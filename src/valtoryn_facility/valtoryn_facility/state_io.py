#!/usr/bin/env python3
"""Coordinator state serialisation for restart-safe order processing.

The order API skeleton is in-memory only; this module adds an honest,
versioned persistence format so a service restart does not lose orders,
idempotency keys, lane reservations, in-flight routes, charge tasks or
robot state. It is a single JSON document written durably and atomically
(unique tmp file, fsync, replace, directory fsync); it is not a database and
provides no replication.

What is preserved across a restart:

* every order record, including PENDING queue entries, IN_PROGRESS routes
  with their node/lane reservations and route indices, NEEDS_VERIFICATION
  parks, and all terminal history;
* the reservation maps, offline set, offline-completion ledger, charge
  tasks and event log;
* robot states including capability declarations, position, availability,
  battery and charging progress;
* coordinator tuning (battery/charge parameters) so restored behaviour
  matches the running configuration.

Timestamps are the caller-supplied simulation/service clock values, not
wall-clock time; a restored coordinator continues on whatever clock the
caller uses.
"""
from __future__ import annotations

import hashlib
import hmac
import json
import os
import tempfile
from pathlib import Path
from typing import Any

from .coordinator import ChargeTask, FleetCoordinator, Order, OrderState, RobotHold
from .dispatch import Capability, OrderRequest, RobotState
from .facility_model import FacilityMap

STATE_FORMAT = "valtoryn-fleet-state"
STATE_VERSION = 1
CHECKSUM_FIELD = "checksum"


ALGORITHM_FIELD = "checksum_alg"
ALG_SHA256 = "sha256"
ALG_HMAC_SHA256 = "hmac-sha256"


class StateFormatError(ValueError):
    """Raised when a state document is malformed or from a newer format."""


def _checksum(document: dict[str, Any], key: bytes | None = None) -> str:
    """Digest over the canonical JSON of the document minus its checksum.

    Without ``key`` this is a plain SHA-256: it detects accidental corruption
    only, since anyone who can edit the file can recompute it. With ``key`` it
    is HMAC-SHA-256, which also detects deliberate edits by anyone without the
    key. The algorithm name is part of the digested payload."""
    payload = {k: v for k, v in document.items() if k != CHECKSUM_FIELD}
    canonical = json.dumps(
        payload, sort_keys=True, separators=(",", ":")
    ).encode("utf-8")
    if key is not None:
        return hmac.new(key, canonical, hashlib.sha256).hexdigest()
    return hashlib.sha256(canonical).hexdigest()


def _verify_checksum(
    document: dict[str, Any],
    path: Path,
    key: bytes | None = None,
    allow_unchecksummed: bool = False,
) -> None:
    recorded = document.get(CHECKSUM_FIELD)
    if recorded is None:
        if allow_unchecksummed and key is None:
            return  # explicit one-time migration of a pre-checksum file
        raise StateFormatError(
            f"{path}: state file has no checksum; refusing to load it "
            "(pre-checksum files need allow_unchecksummed=True, and never "
            "when an integrity key is configured)"
        )
    algorithm = document.get(ALGORITHM_FIELD, ALG_SHA256)
    if key is not None and algorithm != ALG_HMAC_SHA256:
        raise StateFormatError(
            f"{path}: integrity key configured but the file is not "
            f"{ALG_HMAC_SHA256}-protected (downgrade refused)"
        )
    if key is None and algorithm == ALG_HMAC_SHA256:
        raise StateFormatError(
            f"{path}: file is {ALG_HMAC_SHA256}-protected; the integrity key is required"
        )
    if not isinstance(recorded, str) or not hmac.compare_digest(
        recorded, _checksum(document, key)
    ):
        raise StateFormatError(
            f"{path}: state checksum mismatch — file is corrupt or tampered"
        )


def _capability_to_dict(capability: Capability) -> dict[str, Any]:
    return {
        "name": capability.name,
        "kind": capability.kind,
        "verified": capability.verified,
        "verification_ref": capability.verification_ref,
    }


def _capability_from_dict(data: dict[str, Any]) -> Capability:
    return Capability(
        name=data["name"],
        kind=data["kind"],
        verified=bool(data.get("verified", False)),
        verification_ref=data.get("verification_ref", ""),
    )


def _robot_to_dict(robot: RobotState) -> dict[str, Any]:
    return {
        "robot_id": robot.robot_id,
        "at_node": robot.at_node,
        "available": robot.available,
        "battery": robot.battery,
        "capabilities": {
            name: _capability_to_dict(capability)
            for name, capability in sorted(robot.capabilities.items())
        },
    }


def _robot_from_dict(data: dict[str, Any]) -> RobotState:
    return RobotState(
        robot_id=data["robot_id"],
        capabilities={
            name: _capability_from_dict(cap)
            for name, cap in data.get("capabilities", {}).items()
        },
        at_node=data.get("at_node", ""),
        available=bool(data.get("available", True)),
        battery=float(data.get("battery", 1.0)),
    )


def _request_to_dict(request: OrderRequest) -> dict[str, Any]:
    return {
        "order_id": request.order_id,
        "idempotency_key": request.idempotency_key,
        "task_type": request.task_type,
        "required_capabilities": list(request.required_capabilities),
        "pickup_node": request.pickup_node,
        "dropoff_node": request.dropoff_node,
        "require_verified": request.require_verified,
        "priority": request.priority,
        "robot_id": request.robot_id,
    }


def _request_from_dict(data: dict[str, Any]) -> OrderRequest:
    return OrderRequest(
        order_id=data["order_id"],
        idempotency_key=data["idempotency_key"],
        task_type=data["task_type"],
        required_capabilities=tuple(data.get("required_capabilities", ())),
        pickup_node=data["pickup_node"],
        dropoff_node=data["dropoff_node"],
        require_verified=bool(data.get("require_verified", True)),
        priority=int(data.get("priority", 0)),
        robot_id=str(data.get("robot_id", "")),
    )


def _order_to_dict(order: Order) -> dict[str, Any]:
    return {
        "order_id": order.order_id,
        "idempotency_key": order.idempotency_key,
        "request": _request_to_dict(order.request),
        "state": order.state.value,
        "robot_id": order.robot_id,
        "route_nodes": list(order.route_nodes),
        "route_edges": list(order.route_edges),
        "rejection_reason": order.rejection_reason,
        "rejection_detail": order.rejection_detail,
        "queue_detail": order.queue_detail,
        "comms_lost": order.comms_lost,
        "created_at": order.created_at,
        "started_at": order.started_at,
        "completed_at": order.completed_at,
        "history": list(order.history),
    }


def _order_from_dict(data: dict[str, Any]) -> Order:
    try:
        state = OrderState(data["state"])
    except (KeyError, ValueError) as exc:
        raise StateFormatError(f"unknown order state {data.get('state')!r}") from exc
    return Order(
        order_id=data["order_id"],
        idempotency_key=data["idempotency_key"],
        request=_request_from_dict(data["request"]),
        state=state,
        robot_id=data.get("robot_id"),
        route_nodes=tuple(data.get("route_nodes", ())),
        route_edges=tuple(data.get("route_edges", ())),
        rejection_reason=data.get("rejection_reason", ""),
        rejection_detail=data.get("rejection_detail", ""),
        queue_detail=data.get("queue_detail", ""),
        comms_lost=bool(data.get("comms_lost", False)),
        created_at=float(data.get("created_at", 0.0)),
        started_at=data.get("started_at"),
        completed_at=data.get("completed_at"),
        history=list(data.get("history", [])),
    )


def _charge_task_to_dict(task: ChargeTask) -> dict[str, Any]:
    return {
        "robot_id": task.robot_id,
        "charge_node": task.charge_node,
        "node_ids": list(task.node_ids),
        "started_at": task.started_at,
        "docked": task.docked,
        "docked_at": task.docked_at,
    }


def _charge_task_from_dict(data: dict[str, Any]) -> ChargeTask:
    return ChargeTask(
        robot_id=data["robot_id"],
        charge_node=data["charge_node"],
        node_ids=tuple(data.get("node_ids", ())),
        started_at=float(data.get("started_at", 0.0)),
        docked=bool(data.get("docked", False)),
        docked_at=data.get("docked_at"),
    )


def coordinator_to_dict(coordinator: FleetCoordinator) -> dict[str, Any]:
    """Serialise a coordinator's full mutable state to a JSON-able dict."""
    return {
        "format": STATE_FORMAT,
        "version": STATE_VERSION,
        "tuning": {
            "min_battery": coordinator.min_battery,
            "battery_range_m": coordinator.battery_range_m,
            "charge_threshold": coordinator.charge_threshold,
            "charge_resume": coordinator.charge_resume,
            "charge_rate": coordinator.charge_rate,
        },
        "robots": {
            robot_id: _robot_to_dict(robot)
            for robot_id, robot in sorted(coordinator.robots.items())
        },
        "orders": [_order_to_dict(order) for order in coordinator.orders],
        "pending_order_ids": [order.order_id for order in coordinator._pending],
        "active_orders": {
            robot_id: order.order_id
            for robot_id, order in sorted(coordinator._active.items())
        },
        "node_owner": dict(sorted(coordinator.node_owner.items())),
        "edge_owner": dict(sorted(coordinator.edge_owner.items())),
        "routes": {
            robot_id: list(nodes)
            for robot_id, nodes in sorted(coordinator.routes.items())
        },
        "route_edges": {
            robot_id: list(edges)
            for robot_id, edges in sorted(coordinator.route_edges.items())
        },
        "route_index": dict(sorted(coordinator.route_index.items())),
        "offline": sorted(coordinator.offline),
        "offline_completions": dict(sorted(coordinator._offline_completions.items())),
        "charge_tasks": {
            robot_id: _charge_task_to_dict(task)
            for robot_id, task in sorted(coordinator.charge_tasks.items())
        },
        "holds": {
            robot_id: {
                "reason": hold.reason,
                "since": hold.since,
                "order_id": hold.order_id,
                "node_ids": list(hold.node_ids),
                "edge_ids": list(hold.edge_ids),
            }
            for robot_id, hold in sorted(coordinator.holds.items())
        },
        "events": list(coordinator.events),
    }


def coordinator_from_dict(
    facility: FacilityMap, data: dict[str, Any]
) -> FleetCoordinator:
    """Rebuild a coordinator from :func:`coordinator_to_dict` output.

    The facility map is supplied by the caller (it is configuration, not
    mutable state) and must match the document the state was written
    against; node/edge references inside orders and reservations are kept
    verbatim so a mismatched facility surfaces as ordinary runtime errors,
    not silent corruption."""
    if not isinstance(data, dict):
        raise StateFormatError("state document must be a JSON object")
    if data.get("format") != STATE_FORMAT:
        raise StateFormatError(
            f"not a {STATE_FORMAT} document (format={data.get('format')!r})"
        )
    version = data.get("version")
    if version != STATE_VERSION:
        raise StateFormatError(
            f"unsupported state version {version!r}; expected {STATE_VERSION}"
        )

    tuning = data.get("tuning", {})
    coordinator = FleetCoordinator(
        facility,
        {
            robot_id: _robot_from_dict(robot)
            for robot_id, robot in data.get("robots", {}).items()
        },
        min_battery=float(tuning.get("min_battery", 0.25)),
        battery_range_m=float(tuning.get("battery_range_m", 400.0)),
        charge_threshold=float(tuning.get("charge_threshold", 0.30)),
        charge_resume=float(tuning.get("charge_resume", 0.80)),
        charge_rate=float(tuning.get("charge_rate", 0.01)),
    )

    orders = [_order_from_dict(raw) for raw in data.get("orders", [])]
    coordinator.orders = orders
    for order in orders:
        coordinator._by_key[order.idempotency_key] = order
        coordinator._by_id[order.order_id] = order
    coordinator._pending = [
        coordinator._by_id[order_id]
        for order_id in data.get("pending_order_ids", [])
        if order_id in coordinator._by_id
    ]
    coordinator._active = {
        robot_id: coordinator._by_id[order_id]
        for robot_id, order_id in data.get("active_orders", {}).items()
        if order_id in coordinator._by_id
    }

    coordinator.node_owner = dict(data.get("node_owner", {}))
    coordinator.edge_owner = dict(data.get("edge_owner", {}))
    coordinator.routes = {
        robot_id: tuple(nodes)
        for robot_id, nodes in data.get("routes", {}).items()
    }
    coordinator.route_edges = {
        robot_id: tuple(edges)
        for robot_id, edges in data.get("route_edges", {}).items()
    }
    coordinator.route_index = {
        robot_id: int(index)
        for robot_id, index in data.get("route_index", {}).items()
    }
    coordinator.offline = set(data.get("offline", []))
    coordinator._offline_completions = {
        robot_id: float(t)
        for robot_id, t in data.get("offline_completions", {}).items()
    }
    coordinator.charge_tasks = {
        robot_id: _charge_task_from_dict(raw)
        for robot_id, raw in data.get("charge_tasks", {}).items()
    }
    coordinator.holds = {
        robot_id: RobotHold(
            robot_id=robot_id,
            reason=str(raw.get("reason", "")),
            since=float(raw.get("since", 0.0)),
            order_id=str(raw.get("order_id", "")),
            node_ids=tuple(raw.get("node_ids", ())),
            edge_ids=tuple(raw.get("edge_ids", ())),
        )
        for robot_id, raw in data.get("holds", {}).items()
    }
    coordinator.events = list(data.get("events", []))
    return coordinator


def _fsync_directory(directory: Path) -> None:
    """Flush a directory entry so the rename survives a crash (POSIX)."""
    try:
        fd = os.open(directory, os.O_RDONLY)
    except OSError:
        return  # e.g. Windows: directories cannot be opened this way
    try:
        os.fsync(fd)
    except OSError:
        pass
    finally:
        os.close(fd)


def save_state(
    coordinator: FleetCoordinator, path: str | Path, key: bytes | None = None
) -> Path:
    """Write coordinator state durably and atomically.

    The document goes to a uniquely named temporary file in the target
    directory (two writers can never share one), is flushed and fsynced, then
    renamed over ``path`` and the directory is fsynced, so a crash leaves
    either the old or the new file — never a truncated one. ``key`` selects
    HMAC-SHA-256 integrity (see :func:`_checksum`)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    document = coordinator_to_dict(coordinator)
    document[ALGORITHM_FIELD] = ALG_HMAC_SHA256 if key is not None else ALG_SHA256
    document[CHECKSUM_FIELD] = _checksum(document, key)
    fd, tmp_name = tempfile.mkstemp(
        dir=path.parent, prefix=path.name + ".", suffix=".tmp"
    )
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as fh:
            fh.write(json.dumps(document, indent=2, sort_keys=True))
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp_name, path)
    except BaseException:
        try:
            os.unlink(tmp_name)
        except OSError:
            pass
        raise
    _fsync_directory(path.parent)
    return path


def load_state(
    facility: FacilityMap,
    path: str | Path,
    key: bytes | None = None,
    allow_unchecksummed: bool = False,
) -> FleetCoordinator:
    """Load coordinator state previously written by :func:`save_state`.

    A checksum is mandatory. ``allow_unchecksummed`` exists only to migrate a
    file written before checksums existed; it is refused when ``key`` is set.
    ``key`` must match the key used to write an HMAC-protected file."""
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8"))
    except FileNotFoundError:
        raise
    except json.JSONDecodeError as exc:
        raise StateFormatError(f"{path}: invalid JSON: {exc}") from exc
    if not isinstance(data, dict):
        raise StateFormatError(f"{path}: state document must be a JSON object")
    _verify_checksum(data, path, key, allow_unchecksummed)
    return coordinator_from_dict(facility, data)
