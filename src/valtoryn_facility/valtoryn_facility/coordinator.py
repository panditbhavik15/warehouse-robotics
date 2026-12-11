#!/usr/bin/env python3
"""Minimal reservation/queue fleet coordinator baseline (FR-F4, ADR-008).

Coordination model implemented here:

* **Queueing.** Orders arrive, are dispatched by capability matching, and only
  start when their whole route can be reserved.
* **Reservation.** A robot reserves every node and every lane of its route
  atomically: all-or-nothing. It then releases each node/lane as it advances.
  Because a robot never holds reservations while waiting for more, the baseline
  cannot deadlock; the cost is reduced concurrency on shared aisles. This is
  the documented "minimal baseline", not the full negotiation/RMF behaviour.
* **Order lifecycle.** PENDING -> IN_PROGRESS -> COMPLETED, with REJECTED for
  default-deny/invalid orders, FAILED for a confirmed failed execution, and
  NEEDS_VERIFICATION for an ambiguous pick/drop outcome (FR-F6). Verification
  is never guessed: an ambiguous outcome parks the order until an operator
  resolves it.
* **Idempotency.** Re-submitting a request with the same idempotency key
  returns the existing order and never creates a duplicate (FR-F6).
* **Comms loss.** The whole route is released to the robot at assignment, so a
  robot that loses connectivity finishes its released base and reports on
  reconnect (FR-F3 store-and-forward). The order is only marked COMPLETED
  after that reconciliation, and it records that comms were lost.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from enum import Enum
from typing import Any

from .dispatch import (
    DEFAULT_MIN_BATTERY,
    Assignment,
    OrderRequest,
    Rejection,
    RobotState,
    select_robot,
)
from .facility_model import FacilityMap


class IdempotencyConflict(ValueError):
    """An idempotency key was reused for a different request."""


class OrderState(str, Enum):
    PENDING = "PENDING"
    IN_PROGRESS = "IN_PROGRESS"
    NEEDS_VERIFICATION = "NEEDS_VERIFICATION"
    COMPLETED = "COMPLETED"
    FAILED = "FAILED"
    REJECTED = "REJECTED"


TERMINAL_STATES = {
    OrderState.COMPLETED,
    OrderState.FAILED,
    OrderState.REJECTED,
}

# A delay reason is free text from a robot gateway, so it is bounded before it
# enters responses, events and logs.
MAX_DELAY_REASON = 200


def _finite_non_negative(value: Any, name: str) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number >= 0")
    number = float(value)
    if not math.isfinite(number) or number < 0.0:
        raise ValueError(f"{name} must be a finite number >= 0, got {value!r}")
    return number


@dataclass
class ChargeTask:
    """Internal charge dispatch for one robot (not a WMS order).

    The robot reserves a lane route to the nearest reachable charging station,
    docks on arrival, and recharges only while ``tick`` advances simulated
    time. It is released back to the available pool once battery reaches
    ``charge_resume`` (hysteresis above ``charge_threshold`` so a robot does
    not oscillate between charging and dispatch)."""

    robot_id: str
    charge_node: str
    node_ids: tuple[str, ...]
    started_at: float = 0.0
    docked: bool = False
    docked_at: float | None = None


@dataclass
class RobotHold:
    """A robot whose position/payload state is unconfirmed after a failed or
    ambiguous outcome reported mid-route.

    The robot stays unavailable and keeps reserving the node it last
    confirmed and the lane it was driving, so no other robot can be routed
    into where it may physically be, until a positive position confirmation
    (:meth:`FleetCoordinator.clear_hold`)."""

    robot_id: str
    reason: str
    since: float
    order_id: str
    node_ids: tuple[str, ...]
    edge_ids: tuple[str, ...]


@dataclass
class ProgressReport:
    """A timestamped progress/ETA report from one robot gateway (ADR-015).

    The robot states where it is on its reserved route and how many seconds it
    still needs. The coordinator stores that statement; it does not verify it
    and does not extrapolate it. A report adds no time window to any
    reservation. ``reported_at`` is coordinator time ``t`` supplied by the
    caller, not a wall-clock reading."""

    robot_id: str
    order_id: str | None
    node_id: str
    route_index: int
    route_length: int
    eta_seconds: float | None
    delay_reason: str
    reported_at: float

    @property
    def fraction(self) -> float:
        """Route index as a fraction of the nodes left behind (0..1)."""
        if self.route_length <= 1:
            return 1.0
        return min(1.0, max(0.0, self.route_index / (self.route_length - 1)))

    def snapshot(self, now: float | None = None, stale_after: float = 0.0) -> dict[str, Any]:
        age = None if now is None else round(max(0.0, now - self.reported_at), 3)
        return {
            "robot_id": self.robot_id,
            "order_id": self.order_id,
            "node_id": self.node_id,
            "route_index": self.route_index,
            "route_length": self.route_length,
            "fraction": round(self.fraction, 3),
            "eta_seconds": (
                None if self.eta_seconds is None else round(self.eta_seconds, 3)
            ),
            "delay_reason": self.delay_reason,
            "reported_at": round(self.reported_at, 3),
            "age_seconds": age,
            "stale": None if age is None else age > stale_after,
        }


@dataclass
class Order:
    order_id: str
    idempotency_key: str
    request: OrderRequest
    state: OrderState = OrderState.PENDING
    robot_id: str | None = None
    route_nodes: tuple[str, ...] = ()
    route_edges: tuple[str, ...] = ()
    rejection_reason: str = ""
    rejection_detail: str = ""
    queue_detail: str = ""
    comms_lost: bool = False
    created_at: float = 0.0
    started_at: float | None = None
    completed_at: float | None = None
    history: list[str] = field(default_factory=list)

    @property
    def duration(self) -> float | None:
        if self.started_at is None or self.completed_at is None:
            return None
        return self.completed_at - self.started_at

    def snapshot(self) -> dict[str, Any]:
        return {
            "order_id": self.order_id,
            "idempotency_key": self.idempotency_key,
            "task_type": self.request.task_type,
            "pickup_node": self.request.pickup_node,
            "dropoff_node": self.request.dropoff_node,
            "state": self.state.value,
            "robot_id": self.robot_id,
            "comms_lost": self.comms_lost,
            "rejection_reason": self.rejection_reason,
            "rejection_detail": self.rejection_detail,
            "queue_detail": self.queue_detail,
            "created_at": round(self.created_at, 3),
            "started_at": None if self.started_at is None else round(self.started_at, 3),
            "completed_at": (
                None if self.completed_at is None else round(self.completed_at, 3)
            ),
            "duration": None if self.duration is None else round(self.duration, 3),
        }


def _request_differences(old: OrderRequest, new: OrderRequest) -> list[str]:
    """Names of the fields that differ between two requests (``order_id`` excluded:
    the API generates a fresh one for every call, so a replay legitimately differs)."""
    fields = (
        "task_type",
        "required_capabilities",
        "pickup_node",
        "dropoff_node",
        "require_verified",
        "priority",
        "robot_id",
    )
    return [f for f in fields if getattr(old, f) != getattr(new, f)]


class FleetCoordinator:
    """Reservation/queue baseline over one facility model and a robot set."""

    def __init__(
        self,
        facility: FacilityMap,
        robots: dict[str, RobotState],
        min_battery: float = DEFAULT_MIN_BATTERY,
        battery_range_m: float = 400.0,
        charge_threshold: float = 0.30,
        charge_resume: float = 0.80,
        charge_rate: float = 0.01,
        progress_stale_after: float = 60.0,
    ) -> None:
        if progress_stale_after < 0:
            raise ValueError("progress_stale_after must be >= 0")
        self.facility = facility
        self.robots = robots
        self.min_battery = min_battery
        self.battery_range_m = battery_range_m
        self.charge_threshold = charge_threshold
        self.charge_resume = charge_resume
        self.charge_rate = charge_rate
        self.progress_stale_after = progress_stale_after
        self.orders: list[Order] = []
        self.node_owner: dict[str, str] = {}
        self.edge_owner: dict[str, str] = {}
        self.routes: dict[str, tuple[str, ...]] = {}
        self.route_edges: dict[str, tuple[str, ...]] = {}
        self.route_index: dict[str, int] = {}
        self.offline: set[str] = set()
        # Indexes that keep lookups independent of backlog size: the order-id
        # index, the PENDING worklist and each robot's active order. Without them
        # every submit/lookup/complete scanned ``self.orders`` and per-order cost
        # grew with the queue (measured by the ``cycle`` benchmark workload).
        self._by_key: dict[str, Order] = {}
        self._by_id: dict[str, Order] = {}
        self._pending: list[Order] = []
        self._active: dict[str, Order] = {}
        self._offline_completions: dict[str, float] = {}
        self.charge_tasks: dict[str, ChargeTask] = {}
        self.holds: dict[str, RobotHold] = {}
        # Latest robot-reported progress/ETA per robot. Runtime-only: these
        # statements describe a live route and are dropped on restart and when
        # the route ends (``_release``).
        self.progress: dict[str, ProgressReport] = {}
        self.last_t = 0.0
        self.events: list[str] = []

    # ---- intake -------------------------------------------------------
    def submit(self, request: OrderRequest, t: float = 0.0) -> Order:
        existing = self._by_key.get(request.idempotency_key)
        if existing is not None:
            changed = _request_differences(existing.request, request)
            if changed:
                raise IdempotencyConflict(
                    f"idempotency key {request.idempotency_key!r} was already used "
                    f"for order {existing.order_id!r} with a different request "
                    f"({', '.join(changed)})"
                )
            self._log(t, f"idempotent replay for key {request.idempotency_key!r}")
            return existing
        if request.order_id in self._by_id:
            raise ValueError(
                f"order_id {request.order_id!r} already exists with a different idempotency key"
            )

        order = Order(
            order_id=request.order_id,
            idempotency_key=request.idempotency_key,
            request=request,
            created_at=t,
        )
        self.orders.append(order)
        self._by_key[request.idempotency_key] = order
        self._by_id[order.order_id] = order
        order.history.append(f"t={t:.2f} submitted")
        for node_id in (request.pickup_node, request.dropoff_node):
            if node_id not in self.facility.nodes:
                order.state = OrderState.REJECTED
                order.rejection_reason = "INVALID_ORDER"
                order.rejection_detail = f"unknown facility node {node_id!r}"
                order.history.append(f"t={t:.2f} rejected: unknown node {node_id!r}")
                return order
        self._pending.append(order)
        return order

    # ---- dispatch -----------------------------------------------------
    def assign_pending(self, t: float = 0.0) -> list[Order]:
        """Dispatch and reserve every PENDING order that can start now."""
        started: list[Order] = []
        pending = list(self._pending)
        pending.sort(key=lambda o: (-o.request.priority, o.created_at, o.order_id))
        for order in pending:
            assignment = select_robot(
                order.request,
                self.robots,
                self.facility,
                self.min_battery,
                blocked_nodes=self.node_owner,
                blocked_edges=self.edge_owner,
                low_battery_retryable=self._has_chargers(),
                recovering=set(self.charge_tasks) | set(self.holds),
                offline=self.offline,
            )
            if isinstance(assignment, Rejection):
                if assignment.retryable:
                    # Transient denial (busy robot, low battery, lanes reserved
                    # by another robot): keep the order queued for the next
                    # dispatch pass instead of rejecting it permanently.
                    order.queue_detail = assignment.detail
                    order.history.append(
                        f"t={t:.2f} queued: {assignment.detail}"
                    )
                    continue
                order.state = OrderState.REJECTED
                order.rejection_reason = assignment.reason
                order.rejection_detail = assignment.detail
                order.history.append(
                    f"t={t:.2f} denied ({assignment.reason}): {assignment.detail}"
                )
                continue
            self._try_start(order, assignment, t, started)
        # Orders this pass could not start stay queued; the rest left PENDING.
        self._pending = [o for o in pending if o.state is OrderState.PENDING]
        return started

    def _try_start(
        self,
        order: Order,
        assignment: Assignment,
        t: float,
        started: list[Order],
    ) -> None:
        robot_id = assignment.robot_id
        node_ids = assignment.node_ids
        edge_ids = assignment.edge_ids
        if not self._try_reserve(robot_id, node_ids, edge_ids):
            order.queue_detail = "route held by another robot"
            order.history.append(f"t={t:.2f} queued: route held by another robot")
            return

        order.state = OrderState.IN_PROGRESS
        order.robot_id = robot_id
        order.route_nodes = node_ids
        order.route_edges = edge_ids
        order.started_at = t
        order.queue_detail = ""
        order.history.append(
            f"t={t:.2f} started on {robot_id} ({len(node_ids)} nodes, "
            f"{len(edge_ids)} lanes reserved)"
        )
        robot = self.robots[robot_id]
        robot.available = False
        self._active[robot_id] = order
        self.routes[robot_id] = node_ids
        self.route_edges[robot_id] = edge_ids
        self.route_index[robot_id] = 0
        self._log(t, f"{order.order_id} started on {robot_id}")
        started.append(order)

    def _try_reserve(
        self, robot_id: str, node_ids: tuple[str, ...], edge_ids: tuple[str, ...]
    ) -> bool:
        for node_id in node_ids:
            owner = self.node_owner.get(node_id)
            if owner is not None and owner != robot_id:
                return False
        for edge_id in edge_ids:
            owner = self.edge_owner.get(edge_id)
            if owner is not None and owner != robot_id:
                return False
        for node_id in node_ids:
            self.node_owner[node_id] = robot_id
        for edge_id in edge_ids:
            self.edge_owner[edge_id] = robot_id
        return True

    # ---- execution ----------------------------------------------------
    def active_order(self, robot_id: str) -> Order | None:
        return self._active.get(robot_id)

    def advance_to(self, robot_id: str, node_id: str, t: float = 0.0) -> None:
        """Record that a robot reached ``node_id``; release nodes it has left."""
        route = self.routes.get(robot_id)
        if route is None:
            raise KeyError(f"robot {robot_id!r} holds no route")
        if node_id not in route:
            raise KeyError(f"node {node_id!r} is not on the route of {robot_id!r}")
        # A route may legitimately revisit a node (a pickup that is not on the
        # way from the robot's position to the dropoff forces a retrace), so
        # look for the node from the current index onwards, never before it.
        current = self.route_index[robot_id]
        try:
            index = route.index(node_id, current)
        except ValueError:
            raise ValueError(
                f"{robot_id!r} cannot move backwards along its route"
            ) from None
        # Only release a node/lane that the route does not visit again: a route
        # that retraces a lane lists it twice, and releasing it on the first pass
        # would drop the reservation the robot still needs later.
        upcoming_nodes = set(route[index:])
        for passed in route[:index]:
            if passed in upcoming_nodes:
                continue
            if self.node_owner.get(passed) == robot_id:
                del self.node_owner[passed]
        edges = self.route_edges[robot_id]
        upcoming_edges = set(edges[index:])
        for passed_edge in edges[:index]:
            if passed_edge in upcoming_edges:
                continue
            if self.edge_owner.get(passed_edge) == robot_id:
                del self.edge_owner[passed_edge]
        self.route_index[robot_id] = index
        self.robots[robot_id].at_node = node_id

        task = self.charge_tasks.get(robot_id)
        if (
            task is not None
            and not task.docked
            and node_id == task.charge_node
            and index == len(route) - 1
        ):
            task.docked = True
            task.docked_at = t
            self._log(t, f"{robot_id} docked at charger node {node_id}")

    # ---- charging -----------------------------------------------------
    def _has_chargers(self) -> bool:
        return any(
            asset.available and asset.parent_node in self.facility.nodes
            for asset in self.facility.assets_of_type("charging_station")
        )

    def maybe_send_to_charge(self, robot_id: str, t: float = 0.0) -> bool:
        """Dispatch an idle, low-battery robot to the nearest reachable charger.

        Returns True when a charge route was reserved. The robot keeps its
        normal lane reservations while driving to the station, so charging
        obeys the same traffic rules as order work. A robot already at a
        charger node docks immediately; one with an empty battery (0%) is
        stranded and is left alone rather than sent driving on nothing."""
        robot = self.robots.get(robot_id)
        if robot is None:
            return False
        if (
            not robot.available
            or robot_id in self.offline
            or robot_id in self._active
            or robot_id in self.charge_tasks
        ):
            return False
        if not (0.0 < robot.battery < self.charge_threshold):
            return False

        # Charger contention: a charger node hosts at most one robot — skip
        # nodes already claimed by another robot's charge task (docked or
        # still en route).
        claimed = {
            task.charge_node
            for rid, task in self.charge_tasks.items()
            if rid != robot_id
        }
        best: tuple[str, Any] | None = None
        for asset in self.facility.assets_of_type("charging_station"):
            if not asset.available or asset.parent_node not in self.facility.nodes:
                continue
            node_id = asset.parent_node
            if node_id in claimed:
                continue
            route = self.facility.shortest_path(
                robot.at_node,
                node_id,
                blocked_nodes=self.node_owner,
                blocked_edges=self.edge_owner,
            )
            if route is not None and (
                best is None or route.duration < best[1].duration
            ):
                best = (node_id, route)
        if best is None:
            return False

        charge_node, route = best
        if not self._try_reserve(robot_id, route.node_ids, route.edge_ids):
            return False

        robot.available = False
        self.routes[robot_id] = route.node_ids
        self.route_edges[robot_id] = route.edge_ids
        self.route_index[robot_id] = 0
        task = ChargeTask(
            robot_id=robot_id,
            charge_node=charge_node,
            node_ids=route.node_ids,
            started_at=t,
            docked=not route.edge_ids,
            docked_at=t if not route.edge_ids else None,
        )
        self.charge_tasks[robot_id] = task
        self._log(
            t,
            f"{robot_id} dispatched to charger at {charge_node} "
            f"(battery {robot.battery:.0%})",
        )
        return True

    def tick(self, dt: float, t: float = 0.0) -> None:
        """Advance charging for docked robots by ``dt`` seconds of sim time.

        Callers without a simulation clock (e.g. a live robot gateway) drive
        this explicitly; the coordinator itself has no wall-clock assumption."""
        if dt <= 0:
            return
        for robot_id, task in list(self.charge_tasks.items()):
            if not task.docked:
                continue
            robot = self.robots[robot_id]
            robot.battery = min(1.0, robot.battery + self.charge_rate * dt)
            if robot.battery >= self.charge_resume:
                self._finish_charge(robot_id, t)

    def _finish_charge(self, robot_id: str, t: float) -> None:
        robot = self.robots[robot_id]
        self._release(robot_id)
        robot.available = True
        self.routes.pop(robot_id, None)
        self.route_edges.pop(robot_id, None)
        self.route_index.pop(robot_id, None)
        self.charge_tasks.pop(robot_id, None)
        self._log(t, f"{robot_id} charged to {robot.battery:.0%}; back in service")

    def set_battery(self, robot_id: str, level: float, t: float = 0.0) -> None:
        """Record a *reported* state of charge (0..1) and react to it.

        This is the live-gateway counterpart of ``consume_distance``/``tick``
        (which model battery in simulation): a docked robot that reports at or
        above ``charge_resume`` returns to service, and an idle robot below
        ``charge_threshold`` is sent to a charger. Raises ``ValueError`` for a
        non-finite or out-of-range level and ``KeyError`` for an unknown robot."""
        if not (level == level and 0.0 <= level <= 1.0):
            raise ValueError(f"battery level must be within 0..1, got {level!r}")
        robot = self.robots[robot_id]
        robot.battery = float(level)
        task = self.charge_tasks.get(robot_id)
        if task is not None:
            if task.docked and robot.battery >= self.charge_resume:
                self._finish_charge(robot_id, t)
        else:
            self.maybe_send_to_charge(robot_id, t)

    def consume_distance(self, robot_id: str, distance: float) -> None:
        robot = self.robots[robot_id]
        robot.battery = max(0.0, robot.battery - distance / self.battery_range_m)

    def complete_route(self, robot_id: str, t: float = 0.0) -> Order | None:
        """Finish the active order once the robot has reported its last node.

        Raises ``ValueError`` if the final route node has not been reported."""
        order = self.active_order(robot_id)
        if order is None:
            return None
        route = self.routes.get(robot_id, ())
        if route and self.route_index.get(robot_id, 0) < len(route) - 1:
            # Completing early would release every reservation under a robot
            # that is still driving its route.
            raise ValueError(
                f"{robot_id!r} has not reported the final route node "
                f"{route[-1]!r} (last reported {route[self.route_index.get(robot_id, 0)]!r}); "
                "route cannot be completed"
            )
        if robot_id in self.offline:
            self._offline_completions[robot_id] = t
            order.history.append(
                f"t={t:.2f} released base completed while offline; awaiting reconciliation"
            )
            self._log(t, f"{order.order_id} base completed offline on {robot_id}")
            return None
        return self._finalise(order, t)

    def _finalise(self, order: Order, t: float) -> Order:
        order.state = OrderState.COMPLETED
        order.completed_at = t
        order.history.append(f"t={t:.2f} completed")
        self._detach_robot(order)
        self._log(t, f"{order.order_id} completed")
        return order

    def _detach_robot(self, order: Order) -> None:
        """Release the robot's route resources, but only if ``order`` owns them.

        Resources are keyed by robot, not by order. An order parked in
        NEEDS_VERIFICATION no longer owns its former robot's reservations (the
        robot may already be executing another order), so resolving it later
        must not release, reset or free anything that now belongs to the
        robot's current order."""
        robot_id = order.robot_id
        if robot_id is None or self._active.get(robot_id) is not order:
            return
        self._release(robot_id)
        self.robots[robot_id].available = True
        self._active.pop(robot_id, None)
        self.routes.pop(robot_id, None)
        self.route_edges.pop(robot_id, None)
        self.route_index.pop(robot_id, None)
        self._offline_completions.pop(robot_id, None)

    def _hold_or_release(self, order: Order, reason: str, t: float) -> None:
        """Free the robot if its position is known, otherwise hold it in place.

        If the robot already reported the final route node its position is
        known and everything is released as before. Mid-route it may be
        stopped anywhere on its current lane, so the last confirmed node, the
        lane it was driving and the node ahead stay reserved and the robot
        stays unavailable until :meth:`clear_hold`."""
        robot_id = order.robot_id
        if robot_id is None or self._active.get(robot_id) is not order:
            return
        route = self.routes.get(robot_id, ())
        index = self.route_index.get(robot_id, 0)
        if not route or index >= len(route) - 1:
            self._detach_robot(order)
            return
        edges = self.route_edges.get(robot_id, ())
        keep_nodes = tuple(route[index : index + 2])
        keep_edges = tuple(edges[index : index + 1])
        self._release(robot_id)
        for node_id in keep_nodes:
            self.node_owner[node_id] = robot_id
        for edge_id in keep_edges:
            self.edge_owner[edge_id] = robot_id
        self.robots[robot_id].available = False
        self._active.pop(robot_id, None)
        self.routes.pop(robot_id, None)
        self.route_edges.pop(robot_id, None)
        self.route_index.pop(robot_id, None)
        self._offline_completions.pop(robot_id, None)
        self.holds[robot_id] = RobotHold(
            robot_id, reason, t, order.order_id, keep_nodes, keep_edges
        )
        order.history.append(
            f"t={t:.2f} {robot_id} held at {route[index]!r} ({reason}); "
            "lane stays reserved until its position is confirmed"
        )
        self._log(t, f"{robot_id} held at {route[index]} ({reason})")

    def abort_charge(self, robot_id: str, t: float = 0.0, reason: str = "charge route failed") -> bool:
        """Give up a charge task whose route could not be driven.

        Like a failed outcome mid-route, the robot's position is unconfirmed,
        so it is held (last node, lane, node ahead stay reserved) rather than
        released. A robot that already reached its charger (route finished)
        is simply returned to service. Returns False if no charge task exists."""
        task = self.charge_tasks.get(robot_id)
        if task is None:
            return False
        route = self.routes.get(robot_id, ())
        index = self.route_index.get(robot_id, 0)
        edges = self.route_edges.get(robot_id, ())
        del self.charge_tasks[robot_id]
        self._release(robot_id)
        robot = self.robots[robot_id]
        for container in (self.routes, self.route_edges, self.route_index):
            container.pop(robot_id, None)
        if not route or index >= len(route) - 1:
            robot.available = True
            self._log(t, f"{robot_id} charge task aborted at {robot.at_node} ({reason})")
            return True
        keep_nodes = tuple(route[index : index + 2])
        keep_edges = tuple(edges[index : index + 1])
        for node_id in keep_nodes:
            self.node_owner[node_id] = robot_id
        for edge_id in keep_edges:
            self.edge_owner[edge_id] = robot_id
        robot.available = False
        self.holds[robot_id] = RobotHold(robot_id, reason, t, "", keep_nodes, keep_edges)
        self._log(t, f"{robot_id} held at {route[index]} ({reason})")
        return True

    def clear_hold(
        self, robot_id: str, node_id: str, t: float = 0.0, force: bool = False
    ) -> None:
        """Positively confirm where a held robot is and return it to service.

        ``node_id`` must be inside the area the hold still reserves (its last
        confirmed node, the lane it was driving, the node ahead) unless
        ``force`` is set for an operator who has verified the robot elsewhere.
        Raises ``KeyError`` if the robot is not held and ``ValueError`` for an
        unknown node or a position outside the held area."""
        hold = self.holds.get(robot_id)
        if hold is None:
            raise KeyError(f"robot {robot_id!r} is not held")
        if node_id not in self.facility.nodes:
            raise ValueError(f"unknown facility node {node_id!r}")
        if node_id not in hold.node_ids and not force:
            raise ValueError(
                f"{node_id!r} is outside the area held for {robot_id!r} "
                f"({', '.join(hold.node_ids)}); confirm with force after "
                "verifying the robot's position"
            )
        self._release(robot_id)
        del self.holds[robot_id]
        robot = self.robots[robot_id]
        robot.at_node = node_id
        robot.available = robot_id not in self.charge_tasks
        self._log(t, f"{robot_id} hold cleared at {node_id}")

    def _release(self, robot_id: str) -> None:
        self.progress.pop(robot_id, None)
        for node_id in [n for n, owner in self.node_owner.items() if owner == robot_id]:
            del self.node_owner[node_id]
        for edge_id in [e for e, owner in self.edge_owner.items() if owner == robot_id]:
            del self.edge_owner[edge_id]

    # ---- progress and wait estimates ----------------------------------
    def report_progress(
        self,
        robot_id: str,
        *,
        eta_seconds: float | None = None,
        delay_reason: str = "",
        t: float = 0.0,
    ) -> ProgressReport:
        """Record a robot's own progress/ETA statement for its current route.

        ``eta_seconds`` is the remaining time the robot reports; ``None`` means
        it gives no time. ``delay_reason`` is optional free text. The report is
        stored against the robot and the current route index; it never changes
        a reservation, the queue order or an order state. Raises ``KeyError``
        when the robot holds no route and ``ValueError`` for a bad ETA or
        reason."""
        route = self.routes.get(robot_id)
        if route is None:
            raise KeyError(f"robot {robot_id!r} holds no reserved route")
        eta = None if eta_seconds is None else _finite_non_negative(eta_seconds, "eta_seconds")
        if not isinstance(delay_reason, str):
            raise ValueError("delay_reason must be a string")
        reason = delay_reason.strip()
        if len(reason) > MAX_DELAY_REASON:
            raise ValueError(
                f"delay_reason must be at most {MAX_DELAY_REASON} characters"
            )
        index = self.route_index.get(robot_id, 0)
        order = self._active.get(robot_id)
        report = ProgressReport(
            robot_id=robot_id,
            order_id=None if order is None else order.order_id,
            node_id=route[index],
            route_index=index,
            route_length=len(route),
            eta_seconds=eta,
            delay_reason=reason,
            reported_at=float(t),
        )
        self.progress[robot_id] = report
        detail = f"ETA {eta:.1f}s" if eta is not None else "no ETA"
        if reason:
            detail += f", delay: {reason}"
        self._log(
            t,
            f"{robot_id} progress {index + 1}/{len(route)} at {route[index]} ({detail})",
        )
        return report

    def robot_progress(self, robot_id: str) -> ProgressReport | None:
        """Latest stored report for ``robot_id``, or ``None``."""
        return self.progress.get(robot_id)

    def progress_view(self, robot_id: str | None, now: float | None = None) -> dict[str, Any] | None:
        """JSON view of a robot's latest report, with age and staleness."""
        if robot_id is None:
            return None
        report = self.progress.get(robot_id)
        if report is None:
            return None
        return report.snapshot(self._now(now), self.progress_stale_after)

    def _now(self, now: float | None) -> float:
        return self.last_t if now is None else float(now)

    def queue_wait_estimate(self, now: float | None = None) -> dict[str, Any]:
        """Lower bound on the wait for a queued order, from reported ETAs.

        The bound is the longest fresh remaining time among robots that hold a
        reservation or a charge task. It is a lower bound, not an arrival
        estimate: a queued order has no assigned robot and no fixed route yet,
        and a robot without a fresh report contributes nothing. Robots that
        hold resources but have no usable report are listed so a caller can
        see that the bound is incomplete."""
        moment = self._now(now)
        holders = (
            set(self.node_owner.values())
            | set(self.edge_owner.values())
            | set(self.charge_tasks)
        )
        fresh: list[tuple[str, float]] = []
        stale: list[str] = []
        unreported: list[str] = []
        for holder in sorted(holders):
            report = self.progress.get(holder)
            if report is None or report.eta_seconds is None:
                unreported.append(holder)
                continue
            if moment - report.reported_at > self.progress_stale_after:
                stale.append(holder)
                continue
            fresh.append((holder, report.eta_seconds))
        return {
            "estimate_seconds": (
                None if not fresh else round(max(eta for _, eta in fresh), 3)
            ),
            "kind": "lower_bound",
            "basis": (
                "longest reported remaining time among robots that hold a "
                "reservation or a charge task"
            ),
            "reporting_robots": [robot_id for robot_id, _ in fresh],
            "stale_robots": stale,
            "unreported_robots": unreported,
        }

    def order_snapshot(self, order: Order, now: float | None = None) -> dict[str, Any]:
        """Order JSON plus live progress or a queue wait estimate.

        ``progress`` is set for an IN_PROGRESS order with a report from its
        robot. ``wait_estimate`` is set for a PENDING order. Both are ``None``
        otherwise. Neither field is persisted: they describe live reports."""
        data = order.snapshot()
        data["progress"] = (
            self.progress_view(order.robot_id, now)
            if order.state is OrderState.IN_PROGRESS
            else None
        )
        data["wait_estimate"] = (
            self.queue_wait_estimate(now) if order.state is OrderState.PENDING else None
        )
        return data

    # ---- verification and connectivity --------------------------------
    def report_outcome(
        self, order_id: str, confirmed: bool | None, t: float = 0.0
    ) -> Order:
        """Report a pick/drop outcome; ``None`` means ambiguous (needs verification)."""
        order = self._order(order_id)
        if order.state not in (OrderState.IN_PROGRESS, OrderState.NEEDS_VERIFICATION):
            raise ValueError(
                f"order {order_id!r} is {order.state.value}; outcome cannot be reported"
            )
        if confirmed is None:
            order.state = OrderState.NEEDS_VERIFICATION
            order.history.append(
                f"t={t:.2f} ambiguous pick/drop outcome; parked for verification"
            )
            self._hold_or_release(order, "ambiguous pick/drop outcome", t)
            self._log(t, f"{order_id} needs verification")
            return order
        if confirmed:
            if order.state is OrderState.NEEDS_VERIFICATION:
                order.history.append(f"t={t:.2f} verification confirmed")
                return self._finalise(order, t)
            order.history.append(f"t={t:.2f} outcome confirmed")
            return self._finalise(order, t)
        order.state = OrderState.FAILED
        order.completed_at = t
        order.history.append(f"t={t:.2f} outcome reported failed")
        self._hold_or_release(order, "outcome reported failed", t)
        self._log(t, f"{order_id} failed")
        return order

    def go_offline(self, robot_id: str, t: float = 0.0) -> None:
        self.offline.add(robot_id)
        order = self.active_order(robot_id)
        if order is not None:
            order.comms_lost = True
            order.history.append(
                f"t={t:.2f} connectivity lost; robot continues its released base"
            )
        self._log(t, f"{robot_id} offline; released base continues")

    def go_online(self, robot_id: str, t: float = 0.0) -> Order | None:
        self.offline.discard(robot_id)
        order = self.active_order(robot_id)
        self._log(t, f"{robot_id} online")
        if robot_id in self._offline_completions and order is not None:
            completed = self._finalise(order, t)
            completed.history.append(f"t={t:.2f} reconciled after reconnect")
            return completed
        return order

    # ---- reporting ----------------------------------------------------
    def _order(self, order_id: str) -> Order:
        order = self._by_id.get(order_id)
        if order is None:
            raise KeyError(f"unknown order {order_id!r}")
        return order

    def order(self, order_id: str) -> Order:
        """Look an order up by id through the index (backlog-independent)."""
        return self._order(order_id)

    def has_order(self, order_id: str) -> bool:
        return order_id in self._by_id

    def record_event(self, t: float, message: str) -> None:
        """Append an externally observed event (monitors, gateways) to the log."""
        self._log(t, message)

    # The event log is a diagnostic ring buffer: it is persisted and returned
    # in every snapshot, so it must not grow without bound.
    MAX_EVENTS = 10_000

    def _log(self, t: float, message: str) -> None:
        self.last_t = max(self.last_t, float(t))
        self.events.append(f"t={t:.2f} {message}")
        excess = len(self.events) - self.MAX_EVENTS
        if excess > 0:
            del self.events[:excess]

    def prune_terminal(self, keep: int) -> int:
        """Drop the oldest finished orders, keeping the newest ``keep``.

        Only COMPLETED/FAILED/REJECTED orders are removed (never PENDING,
        IN_PROGRESS or NEEDS_VERIFICATION). Their idempotency keys are
        forgotten with them, so a replay of a pruned key creates a new order:
        choose ``keep`` larger than the WMS retry window. Returns the number
        removed."""
        if keep < 0:
            raise ValueError("keep must be >= 0")
        finished = [o for o in self.orders if o.state in TERMINAL_STATES]
        doomed = finished[: max(0, len(finished) - keep)]
        if not doomed:
            return 0
        gone = {id(o) for o in doomed}
        self.orders = [o for o in self.orders if id(o) not in gone]
        for order in doomed:
            self._by_id.pop(order.order_id, None)
            if self._by_key.get(order.idempotency_key) is order:
                del self._by_key[order.idempotency_key]
        return len(doomed)

    def pending_orders(self) -> list[Order]:
        return list(self._pending)

    def unfinished_orders(self) -> list[Order]:
        return [
            o
            for o in self.orders
            if o.state not in TERMINAL_STATES
            and o.state is not OrderState.NEEDS_VERIFICATION
        ]

    def snapshot(self) -> dict[str, Any]:
        return {
            "orders": [order.snapshot() for order in self.orders],
            "robots": {
                robot_id: {
                    "at_node": robot.at_node,
                    "available": robot.available,
                    "battery": round(robot.battery, 4),
                    "offline": robot_id in self.offline,
                    "charging": robot_id in self.charge_tasks,
                    "charge_docked": (
                        self.charge_tasks[robot_id].docked
                        if robot_id in self.charge_tasks
                        else False
                    ),
                    "held": robot_id in self.holds,
                    "progress": self.progress_view(robot_id),
                }
                for robot_id, robot in sorted(self.robots.items())
            },
            "reservations": {
                "nodes": dict(sorted(self.node_owner.items())),
                "edges": dict(sorted(self.edge_owner.items())),
            },
            "events": list(self.events),
        }
