#!/usr/bin/env python3
"""VDA 5050 v3 MQTT transport for the fleet order API (gate G-E, TD-9).

Thin gateway per the Phase 1 gate decision: `ros-industrial/vda5050_interfaces`
implements spec 2.0.0 only, so Valtoryn speaks VDA 5050 **v3** JSON directly
over MQTT using the codecs in :mod:`valtoryn_facility.exporters` (validated
against the vendored upstream schemas).

Current prototype topic paths (not yet VDA 5050 v3-conformant)::

    vda5050/v3/order/{manufacturer}/{serialNumber}
    vda5050/v3/state/{manufacturer}/{serialNumber}
    vda5050/v3/instantActions/{manufacturer}/{serialNumber}
    vda5050/v3/visualization/{manufacturer}/{serialNumber}

VDA 5050 v3.0.0 §4.3 uses the topic-level order
`interfaceName/majorVersion/manufacturer/serialNumber/topic`; for this
interface the order topic should therefore be
`vda5050/v3/{manufacturer}/{serialNumber}/order` (and likewise for the
other topics). The specification also defines `instantActions` as
fleet-control -> mobile-robot, while this prototype currently publishes it
from the robot side. Do not connect this gateway to a live VDA 5050 master
or claim v3 topic conformance until both gaps are fixed and tested.

The MQTT client is pluggable: any object with ``connect``/``subscribe``/
``publish``/``loop_start``/``loop_stop``/``disconnect`` (the paho-mqtt
interface) works. ``paho-mqtt`` is an optional dependency — tests inject a
fake client, so no broker is needed for unit coverage.

Honest boundaries: order documents are validated against the vendored v3
schema and then mapped onto the internal order contract (first/last horizon
node become pickup/dropoff). Full horizon-level order semantics (per-edge
released flags, action states) are published but not yet executed
node-by-node — the bridge/coordinator still drives routes.
"""
from __future__ import annotations

import json
import logging
import threading
from pathlib import Path
from datetime import datetime, timezone
from typing import Any, Callable, Protocol

from .api import OrderService
from .exporters import vehicle_state
from .facility_model import FacilityMap, repo_root

log = logging.getLogger("valtoryn_facility.vda_mqtt")

ORDER_SCHEMA_RELPATH = Path("schemas") / "vda5050" / "order.schema.json"


def load_order_schema() -> dict[str, Any] | None:
    """Load the vendored VDA 5050 v3 order schema, or None if not found."""
    try:
        path = repo_root() / ORDER_SCHEMA_RELPATH
        return json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        return None

VDA_VERSION = "3.0.0"
TOPIC_PREFIX = f"vda5050/v{VDA_VERSION.split('.')[0]}"


def order_topic(manufacturer: str, serial_number: str) -> str:
    return f"{TOPIC_PREFIX}/order/{manufacturer}/{serial_number}"


def state_topic(manufacturer: str, serial_number: str) -> str:
    return f"{TOPIC_PREFIX}/state/{manufacturer}/{serial_number}"


def instant_actions_topic(manufacturer: str, serial_number: str) -> str:
    return f"{TOPIC_PREFIX}/instantActions/{manufacturer}/{serial_number}"


class MqttClientLike(Protocol):
    """Minimal paho-mqtt-compatible surface the gateway relies on."""

    def connect(self, host: str, port: int = 1883, **kwargs: Any) -> None: ...
    def subscribe(self, topic: str, qos: int = 0) -> None: ...
    def publish(
        self, topic: str, payload: str | bytes, qos: int = 0, retain: bool = False
    ) -> None: ...
    def loop_start(self) -> None: ...
    def loop_stop(self) -> None: ...
    def disconnect(self) -> None: ...
    def username_pw_set(self, username: str, password: str) -> None: ...
    def tls_set(self, **kwargs: Any) -> None: ...


OrderHandler = Callable[[str, dict[str, Any]], None]


class VdaMqttGateway:
    """Bridges VDA 5050 v3 MQTT topics to an :class:`OrderService`.

    On start it subscribes to every robot's order topic; inbound order JSON
    is schema-checked, translated into the order contract and submitted.
    :meth:`publish_states` emits each robot's ``vehicleState`` document (and
    an empty ``instantActions`` document) on the state topics.
    """

    def __init__(
        self,
        facility: FacilityMap,
        service: OrderService,
        robots: dict[str, str],
        *,
        manufacturer: str = "valtoryn",
        client: MqttClientLike | None = None,
        client_factory: Callable[[], MqttClientLike] | None = None,
        on_error: Callable[[str], None] | None = None,
        order_schema: dict[str, Any] | None = None,
    ) -> None:
        """``robots`` maps robot_id -> serialNumber used in topics.

        Exactly one of ``client`` (pre-built, e.g. for tests) or
        ``client_factory`` (e.g. ``paho.mqtt.client.Client``) must be given.
        """
        if (client is None) == (client_factory is None):
            raise ValueError("provide exactly one of client or client_factory")
        self.facility = facility
        self.service = service
        self.manufacturer = manufacturer
        self.robots = dict(robots)
        self._serial_to_robot = {sn: rid for rid, sn in self.robots.items()}
        self._client = client if client is not None else client_factory()
        self._on_error = on_error or (lambda msg: log.warning("%s", msg))
        self._order_handlers: dict[str, OrderHandler] = {}
        self._lock = threading.Lock()
        self._order_schema = order_schema if order_schema is not None else load_order_schema()
        if self._order_schema is None:
            log.warning(
                "VDA 5050 order schema not found: inbound orders get structural "
                "checks only, not full schema validation"
            )

    # ---- connection ----------------------------------------------------
    def connect(
        self,
        host: str,
        port: int = 1883,
        username: str | None = None,
        password: str | None = None,
        tls: dict[str, Any] | None = None,
    ) -> None:
        """Connect, wire callbacks and subscribe to all order topics."""
        client = self._client
        client.on_message = self._on_message  # type: ignore[attr-defined]
        client.on_connect = self._on_connect  # type: ignore[attr-defined]
        if username is not None:
            client.username_pw_set(username, password or "")
        if tls:
            client.tls_set(**tls)
        client.connect(host, port)
        client.loop_start()

    def close(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def _on_connect(self, client: Any, userdata: Any, flags: Any, rc: int) -> None:
        for rid in self.robots:
            sn = self.robots[rid]
            topic = order_topic(self.manufacturer, sn)
            client.subscribe(topic, qos=1)
            log.info("subscribed %s (robot %s)", topic, rid)

    # ---- inbound orders -------------------------------------------------
    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        """paho network-thread callback: must never raise."""
        topic = getattr(msg, "topic", "")
        try:
            self._handle_message(topic, msg)
        except Exception as exc:  # noqa: BLE001 - keep the MQTT loop alive
            self._on_error(f"unhandled error processing {topic}: {type(exc).__name__}: {exc}")

    def _handle_message(self, topic: str, msg: Any) -> None:
        try:
            document = json.loads(msg.payload)
        except (ValueError, TypeError) as exc:  # JSON and UTF-8 decode errors
            self._on_error(f"undecodable order on {topic}: {exc}")
            return
        if not isinstance(document, dict):
            self._on_error(
                f"order on {topic} must be a JSON object, got {type(document).__name__}"
            )
            return
        serial = topic.rsplit("/", 1)[-1]
        robot_id = self._serial_to_robot.get(serial)
        if robot_id is None:
            self._on_error(f"order on unknown serialNumber {serial!r}")
            return
        problem = self._validate_order(document)
        if problem is not None:
            self._on_error(f"order on {topic} rejected: {problem}")
            return
        handler = self._order_handlers.get(robot_id)
        if handler is not None:
            handler(robot_id, document)
        else:
            self._default_order_handler(robot_id, document)

    def _validate_order(self, document: dict[str, Any]) -> str | None:
        """Return a description of why the order is invalid, or None."""
        if self._order_schema is not None:
            try:
                import jsonschema
            except ImportError:  # pragma: no cover - optional dependency
                jsonschema = None  # type: ignore[assignment]
            if jsonschema is not None:
                error = jsonschema.exceptions.best_match(
                    jsonschema.Draft202012Validator(self._order_schema).iter_errors(
                        document
                    )
                )
                if error is not None:
                    where = "/".join(str(p) for p in error.absolute_path) or "<root>"
                    return f"schema violation at {where}: {error.message}"
                return None
        # Structural fallback when the schema or jsonschema is unavailable.
        if not isinstance(document.get("orderId"), str) or not document["orderId"]:
            return "'orderId' must be a non-empty string"
        nodes = document.get("nodes")
        if not isinstance(nodes, list) or not all(
            isinstance(n, dict) and isinstance(n.get("nodeId"), str) for n in nodes
        ):
            return "'nodes' must be a list of objects with a string 'nodeId'"
        return None

    def set_order_handler(self, robot_id: str, handler: OrderHandler) -> None:
        """Override how an inbound VDA order is turned into work."""
        self._order_handlers[robot_id] = handler

    def _default_order_handler(self, robot_id: str, document: dict[str, Any]) -> None:
        order_id = str(document.get("orderId", ""))
        nodes = document.get("nodes") or []
        node_ids = [str(n.get("nodeId", "")) for n in nodes]
        node_ids = [n for n in node_ids if n in self.facility.nodes]
        if not order_id or len(node_ids) < 2:
            self._on_error(
                f"order {order_id!r} on {robot_id}: need orderId and >=2 "
                "horizon nodes that exist in the facility map"
            )
            return
        body = {
            "order_id": order_id,
            "task_type": "vda5050_order",
            "required_capabilities": ["navigation.autonomous"],
            "pickup_node": node_ids[0],
            "dropoff_node": node_ids[-1],
        }
        try:
            self.service.submit_order(body, f"vda:{order_id}")
        except Exception as exc:  # ApiError or coordinator rejection
            self._on_error(f"order {order_id} rejected: {exc}")

    # ---- outbound state -------------------------------------------------
    def state_document(
        self,
        robot_id: str,
        *,
        order_id: str = "",
        order_update_id: int = 0,
        node_states: list[tuple[str, int, bool]] | None = None,
        edge_states: list[tuple[str, int, bool]] | None = None,
        last_node_id: str = "",
        last_node_sequence_id: int = 0,
        position: tuple[float, float, float] | None = None,
        battery: float = 1.0,
        driving: bool = False,
        charging: bool = False,
        errors: list[dict[str, Any]] | None = None,
    ) -> dict[str, Any]:
        document = vehicle_state(
            self.facility,
            robot_id=robot_id,
            order_id=order_id,
            order_update_id=order_update_id,
            node_states=node_states or [],
            edge_states=edge_states or [],
            last_node_id=last_node_id,
            last_node_sequence_id=last_node_sequence_id,
            position=position,
            battery=battery,
            driving=driving,
            charging=charging,
            header_id=0,
            timestamp=datetime.now(timezone.utc).strftime(
                "%Y-%m-%dT%H:%M:%S.%f"
            )[:-3] + "Z",
            manufacturer=self.manufacturer,
            serial_number=self.robots.get(robot_id, robot_id),
        )
        if errors:
            document["errors"] = errors
        return document

    def publish_state(self, robot_id: str, document: dict[str, Any]) -> None:
        sn = self.robots.get(robot_id, robot_id)
        self._client.publish(
            state_topic(self.manufacturer, sn),
            json.dumps(document),
            qos=0,
            retain=False,
        )

    def publish_instant_actions(self, robot_id: str, actions: list[dict[str, Any]]) -> None:
        sn = self.robots.get(robot_id, robot_id)
        self._client.publish(
            instant_actions_topic(self.manufacturer, sn),
            json.dumps(
                {
                    "headerId": 0,
                    "timestamp": datetime.now(timezone.utc).strftime(
                        "%Y-%m-%dT%H:%M:%S.%f"
                    )[:-3] + "Z",
                    "version": VDA_VERSION,
                    "manufacturer": self.manufacturer,
                    "serialNumber": sn,
                    "instantActions": actions,
                }
            ),
            qos=0,
            retain=False,
        )

    def publish_states(self, documents: dict[str, dict[str, Any]]) -> None:
        """Publish a batch of vehicleState docs keyed by robot_id."""
        with self._lock:
            for robot_id, document in documents.items():
                self.publish_state(robot_id, document)
                self.publish_instant_actions(robot_id, [])
