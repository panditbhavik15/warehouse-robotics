#!/usr/bin/env python3
"""VDA 5050 v3 MQTT transport for the fleet order API (gate G-E, TD-9).

Thin gateway per the Phase 1 gate decision: `ros-industrial/vda5050_interfaces`
implements spec 2.0.0 only, so Valtoryn speaks VDA 5050 **v3** JSON directly
over MQTT using the codecs in :mod:`valtoryn_facility.exporters` (validated
against the vendored upstream schemas).

Topic structure (VDA 5050 v3.0.0 section 4.3 as read by this project, see
issue #58; not verified against a live master)::

    vda5050/v3/{manufacturer}/{serialNumber}/order            master -> vehicle
    vda5050/v3/{manufacturer}/{serialNumber}/instantActions   master -> vehicle
    vda5050/v3/{manufacturer}/{serialNumber}/state            vehicle -> master
    vda5050/v3/{manufacturer}/{serialNumber}/visualization    vehicle -> master

This gateway plays the **vehicle** side: it subscribes to ``order`` and
``instantActions`` and publishes ``state``. It never publishes
``instantActions`` (that direction belongs to the master); inbound instant
actions are not executed yet and are reported through ``on_error`` rather
than silently ignored. No live-master interoperability or v3 conformance is
claimed.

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


TOPIC_ORDER = "order"
TOPIC_STATE = "state"
TOPIC_INSTANT_ACTIONS = "instantActions"
TOPIC_CONNECTION = "connection"


def _topic(manufacturer: str, serial_number: str, subtopic: str) -> str:
    return f"{TOPIC_PREFIX}/{manufacturer}/{serial_number}/{subtopic}"


def order_topic(manufacturer: str, serial_number: str) -> str:
    return _topic(manufacturer, serial_number, TOPIC_ORDER)


def state_topic(manufacturer: str, serial_number: str) -> str:
    return _topic(manufacturer, serial_number, TOPIC_STATE)


def instant_actions_topic(manufacturer: str, serial_number: str) -> str:
    return _topic(manufacturer, serial_number, TOPIC_INSTANT_ACTIONS)


def parse_topic(topic: str) -> tuple[str, str, str] | None:
    """Split ``<interface>/<major>/<manufacturer>/<serial>/<subtopic>``.

    Returns ``(manufacturer, serialNumber, subtopic)`` or None if the topic is
    not under this interface's prefix."""
    parts = topic.split("/")
    prefix = TOPIC_PREFIX.split("/")
    if len(parts) != len(prefix) + 3 or parts[: len(prefix)] != prefix:
        return None
    manufacturer, serial, subtopic = parts[len(prefix):]
    if not manufacturer or not serial or not subtopic:
        return None
    return manufacturer, serial, subtopic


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
    :meth:`publish_states` emits each robot's ``vehicleState`` document on the
    state topics.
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
        self._header_ids: dict[tuple[str, str], int] = {}
        self._header_lock = threading.Lock()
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
        if tls is not None:  # {} = TLS with library defaults
            client.tls_set(**tls)
        will_set = getattr(client, "will_set", None)
        if callable(will_set):
            # If the connection drops, the broker publishes OFFLINE per vehicle.
            for rid, sn in self.robots.items():
                if len(self.robots) == 1:  # MQTT allows a single will per client
                    will_set(
                        _topic(self.manufacturer, sn, TOPIC_CONNECTION),
                        json.dumps(self.connection_document(rid, "CONNECTIONBROKEN")),
                        qos=1,
                        retain=True,
                    )
        if username is not None and tls is None:
            self._on_error(
                "WARNING: MQTT credentials are sent without TLS; pass tls={...}"
            )
        client.connect(host, port)
        client.loop_start()

    def close(self) -> None:
        self._client.loop_stop()
        self._client.disconnect()

    def _on_connect(self, client: Any, userdata: Any, flags: Any, rc: int) -> None:
        for rid in self.robots:
            sn = self.robots[rid]
            for topic in (
                order_topic(self.manufacturer, sn),
                instant_actions_topic(self.manufacturer, sn),
            ):
                client.subscribe(topic, qos=1)
                log.info("subscribed %s (robot %s)", topic, rid)
            self.publish_connection(rid, "ONLINE")

    # ---- inbound orders -------------------------------------------------
    def _on_message(self, client: Any, userdata: Any, msg: Any) -> None:
        """paho network-thread callback: must never raise."""
        topic = getattr(msg, "topic", "")
        try:
            self._handle_message(topic, msg)
        except Exception as exc:  # noqa: BLE001 - keep the MQTT loop alive
            self._on_error(f"unhandled error processing {topic}: {type(exc).__name__}: {exc}")

    def _handle_message(self, topic: str, msg: Any) -> None:
        parsed = parse_topic(topic)
        if parsed is None:
            self._on_error(f"message on unexpected topic {topic!r}")
            return
        manufacturer, serial, subtopic = parsed
        if manufacturer != self.manufacturer:
            self._on_error(f"message for foreign manufacturer {manufacturer!r} on {topic}")
            return
        if subtopic not in (TOPIC_ORDER, TOPIC_INSTANT_ACTIONS):
            self._on_error(f"no handler for subtopic {subtopic!r} on {topic}")
            return
        try:
            document = json.loads(msg.payload)
        except (ValueError, TypeError) as exc:  # JSON and UTF-8 decode errors
            self._on_error(f"undecodable {subtopic} on {topic}: {exc}")
            return
        if not isinstance(document, dict):
            self._on_error(
                f"{subtopic} on {topic} must be a JSON object, got {type(document).__name__}"
            )
            return
        robot_id = self._serial_to_robot.get(serial)
        if robot_id is None:
            self._on_error(f"{subtopic} on unknown serialNumber {serial!r}")
            return
        if subtopic == TOPIC_INSTANT_ACTIONS:
            self._handle_instant_actions(robot_id, document)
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

    def _handle_instant_actions(self, robot_id: str, document: dict[str, Any]) -> None:
        """Instant actions are master -> vehicle; none are executed yet.

        They are reported (fail closed) instead of being dropped silently so an
        operator can see that a cancel/pause request was NOT honoured."""
        actions = document.get("instantActions")
        if not isinstance(actions, list):
            self._on_error(f"instantActions for {robot_id} must carry an 'instantActions' list")
            return
        for action in actions:
            action_type = action.get("actionType") if isinstance(action, dict) else None
            self._on_error(
                f"instant action {action_type!r} for {robot_id} not supported; ignored"
            )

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
        unknown = [n for n in node_ids if n not in self.facility.nodes]
        if unknown:
            # Never silently drop nodes: that would map pickup/dropoff onto
            # the wrong places.
            self._on_error(
                f"order {order_id!r} on {robot_id}: node(s) {unknown} not in the facility map"
            )
            return
        if not order_id or len(node_ids) < 2:
            self._on_error(
                f"order {order_id!r} on {robot_id}: need orderId and >=2 horizon nodes"
            )
            return
        body = {
            "order_id": order_id,
            "task_type": "vda5050_order",
            "required_capabilities": ["navigation.autonomous"],
            "pickup_node": node_ids[0],
            "dropoff_node": node_ids[-1],
            # an order addressed to one vehicle is executed by that vehicle
            "robot_id": robot_id,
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
            header_id=self._next_header_id(robot_id, TOPIC_STATE),
            timestamp=datetime.now(timezone.utc).strftime(
                "%Y-%m-%dT%H:%M:%S.%f"
            )[:-3] + "Z",
            manufacturer=self.manufacturer,
            serial_number=self.robots.get(robot_id, robot_id),
        )
        if errors:
            document["errors"] = errors
        return document

    def _next_header_id(self, robot_id: str, subtopic: str) -> int:
        """headerId increases by one per message on each (vehicle, topic)."""
        with self._header_lock:
            key = (robot_id, subtopic)
            value = self._header_ids.get(key, 0)
            self._header_ids[key] = value + 1
            return value

    def connection_document(self, robot_id: str, state: str) -> dict[str, Any]:
        """Connection message. The field names follow the repository's reading
        of VDA 5050 v3 and were not checked against the specification text."""
        return {
            "headerId": self._next_header_id(robot_id, TOPIC_CONNECTION),
            "timestamp": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%f")[:-3] + "Z",
            "version": VDA_VERSION,
            "manufacturer": self.manufacturer,
            "serialNumber": self.robots.get(robot_id, robot_id),
            "connectionState": state,
        }

    def publish_connection(self, robot_id: str, state: str = "ONLINE") -> None:
        sn = self.robots.get(robot_id, robot_id)
        self._client.publish(
            _topic(self.manufacturer, sn, TOPIC_CONNECTION),
            json.dumps(self.connection_document(robot_id, state)),
            qos=1,
            retain=True,
        )

    def publish_state(self, robot_id: str, document: dict[str, Any]) -> None:
        sn = self.robots.get(robot_id, robot_id)
        self._client.publish(
            state_topic(self.manufacturer, sn),
            json.dumps(document),
            qos=0,
            retain=False,
        )

    def publish_states(self, documents: dict[str, dict[str, Any]]) -> None:
        """Publish a batch of vehicleState docs keyed by robot_id."""
        with self._lock:
            for robot_id, document in documents.items():
                self.publish_state(robot_id, document)
