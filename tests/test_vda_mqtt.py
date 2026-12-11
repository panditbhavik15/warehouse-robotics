#!/usr/bin/env python3
"""Unit tests for the VDA 5050 v3 MQTT gateway (gate G-E thin build).

Uses a fake MQTT client — no broker required. Order documents are checked
against the vendored v3 schema where applicable.
"""
from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from valtoryn_facility.api import OrderService  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.vda_mqtt import (  # noqa: E402
    VdaMqttGateway,
    instant_actions_topic,
    order_topic,
    parse_topic,
    state_topic,
)

from run_fleet_sim import build_fleet  # noqa: E402


class FakeMqtt:
    """Minimal paho-like client recording publishes and capturing handlers."""

    def __init__(self) -> None:
        self.published: list[tuple[str, str]] = []
        self.subscriptions: list[str] = []
        self.connected: tuple[str, int] | None = None
        self.on_message = None
        self.on_connect = None
        self.stopped = False

    def connect(self, host: str, port: int = 1883, **kwargs: object) -> None:
        self.connected = (host, port)
        if self.on_connect is not None:
            self.on_connect(self, None, {}, 0)

    def subscribe(self, topic: str, qos: int = 0) -> None:
        self.subscriptions.append(topic)

    def publish(
        self, topic: str, payload: str | bytes, qos: int = 0, retain: bool = False
    ) -> None:
        self.published.append((topic, payload if isinstance(payload, str) else payload.decode()))

    def loop_start(self) -> None:
        pass

    def loop_stop(self) -> None:
        self.stopped = True

    def disconnect(self) -> None:
        pass

    def username_pw_set(self, username: str, password: str) -> None:
        pass

    def tls_set(self, **kwargs: object) -> None:
        pass

    def inject(self, topic: str, document: dict) -> None:
        class Msg:
            pass

        msg = Msg()
        msg.topic = topic
        msg.payload = json.dumps(document).encode()
        self.on_message(self, None, msg)


def make_gateway() -> tuple[VdaMqttGateway, FakeMqtt, OrderService]:
    facility = load_facility()
    coordinator = FleetCoordinator(facility, build_fleet())
    service = OrderService(facility, coordinator, clock=lambda: 0.0)
    client = FakeMqtt()
    gateway = VdaMqttGateway(
        facility, service, {"amr_01": "AMR-001", "amr_02": "AMR-002"},
        client=client,
    )
    return gateway, client, service


class TopicNamingTest(unittest.TestCase):
    def test_topics_follow_vda_convention(self):
        self.assertEqual(
            order_topic("valtoryn", "AMR-001"),
            "vda5050/v3/valtoryn/AMR-001/order",
        )
        self.assertEqual(
            state_topic("valtoryn", "AMR-001"),
            "vda5050/v3/valtoryn/AMR-001/state",
        )
        self.assertEqual(
            instant_actions_topic("valtoryn", "AMR-001"),
            "vda5050/v3/valtoryn/AMR-001/instantActions",
        )


    def test_parse_topic_round_trips_and_rejects_foreign_shapes(self):
        self.assertEqual(
            parse_topic(order_topic("valtoryn", "AMR-001")),
            ("valtoryn", "AMR-001", "order"),
        )
        for bad in (
            "vda5050/v3/order/valtoryn/AMR-001/extra",
            "vda5050/v2/valtoryn/AMR-001/order",
            "vda5050/v3/valtoryn/AMR-001",
            "other/v3/valtoryn/AMR-001/order",
            "vda5050/v3//AMR-001/order",
        ):
            with self.subTest(topic=bad):
                self.assertIsNone(parse_topic(bad))


class GatewayLifecycleTest(unittest.TestCase):
    def test_connect_subscribes_all_order_topics(self):
        gateway, client, _ = make_gateway()
        gateway.connect("broker.local", 1889)
        self.assertEqual(client.connected, ("broker.local", 1889))
        self.assertEqual(
            sorted(client.subscriptions),
            sorted(
                f("valtoryn", sn)
                for sn in ("AMR-001", "AMR-002")
                for f in (order_topic, instant_actions_topic)
            ),
        )
        gateway.close()
        self.assertTrue(client.stopped)

    def test_requires_exactly_one_client_source(self):
        facility = load_facility()
        coordinator = FleetCoordinator(facility, build_fleet())
        service = OrderService(facility, coordinator, clock=lambda: 0.0)
        with self.assertRaises(ValueError):
            VdaMqttGateway(facility, service, {"r": "S"})
        with self.assertRaises(ValueError):
            VdaMqttGateway(
                facility, service, {"r": "S"},
                client=FakeMqtt(), client_factory=FakeMqtt,
            )


class InboundOrderTest(unittest.TestCase):
    def _order(self, **overrides):
        doc = {
            "headerId": 1,
            "timestamp": "2026-01-01T00:00:00.000Z",
            "version": "3.0.0",
            "manufacturer": "valtoryn",
            "serialNumber": "AMR-001",
            "orderId": "vda-order-1",
            "orderUpdateId": 0,
            "nodes": [
                {"nodeId": "pick_1", "sequenceId": 0, "released": True, "actions": []},
                {"nodeId": "drop_1", "sequenceId": 1, "released": True, "actions": []},
            ],
            "edges": [
                {
                    "edgeId": "e_pick1_drop1",
                    "sequenceId": 0,
                    "released": True,
                    "startNodeId": "pick_1",
                    "endNodeId": "drop_1",
                    "actions": [],
                }
            ],
        }
        doc.update(overrides)
        return doc

    def test_valid_order_reaches_order_service(self):
        gateway, client, service = make_gateway()
        gateway.connect("broker", 1883)
        client.inject(
            order_topic("valtoryn", "AMR-001"), self._order()
        )
        orders = service.orders()
        self.assertEqual(len(orders), 1)
        self.assertEqual(orders[0]["order_id"], "vda-order-1")

    def test_order_for_unknown_serial_is_dropped(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        client.inject(
            order_topic("valtoryn", "NOPE-9"), self._order()
        )
        self.assertEqual(service.orders(), [])
        self.assertTrue(any("unknown serial" in e for e in errors))

    def test_order_without_facility_nodes_is_rejected(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        client.inject(
            order_topic("valtoryn", "AMR-001"),
            self._order(
                nodes=[
                    {"nodeId": "nope", "sequenceId": 0, "released": True, "actions": []},
                    {"nodeId": "nope2", "sequenceId": 1, "released": True, "actions": []},
                ],
                edges=[],
            ),
        )
        self.assertEqual(service.orders(), [])
        self.assertTrue(errors)

    def test_undecodable_payload_is_reported(self):
        gateway, client, _ = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)

        class Bad:
            topic = order_topic("valtoryn", "AMR-001")
            payload = b"not json{"

        client.on_message(client, None, Bad())
        self.assertTrue(any("undecodable" in e for e in errors))


    def _inject_raw(self, payload):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)

        class Msg:
            topic = order_topic("valtoryn", "AMR-001")

        Msg.payload = payload
        client.on_message(client, None, Msg())  # must not raise
        return errors, service

    def test_non_utf8_payload_is_reported_not_raised(self):
        errors, service = self._inject_raw(b"\xff\xfe\x00bad")
        self.assertTrue(any("undecodable" in e for e in errors), errors)
        self.assertEqual(service.orders(), [])

    def test_non_object_json_is_reported_not_raised(self):
        for payload in (b"[]", b"3", b'"text"', b"null"):
            with self.subTest(payload=payload):
                errors, service = self._inject_raw(payload)
                self.assertTrue(any("JSON object" in e for e in errors), errors)
                self.assertEqual(service.orders(), [])

    def test_schema_invalid_order_is_rejected(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        bad = self._order()
        del bad["nodes"][0]["actions"]  # required by the v3 order schema
        client.inject(order_topic("valtoryn", "AMR-001"), bad)
        self.assertEqual(service.orders(), [])
        self.assertTrue(any("schema violation" in e for e in errors), errors)

    def test_handler_exception_never_escapes_the_mqtt_thread(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)

        def boom(robot_id, document):
            raise RuntimeError("handler bug")

        gateway.set_order_handler("amr_01", boom)
        client.inject(order_topic("valtoryn", "AMR-001"), self._order())
        self.assertTrue(any("handler bug" in e for e in errors), errors)


class OutboundStateTest(unittest.TestCase):
    def test_publish_state_emits_state_only_never_instant_actions(self):
        gateway, client, _ = make_gateway()
        doc = gateway.state_document(
            "amr_01",
            order_id="vda-order-1",
            node_states=[("pick_1", 0, True), ("drop_1", 1, False)],
            edge_states=[("e_pick1_drop1", 0, False)],
            last_node_id="pick_1",
            last_node_sequence_id=0,
            battery=0.9,
        )
        gateway.publish_states({"amr_01": doc})
        topics = [t for t, _ in client.published]
        self.assertEqual(topics, [state_topic("valtoryn", "AMR-001")])
        # instantActions is master -> vehicle; the vehicle side never publishes it
        self.assertFalse(any(t.endswith("/instantActions") for t in topics))
        state_payload = next(
            p for t, p in client.published
            if t == state_topic("valtoryn", "AMR-001")
        )
        parsed = json.loads(state_payload)
        self.assertEqual(parsed["version"], "3.0.0")
        self.assertEqual(parsed["serialNumber"], "AMR-001")
        self.assertEqual(
            parsed["powerSupply"]["stateOfCharge"], 90.0
        )
        self.assertEqual(len(parsed["nodeStates"]), 2)

    def test_inbound_instant_actions_are_reported_not_silently_dropped(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        client.inject(
            instant_actions_topic("valtoryn", "AMR-002"),
            {
                "headerId": 1,
                "timestamp": "2026-01-01T00:00:00.000Z",
                "version": "3.0.0",
                "manufacturer": "valtoryn",
                "serialNumber": "AMR-002",
                "instantActions": [{"actionType": "cancelOrder", "actionId": "a1"}],
            },
        )
        self.assertTrue(any("cancelOrder" in e and "not supported" in e for e in errors), errors)
        self.assertEqual(service.orders(), [])

    def test_instant_actions_without_a_list_or_for_unknown_vehicle_are_reported(self):
        gateway, client, _ = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        client.inject(instant_actions_topic("valtoryn", "AMR-001"), {"x": 1})
        client.inject(instant_actions_topic("valtoryn", "NOPE"), {"instantActions": []})
        self.assertEqual(len(errors), 2, errors)

    def test_foreign_manufacturer_and_odd_topics_are_ignored_with_an_error(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        client.inject(order_topic("someone-else", "AMR-001"), {"orderId": "x"})
        client.inject("vda5050/v3/valtoryn/AMR-001/state", {"x": 1})
        client.inject("not/a/vda/topic", {"x": 1})
        self.assertEqual(len(errors), 3, errors)
        self.assertEqual(service.orders(), [])


if __name__ == "__main__":
    unittest.main()
