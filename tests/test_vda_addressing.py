#!/usr/bin/env python3
"""VDA gateway: vehicle addressing, node strictness, headerId, connection (#60, #61)."""
from __future__ import annotations

import json
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tests"))
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from test_vda_mqtt import FakeMqtt, InboundOrderTest, make_gateway  # noqa: E402
from valtoryn_facility.api import OrderService  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.vda_mqtt import (  # noqa: E402
    VdaMqttGateway,
    order_topic,
    state_topic,
)
from run_fleet_sim import build_fleet  # noqa: E402

order = InboundOrderTest()._order


class AddressingTests(unittest.TestCase):
    def test_order_on_a_vehicle_topic_is_executed_by_that_vehicle(self):
        for serial, robot in (("AMR-002", "amr_02"), ("AMR-001", "amr_01")):
            gateway, client, service = make_gateway()
            gateway.connect("broker", 1883)
            # pick_1 is next to amr_01, so unaddressed dispatch would choose it
            client.inject(order_topic("valtoryn", serial), order(orderId=f"o-{serial}"))
            service.dispatch({})
            self.assertEqual(service.orders()[0]["robot_id"], robot)

    def test_unknown_nodes_reject_the_order_instead_of_being_dropped(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        doc = order()
        doc["nodes"][1]["nodeId"] = "nowhere"
        doc["edges"][0]["endNodeId"] = "nowhere"
        client.inject(order_topic("valtoryn", "AMR-001"), doc)
        self.assertEqual(service.orders(), [])
        self.assertTrue(any("nowhere" in e for e in errors), errors)

    def test_changed_order_update_is_reported_not_swallowed(self):
        gateway, client, service = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883)
        client.inject(order_topic("valtoryn", "AMR-001"), order())
        client.inject(order_topic("valtoryn", "AMR-001"), order(
            orderUpdateId=1,
            nodes=[
                {"nodeId": "pick_1", "sequenceId": 0, "released": True, "actions": []},
                {"nodeId": "drop_2", "sequenceId": 1, "released": True, "actions": []},
            ],
            edges=[],
        ))
        self.assertEqual(len(service.orders()), 1)
        self.assertTrue(any("different request" in e for e in errors), errors)


class HeaderAndConnectionTests(unittest.TestCase):
    def test_state_header_ids_increase_per_vehicle(self):
        gateway, client, _ = make_gateway()
        for _ in range(3):
            gateway.publish_state("amr_01", gateway.state_document("amr_01"))
        gateway.publish_state("amr_02", gateway.state_document("amr_02"))
        ids = [
            (t, json.loads(p)["headerId"]) for t, p in client.published
        ]
        self.assertEqual(
            ids,
            [(state_topic("valtoryn", "AMR-001"), 0)] * 0
            + [
                (state_topic("valtoryn", "AMR-001"), 0),
                (state_topic("valtoryn", "AMR-001"), 1),
                (state_topic("valtoryn", "AMR-001"), 2),
                (state_topic("valtoryn", "AMR-002"), 0),
            ],
        )

    def test_connect_announces_online_retained_qos1(self):
        gateway, client, _ = make_gateway()
        published = []
        client.publish = lambda t, p, qos=0, retain=False: published.append((t, json.loads(p), qos, retain))
        gateway.connect("broker", 1883)
        online = [m for m in published if m[0].endswith("/connection")]
        self.assertEqual(len(online), 2)
        for _topic, doc, qos, retain in online:
            self.assertEqual(doc["connectionState"], "ONLINE")
            self.assertEqual((qos, retain), (1, True))

    def test_single_vehicle_gateway_registers_a_last_will(self):
        facility = load_facility()
        service = OrderService(facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0)
        client = FakeMqtt()
        wills = []
        client.will_set = lambda topic, payload, qos=0, retain=False: wills.append((topic, json.loads(payload), qos, retain))
        gateway = VdaMqttGateway(facility, service, {"amr_01": "AMR-001"}, client=client)
        gateway.connect("broker", 1883)
        self.assertEqual(len(wills), 1)
        self.assertTrue(wills[0][0].endswith("/AMR-001/connection"))
        self.assertEqual(wills[0][1]["connectionState"], "CONNECTIONBROKEN")

    def test_credentials_without_tls_are_flagged(self):
        gateway, client, _ = make_gateway()
        errors = []
        gateway._on_error = errors.append
        gateway.connect("broker", 1883, username="u", password="p")
        self.assertTrue(any("without TLS" in e for e in errors), errors)
        errors.clear()
        gateway2, _, _ = make_gateway()
        gateway2._on_error = errors.append
        gateway2.connect("broker", 8883, username="u", password="p", tls={})
        self.assertEqual(errors, [])


if __name__ == "__main__":
    unittest.main()
