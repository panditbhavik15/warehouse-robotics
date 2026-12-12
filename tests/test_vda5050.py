#!/usr/bin/env python3
"""VDA 5050 v3 codec tests: generated orders/states must validate against the
vendored upstream JSON schemas (schemas/vda5050/, copied from the VDA5050
vda5050 repo master branch). This is schema conformance only — it is not a
live-master interoperability claim (gate G-E remains open).
"""
from __future__ import annotations

import json
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

import jsonschema  # noqa: E402

from valtoryn_facility.exporters import (  # noqa: E402
    apply_horizon_update,
    route_to_vda5050_order,
    to_vda5050_order,
    vehicle_state,
)
from valtoryn_facility.facility_model import load_facility  # noqa: E402

FACILITY_PATH = ROOT / "facilities" / "warehouse_ref.yaml"
SCHEMA_DIR = ROOT / "schemas" / "vda5050"


def _load(name: str) -> dict:
    return json.loads((SCHEMA_DIR / name).read_text(encoding="utf-8"))


ORDER_SCHEMA = _load("order.schema.json")
STATE_SCHEMA = _load("state.schema.json")


class Vda5050SchemaTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.facility = load_facility(FACILITY_PATH)
        route = cls.facility.shortest_path("pick_1", "drop_1")
        assert route is not None
        cls.route = route

    def test_order_validates_against_v3_schema(self):
        order = route_to_vda5050_order(
            self.facility, "order-1", self.route, released_count=3
        )
        jsonschema.validate(order, ORDER_SCHEMA)

    def test_full_release_order_validates(self):
        order = to_vda5050_order(
            self.facility,
            "order-2",
            self.route.node_ids,
            order_update_id=2,
            header_id=7,
            timestamp="2026-12-02T12:00:00.000Z",
            manufacturer="valtoryn",
            serial_number="ref-amr-001",
        )
        jsonschema.validate(order, ORDER_SCHEMA)
        self.assertEqual(order["orderUpdateId"], 2)
        self.assertEqual(order["headerId"], 7)
        self.assertTrue(all(n["released"] for n in order["nodes"]))

    def test_horizon_update_still_validates(self):
        order = to_vda5050_order(
            self.facility, "order-3", self.route.node_ids, released_count=2
        )
        updated = apply_horizon_update(order, len(self.route.node_ids))
        jsonschema.validate(updated, ORDER_SCHEMA)
        self.assertEqual(updated["orderUpdateId"], 1)

    def test_vehicle_state_validates(self):
        order = to_vda5050_order(
            self.facility, "order-4", self.route.node_ids, released_count=3
        )
        state = vehicle_state(
            self.facility,
            robot_id="amr_01",
            order_id="order-4",
            order_update_id=0,
            node_states=[
                (n["nodeId"], n["sequenceId"], n["released"])
                for n in order["nodes"]
            ],
            edge_states=[
                (e["edgeId"], e["sequenceId"], e["released"])
                for e in order["edges"]
            ],
            last_node_id=self.route.node_ids[0],
            last_node_sequence_id=0,
            position=(-7.0, 4.0, 0.0),
            battery=0.87,
            driving=True,
            serial_number="ref-amr-001",
        )
        jsonschema.validate(state, STATE_SCHEMA)
        self.assertEqual(state["powerSupply"]["stateOfCharge"], 87.0)
        self.assertTrue(state["mobileRobotPosition"]["localized"])

    def test_vehicle_state_idle_minimal(self):
        state = vehicle_state(
            self.facility,
            robot_id="amr_02",
            order_id="",
            order_update_id=0,
            node_states=[],
            edge_states=[],
            last_node_id="",
            last_node_sequence_id=0,
            battery=0.5,
        )
        jsonschema.validate(state, STATE_SCHEMA)
        self.assertNotIn("mobileRobotPosition", state)

    def test_v3_edge_has_no_v2_fields(self):
        order = route_to_vda5050_order(
            self.facility, "order-5", self.route
        )
        for edge in order["edges"]:
            self.assertIn("maximumSpeed", edge)
            self.assertIn("actions", edge)
            self.assertNotIn("startNodeId", edge)
            self.assertNotIn("endNodeId", edge)
            self.assertNotIn("maxSpeed", edge)


if __name__ == "__main__":
    unittest.main()
