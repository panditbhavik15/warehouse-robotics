#!/usr/bin/env python3
"""A route may only be completed after its final node is reported (issue #37)."""
from __future__ import annotations

import sys
import threading
import unittest
import json
import urllib.error
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import MOVE_CAPABILITIES, build_fleet  # noqa: E402
from valtoryn_facility.api import API_PREFIX, OrderService, make_server  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import OrderRequest  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402


def started_coordinator():
    facility = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")
    c = FleetCoordinator(facility, build_fleet())
    order = c.submit(
        OrderRequest("o1", "k1", "move", MOVE_CAPABILITIES, "pick_1", "drop_1"), 0.0
    )
    c.assign_pending(1.0)
    return c, order


class CompleteRouteTests(unittest.TestCase):
    def test_completion_before_final_node_is_refused_and_changes_nothing(self):
        c, order = started_coordinator()
        robot_id = order.robot_id
        nodes, edges = dict(c.node_owner), dict(c.edge_owner)
        with self.assertRaises(ValueError):
            c.complete_route(robot_id, 2.0)
        self.assertEqual(order.state, OrderState.IN_PROGRESS)
        self.assertEqual(c.node_owner, nodes)
        self.assertEqual(c.edge_owner, edges)
        self.assertIs(c.active_order(robot_id), order)

    def test_midway_completion_is_refused_too(self):
        c, order = started_coordinator()
        route = c.routes[order.robot_id]
        c.advance_to(order.robot_id, route[len(route) // 2], 2.0)
        with self.assertRaises(ValueError):
            c.complete_route(order.robot_id, 3.0)
        self.assertEqual(order.state, OrderState.IN_PROGRESS)

    def test_completion_after_final_node_succeeds(self):
        c, order = started_coordinator()
        for node in c.routes[order.robot_id][1:]:
            c.advance_to(order.robot_id, node, 2.0)
        done = c.complete_route(order.robot_id, 3.0)
        self.assertEqual(done.state, OrderState.COMPLETED)
        self.assertEqual(c.node_owner, {})


class CompletedEndpointTests(unittest.TestCase):
    def setUp(self):
        facility = load_facility()
        self.coordinator = FleetCoordinator(facility, build_fleet())
        service = OrderService(facility, self.coordinator, clock=lambda: 0.0)
        self.server = make_server(service, host="127.0.0.1", port=0, log=None)
        self.thread = threading.Thread(target=self.server.serve_forever, daemon=True)
        self.thread.start()
        host, port = self.server.server_address[:2]
        self.base = f"http://{host}:{port}{API_PREFIX}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.thread.join(timeout=5)

    def call(self, method, path, body=None, key=None):
        headers = {"Content-Type": "application/json"}
        if key:
            headers["Idempotency-Key"] = key
        req = urllib.request.Request(
            self.base + path,
            data=json.dumps(body).encode() if body is not None else None,
            method=method,
            headers=headers,
        )
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, json.loads(r.read() or b"{}")
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read() or b"{}")

    def test_early_completed_callback_is_409_and_keeps_reservations(self):
        self.call(
            "POST", "/orders",
            {
                "task_type": "move", "pickup_node": "pick_1",
                "dropoff_node": "drop_1",
                "required_capabilities": list(MOVE_CAPABILITIES),
            },
            key="k",
        )
        _, dispatched = self.call("POST", "/dispatch", {})
        robot_id = dispatched["started"][0]["robot_id"]
        held = dict(self.coordinator.node_owner)
        status, payload = self.call("POST", f"/robots/{robot_id}/completed", {})
        self.assertEqual(status, 409)
        self.assertEqual(payload["error"]["code"], "ROUTE_NOT_FINISHED")
        self.assertEqual(self.coordinator.node_owner, held)
        for node in self.coordinator.routes[robot_id][1:]:
            self.call("POST", f"/robots/{robot_id}/position", {"node": node})
        status, payload = self.call("POST", f"/robots/{robot_id}/completed", {})
        self.assertEqual(status, 200)
        self.assertEqual(payload["state"], "COMPLETED")


if __name__ == "__main__":
    unittest.main()
