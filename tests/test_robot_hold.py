#!/usr/bin/env python3
"""A robot with an unconfirmed position keeps its corridor reserved.

Covers QA audit issues #40 (ambiguous/failed outcome mid-route), #104 (a
failure/timeout alone must not free the corridor) and #113 (reservation
release on failure is conditional), plus the stalled-robot acceptance
scenario from #116 at the coordinator level (software only).
"""
from __future__ import annotations

import json
import sys
import tempfile
import threading
import unittest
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
from valtoryn_facility.state_io import load_state, save_state  # noqa: E402

FACILITY = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")


def move(i, pickup="pick_1", dropoff="drop_1"):
    return OrderRequest(f"o{i}", f"k{i}", "move", MOVE_CAPABILITIES, pickup, dropoff)


def stalled_robot():
    """amr_01 running pick_1 -> drop_1, stopped mid-route; outcome reported failed."""
    c = FleetCoordinator(FACILITY, build_fleet())
    a = c.submit(move(1), 0.0)
    c.assign_pending(1.0)
    rid = a.robot_id
    route = c.routes[rid]
    c.advance_to(rid, route[2], 2.0)  # robot confirmed at route[2], then stalls
    return c, a, rid, route


class HoldTests(unittest.TestCase):
    def test_failed_outcome_mid_route_holds_the_robot_and_its_lane(self):
        c, a, rid, route = stalled_robot()
        c.report_outcome("o1", False, 5.0)
        self.assertEqual(a.state, OrderState.FAILED)
        hold = c.holds[rid]
        self.assertEqual(hold.node_ids, tuple(route[2:4]))
        self.assertFalse(c.robots[rid].available)
        self.assertEqual(set(c.node_owner), set(hold.node_ids))
        self.assertEqual(set(c.edge_owner), set(hold.edge_ids))
        self.assertTrue(all(owner == rid for owner in c.node_owner.values()))
        self.assertNotIn(rid, c.routes)  # no further route processing
        self.assertIsNone(c.active_order(rid))

    def test_ambiguous_outcome_mid_route_holds_too(self):
        c, a, rid, _ = stalled_robot()
        c.report_outcome("o1", None, 5.0)
        self.assertEqual(a.state, OrderState.NEEDS_VERIFICATION)
        self.assertIn(rid, c.holds)
        self.assertFalse(c.robots[rid].available)

    def test_outcome_at_the_final_node_releases_everything(self):
        c, a, rid, route = stalled_robot()
        for node in route[3:]:
            c.advance_to(rid, node, 3.0)
        c.report_outcome("o1", False, 5.0)
        self.assertEqual(c.holds, {})
        self.assertTrue(c.robots[rid].available)
        self.assertEqual(c.node_owner, {})

    def test_clear_hold_requires_a_position_inside_the_held_area(self):
        c, a, rid, route = stalled_robot()
        c.report_outcome("o1", False, 5.0)
        with self.assertRaises(ValueError):
            c.clear_hold(rid, "drop_2", 6.0)  # nowhere near the held lane
        self.assertIn(rid, c.holds)
        with self.assertRaises(ValueError):
            c.clear_hold(rid, "no_such_node", 6.0)
        with self.assertRaises(KeyError):
            c.clear_hold("amr_02", route[2], 6.0)  # not held
        c.clear_hold(rid, route[2], 7.0)
        self.assertNotIn(rid, c.holds)
        self.assertTrue(c.robots[rid].available)
        self.assertEqual(c.robots[rid].at_node, route[2])
        self.assertEqual(c.node_owner, {})
        self.assertEqual(c.edge_owner, {})

    def test_force_clears_a_robot_verified_elsewhere(self):
        c, a, rid, route = stalled_robot()
        c.report_outcome("o1", False, 5.0)
        c.clear_hold(rid, "drop_2", 6.0, force=True)
        self.assertEqual(c.robots[rid].at_node, "drop_2")
        self.assertTrue(c.robots[rid].available)

    def test_resolving_a_parked_order_does_not_clear_the_hold(self):
        c, a, rid, _ = stalled_robot()
        c.report_outcome("o1", None, 5.0)
        c.report_outcome("o1", True, 6.0)  # payload verified OK, position still unknown
        self.assertEqual(a.state, OrderState.COMPLETED)
        self.assertIn(rid, c.holds)
        self.assertTrue(c.node_owner)


class StalledCorridorScenarioTests(unittest.TestCase):
    """#116: B must hold until A has genuinely cleared, then resume unaided."""

    def test_second_robot_waits_for_the_held_corridor_then_proceeds(self):
        c, a, rid, route = stalled_robot()
        c.report_outcome("o1", False, 5.0)
        held_node = c.holds[rid].node_ids[0]
        b = c.submit(move(2, "pick_2", held_node), 6.0)
        for t in (7.0, 20.0, 200.0):  # time passes; A never clears
            c.assign_pending(t)
            self.assertEqual(b.state, OrderState.PENDING, f"B started at t={t}")
            self.assertIsNone(b.robot_id)
        self.assertIn("held by another robot", b.queue_detail)
        self.assertEqual(set(c.node_owner), set(c.holds[rid].node_ids))  # never released

        c.clear_hold(rid, held_node, 210.0)  # A is observed clear
        c.assign_pending(211.0)
        self.assertEqual(b.state, OrderState.IN_PROGRESS)

    def test_all_robots_held_queues_orders_instead_of_rejecting(self):
        c, a, rid, route = stalled_robot()
        c.report_outcome("o1", False, 5.0)
        other = "amr_02" if rid == "amr_01" else "amr_01"
        c.robots[other].available = False
        c.holds[other] = type(c.holds[rid])(other, "test", 5.0, "x", (), ())
        b = c.submit(move(3), 6.0)
        c.assign_pending(7.0)
        self.assertEqual(b.state, OrderState.PENDING)  # not REJECTED

    def test_hold_survives_a_restart(self):
        c, a, rid, route = stalled_robot()
        c.report_outcome("o1", False, 5.0)
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "state.json"
            save_state(c, path)
            restored = load_state(FACILITY, path)
        self.assertEqual(restored.holds[rid], c.holds[rid])
        self.assertEqual(restored.node_owner, c.node_owner)
        self.assertFalse(restored.robots[rid].available)


class HoldApiTests(unittest.TestCase):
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
            method=method, headers=headers,
        )
        try:
            with urllib.request.urlopen(req, timeout=10) as r:
                return r.status, json.loads(r.read() or b"{}")
        except urllib.error.HTTPError as exc:
            return exc.code, json.loads(exc.read() or b"{}")

    def test_hold_is_visible_and_clearable_over_http(self):
        self.call("POST", "/orders", {
            "task_type": "move", "pickup_node": "pick_1", "dropoff_node": "drop_1",
            "required_capabilities": list(MOVE_CAPABILITIES), "order_id": "m1",
        }, key="k")
        _, dispatched = self.call("POST", "/dispatch", {})
        rid = dispatched["started"][0]["robot_id"]
        route = self.coordinator.routes[rid]
        self.call("POST", f"/robots/{rid}/position", {"node": route[1]})
        status, _ = self.call("POST", "/orders/m1/outcome", {"confirmed": False})
        self.assertEqual(status, 200)

        _, robot = self.call("GET", f"/robots/{rid}")
        self.assertFalse(robot["available"])
        self.assertEqual(robot["hold"]["reason"], "outcome reported failed")
        self.assertIn(route[1], robot["hold"]["held_nodes"])

        status, payload = self.call("POST", f"/robots/{rid}/hold/clear", {"node": "drop_2"})
        self.assertEqual((status, payload["error"]["code"]), (409, "OUTSIDE_HELD_AREA"))
        status, payload = self.call("POST", f"/robots/{rid}/hold/clear", {"node": "nope"})
        self.assertEqual(status, 400)
        status, robot = self.call("POST", f"/robots/{rid}/hold/clear", {"node": route[1]})
        self.assertEqual(status, 200)
        self.assertTrue(robot["available"])
        self.assertIsNone(robot["hold"])
        status, payload = self.call("POST", f"/robots/{rid}/hold/clear", {"node": route[1]})
        self.assertEqual((status, payload["error"]["code"]), (409, "NOT_HELD"))


if __name__ == "__main__":
    unittest.main()
