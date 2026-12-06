#!/usr/bin/env python3
"""Stall, hold-escalation, occupancy and charge-abort behaviour (issues #108, #112, #114, #116)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import MOVE_CAPABILITIES, build_fleet  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import OrderRequest  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402
from valtoryn_facility.occupancy import (  # noqa: E402
    HOLD_ESCALATION,
    STALLED,
    StallDetector,
    nearest_edge,
    nearest_node,
    occupancy_violations,
)

F = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")


def running():
    c = FleetCoordinator(F, build_fleet())
    a = c.submit(OrderRequest("o1", "k1", "move", MOVE_CAPABILITIES, "pick_1", "drop_1"), 0.0)
    c.assign_pending(1.0)
    return c, a, a.robot_id


class StallTests(unittest.TestCase):
    def test_no_progress_is_reported_once_and_corridor_is_not_released(self):
        c, a, rid = running()
        d = StallDetector(stall_timeout=100.0)
        self.assertEqual(d.check(c, 0.0), [])
        self.assertEqual(d.check(c, 99.0), [])
        events = d.check(c, 101.0)
        self.assertEqual([(e.kind, e.robot_id) for e in events], [(STALLED, rid)])
        self.assertEqual(d.check(c, 500.0), [])  # once per stall
        self.assertTrue(c.node_owner)  # reporting never releases
        self.assertEqual(a.state, OrderState.IN_PROGRESS)

    def test_progress_resets_the_stall_clock(self):
        c, a, rid = running()
        d = StallDetector(stall_timeout=100.0)
        d.check(c, 0.0)
        c.advance_to(rid, c.routes[rid][1], 90.0)
        d.check(c, 90.0)
        self.assertEqual(d.check(c, 150.0), [])
        self.assertEqual(len(d.check(c, 195.0)), 1)

    def test_held_robot_is_escalated_periodically(self):
        c, a, rid = running()
        c.advance_to(rid, c.routes[rid][2], 2.0)
        c.report_outcome("o1", False, 5.0)
        d = StallDetector(escalation_interval=60.0)
        first = d.check(c, 10.0)
        self.assertEqual(first[0].kind, HOLD_ESCALATION)
        self.assertEqual(d.check(c, 40.0), [])
        self.assertEqual(d.check(c, 75.0)[0].kind, HOLD_ESCALATION)

    def test_idle_robots_are_never_stalled(self):
        c = FleetCoordinator(F, build_fleet())
        d = StallDetector(stall_timeout=1.0)
        d.check(c, 0.0)
        self.assertEqual(d.check(c, 1000.0), [])


class OccupancyTests(unittest.TestCase):
    def test_pose_mapping(self):
        n = F.nodes["pick_1"].pose
        self.assertEqual(nearest_node(F, n.x + 0.1, n.y, 0.5), "pick_1")
        self.assertIsNone(nearest_node(F, n.x + 5.0, n.y + 5.0, 0.5))
        a, b = F.nodes["west_n"].pose, F.nodes["west_c"].pose
        self.assertEqual(nearest_edge(F, (a.x + b.x) / 2, (a.y + b.y) / 2, 0.3), "e_westn_westc")

    def test_robot_on_a_lane_reserved_by_another_is_flagged(self):
        c, a, rid = running()
        other = "amr_02" if rid == "amr_01" else "amr_01"
        edge_id = next(iter(c.edge_owner))
        e = F.edges[edge_id]
        pa, pb = F.nodes[e.start_node].pose, F.nodes[e.end_node].pose
        mid = ((pa.x + pb.x) / 2, (pa.y + pb.y) / 2)
        flagged = occupancy_violations(F, c, other, *mid)
        self.assertTrue(any(v.kind == "OCCUPANCY_VIOLATION" and rid in v.detail for v in flagged))
        self.assertEqual(occupancy_violations(F, c, rid, *mid), [])  # its own lane


class ChargeAbortTests(unittest.TestCase):
    def _charging(self):
        c = FleetCoordinator(F, build_fleet())
        c.robots["amr_01"].battery = 0.2
        c.robots["amr_01"].at_node = "drop_2"  # far from a charger: multi-node route
        self.assertTrue(c.maybe_send_to_charge("amr_01", 0.0))
        return c

    def test_failed_charge_route_holds_the_robot_where_it_is(self):
        c = self._charging()
        route = c.routes["amr_01"]
        self.assertGreater(len(route), 2)
        c.advance_to("amr_01", route[1], 1.0)
        self.assertTrue(c.abort_charge("amr_01", 2.0, "goal failed"))
        self.assertNotIn("amr_01", c.charge_tasks)
        self.assertIn("amr_01", c.holds)
        self.assertFalse(c.robots["amr_01"].available)
        self.assertEqual(set(c.node_owner), set(c.holds["amr_01"].node_ids))
        c.clear_hold("amr_01", route[1], 3.0)
        self.assertTrue(c.robots["amr_01"].available)

    def test_abort_without_a_task_is_a_noop(self):
        c = FleetCoordinator(F, build_fleet())
        self.assertFalse(c.abort_charge("amr_01"))


if __name__ == "__main__":
    unittest.main()
