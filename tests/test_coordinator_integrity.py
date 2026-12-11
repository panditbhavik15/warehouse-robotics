#!/usr/bin/env python3
"""Regression tests for FleetCoordinator state-integrity (QA audit #35)."""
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


def make_coordinator() -> FleetCoordinator:
    facility = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")
    return FleetCoordinator(facility, build_fleet())


def move(i: int, pickup: str = "pick_1", dropoff: str = "drop_1") -> OrderRequest:
    return OrderRequest(
        f"o{i}", f"k{i}", "move", MOVE_CAPABILITIES, pickup, dropoff
    )


class ParkedOrderResolutionTests(unittest.TestCase):
    """Issue #36: resolving a parked order must not touch the robot's new order."""

    def _park_then_reassign(self):
        c = make_coordinator()
        a = c.submit(move(1), 0.0)
        c.assign_pending(1.0)
        robot_id = a.robot_id
        # the robot reported its final node: its position is known, so the
        # ambiguous outcome frees it for the next order (mid-route it would
        # be held instead, see tests/test_robot_hold.py)
        for node in c.routes[robot_id][1:]:
            c.advance_to(robot_id, node, 1.5)
        c.report_outcome("o1", None, 2.0)
        self.assertEqual(a.state, OrderState.NEEDS_VERIFICATION)
        b = c.submit(move(2, "drop_1", "pick_1"), 3.0)  # starts where the robot stands
        c.assign_pending(4.0)
        self.assertEqual(b.state, OrderState.IN_PROGRESS)
        self.assertEqual(b.robot_id, robot_id)
        return c, a, b, robot_id

    def test_confirming_parked_order_keeps_current_order_state(self):
        c, a, b, robot_id = self._park_then_reassign()
        nodes_before = dict(c.node_owner)
        edges_before = dict(c.edge_owner)
        c.report_outcome("o1", True, 5.0)
        self.assertEqual(a.state, OrderState.COMPLETED)
        self.assertEqual(b.state, OrderState.IN_PROGRESS)
        self.assertIs(c.active_order(robot_id), b)
        self.assertFalse(c.robots[robot_id].available)
        self.assertEqual(c.node_owner, nodes_before)
        self.assertEqual(c.edge_owner, edges_before)
        self.assertEqual(c.route_index[robot_id], 0)

    def test_failing_parked_order_keeps_current_order_state(self):
        c, a, b, robot_id = self._park_then_reassign()
        nodes_before = dict(c.node_owner)
        c.report_outcome("o1", False, 5.0)
        self.assertEqual(a.state, OrderState.FAILED)
        self.assertIs(c.active_order(robot_id), b)
        self.assertFalse(c.robots[robot_id].available)
        self.assertEqual(c.node_owner, nodes_before)

    def test_current_order_still_completes_after_parked_resolution(self):
        c, a, b, robot_id = self._park_then_reassign()
        c.report_outcome("o1", True, 5.0)
        route = c.routes[robot_id]
        for node in route[1:]:
            c.advance_to(robot_id, node, 6.0)
        c.complete_route(robot_id, 7.0)
        self.assertEqual(b.state, OrderState.COMPLETED)
        self.assertTrue(c.robots[robot_id].available)
        self.assertEqual(c.node_owner, {})


if __name__ == "__main__":
    unittest.main()
