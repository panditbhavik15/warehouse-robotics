#!/usr/bin/env python3
"""Offline robots must not receive new orders (issue #38)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import MOVE_CAPABILITIES, build_fleet  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.dispatch import OrderRequest, Rejection, select_robot  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402

FACILITY = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")


def move(i, pickup="pick_1", dropoff="drop_1"):
    return OrderRequest(f"o{i}", f"k{i}", "move", MOVE_CAPABILITIES, pickup, dropoff)


class OfflineDispatchTests(unittest.TestCase):
    def test_select_robot_skips_offline_robot(self):
        robots = build_fleet()
        result = select_robot(move(1), robots, FACILITY, offline={"amr_01"})
        self.assertNotIsInstance(result, Rejection)
        self.assertEqual(result.robot_id, "amr_02")

    def test_all_offline_is_a_retryable_denial(self):
        result = select_robot(
            move(1), build_fleet(), FACILITY, offline={"amr_01", "amr_02"}
        )
        self.assertIsInstance(result, Rejection)
        self.assertTrue(result.retryable)
        self.assertIn("OFFLINE", result.detail)

    def test_coordinator_queues_order_while_every_robot_is_offline(self):
        c = FleetCoordinator(FACILITY, build_fleet())
        c.go_offline("amr_01", 0.0)
        c.go_offline("amr_02", 0.0)
        order = c.submit(move(1), 0.0)
        c.assign_pending(1.0)
        self.assertEqual(order.state, OrderState.PENDING)
        self.assertIsNone(order.robot_id)
        self.assertEqual(c.node_owner, {})
        self.assertIn("OFFLINE", order.queue_detail)

    def test_order_starts_after_a_robot_comes_back_online(self):
        c = FleetCoordinator(FACILITY, build_fleet())
        c.go_offline("amr_01", 0.0)
        c.go_offline("amr_02", 0.0)
        order = c.submit(move(1), 0.0)
        c.assign_pending(1.0)
        c.go_online("amr_01", 2.0)
        c.assign_pending(3.0)
        self.assertEqual(order.state, OrderState.IN_PROGRESS)
        self.assertEqual(order.robot_id, "amr_01")

    def test_offline_robot_still_finishes_its_released_base(self):
        c = FleetCoordinator(FACILITY, build_fleet())
        order = c.submit(move(1), 0.0)
        c.assign_pending(1.0)
        robot_id = order.robot_id
        c.go_offline(robot_id, 2.0)
        for node in c.routes[robot_id][1:]:
            c.advance_to(robot_id, node, 3.0)
        self.assertIsNone(c.complete_route(robot_id, 4.0))  # awaits reconnect
        done = c.go_online(robot_id, 5.0)
        self.assertEqual(done.state, OrderState.COMPLETED)


if __name__ == "__main__":
    unittest.main()
