#!/usr/bin/env python3
"""A failed state write rolls the change back and returns 503 (issue #55)."""
from __future__ import annotations

import sys
import tempfile
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import MOVE_CAPABILITIES, build_fleet  # noqa: E402
from valtoryn_facility import api  # noqa: E402
from valtoryn_facility.api import ApiError, OrderService  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator, OrderState  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402

BODY = {
    "task_type": "move", "pickup_node": "pick_1", "dropoff_node": "drop_1",
    "required_capabilities": list(MOVE_CAPABILITIES),
}


class RollbackTests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        facility = load_facility()
        self.coordinator = FleetCoordinator(facility, build_fleet())
        self.service = OrderService(
            facility, self.coordinator, clock=lambda: 0.0,
            state_path=str(Path(self.tmp.name) / "state.json"),
        )

    def tearDown(self):
        self.tmp.cleanup()

    def failing(self):
        return mock.patch.object(api, "save_state", side_effect=OSError("disk full"))

    def test_failed_submit_leaves_no_order_and_a_retry_succeeds(self):
        with self.failing():
            with self.assertRaises(ApiError) as ctx:
                self.service.submit_order(dict(BODY), "key-1")
        self.assertEqual((ctx.exception.status, ctx.exception.code), (503, "PERSISTENCE_FAILED"))
        self.assertNotIn("disk full", ctx.exception.detail)
        self.assertEqual(self.coordinator.orders, [])
        self.assertEqual(self.service.orders(), [])
        order, created = self.service.submit_order(dict(BODY), "key-1")  # same key: not a replay
        self.assertTrue(created)
        self.assertEqual(order["state"], "PENDING")

    def test_failed_dispatch_is_rolled_back_including_reservations(self):
        self.service.submit_order(dict(BODY), "key-1")
        with self.failing():
            with self.assertRaises(ApiError):
                self.service.dispatch({})
        self.assertEqual(self.coordinator.node_owner, {})
        self.assertTrue(all(r.available for r in self.coordinator.robots.values()))
        self.assertEqual(self.service.orders()[0]["state"], OrderState.PENDING.value)
        started = self.service.dispatch({})["started"]
        self.assertEqual(len(started), 1)

    def test_coordinator_identity_is_preserved(self):
        ident = self.service.coordinator
        with self.failing():
            with self.assertRaises(ApiError):
                self.service.submit_order(dict(BODY), "key-1")
        self.assertIs(self.service.coordinator, ident)
        self.assertIs(self.service.coordinator, self.coordinator)

    def test_success_is_unchanged_and_in_memory_service_never_snapshots(self):
        self.service.submit_order(dict(BODY), "key-1")
        self.assertTrue((Path(self.tmp.name) / "state.json").exists())
        facility = load_facility()
        mem = OrderService(facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0)
        with mock.patch.object(api, "coordinator_to_dict", side_effect=AssertionError("no snapshot")):
            mem.submit_order(dict(BODY), "k")


if __name__ == "__main__":
    unittest.main()
