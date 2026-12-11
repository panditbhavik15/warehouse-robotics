#!/usr/bin/env python3
"""Acceptance scenario single_lane_stall (issues #111, #116).

The tests assert the recorded evidence is not vacuous: B really is queued for
the whole hold, the lane really is released only after the confirmation, the
escalation really arrives inside the bound, and the mocked Nav2 futures never
resolve (otherwise A would not be stalled at all).
"""
from __future__ import annotations

import json
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

import single_lane_stall as sls  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402


def report(**kwargs) -> dict:
    return sls.build_report(**kwargs)


def criterion(rep: dict, cid: str) -> dict:
    return next(c for c in rep["criteria"] if c["id"] == cid)


def kinds(rep: dict) -> list[str]:
    return [e["kind"] for e in criterion(rep, "C2")["evidence"]["events"]]


class FacilityPremiseTests(unittest.TestCase):
    def test_the_corridor_has_no_alternative_path(self):
        facility = load_facility(sls.FACILITY_PATH)
        route = facility.shortest_path("bay_east", "bay_west")
        self.assertIsNotNone(route)
        self.assertIn("lane_mid", route.node_ids)
        self.assertIsNone(
            facility.shortest_path("bay_east", "bay_west", blocked_nodes=["lane_mid"]),
            "a detour around the corridor would make the scenario premise false",
        )


class ReportTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rep = report()

    def test_result_is_labelled_simulated_and_not_physical(self):
        self.assertEqual(self.rep["evidence"], "simulated")
        self.assertIn("unit (mocked Nav2 goal futures", self.rep["level"])
        self.assertIn("Not a Gazebo run", self.rep["note"])
        self.assertIn("not physical validation", self.rep["note"])

    def test_mocked_goals_never_resolve(self):
        nav = self.rep["mocked_nav2"]
        self.assertEqual(nav["goals_sent"], sls.MAX_FAILURES)
        self.assertEqual(nav["resolved"], 0)
        self.assertTrue(self.rep["passed"])

    def test_c1_b_waits_outside_the_corridor_for_the_whole_hold(self):
        samples = criterion(self.rep, "C1")["evidence"]["samples"]
        self.assertEqual(len(samples), 3)
        for sample in samples:
            self.assertEqual(sample["b_state"], "PENDING")
            self.assertEqual(sample["b_at_node"], "bay_east")
            self.assertFalse(sample["inside_corridor"])
            self.assertEqual(sample["occupancy_violations"], 0)
        # The last sample is taken long after the give-up, so B waited for the
        # whole hold rather than merely missing the first dispatch pass.
        self.assertGreater(samples[-1]["t"], self.rep["gave_up_at"] + 300.0)

    def test_c2_events_are_timestamped_ordered_and_show_the_release(self):
        events = criterion(self.rep, "C2")["evidence"]["events"]
        times = [e["t"] for e in events]
        self.assertEqual(times, sorted(times))
        for event in events:
            self.assertIn("kind", event)
            self.assertIn("detail", event)
        order = kinds(self.rep)
        self.assertLess(order.index("A_HELD"), order.index("B_QUEUED"))
        self.assertLess(order.index("B_QUEUED"), order.index("A_OBSERVED_CLEAR"))
        self.assertLess(order.index("A_OBSERVED_CLEAR"), order.index("RESERVATION_RELEASED"))
        released = next(e for e in events if e["kind"] == "RESERVATION_RELEASED")
        self.assertIn("e_lanemid_lanee", released["detail"])
        self.assertIn("lane_mid", released["detail"])

    def test_c3_b_resumes_without_manual_intervention(self):
        evidence = criterion(self.rep, "C3")["evidence"]
        self.assertEqual(evidence["b_state"], "IN_PROGRESS")
        cleared = next(
            e["t"] for e in criterion(self.rep, "C2")["evidence"]["events"]
            if e["kind"] == "A_OBSERVED_CLEAR"
        )
        self.assertGreater(evidence["resumed_at"], cleared)
        self.assertIn("B_RESUMED", kinds(self.rep))

    def test_c4_escalation_is_bounded_and_the_lane_is_never_released(self):
        evidence = criterion(self.rep, "C4")["evidence"]
        self.assertLessEqual(evidence["bound_s"], self.rep["escalation_interval_s"] + 1.0)
        self.assertIsNotNone(evidence["first_escalation_at"])
        self.assertLessEqual(
            evidence["first_escalation_at"] - self.rep["gave_up_at"],
            evidence["bound_s"],
        )
        self.assertTrue(evidence["lane_reserved_at_horizon"])
        self.assertEqual(evidence["b_state_at_horizon"], "PENDING")
        self.assertGreater(evidence["horizon_s"], self.rep["gave_up_at"] + 200.0)
        self.assertTrue(evidence["escalations"])
        first = evidence["escalations"][0]
        self.assertEqual(first["kind"], "HOLD_ESCALATION")
        self.assertLessEqual(first["t"], evidence["first_escalation_at"])
        self.assertIn("stays reserved", first["detail"])

    def test_report_is_deterministic_and_strict_json(self):
        again = report()
        self.assertEqual(
            json.dumps(self.rep, sort_keys=True), json.dumps(again, sort_keys=True)
        )
        json.dumps(self.rep, allow_nan=False)

    def test_cli_writes_the_report(self):
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "nested" / "report.json"
            code = sls.main(["--out", str(out)])
            self.assertEqual(code, 0)
            written = json.loads(out.read_text(encoding="utf-8"))
            self.assertTrue(written["passed"])
            self.assertEqual(len(written["criteria"]), 4)


if __name__ == "__main__":
    unittest.main()
