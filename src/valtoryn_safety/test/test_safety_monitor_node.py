#!/usr/bin/env python3
"""Unit tests for the safety monitor adapter (QA audit #92).

No ROS needed: these exercise ``SafetyMonitorCore`` and
``message_age_seconds``, the parts of ``safety_monitor_node`` that decide
freshness and the motion verdict. Runs under ``colcon test`` (pytest) and
under plain unittest.
"""
from __future__ import annotations

import unittest
from types import SimpleNamespace

from valtoryn_safety.safety_gate import Verdict
from valtoryn_safety.safety_monitor_node import (
    HEARTBEAT_TIMEOUT_S,
    SafetyMonitorCore,
    message_age_seconds,
)


def status(**overrides) -> SimpleNamespace:
    base = dict(
        safety_domain_alive=True,
        emergency_stop_active=False,
        protective_field_clear=True,
        degraded_mode=False,
        safety_state_id="RUN",
        battery_soc=80.0,
    )
    base.update(overrides)
    return SimpleNamespace(**base)


def core_with(msg=None, *, receipt: float = 100.0, age: float = 0.01) -> SafetyMonitorCore:
    core = SafetyMonitorCore()
    core.on_status(msg if msg is not None else status(), receipt, age)
    return core


class VerdictTests(unittest.TestCase):
    def test_fresh_healthy_status_allows_motion(self):
        core = core_with(receipt=100.0, age=0.01)
        self.assertTrue(core.allows_motion(100.0))
        self.assertIs(core.gate(100.0).verdict, Verdict.ALLOW)

    def test_no_status_ever_received_denies(self):
        core = SafetyMonitorCore()
        self.assertFalse(core.allows_motion(0.0))
        self.assertEqual(core.gate(0.0).reasons, ("no_safety_state",))

    def test_degraded_status_allows_and_reports_degraded(self):
        core = core_with(status(degraded_mode=True))
        self.assertTrue(core.allows_motion(100.0))
        self.assertIs(core.gate(100.0).verdict, Verdict.ALLOW_DEGRADED)

    def test_each_deny_cause_denies(self):
        cases = [
            ({"emergency_stop_active": True}, "emergency_stop"),
            ({"protective_field_clear": False}, "protective_field_blocked"),
            ({"safety_domain_alive": False}, "safety_domain_dead"),
        ]
        for overrides, reason in cases:
            with self.subTest(reason=reason):
                core = core_with(status(**overrides))
                result = core.gate(100.0)
                self.assertIs(result.verdict, Verdict.DENY)
                self.assertIn(reason, result.reasons)
                self.assertFalse(core.allows_motion(100.0))

    def test_status_older_than_the_heartbeat_timeout_denies(self):
        core = core_with(receipt=100.0, age=HEARTBEAT_TIMEOUT_S + 0.1)
        result = core.gate(100.0)
        self.assertIs(result.verdict, Verdict.DENY)
        self.assertIn("heartbeat_stale", result.reasons)

    def test_freshness_uses_when_the_status_was_produced(self):
        # Arrived now but already 5 s old: a replayed status must not look fresh.
        core = core_with(receipt=100.0, age=5.0)
        self.assertFalse(core.allows_motion(100.0))

    def test_unset_stamp_cannot_prove_freshness(self):
        age = message_age_seconds(0, 0, 10**9)
        self.assertNotEqual(age, age)  # NaN
        core = core_with(age=age)
        self.assertFalse(core.allows_motion(100.0))

    def test_stamp_in_the_future_beyond_the_timeout_denies(self):
        self.assertFalse(core_with(age=-2.0).allows_motion(100.0))

    def test_newest_status_replaces_the_previous_one(self):
        core = core_with(status(emergency_stop_active=True))
        self.assertFalse(core.allows_motion(100.0))
        core.on_status(status(), 101.0, 0.0)
        self.assertTrue(core.allows_motion(101.0))


class MessageAgeTests(unittest.TestCase):
    def test_age_from_a_real_stamp(self):
        clock_now = 1_000_000_000  # 1.0 s in ns
        self.assertAlmostEqual(message_age_seconds(0, 900_000_000, clock_now), 0.1)

    def test_future_stamp_gives_a_negative_age(self):
        self.assertAlmostEqual(message_age_seconds(2, 0, 1_000_000_000), -1.0)

    def test_unset_stamp_is_nan(self):
        self.assertNotEqual(message_age_seconds(0, 0, 0), message_age_seconds(0, 0, 0))


class RosFreeTests(unittest.TestCase):
    def test_the_unit_testable_part_does_not_import_rclpy(self):
        import valtoryn_safety.safety_monitor_node as module

        self.assertNotIn("rclpy", module.__dict__)


if __name__ == "__main__":
    unittest.main()
