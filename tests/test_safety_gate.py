#!/usr/bin/env python3
"""Unit tests for the safety-domain read-only gate (Phase 5).

Covers every verdict path of ``safety_gate.evaluate``: allow, degraded,
deny on each cause, heartbeat staleness, and the fail-safe None case.

Run: python -m unittest tests.test_safety_gate -v
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_safety"))

from valtoryn_safety.safety_gate import (  # noqa: E402
    SafetySnapshot,
    Verdict,
    evaluate,
    stamp_from_message_age,
)


def healthy(**kw) -> SafetySnapshot:
    base = dict(
        stamp=100.0,
        safety_domain_alive=True,
        emergency_stop_active=False,
        protective_field_clear=True,
        degraded_mode=False,
        safety_state_id="RUN",
        battery_soc=80.0,
    )
    base.update(kw)
    return SafetySnapshot(**base)


class SafetyGateTests(unittest.TestCase):
    def test_allow_when_all_clear(self):
        r = evaluate(healthy(), now=100.1)
        self.assertEqual(r.verdict, Verdict.ALLOW)
        self.assertEqual(r.reasons, ())

    def test_degraded_mode_allows_with_flag(self):
        r = evaluate(healthy(degraded_mode=True), now=100.1)
        self.assertEqual(r.verdict, Verdict.ALLOW_DEGRADED)
        self.assertIn("degraded_mode", r.reasons)

    def test_emergency_stop_denies(self):
        r = evaluate(healthy(emergency_stop_active=True), now=100.1)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("emergency_stop", r.reasons)

    def test_protective_field_blocked_denies(self):
        r = evaluate(healthy(protective_field_clear=False), now=100.1)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("protective_field_blocked", r.reasons)

    def test_dead_safety_domain_denies(self):
        r = evaluate(healthy(safety_domain_alive=False), now=100.1)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("safety_domain_dead", r.reasons)

    def test_stale_heartbeat_denies(self):
        r = evaluate(healthy(), now=100.1 + 0.6, heartbeat_timeout=0.5)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("heartbeat_stale", r.reasons)

    def test_future_stamp_denies(self):
        # clock skew protection: stamp far in the future is also stale
        r = evaluate(healthy(stamp=200.0), now=100.1, heartbeat_timeout=0.5)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("heartbeat_stale", r.reasons)

    def test_no_state_fails_safe(self):
        r = evaluate(None, now=100.0)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("no_safety_state", r.reasons)

    def test_multiple_reasons_all_reported(self):
        r = evaluate(
            healthy(emergency_stop_active=True, protective_field_clear=False),
            now=100.1,
        )
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("emergency_stop", r.reasons)
        self.assertIn("protective_field_blocked", r.reasons)

    def test_boundary_age_exactly_timeout(self):
        # age == timeout is NOT stale (strictly greater required)
        r = evaluate(healthy(), now=100.5, heartbeat_timeout=0.5)
        self.assertEqual(r.verdict, Verdict.ALLOW)

    def test_nan_stamp_denies(self):
        r = evaluate(healthy(stamp=float("nan")), now=100.0)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("heartbeat_stale", r.reasons)

    def test_non_finite_stamp_or_clock_denies(self):
        for stamp, now in (
            (float("inf"), 100.0),
            (float("-inf"), 100.0),
            (100.0, float("nan")),
            (100.0, float("inf")),
        ):
            with self.subTest(stamp=stamp, now=now):
                r = evaluate(healthy(stamp=stamp), now=now)
                self.assertEqual(r.verdict, Verdict.DENY)
                self.assertIn("heartbeat_stale", r.reasons)

    def test_nan_timeout_denies(self):
        r = evaluate(healthy(), now=100.0, heartbeat_timeout=float("nan"))
        self.assertEqual(r.verdict, Verdict.DENY)


class MessageAgeTests(unittest.TestCase):
    """Issue #87: freshness must come from the message stamp, not receipt."""

    def snap(self, receipt, age):
        return healthy(stamp=stamp_from_message_age(receipt, age))

    def test_fresh_message_is_allowed(self):
        r = evaluate(self.snap(100.0, 0.02), now=100.0)
        self.assertEqual(r.verdict, Verdict.ALLOW)

    def test_replayed_old_message_is_denied_even_though_just_received(self):
        # e.g. a latched TRANSIENT_LOCAL sample from a safety domain that died
        # 30 s ago, delivered to a freshly started monitor "now"
        r = evaluate(self.snap(100.0, 30.0), now=100.0)
        self.assertEqual(r.verdict, Verdict.DENY)
        self.assertIn("heartbeat_stale", r.reasons)

    def test_message_stamped_in_the_future_is_denied(self):
        r = evaluate(self.snap(100.0, -5.0), now=100.0)
        self.assertEqual(r.verdict, Verdict.DENY)

    def test_unset_or_non_finite_age_is_denied(self):
        for age in (float("nan"), float("inf"), float("-inf")):
            with self.subTest(age=age):
                r = evaluate(self.snap(100.0, age), now=100.0)
                self.assertEqual(r.verdict, Verdict.DENY)

    def test_age_is_measured_from_production_time(self):
        stamp = stamp_from_message_age(100.0, 0.3)
        self.assertAlmostEqual(stamp, 99.7)
        self.assertEqual(evaluate(healthy(stamp=stamp), now=100.1).verdict, Verdict.ALLOW)
        self.assertEqual(evaluate(healthy(stamp=stamp), now=100.4).verdict, Verdict.DENY)


if __name__ == "__main__":
    unittest.main()
