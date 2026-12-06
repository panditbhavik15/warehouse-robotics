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


if __name__ == "__main__":
    unittest.main()
