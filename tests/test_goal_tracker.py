#!/usr/bin/env python3
"""Goal-lifecycle regression tests (QA audit #101: #102, #103, #105)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

from valtoryn_facility.goal_tracker import (  # noqa: E402
    ADVANCE,
    GIVE_UP,
    RETRY,
    STATUS_SUCCEEDED,
    GoalTracker,
)

ABORTED = 6


class GoalTrackerTests(unittest.TestCase):
    def test_success_advances_and_clears_busy(self):
        t = GoalTracker()
        goal = t.begin("n1", "o1", 0.0)
        self.assertTrue(t.busy)
        res = t.result(goal.generation, STATUS_SUCCEEDED, 5.0)
        self.assertEqual(res.kind, ADVANCE)
        self.assertEqual(res.goal.target, "n1")
        self.assertFalse(t.busy)
        self.assertEqual(t.failures, 0)

    def test_send_exception_clears_busy_and_schedules_retry(self):  # #102
        t = GoalTracker(backoff=2.0)
        goal = t.begin("n1", "o1", 0.0)
        res = t.send_failed(goal.generation, 1.0, "RuntimeError: boom")
        self.assertEqual(res.kind, RETRY)
        self.assertFalse(t.busy)
        self.assertFalse(t.can_send(2.0))  # backoff
        self.assertTrue(t.can_send(3.5))

    def test_result_exception_clears_busy(self):  # #102
        t = GoalTracker()
        goal = t.begin("n1", "o1", 0.0)
        res = t.result_failed(goal.generation, 1.0, "ValueError: bad")
        self.assertEqual(res.kind, RETRY)
        self.assertFalse(t.busy)

    def test_rejected_goal_is_a_failure_not_a_hang(self):  # #103
        t = GoalTracker()
        goal = t.begin("n1", "o1", 0.0)
        res = t.rejected(goal.generation, 0.5)
        self.assertEqual(res.kind, RETRY)
        self.assertIn("rejected", res.reason)
        self.assertFalse(t.busy)

    def test_no_result_expires_after_the_declared_timeout(self):  # #102
        t = GoalTracker(timeout=120.0)
        t.begin("n1", "o1", 0.0)
        self.assertIsNone(t.expire(120.0))  # exactly at the limit: still waiting
        self.assertTrue(t.busy)
        res = t.expire(120.5)
        self.assertEqual(res.kind, RETRY)
        self.assertIn("no result", res.reason)
        self.assertFalse(t.busy)

    def test_late_result_of_expired_goal_is_ignored(self):  # #105
        t = GoalTracker(timeout=10.0)
        old = t.begin("n1", "o1", 0.0)
        t.expire(11.0)
        new = t.begin("n1", "o1", 20.0)
        self.assertIsNone(t.result(old.generation, STATUS_SUCCEEDED, 21.0))
        self.assertTrue(t.busy)  # the replacement goal is untouched
        self.assertIs(t.current, new)
        self.assertEqual(t.result(new.generation, STATUS_SUCCEEDED, 22.0).kind, ADVANCE)

    def test_late_events_of_abandoned_goal_are_ignored(self):  # #105
        t = GoalTracker()
        old = t.begin("n1", "o1", 0.0)
        abandoned = t.abandon()
        self.assertIs(abandoned, old)
        new = t.begin("n2", "o1", 1.0)
        self.assertIsNone(t.result(old.generation, STATUS_SUCCEEDED, 2.0))
        self.assertIsNone(t.send_failed(old.generation, 2.0, "x"))
        self.assertIsNone(t.rejected(old.generation, 2.0))
        self.assertFalse(t.attach_handle(old.generation, object()))
        self.assertIs(t.current, new)
        self.assertEqual(t.failures, 0)

    def test_attach_handle_keeps_handle_for_cancellation(self):
        t = GoalTracker()
        goal = t.begin("n1", "o1", 0.0)
        handle = object()
        self.assertTrue(t.attach_handle(goal.generation, handle))
        self.assertIs(t.abandon().handle, handle)

    def test_non_success_status_retries_then_gives_up(self):
        t = GoalTracker(max_failures=3, backoff=1.0)
        kinds = []
        now = 0.0
        for _ in range(3):
            goal = t.begin("n1", "o1", now)
            kinds.append(t.result(goal.generation, ABORTED, now + 1).kind)
            now += 100.0
        self.assertEqual(kinds, [RETRY, RETRY, GIVE_UP])
        self.assertEqual(t.failures, 0)  # reset after escalation
        self.assertTrue(t.can_send(now))

    def test_success_resets_the_failure_streak(self):
        t = GoalTracker(max_failures=3)
        g = t.begin("n1", "o1", 0.0)
        t.result(g.generation, ABORTED, 1.0)
        g = t.begin("n1", "o1", 10.0)
        t.result(g.generation, STATUS_SUCCEEDED, 11.0)
        self.assertEqual(t.failures, 0)

    def test_cannot_begin_while_a_goal_is_in_flight(self):
        t = GoalTracker()
        t.begin("n1", "o1", 0.0)
        with self.assertRaises(RuntimeError):
            t.begin("n2", "o1", 1.0)

    def test_invalid_configuration_is_rejected(self):
        with self.assertRaises(ValueError):
            GoalTracker(timeout=0)
        with self.assertRaises(ValueError):
            GoalTracker(max_failures=0)


if __name__ == "__main__":
    unittest.main()
