#!/usr/bin/env python3
"""Per-robot navigation-goal lifecycle, independent of ROS.

The fleet bridge sends one Nav2 ``navigate_to_pose`` goal per route leg. This
module owns the bookkeeping that decides what a goal event *means*, so it can
be unit-tested with plain Python (no rclpy, no Gazebo):

* every goal gets a **generation number**; events carry the generation they
  were created for, and events from a superseded/abandoned goal are ignored
  (a late SUCCEEDED from an old goal must never advance a replacement goal);
* a goal that gets no result within ``timeout`` seconds is **expired**: the
  caller cancels it and the leg is treated as failed (never silently stuck
  ``busy`` forever);
* send errors, result errors and rejected goals all end the leg as failures
  with bounded retries and backoff;
* after ``max_failures`` consecutive failed legs the tracker reports
  ``give_up`` so the caller can escalate.

Nothing here touches reservations: whether a corridor may be released after a
failure is the coordinator's decision, not the tracker's.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any

# action_msgs/msg/GoalStatus.STATUS_SUCCEEDED
STATUS_SUCCEEDED = 4

ADVANCE = "advance"
RETRY = "retry"
GIVE_UP = "give_up"


@dataclass
class LegGoal:
    """One in-flight navigation goal."""

    generation: int
    target: str
    order_id: str | None
    started_at: float
    handle: Any = None  # the action goal handle, once the server accepted it


@dataclass(frozen=True)
class Resolution:
    """What the caller should do after a goal event."""

    kind: str  # ADVANCE | RETRY | GIVE_UP
    goal: LegGoal
    reason: str = ""


class GoalTracker:
    def __init__(
        self,
        timeout: float = 120.0,
        max_failures: int = 5,
        backoff: float = 2.0,
    ) -> None:
        if timeout <= 0:
            raise ValueError("timeout must be positive")
        if max_failures < 1:
            raise ValueError("max_failures must be at least 1")
        self.timeout = timeout
        self.max_failures = max_failures
        self.backoff = backoff
        self.current: LegGoal | None = None
        self.failures = 0
        self.retry_after = 0.0
        self._generation = 0

    # ---- state ---------------------------------------------------------
    @property
    def busy(self) -> bool:
        return self.current is not None

    def can_send(self, now: float) -> bool:
        return self.current is None and now >= self.retry_after

    # ---- lifecycle -----------------------------------------------------
    def begin(self, target: str, order_id: str | None, now: float) -> LegGoal:
        """Register a goal about to be sent; returns it (carry ``generation``)."""
        if self.current is not None:
            raise RuntimeError("a goal is already in flight; abandon it first")
        self._generation += 1
        self.current = LegGoal(self._generation, target, order_id, now)
        return self.current

    def attach_handle(self, generation: int, handle: Any) -> bool:
        """Remember the accepted goal handle (for cancellation). False if stale."""
        if not self._is_current(generation):
            return False
        self.current.handle = handle  # type: ignore[union-attr]
        return True

    def abandon(self) -> LegGoal | None:
        """Invalidate the in-flight goal; its late events will be ignored.

        Returns the abandoned goal so the caller can cancel its handle."""
        goal, self.current = self.current, None
        return goal

    def send_failed(self, generation: int, now: float, reason: str) -> Resolution | None:
        return self._fail(generation, now, f"goal send failed: {reason}")

    def rejected(self, generation: int, now: float) -> Resolution | None:
        return self._fail(generation, now, "goal rejected by the action server")

    def result(self, generation: int, status: int, now: float) -> Resolution | None:
        if not self._is_current(generation):
            return None  # late result of an abandoned/replaced goal
        if status == STATUS_SUCCEEDED:
            goal = self.current
            self.current = None
            self.failures = 0
            self.retry_after = 0.0
            return Resolution(ADVANCE, goal)  # type: ignore[arg-type]
        return self._fail(generation, now, f"goal ended with status {status}")

    def result_failed(self, generation: int, now: float, reason: str) -> Resolution | None:
        return self._fail(generation, now, f"goal result error: {reason}")

    def expire(self, now: float) -> Resolution | None:
        """Fail a goal that has produced no result within ``timeout``."""
        goal = self.current
        if goal is None or now - goal.started_at <= self.timeout:
            return None
        return self._fail(
            goal.generation, now, f"no result within {self.timeout:.0f} s"
        )

    # ---- internals -----------------------------------------------------
    def _is_current(self, generation: int) -> bool:
        return self.current is not None and self.current.generation == generation

    def _fail(self, generation: int, now: float, reason: str) -> Resolution | None:
        if not self._is_current(generation):
            return None
        goal = self.current
        self.current = None
        self.failures += 1
        if self.failures >= self.max_failures:
            self.failures = 0
            self.retry_after = 0.0
            return Resolution(GIVE_UP, goal, reason)  # type: ignore[arg-type]
        self.retry_after = now + self.backoff * self.failures
        return Resolution(RETRY, goal, reason)  # type: ignore[arg-type]
