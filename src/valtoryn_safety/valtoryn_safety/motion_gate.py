"""Fail-closed motion gate that consumes the safety-gate verdict (issue #88).

The safety monitor is read-only: it publishes a verdict and nothing acts on
it. This module is the pure core of the consumer (``safety_gate_consumer_node``).
It turns a verdict plus a requested velocity into the velocity that may be
sent to the drive.

Fail-closed rule: a missing or stale verdict, or a DENY verdict, always gives
zero velocity. A command that is not a finite number also gives zero. An
``ALLOW_DEGRADED`` verdict scales the command down by
``degraded_speed_scale``.

This is not a safety-rated stop path. The protective function stays in the
independent safety domain; this code only stops asking for motion.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from .safety_gate import Verdict

DEFAULT_GATE_TIMEOUT_S = 0.5
DEFAULT_DEGRADED_SPEED_SCALE = 0.5

REASON_ALLOW = "allow"
REASON_ALLOW_DEGRADED = "allow_degraded"
REASON_DENY = "deny"
REASON_NO_VERDICT = "no_gate_verdict"
REASON_STALE = "gate_stale"
REASON_INVALID = "invalid_command"


@dataclass(frozen=True)
class MotionCommand:
    """Velocity that may be sent to the drive, and why."""

    linear_x: float
    angular_z: float
    allowed: bool
    reason: str


class MotionGateCore:
    """Verdict in, motion out. Transport-free so it is unit-testable."""

    def __init__(
        self,
        gate_timeout: float = DEFAULT_GATE_TIMEOUT_S,
        degraded_speed_scale: float = DEFAULT_DEGRADED_SPEED_SCALE,
    ) -> None:
        if not math.isfinite(gate_timeout) or gate_timeout <= 0.0:
            raise ValueError("gate_timeout must be a positive finite number")
        if (
            not math.isfinite(degraded_speed_scale)
            or not 0.0 <= degraded_speed_scale <= 1.0
        ):
            raise ValueError(
                "degraded_speed_scale must be a finite number from 0.0 to 1.0"
            )
        self.gate_timeout = gate_timeout
        self.degraded_speed_scale = degraded_speed_scale
        self.last_verdict: Verdict | None = None
        self._receipt: float | None = None

    def on_gate(self, verdict: Verdict, receipt: float) -> None:
        """Record a verdict received at ``receipt`` (monotonic seconds)."""
        self.last_verdict = verdict
        self._receipt = receipt

    def command(self, linear_x: float, angular_z: float, now: float) -> MotionCommand:
        """Velocity to publish at ``now``: the request, a scaled request, or zero."""
        if self.last_verdict is None or self._receipt is None:
            return MotionCommand(0.0, 0.0, False, REASON_NO_VERDICT)
        age = now - self._receipt
        if (
            not math.isfinite(age)
            or age > self.gate_timeout
            or age < -self.gate_timeout
        ):
            return MotionCommand(0.0, 0.0, False, REASON_STALE)
        if self.last_verdict is Verdict.DENY:
            return MotionCommand(0.0, 0.0, False, REASON_DENY)
        if not (math.isfinite(linear_x) and math.isfinite(angular_z)):
            return MotionCommand(0.0, 0.0, False, REASON_INVALID)
        if self.last_verdict is Verdict.ALLOW_DEGRADED:
            scale = self.degraded_speed_scale
            return MotionCommand(
                linear_x * scale,
                angular_z * scale,
                True,
                REASON_ALLOW_DEGRADED,
            )
        return MotionCommand(linear_x, angular_z, True, REASON_ALLOW)
