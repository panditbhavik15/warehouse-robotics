"""Safety-domain read-only interface: gate logic for ROS consumers.

The safety domain is independent certified hardware outside ROS 2
(ADR-010, HARDWARE_INTERFACE_SPECIFICATION section 2 rule 7). ROS nodes
consume its state read-only via the ``SafetyStatus`` message; they must
never command the safety-rated stop path.

This module is the pure decision core: it maps a ``SafetyStatus``
snapshot plus heartbeat freshness to a motion verdict. The ROS node
(``safety_monitor_node``) is a thin adapter; all policy lives here so it
is unit-testable without ROS.

Verdicts
--------
- ``ALLOW``           — all clear; motion permitted at normal limits.
- ``ALLOW_DEGRADED``  — safety domain alive and no stop asserted, but
                        ``degraded_mode`` is set; consumers should apply
                        reduced speed/acceleration (policy: caller's).
- ``DENY``            — motion must not be commanded: E-stop active,
                        protective field not clear, safety domain dead,
                        or heartbeat stale.

Fail-safe rule: a missing, stale, or malformed safety state always
denies motion. ROS can never override the safety domain; it can only
choose to stop asking for motion.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass
from enum import Enum


class Verdict(Enum):
    ALLOW = "allow"
    ALLOW_DEGRADED = "allow_degraded"
    DENY = "deny"


# Wire codes for ``SafetyGateStatus.verdict`` (issue #88). Keep in step with
# the constants in ``valtoryn_interfaces/msg/SafetyGateStatus.msg``.
VERDICT_CODES = {
    Verdict.ALLOW: 0,
    Verdict.ALLOW_DEGRADED: 1,
    Verdict.DENY: 2,
}


def verdict_code(verdict: Verdict) -> int:
    """Integer code published in ``SafetyGateStatus.verdict``."""
    return VERDICT_CODES[verdict]


def verdict_from_code(code: int) -> Verdict:
    """Verdict for a wire code. An unknown code raises ``ValueError``."""
    for verdict, value in VERDICT_CODES.items():
        if value == code:
            return verdict
    raise ValueError(f"unknown safety gate verdict code: {code!r}")


@dataclass(frozen=True)
class SafetySnapshot:
    """Transport-agnostic view of the SafetyStatus message fields."""

    stamp: float = 0.0               # message timestamp (s, monotonic base)
    safety_domain_alive: bool = False
    emergency_stop_active: bool = False
    protective_field_clear: bool = False
    degraded_mode: bool = False
    safety_state_id: str = ""
    battery_soc: float = 0.0


@dataclass(frozen=True)
class GateResult:
    verdict: Verdict
    reasons: tuple[str, ...]
    age: float


def snapshot_from_msg(msg, stamp: float | None = None) -> SafetySnapshot:
    """Adapt a ``SafetyStatus`` msg (or duck-typed object) to a snapshot."""
    return SafetySnapshot(
        stamp=stamp if stamp is not None else time.monotonic(),
        safety_domain_alive=bool(getattr(msg, "safety_domain_alive", False)),
        emergency_stop_active=bool(getattr(msg, "emergency_stop_active", False)),
        protective_field_clear=bool(getattr(msg, "protective_field_clear", False)),
        degraded_mode=bool(getattr(msg, "degraded_mode", False)),
        safety_state_id=str(getattr(msg, "safety_state_id", "")),
        battery_soc=float(getattr(msg, "battery_soc", 0.0)),
    )


def stamp_from_message_age(receipt: float, message_age: float) -> float:
    """Freshness stamp for a message, from when it was *produced*.

    ``receipt`` is the local monotonic time the message arrived and
    ``message_age`` is how old its own header stamp says it already was on
    arrival (local clock now minus ``msg.stamp``). Using receipt time alone
    would make a stale message look fresh: a late-joining subscriber to a
    TRANSIENT_LOCAL topic, or a queued/replayed message, is received "now"
    even if the safety domain stopped publishing long ago.

    A non-finite age (unset stamp, bad clock) returns NaN, which ``evaluate``
    denies. A stamp in the future gives a negative age and is denied too once
    it exceeds the heartbeat timeout."""
    if not math.isfinite(message_age) or not math.isfinite(receipt):
        return float("nan")
    return receipt - message_age


def evaluate(
    snap: SafetySnapshot | None,
    *,
    now: float,
    heartbeat_timeout: float = 0.5,
) -> GateResult:
    """Map safety state + freshness to a motion verdict.

    ``snap`` may be None (no message ever received) — always DENY.
    ``now`` and ``snap.stamp`` must share a clock (monotonic seconds);
    the caller is responsible for consistent time bases.
    """
    if snap is None:
        return GateResult(Verdict.DENY, ("no_safety_state",), float("inf"))

    age = now - snap.stamp
    reasons: list[str] = []

    # Fail safe on malformed timing: NaN compares False with everything, so a
    # NaN stamp/now/timeout would otherwise skip the staleness test and ALLOW.
    # ``not (age <= t)`` is also true for NaN, so it can never fall through.
    if (
        not math.isfinite(age)
        or not math.isfinite(heartbeat_timeout)
        or not (-heartbeat_timeout <= age <= heartbeat_timeout)
    ):
        reasons.append("heartbeat_stale")
    if snap.emergency_stop_active:
        reasons.append("emergency_stop")
    if not snap.protective_field_clear:
        reasons.append("protective_field_blocked")
    if not snap.safety_domain_alive:
        reasons.append("safety_domain_dead")

    if reasons:
        return GateResult(Verdict.DENY, tuple(reasons), age)
    if snap.degraded_mode:
        return GateResult(Verdict.ALLOW_DEGRADED, ("degraded_mode",), age)
    return GateResult(Verdict.ALLOW, (), age)
