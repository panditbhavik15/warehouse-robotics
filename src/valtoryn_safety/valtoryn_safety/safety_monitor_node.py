#!/usr/bin/env python3
"""ROS 2 adapter for the safety-domain read-only interface.

Subscribes to ``SafetyStatus`` messages (published by the safety-domain
interface, HA-6) and publishes the motion verdict two ways:

- ``SafetyGateStatus`` on ``/safety_gate_status``: the three-way verdict
  (ALLOW, ALLOW_DEGRADED, DENY), its name and reasons, and
  ``motion_allowed`` (issue #88).
- ``std_msgs/Bool`` on ``/safety_gate``: kept for existing consumers. It can
  only say allowed or not allowed, so it cannot express ALLOW_DEGRADED.

This node is deliberately dumb: all policy lives in ``safety_gate.evaluate``.
It never publishes into the safety domain and never commands motion.
``safety_gate_consumer`` consumes the status message and publishes zero
velocity unless the verdict is fresh and not DENY.

The adapter logic that does not need rclpy lives in :class:`SafetyMonitorCore`
and :func:`message_age_seconds`, so it is unit-tested without ROS in
``src/valtoryn_safety/test/test_safety_monitor_node.py`` (QA audit #92).
The node itself still needs ROS 2 (rclpy + valtoryn_interfaces) to run.
"""
from __future__ import annotations

import time

from .safety_gate import (
    GateResult,
    SafetySnapshot,
    Verdict,
    evaluate,
    snapshot_from_msg,
    stamp_from_message_age,
    verdict_code,
)

# Freshness bound for the safety-domain heartbeat.
HEARTBEAT_TIMEOUT_S = 0.5


def message_age_seconds(stamp_sec: int, stamp_nanosec: int, clock_now_ns: int) -> float:
    """Age of a message from its own stamp; NaN when the stamp is unset.

    An unset stamp (0,0) cannot prove freshness, so it maps to NaN and the gate
    denies. ``clock_now_ns`` is ROS clock time in nanoseconds.
    """
    if stamp_sec == 0 and stamp_nanosec == 0:
        return float("nan")
    stamp_ns = stamp_sec * 1_000_000_000 + stamp_nanosec
    return (clock_now_ns - stamp_ns) * 1e-9


class SafetyMonitorCore:
    """Transport-free part of the safety monitor: status in, verdict out."""

    def __init__(self, heartbeat_timeout: float = HEARTBEAT_TIMEOUT_S) -> None:
        self.heartbeat_timeout = heartbeat_timeout
        self.snapshot: SafetySnapshot | None = None
        self.last_seen = 0.0

    def on_status(self, msg, receipt: float, message_age: float) -> SafetySnapshot:
        """Record a status message received at ``receipt`` (monotonic seconds).

        ``message_age`` is how old the message already was on arrival; a
        negative value means its stamp is in the future.
        """
        stamp = stamp_from_message_age(receipt, message_age)
        self.snapshot = snapshot_from_msg(msg, stamp=stamp)
        self.last_seen = receipt
        return self.snapshot

    def gate(self, now: float) -> GateResult:
        return evaluate(
            self.snapshot, now=now, heartbeat_timeout=self.heartbeat_timeout
        )

    def allows_motion(self, now: float) -> bool:
        return self.gate(now).verdict in (Verdict.ALLOW, Verdict.ALLOW_DEGRADED)


def main() -> int:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from std_msgs.msg import Bool

        from valtoryn_interfaces.msg import SafetyGateStatus, SafetyStatus
    except ImportError as exc:  # pragma: no cover - ROS not installed here
        raise SystemExit(
            "safety_monitor_node requires ROS 2 (rclpy, std_msgs, "
            "valtoryn_interfaces); run on a ROS 2 host"
        ) from exc

    class SafetyMonitorNode(Node):
        def __init__(self) -> None:
            super().__init__("safety_monitor")
            self._core = SafetyMonitorCore()
            self._timeout = self._core.heartbeat_timeout
            # Safety state is safety-relevant: RELIABLE, but VOLATILE on purpose.
            # TRANSIENT_LOCAL would hand a (re)started monitor the last
            # latched status of a possibly dead safety domain; liveness needs
            # a fresh publish, not a replay. (A TRANSIENT_LOCAL publisher is
            # still compatible with this VOLATILE subscriber.)
            qos = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                depth=1,
            )
            self.create_subscription(
                SafetyStatus, "/safety_status", self._on_status, qos
            )
            self._pub = self.create_publisher(Bool, "/safety_gate", 10)
            self._status_pub = self.create_publisher(
                SafetyGateStatus, "/safety_gate_status", 10
            )
            self.create_timer(0.05, self._tick)

        def _on_status(self, msg: SafetyStatus) -> None:
            # Freshness comes from when the status was produced, not received.
            age = message_age_seconds(
                msg.stamp.sec, msg.stamp.nanosec, self.get_clock().now().nanoseconds
            )
            self._core.on_status(msg, time.monotonic(), age)

        def _tick(self) -> None:
            # If no message has ever arrived, the snapshot stays None -> DENY.
            result = self._core.gate(time.monotonic())
            allowed = result.verdict in (Verdict.ALLOW, Verdict.ALLOW_DEGRADED)
            msg = Bool()
            msg.data = allowed
            self._pub.publish(msg)
            status = SafetyGateStatus()
            status.stamp = self.get_clock().now().to_msg()
            status.verdict = verdict_code(result.verdict)
            status.verdict_name = result.verdict.value
            status.reasons = list(result.reasons)
            status.motion_allowed = allowed
            self._status_pub.publish(status)
            if result.verdict == Verdict.DENY:
                self.get_logger().warn(
                    f"safety gate DENY: {','.join(result.reasons)}",
                    throttle_duration_sec=1.0,
                )

    rclpy.init()
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
