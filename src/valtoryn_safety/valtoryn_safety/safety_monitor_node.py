#!/usr/bin/env python3
"""ROS 2 adapter for the safety-domain read-only interface.

Subscribes to ``SafetyStatus`` messages (published by the safety-domain
interface, HA-6) and republishes the motion verdict as ``std_msgs/Bool``
on ``/safety_gate`` plus a ``diagnostic_updater``-style log line. This
node is deliberately dumb: all policy lives in ``safety_gate.evaluate``.

It never publishes into the safety domain and never commands motion —
consumers (e.g. the fleet bridge) read the verdict and choose to stop
requesting motion when it is DENY.

Requires ROS 2 (rclpy + valtoryn_interfaces). Not unit-tested on this
host; logic coverage is in tests/test_safety_gate.py.
"""
from __future__ import annotations

import time


def main() -> int:
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rclpy.time import Time
        from std_msgs.msg import Bool

        from valtoryn_interfaces.msg import SafetyStatus
        from valtoryn_safety.safety_gate import (
            SafetySnapshot,
            Verdict,
            evaluate,
            stamp_from_message_age,
        )
    except ImportError as exc:  # pragma: no cover - ROS not installed here
        raise SystemExit(
            "safety_monitor_node requires ROS 2 (rclpy, std_msgs, "
            "valtoryn_interfaces); run on a ROS 2 host"
        ) from exc

    class SafetyMonitorNode(Node):
        def __init__(self) -> None:
            super().__init__("safety_monitor")
            self._snap: SafetySnapshot | None = None
            self._last_seen = 0.0
            self._timeout = 0.5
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
            self.create_timer(0.05, self._tick)

        def _on_status(self, msg: SafetyStatus) -> None:
            receipt = time.monotonic()
            if msg.stamp.sec == 0 and msg.stamp.nanosec == 0:
                age = float("nan")  # unset stamp: cannot prove freshness
            else:
                age = (self.get_clock().now() - Time.from_msg(msg.stamp)).nanoseconds * 1e-9
            # Freshness comes from when the status was produced, not received.
            stamp = stamp_from_message_age(receipt, age)
            self._snap = SafetySnapshot(
                stamp=stamp,
                safety_domain_alive=msg.safety_domain_alive,
                emergency_stop_active=msg.emergency_stop_active,
                protective_field_clear=msg.protective_field_clear,
                degraded_mode=msg.degraded_mode,
                safety_state_id=msg.safety_state_id,
                battery_soc=msg.battery_soc,
            )
            self._last_seen = receipt

        def _tick(self) -> None:
            # If no message has ever arrived, _snap stays None -> DENY.
            result = evaluate(self._snap, now=time.monotonic(),
                              heartbeat_timeout=self._timeout)
            msg = Bool()
            msg.data = result.verdict in (Verdict.ALLOW, Verdict.ALLOW_DEGRADED)
            self._pub.publish(msg)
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
