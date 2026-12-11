#!/usr/bin/env python3
"""Clearly labelled simulated ``SafetyStatus`` source for simulation runs.

This node is **not** a safety domain. It publishes a healthy (or explicitly
degraded) ``SafetyStatus`` sample so that the safety gate has something to
consume in Gazebo/Nav2 runs. The node name, the log line at start-up and the
``safety_state_id`` all say that the data is simulated.

Use it only in simulation. On hardware the status must come from the
independent safety domain (HA-6); this node says nothing about real safety.
"""
from __future__ import annotations

import math

DEFAULT_PUBLISH_RATE_HZ = 20.0
SIMULATED_STATE_ID = "SIMULATED_HEALTHY"


def status_values(degraded_mode: bool = False) -> dict[str, object]:
    """Field values for one simulated healthy sample."""
    return {
        "safety_domain_alive": True,
        "emergency_stop_active": False,
        "protective_field_clear": True,
        "degraded_mode": degraded_mode,
        "safety_state_id": SIMULATED_STATE_ID,
        "battery_soc": 100.0,
    }


def main() -> int:
    try:
        import rclpy
        from rclpy.node import Node

        from valtoryn_interfaces.msg import SafetyStatus
    except ImportError as exc:  # pragma: no cover - ROS not installed here
        raise SystemExit(
            "sim_safety_status_node requires ROS 2 (rclpy, valtoryn_interfaces); "
            "run on a ROS 2 host"
        ) from exc

    class SimulatedSafetyStatusNode(Node):
        def __init__(self) -> None:
            super().__init__("simulated_safety_status")
            self.declare_parameter("publish_rate", DEFAULT_PUBLISH_RATE_HZ)
            self.declare_parameter("degraded_mode", False)
            rate = float(self.get_parameter("publish_rate").value)
            if not math.isfinite(rate) or rate <= 0.0:
                raise ValueError("publish_rate must be a positive finite number")
            self._degraded = bool(self.get_parameter("degraded_mode").value)
            self._pub = self.create_publisher(SafetyStatus, "/safety_status", 10)
            self.create_timer(1.0 / rate, self._tick)
            self.get_logger().warn(
                "SIMULATED SafetyStatus source: these samples are not from a "
                "safety domain and say nothing about real safety. "
                "Use only in simulation."
            )

        def _tick(self) -> None:
            msg = SafetyStatus()
            msg.stamp = self.get_clock().now().to_msg()
            for name, value in status_values(self._degraded).items():
                setattr(msg, name, value)
            self._pub.publish(msg)

    rclpy.init()
    node = SimulatedSafetyStatusNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        # A signal can shut the context down before this block runs.
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
