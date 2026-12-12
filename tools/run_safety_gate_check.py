#!/usr/bin/env python3
"""ROS-level check of the safety monitor and the fail-closed velocity gate.

Starts the two console scripts, feeds them a synthetic ``SafetyStatus`` series
and a velocity request, and checks the velocity the gate publishes:

1. healthy status        -> ALLOW, the request passes through;
2. emergency stop        -> DENY, zero velocity;
3. degraded mode         -> ALLOW_DEGRADED, scaled velocity;
4. no status             -> verdict goes stale, zero velocity.

The status source is synthetic: this checks the wiring and the fail-closed
policy, not a safety domain and not physical behaviour.

Run on a ROS 2 host with the workspace sourced:
  python tools/run_safety_gate_check.py
Exit codes: 0 passed, 1 failed, 2 ROS not available (skipped).
"""
from __future__ import annotations

import shutil
import subprocess
import sys
import time
from pathlib import Path

MONITOR_EXE = "valtoryn-safety-monitor"
GATE_EXE = "valtoryn-safety-gate"

REQUEST_LINEAR = 0.4
DEGRADED_SCALE = 0.5
TOLERANCE = 0.02


def main() -> int:
    try:
        import rclpy
        from geometry_msgs.msg import TwistStamped
        from rclpy.node import Node

        from valtoryn_interfaces.msg import SafetyGateStatus, SafetyStatus
    except ImportError as exc:
        print(f"SKIP: ROS 2 not available ({exc})")
        return 2

    def find_executable(executable: str) -> str | None:
        """Locate the installed script, by PATH and then in the package prefix."""
        found = shutil.which(executable)
        if found:
            return found
        try:
            from ament_index_python.packages import get_package_prefix

            prefix = Path(get_package_prefix("valtoryn_safety"))
        except Exception as exc:  # noqa: BLE001 - report any lookup failure
            print(f"NOTE: package prefix lookup failed ({exc})")
            return None
        for sub in ("lib/valtoryn_safety", "bin", "lib"):
            candidate = prefix / sub / executable
            if candidate.is_file():
                return str(candidate)
        print(f"NOTE: {executable} not in {prefix}/lib/valtoryn_safety")
        return None

    def node_command(executable: str) -> list[str] | None:
        """Run the installed script, or fall back to the ros2 launcher."""
        script = find_executable(executable)
        if script:
            return [script]
        if shutil.which("ros2"):
            return ["ros2", "run", "valtoryn_safety", executable]
        return None

    monitor_cmd = node_command(MONITOR_EXE)
    gate_cmd = node_command(GATE_EXE)
    if monitor_cmd is None or gate_cmd is None:
        print(f"FAIL: cannot run {MONITOR_EXE} and {GATE_EXE}; build and source the workspace")
        return 1

    processes = [
        subprocess.Popen(monitor_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True),
        subprocess.Popen(gate_cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True),
    ]

    rclpy.init()
    node = Node("safety_gate_check")
    status_pub = node.create_publisher(SafetyStatus, "/safety_status", 10)
    cmd_pub = node.create_publisher(TwistStamped, "/cmd_vel_in", 10)
    seen = {"linear": None, "at": 0.0, "verdict": None, "allowed": None}

    def on_cmd(msg: TwistStamped) -> None:
        seen["linear"] = msg.twist.linear.x
        seen["at"] = time.monotonic()

    def on_gate(msg: SafetyGateStatus) -> None:
        seen["verdict"] = msg.verdict_name
        seen["allowed"] = msg.motion_allowed

    node.create_subscription(TwistStamped, "/cmd_vel_out", on_cmd, 10)
    node.create_subscription(SafetyGateStatus, "/safety_gate_status", on_gate, 10)

    def status_message(**overrides) -> SafetyStatus:
        msg = SafetyStatus()
        msg.stamp = node.get_clock().now().to_msg()
        msg.safety_domain_alive = True
        msg.emergency_stop_active = False
        msg.protective_field_clear = True
        msg.degraded_mode = False
        msg.safety_state_id = "RUN"
        msg.battery_soc = 80.0
        for key, value in overrides.items():
            setattr(msg, key, value)
        return msg

    def drive(seconds: float, status: SafetyStatus | None) -> None:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if status is not None:
                status.stamp = node.get_clock().now().to_msg()
                status_pub.publish(status)
            twist = TwistStamped()
            twist.header.stamp = node.get_clock().now().to_msg()
            twist.twist.linear.x = REQUEST_LINEAR
            cmd_pub.publish(twist)
            rclpy.spin_once(node, timeout_sec=0.02)
            time.sleep(0.03)

    def settle(seconds: float = 0.6, status: SafetyStatus | None = None) -> None:
        """Keep reading the output after a phase so late samples arrive.

        ``status`` must be published again here, or the verdict goes stale
        during the wait and the gate correctly stops.
        """
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            if status is not None:
                status.stamp = node.get_clock().now().to_msg()
                status_pub.publish(status)
            rclpy.spin_once(node, timeout_sec=0.02)

    failures: list[str] = []

    def expect_linear(phase: str, expected: float, since: float) -> None:
        actual = seen["linear"]
        if actual is None or seen["at"] < since:
            failures.append(f"{phase}: no fresh velocity on /cmd_vel_out")
        elif abs(actual - expected) > TOLERANCE:
            failures.append(f"{phase}: expected {expected:.2f} m/s, got {actual:.2f} m/s")
        else:
            print(f"PASS {phase}: /cmd_vel_out linear.x = {actual:.2f} m/s")

    def expect_verdict(phase: str, name: str, allowed: bool) -> None:
        if seen["verdict"] != name or seen["allowed"] is not allowed:
            failures.append(
                f"{phase}: expected verdict {name!r} (allowed={allowed}), "
                f"got {seen['verdict']!r} (allowed={seen['allowed']})"
            )
        else:
            print(f"PASS {phase}: verdict {name!r}, allowed={allowed}")

    try:
        time.sleep(2.0)  # let both nodes finish discovery and start publishing
        if any(p.poll() is not None for p in processes):
            failures.append("a safety node exited during start-up")
        else:
            healthy = status_message()
            since = time.monotonic()
            drive(1.5, healthy)
            settle(status=healthy)
            expect_verdict("healthy", "allow", True)
            expect_linear("healthy", REQUEST_LINEAR, since)

            stopped = status_message(emergency_stop_active=True)
            since = time.monotonic()
            drive(1.0, stopped)
            settle(status=stopped)
            expect_verdict("emergency stop", "deny", False)
            expect_linear("emergency stop", 0.0, since)

            degraded = status_message(degraded_mode=True)
            since = time.monotonic()
            drive(1.0, degraded)
            settle(status=degraded)
            expect_verdict("degraded", "allow_degraded", True)
            expect_linear("degraded", REQUEST_LINEAR * DEGRADED_SCALE, since)

            # No status at all: the verdict must go stale and the gate must stop.
            since = time.monotonic()
            drive(1.0, None)
            settle(1.0)
            expect_linear("stale verdict", 0.0, since)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        for proc in processes:
            proc.terminate()
        for proc in processes:
            try:
                output = proc.communicate(timeout=5)[0]
            except subprocess.TimeoutExpired:
                proc.kill()
                output = proc.communicate()[0]
            if output:
                print(f"--- node log ({' '.join(proc.args)}) ---")
                print(output.rstrip())

    for failure in failures:
        print(f"FAIL {failure}")
    if failures:
        return 1
    print("safety gate check PASSED (synthetic safety status, ROS level)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
