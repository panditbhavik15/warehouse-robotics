#!/usr/bin/env python3
"""Hardware-in-the-loop (HIL) check for the Valtoryn drive layer.

Runs the *same* control path a physical robot uses — ros2_control-style
read/write contract over the drive daemon — against the virtual CiA 402
drives on an in-process CAN bus. This is the Phase 5 "HIL rig for control
loop" at software tier: it exercises enable sequencing, cyclic command/
state exchange, velocity tracking, and odometry integration end to end
without hardware.

What it verifies
----------------
1. Drive-daemon endpoint lifecycle: enable -> command -> state -> disable.
2. Velocity closed loop: measured wheel velocities track IK setpoints.
3. Odometry: pose integrated from *measured* wheel velocity (the same data
   path joint_states -> controller -> odom uses on hardware).
4. Interface parity: the joint names, command interface (velocity) and
   state interfaces (position, velocity) exposed by the daemon match the
   <ros2_control> declaration generated for the physical backend.

Evidence label: SOFTWARE HIL (E1-tier). Not physical validation.

Usage:
  python tools/run_hil_check.py config/robots/ref-amr-diff-v1.yaml
"""
from __future__ import annotations

import json
import math
import socket
import sys
import time
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_tooling.simulate_kinematics import DiffDriveParams, DiffDriveSimulator  # noqa: E402
from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402


def load_drive_params(config_path: Path) -> tuple[DiffDriveParams, dict]:
    """Extract wheel geometry + limits and module parameters from config."""
    cfg = yaml.safe_load(config_path.read_text())
    params = {}
    for mod in cfg.get("modules", []):
        if "locomotion" in mod.get("type", "") or "chassis" in mod.get("type", ""):
            params.update(mod.get("parameters", {}))
    dp = DiffDriveParams(
        wheel_radius=float(params["wheel_radius"]),
        wheel_separation=float(params["wheel_separation"]),
        max_linear_velocity=float(params.get("max_linear_velocity", 1.0)),
        max_angular_velocity=float(params.get("max_angular_velocity", 1.5)),
    )
    return dp, params


def joint_names_from_urdf(urdf_path: Path) -> dict[str, set[str]]:
    """Parse <ros2_control> joint declarations: name -> interface names."""
    import xml.etree.ElementTree as ET

    tree = ET.parse(urdf_path)
    out: dict[str, set[str]] = {}
    for rc in tree.iter("ros2_control"):
        for joint in rc.iter("joint"):
            name = joint.get("name")
            if not name:
                continue
            ifaces = {ci.get("name") for ci in joint.iter("command_interface")}
            ifaces |= {si.get("name") for si in joint.iter("state_interface")}
            out[name] = ifaces
    return out


class DaemonClient:
    """Minimal JSON-lines TCP client for the drive daemon."""

    def __init__(self, host: str, port: int, timeout: float = 3.0):
        self.addr = (host, port)
        self.timeout = timeout

    def rpc(self, msg: dict) -> dict:
        with socket.create_connection(self.addr, timeout=self.timeout) as s:
            s.sendall(json.dumps(msg).encode() + b"\n")
            buf = b""
            while b"\n" not in buf:
                chunk = s.recv(65536)
                if not chunk:
                    raise ConnectionError("daemon closed connection")
                buf += chunk
        return json.loads(buf.split(b"\n", 1)[0])


def run_hil_check(config_path: Path, verbose: bool = True) -> dict:
    dp, _ = load_drive_params(config_path)

    # --- start daemon on virtual bus (two wheel joints = two CAN nodes) ---
    # The URDF declares four wheel joints (fl/fr/rl/rr); each is its own
    # CAN node. Left pair (fl, rl) shares the left wheel command, right
    # pair (fr, rr) the right — matching a 4-wheel differential AMR.
    daemon = DriveDaemon(
        bus_spec="virtual:hil0",
        joints=[
            JointSpec(name="wheel_fl_joint", node_id=2,
                      max_velocity=dp.max_wheel_velocity),
            JointSpec(name="wheel_fr_joint", node_id=3,
                      max_velocity=dp.max_wheel_velocity),
            JointSpec(name="wheel_rl_joint", node_id=4,
                      max_velocity=dp.max_wheel_velocity),
            JointSpec(name="wheel_rr_joint", node_id=5,
                      max_velocity=dp.max_wheel_velocity),
        ],
        control_period=0.005,
    )
    daemon.start_control_loop()

    import threading

    server = threading.Thread(
        target=daemon.serve_forever, args=("127.0.0.1", 0), daemon=True
    )
    # serve_forever binds inside; discover the port via the listener.
    server.start()
    deadline = time.monotonic() + 3.0
    while daemon._listener is None and time.monotonic() < deadline:
        time.sleep(0.01)
    if daemon._listener is None:
        daemon.stop()
        raise RuntimeError("drive daemon TCP endpoint did not start within 3 s")
    port = daemon._listener.getsockname()[1]
    client = DaemonClient("127.0.0.1", port)

    results: dict = {"checks": [], "metrics": {}}

    def check(name: str, ok: bool, detail: str = "") -> None:
        results["checks"].append({"name": name, "ok": bool(ok), "detail": detail})
        if verbose:
            print(f"[{'PASS' if ok else 'FAIL'}] {name} {detail}")

    try:
        # --- 1. enable sequence ---
        reply = client.rpc({"type": "enable"})
        states = {k: v["state"] for k, v in reply["drives"].items()}
        check(
            "daemon enable -> operation_enabled",
            all(s == "operation_enabled" for s in states.values()),
            str(states),
        )

        # --- 2. closed-loop velocity profile ---
        sim = DiffDriveSimulator(dp)
        sim.pose.x = sim.pose.y = sim.pose.theta = 0.0
        dt = 0.05
        duration = 4.0
        steps = int(duration / dt)
        profile = []
        for i in range(steps):
            t = i * dt
            if t < 1.5:
                v_cmd, w_cmd = 0.4, 0.0       # straight
            elif t < 3.0:
                v_cmd, w_cmd = 0.3, 0.6       # arc
            else:
                v_cmd, w_cmd = 0.0, 0.0       # stop
            profile.append((v_cmd, w_cmd))

        max_vel_err = 0.0
        segment_start = 0.0
        last_cmd = profile[0]
        left_joints = ("wheel_fl_joint", "wheel_rl_joint")
        right_joints = ("wheel_fr_joint", "wheel_rr_joint")
        for idx, (v_cmd, w_cmd) in enumerate(profile):
            t = idx * dt
            if (v_cmd, w_cmd) != last_cmd:
                segment_start = t
                last_cmd = (v_cmd, w_cmd)
            # skip the first 0.4 s of each segment: the first-order drive
            # plant (tau=50 ms) plus the 50 ms command cadence makes the
            # step response a real transient, not a tracking error.
            settling = t - segment_start >= 0.4
            ul, ur = sim.inverse_kinematics(v_cmd, w_cmd)
            # Compare against the setpoint the wheels can actually achieve:
            # inverse kinematics clamps to the configured limits, so for a
            # config whose limits are below the profile the raw command is
            # not a reachable reference and would show a false failure.
            v_ref, w_ref = sim.forward_kinematics(ul, ur)
            client.rpc({
                "type": "command",
                "commands": {
                    left_joints[0]: ul, left_joints[1]: ul,
                    right_joints[0]: ur, right_joints[1]: ur,
                },
            })
            time.sleep(dt)
            snap = client.rpc({"type": "state"})
            drives = snap["drives"]
            # measured body velocities: mean of each side's pair
            ul_meas = sum(drives[j]["velocity"] for j in left_joints) / 2.0
            ur_meas = sum(drives[j]["velocity"] for j in right_joints) / 2.0
            v_meas, w_meas = sim.forward_kinematics(ul_meas, ur_meas)
            # integrate measured odometry (same math as step(), no slip)
            if abs(w_meas) < 1e-6:
                sim.pose.x += v_meas * math.cos(sim.pose.theta) * dt
                sim.pose.y += v_meas * math.sin(sim.pose.theta) * dt
            else:
                th_next = sim.pose.theta + w_meas * dt
                sim.pose.x += (v_meas / w_meas) * (
                    math.sin(th_next) - math.sin(sim.pose.theta)
                )
                sim.pose.y -= (v_meas / w_meas) * (
                    math.cos(th_next) - math.cos(sim.pose.theta)
                )
                sim.pose.theta = math.atan2(
                    math.sin(th_next), math.cos(th_next)
                )
            err = max(abs(v_meas - v_ref), abs(w_meas - w_ref))
            if settling and (v_cmd != 0.0 or w_cmd != 0.0):
                max_vel_err = max(max_vel_err, err)

        results["metrics"]["max_velocity_error"] = max_vel_err
        results["metrics"]["final_pose"] = {
            "x": sim.pose.x, "y": sim.pose.y, "theta": sim.pose.theta,
        }
        check(
            "velocity tracking error < 0.15",
            max_vel_err < 0.15,
            f"max_err={max_vel_err:.4f}",
        )
        check(
            "odometry integrated (moved > 0.5 m)",
            abs(sim.pose.x) + abs(sim.pose.y) > 0.5,
            f"pose=({sim.pose.x:.3f},{sim.pose.y:.3f},{sim.pose.theta:.3f})",
        )

        # --- 3. interface parity vs physical-backend URDF ---
        import subprocess
        import tempfile

        urdf_out = Path(tempfile.gettempdir()) / "hil_ref_amr.urdf"
        subprocess.run(
            [
                sys.executable, str(ROOT / "tools" / "gen_urdf.py"),
                str(config_path), "--backend", "physical",
                "--out", str(urdf_out),
            ],
            check=True,
            capture_output=True,
        )
        declared = joint_names_from_urdf(urdf_out)
        expected_joints = {
            "wheel_fl_joint", "wheel_fr_joint",
            "wheel_rl_joint", "wheel_rr_joint",
        }
        parity_ok = expected_joints.issubset(declared.keys())
        for j in expected_joints:
            ifaces = declared.get(j, set())
            parity_ok = parity_ok and {"velocity", "position"} <= ifaces
        daemon_joints = set(daemon._joints.keys())
        parity_ok = parity_ok and daemon_joints == expected_joints
        snap_fields = set(
            next(iter(daemon.snapshot()["drives"].values())).keys()
        )
        parity_ok = parity_ok and {"position", "velocity"} <= snap_fields
        check(
            "sim/real interface parity (URDF <-> daemon)",
            parity_ok,
            f"urdf={sorted(declared)} daemon={sorted(daemon_joints)}",
        )

        # --- 4. clean shutdown ---
        reply = client.rpc({"type": "disable"})
        states = {k: v["state"] for k, v in reply["drives"].items()}
        check(
            "disable -> not operation_enabled",
            all(s != "operation_enabled" for s in states.values()),
            str(states),
        )
    finally:
        daemon.stop()

    results["ok"] = all(c["ok"] for c in results["checks"])
    return results


def main(argv: list[str]) -> int:
    config = Path(argv[1]) if len(argv) > 1 else ROOT / "config/robots/ref-amr-diff-v1.yaml"
    results = run_hil_check(config)
    print(json.dumps(results["metrics"], indent=2))
    if results["ok"]:
        print("HIL check PASSED")
        return 0
    print("HIL check FAILED")
    return 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
