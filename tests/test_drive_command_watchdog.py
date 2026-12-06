#!/usr/bin/env python3
"""Daemon command watchdog: no stale velocity targets (issue #63)."""
from __future__ import annotations

import json
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402


def make(name, timeout):
    return DriveDaemon(
        bus_spec=f"virtual:{name}",
        joints=[
            JointSpec(name="wheel_left", node_id=2, max_velocity=5.0),
            JointSpec(name="wheel_right", node_id=3, max_velocity=5.0),
        ],
        control_period=0.005,
        command_timeout=timeout,
    )


def rpc(daemon, message):
    return daemon._handle(json.dumps(message).encode())


def targets(daemon):
    return {
        n: d["target_velocity"] for n, d in daemon.snapshot()["drives"].items()
    }


def wait_until(predicate, timeout=2.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.01)
    return False


class WatchdogTests(unittest.TestCase):
    def test_stale_command_is_zeroed_after_timeout(self):
        daemon = make("wd-stale", 0.15)
        daemon.start_control_loop()
        try:
            rpc(daemon, {"type": "enable"})
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 2.0, "wheel_right": 2.0}})
            self.assertEqual(targets(daemon), {"wheel_left": 2.0, "wheel_right": 2.0})
            # the controller goes silent: targets must fall to zero
            self.assertTrue(
                wait_until(lambda: all(v == 0.0 for v in targets(daemon).values())),
                targets(daemon),
            )
            self.assertGreaterEqual(daemon.snapshot()["watchdog_trips"], 1)
        finally:
            daemon.stop()

    def test_regular_commands_keep_the_targets(self):
        daemon = make("wd-alive", 0.2)
        daemon.start_control_loop()
        try:
            rpc(daemon, {"type": "enable"})
            end = time.monotonic() + 0.6
            while time.monotonic() < end:
                rpc(daemon, {"type": "command", "commands": {"wheel_left": 1.5, "wheel_right": 1.5}})
                time.sleep(0.05)
            self.assertEqual(targets(daemon), {"wheel_left": 1.5, "wheel_right": 1.5})
            self.assertEqual(daemon.snapshot()["watchdog_trips"], 0)
        finally:
            daemon.stop()

    def test_zero_commands_do_not_arm_the_watchdog(self):
        daemon = make("wd-zero", 0.1)
        daemon.start_control_loop()
        try:
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 0.0}})
            time.sleep(0.3)
            self.assertEqual(daemon.snapshot()["watchdog_trips"], 0)
        finally:
            daemon.stop()

    def test_timeout_none_disables_the_watchdog(self):
        daemon = make("wd-off", None)
        daemon.start_control_loop()
        try:
            rpc(daemon, {"type": "enable"})
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 1.0}})
            time.sleep(0.3)
            self.assertEqual(targets(daemon)["wheel_left"], 1.0)
        finally:
            daemon.stop()

    def test_commands_after_a_trip_work_again(self):
        daemon = make("wd-rearm", 0.1)
        daemon.start_control_loop()
        try:
            rpc(daemon, {"type": "enable"})
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 1.0}})
            self.assertTrue(wait_until(lambda: targets(daemon)["wheel_left"] == 0.0))
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 1.0}})
            self.assertEqual(targets(daemon)["wheel_left"], 1.0)
        finally:
            daemon.stop()


if __name__ == "__main__":
    unittest.main()
