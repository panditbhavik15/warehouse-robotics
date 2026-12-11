#!/usr/bin/env python3
"""Enable/disable sequencing is serialised and starts from zero (issue #66)."""
from __future__ import annotations

import json
import sys
import threading
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402


def make(name):
    return DriveDaemon(
        bus_spec=f"virtual:{name}",
        joints=[JointSpec(name="wheel_left", node_id=2, max_velocity=5.0)],
        control_period=0.005,
        command_timeout=None,
    )


def rpc(daemon, message):
    return daemon._handle(json.dumps(message).encode())


class SequencingTests(unittest.TestCase):
    def test_target_set_before_enable_does_not_move_the_drive_on_enable(self):
        daemon = make("seq-stale")
        daemon.start_control_loop()
        try:
            # a command arrives while disabled and is held as a target ...
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 3.0}})
            self.assertEqual(
                daemon.snapshot()["drives"]["wheel_left"]["target_velocity"], 3.0
            )
            # ... enabling must start from zero, not jump to 3 rad/s
            rpc(daemon, {"type": "enable"})
            time.sleep(0.2)
            drive = daemon.snapshot()["drives"]["wheel_left"]
            self.assertEqual(drive["target_velocity"], 0.0)
            self.assertAlmostEqual(drive["velocity"], 0.0, places=3)
            self.assertEqual(drive["state"], "operation_enabled")
        finally:
            daemon.stop()

    def test_disable_zeroes_targets(self):
        daemon = make("seq-disable")
        daemon.start_control_loop()
        try:
            rpc(daemon, {"type": "enable"})
            rpc(daemon, {"type": "command", "commands": {"wheel_left": 2.0}})
            rpc(daemon, {"type": "disable"})
            self.assertEqual(
                daemon.snapshot()["drives"]["wheel_left"]["target_velocity"], 0.0
            )
        finally:
            daemon.stop()

    def test_command_during_a_sequence_is_refused(self):
        daemon = make("seq-busy")
        try:
            daemon._sequencing = True
            reply = rpc(daemon, {"type": "command", "commands": {"wheel_left": 1.0}})
            self.assertEqual(reply["type"], "error")
            self.assertIn("in progress", reply["error"])
        finally:
            daemon._sequencing = False
            daemon.stop()

    def test_concurrent_enable_disable_and_commands_leave_a_consistent_state(self):
        daemon = make("seq-race")
        daemon.start_control_loop()
        stop = threading.Event()
        errors = []

        def hammer(message):
            while not stop.is_set():
                try:
                    reply = rpc(daemon, message)
                    if reply["type"] == "error" and "in progress" not in reply["error"]:
                        errors.append(reply)
                except Exception as exc:  # noqa: BLE001
                    errors.append(exc)

        threads = [
            threading.Thread(target=hammer, args=(m,), daemon=True)
            for m in (
                {"type": "enable"},
                {"type": "disable"},
                {"type": "command", "commands": {"wheel_left": 1.0}},
            )
        ]
        try:
            for t in threads:
                t.start()
            time.sleep(0.6)
            stop.set()
            for t in threads:
                t.join(timeout=2)
            self.assertEqual(errors, [])
            rpc(daemon, {"type": "disable"})
            snap = daemon.snapshot()
            self.assertFalse(snap["enabled"])
            self.assertEqual(snap["drives"]["wheel_left"]["target_velocity"], 0.0)
        finally:
            stop.set()
            daemon.stop()


if __name__ == "__main__":
    unittest.main()
