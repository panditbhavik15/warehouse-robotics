#!/usr/bin/env python3
"""Daemon fail-closed behaviour (QA audit #62)."""
from __future__ import annotations

import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402


def make_daemon(name: str) -> DriveDaemon:
    return DriveDaemon(
        bus_spec=f"virtual:{name}",
        joints=[JointSpec(name="wheel_left", node_id=2, max_velocity=5.0)],
        control_period=0.005,
    )


class ControlLoopFaultTests(unittest.TestCase):
    """Issue #64: a control-loop exception must not silently end the loop."""

    def test_tick_exception_is_latched_and_fails_closed(self):
        daemon = make_daemon("hard-fault")
        try:
            daemon._handle(b'{"type": "enable"}')
            drive = daemon._joints["wheel_left"]
            calls = {"n": 0}
            original = drive.tick

            def failing_tick(dt):
                calls["n"] += 1
                if calls["n"] == 3:
                    raise RuntimeError("boom")
                return original(dt)

            drive.tick = failing_tick
            daemon.start_control_loop()
            deadline = time.monotonic() + 2.0
            while daemon._control_fault is None and time.monotonic() < deadline:
                time.sleep(0.01)
            snap = daemon.snapshot()
            self.assertIn("RuntimeError: boom", snap["control_fault"])
            self.assertFalse(snap["enabled"])
            # the loop thread is still alive so the fault stays observable
            self.assertTrue(daemon._control_thread.is_alive())
            # new motion and re-enable are refused while faulted
            reply = daemon._handle(
                b'{"type": "command", "commands": {"wheel_left": 1.0}}'
            )
            self.assertEqual(reply["type"], "error")
            self.assertIn("fault", reply["error"])
            self.assertEqual(daemon._handle(b'{"type": "enable"}')["type"], "error")
        finally:
            daemon.stop()

    def test_healthy_daemon_reports_no_fault(self):
        daemon = make_daemon("hard-ok")
        try:
            self.assertIsNone(daemon.snapshot()["control_fault"])
        finally:
            daemon.stop()


if __name__ == "__main__":
    unittest.main()
