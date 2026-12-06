#!/usr/bin/env python3
"""The daemon refuses an unvalidated physical bus unless told otherwise (#67, #73)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_drive"))

from valtoryn_drive import daemon_cli  # noqa: E402
from valtoryn_drive.daemon import DriveDaemon, JointSpec  # noqa: E402
from valtoryn_drive.virtual_bus import VirtualCanBus  # noqa: E402


class NonVirtualBus:
    """Stands in for a real transport: delegates to a virtual bus but is not one."""

    def __init__(self):
        self._inner = VirtualCanBus(name="guard-test")
        self.closed_by_guard = False

    def close(self):
        self.closed_by_guard = True
        self._inner.close()

    def __getattr__(self, name):
        return getattr(self._inner, name)


JOINTS = [JointSpec(name="wheel_left", node_id=2)]


class PhysicalBusGuardTests(unittest.TestCase):
    def test_non_virtual_bus_is_refused_by_default_and_closed(self):
        bus = NonVirtualBus()
        with self.assertRaisesRegex(ValueError, "unvalidated"):
            DriveDaemon(bus=bus, joints=JOINTS)
        self.assertTrue(bus.closed_by_guard)

    def test_explicit_opt_in_is_accepted(self):
        bus = NonVirtualBus()
        daemon = DriveDaemon(bus=bus, joints=JOINTS, allow_physical_bus=True)
        try:
            self.assertTrue(daemon.snapshot()["master"])
        finally:
            daemon.stop()

    def test_virtual_bus_needs_no_opt_in(self):
        daemon = DriveDaemon(bus_spec="virtual:guard-virtual", joints=JOINTS)
        try:
            self.assertFalse(daemon.snapshot()["master"])
        finally:
            daemon.stop()

    def test_cli_exposes_the_opt_in_flag_and_describes_socketcan(self):
        import contextlib
        import io

        out = io.StringIO()
        with contextlib.redirect_stdout(out), self.assertRaises(SystemExit):
            daemon_cli.main(["--help"])
        text = out.getvalue()
        self.assertIn("--allow-unvalidated-physical-bus", text)
        self.assertNotIn("not implemented", text)


if __name__ == "__main__":
    unittest.main()
