#!/usr/bin/env python3
"""Static checks on checked-in ros2_control controller parameters (QA audit #81)."""
from __future__ import annotations

import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
CONFIG_DIR = ROOT / "src" / "valtoryn_bringup" / "config"
MAX_CMD_VEL_TIMEOUT_S = 0.5


def _timeouts(node, path=""):
    if isinstance(node, dict):
        for key, value in node.items():
            if key == "cmd_vel_timeout":
                yield f"{path}/{key}", value
            else:
                yield from _timeouts(value, f"{path}/{key}")


class CommandTimeoutTests(unittest.TestCase):
    def test_cmd_vel_timeout_is_bounded(self):
        """At 1.2 m/s max, 0.5 s bounds uncommanded travel to 0.6 m."""
        found = 0
        for path in sorted(CONFIG_DIR.glob("controllers*.yaml")):
            document = yaml.safe_load(path.read_text(encoding="utf-8"))
            for where, value in _timeouts(document):
                found += 1
                with self.subTest(file=path.name, key=where):
                    self.assertIsInstance(value, (int, float))
                    self.assertGreater(value, 0.0)
                    self.assertLessEqual(value, MAX_CMD_VEL_TIMEOUT_S)
        self.assertGreater(found, 0, "no cmd_vel_timeout found; test is stale")


if __name__ == "__main__":
    unittest.main()
