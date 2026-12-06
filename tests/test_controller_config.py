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


CONFIG = ROOT / "config" / "robots" / "ref-amr-diff-v1.yaml"


def _chassis_parameters():
    document = yaml.safe_load(CONFIG.read_text(encoding="utf-8"))
    module = next(
        m for m in document["modules"] if m["type"].endswith("chassis.differential")
    )
    return module["parameters"]


def _controller_blocks(node):
    """Every mapping that configures a diff_drive_controller (has wheel_separation)."""
    if isinstance(node, dict):
        if "wheel_separation" in node:
            yield node
        for value in node.values():
            yield from _controller_blocks(value)


class GeometryConsistencyTests(unittest.TestCase):
    """The checked-in controller files duplicate robot geometry (issue #82):
    they must not drift from the robot configuration they were derived from."""

    def test_wheel_geometry_matches_the_robot_config(self):
        params = _chassis_parameters()
        seen = 0
        for path in sorted(CONFIG_DIR.glob("controllers*.yaml")):
            document = yaml.safe_load(path.read_text(encoding="utf-8"))
            for block in _controller_blocks(document):
                seen += 1
                with self.subTest(file=path.name):
                    self.assertAlmostEqual(
                        block["wheel_separation"], params["wheel_separation"], places=6
                    )
                    self.assertAlmostEqual(
                        block["wheel_radius"], params["wheel_radius"], places=6
                    )
        self.assertGreater(seen, 0, "no controller block found; test is stale")

    def test_separation_multiplier_is_documented_as_a_simulation_calibration(self):
        for path in sorted(CONFIG_DIR.glob("controllers*.yaml")):
            text = path.read_text(encoding="utf-8")
            if "wheel_separation_multiplier: 1.20" in text:
                with self.subTest(file=path.name):
                    self.assertIn("skid-steer", text)
                    self.assertIn("simulation calibration", text)


if __name__ == "__main__":
    unittest.main()
