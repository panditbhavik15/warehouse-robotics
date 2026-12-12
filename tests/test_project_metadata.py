#!/usr/bin/env python3
"""Project metadata: Python floor, dependency declarations and pins (issue #96).

These checks keep `pyproject.toml`, the pinned requirements files, the ROS
package manifest and the package extras from drifting apart.
"""
from __future__ import annotations

import re
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    tomllib = None


def read(name: str) -> str:
    return (ROOT / name).read_text(encoding="utf-8")


def pinned(text: str) -> dict[str, str]:
    """Return ``{package: version}`` for exact ``==`` pins in a requirements file."""
    pins = {}
    for line in text.splitlines():
        line = line.split("#", 1)[0].strip()
        match = re.fullmatch(r"([A-Za-z0-9_.-]+)==([^\s;]+)", line)
        if match:
            pins[match.group(1).lower()] = match.group(2)
    return pins


@unittest.skipIf(tomllib is None, "tomllib needs Python 3.11+")
class PyprojectTests(unittest.TestCase):
    def setUp(self):
        self.data = tomllib.loads(read("pyproject.toml"))["project"]

    def test_declares_the_supported_python_floor(self):
        self.assertEqual(self.data["requires-python"], ">=3.10")
        ruff = read("ruff.toml")
        self.assertIn('target-version = "py310"', ruff)

    def test_declares_name_version_and_license(self):
        self.assertEqual(self.data["name"], "valtoryn-warehouse-robotics")
        self.assertTrue(self.data["version"])
        self.assertEqual(self.data["license"]["text"], "Apache-2.0")

    def test_runtime_dependencies_match_the_package_manifest(self):
        deps = " ".join(self.data["dependencies"]).lower()
        self.assertIn("pyyaml", deps)
        self.assertIn("jsonschema", deps)
        manifest = read("src/valtoryn_facility/package.xml")
        self.assertIn("<exec_depend>python3-yaml</exec_depend>", manifest)
        self.assertIn("<exec_depend>python3-jsonschema</exec_depend>", manifest)

    def test_mqtt_extra_matches_the_rosdep_declaration(self):
        extras = self.data["optional-dependencies"]
        self.assertIn("paho-mqtt", " ".join(extras["vda-mqtt"]).lower())
        setup_py = read("src/valtoryn_facility/setup.py")
        self.assertIn('"vda-mqtt": ["paho-mqtt>=2.0,<3.0"]', setup_py)
        manifest = read("src/valtoryn_facility/package.xml")
        self.assertIn("<exec_depend>python3-paho-mqtt</exec_depend>", manifest)


class RequirementsTests(unittest.TestCase):
    def test_runtime_pins_cover_the_declared_dependencies(self):
        pins = pinned(read("requirements.txt"))
        self.assertEqual(pins.get("pyyaml"), "6.0.3")
        self.assertEqual(pins.get("jsonschema"), "4.26.0")

    def test_ci_requirements_reuse_the_runtime_pins(self):
        ci = read("requirements-ci.txt")
        self.assertIn("-r requirements.txt", ci)
        self.assertEqual(pinned(ci).get("ruff"), "0.16.9")

    def test_ci_installs_the_pinned_file(self):
        workflow = read(".github/workflows/checks.yml")
        self.assertIn("pip install -r requirements-ci.txt", workflow)


if __name__ == "__main__":
    sys.exit(unittest.main())
