#!/usr/bin/env python3
"""Packaging: the workspace imports by package name, not ``sys.path`` edits (issue #96).

The tools are installed as ``valtoryn_tooling`` and the library packages as
themselves. These checks keep that true in the source, the metadata and CI.
"""
from __future__ import annotations

import importlib
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

try:
    import tomllib
except ModuleNotFoundError:  # Python 3.10
    tomllib = None


def installed(name: str) -> bool:
    try:
        importlib.import_module(name)
    except ImportError:
        return False
    return True


class NoPathHacksTests(unittest.TestCase):
    def test_tools_and_tests_do_not_edit_sys_path(self):
        offenders = []
        for folder in ("tools", "tests"):
            for path in sorted((ROOT / folder).glob("*.py")):
                if path.name == "test_packaging.py":
                    continue  # this file names the pattern it forbids
                if "sys.path.insert" in path.read_text(encoding="utf-8"):
                    offenders.append(path.relative_to(ROOT).as_posix())
        self.assertEqual(offenders, [])

    def test_both_directories_are_packages(self):
        self.assertTrue((ROOT / "tools" / "__init__.py").is_file())
        self.assertTrue((ROOT / "tests" / "__init__.py").is_file())

    def test_tests_import_shared_helpers_as_package_modules(self):
        text = (ROOT / "tests" / "test_state_io.py").read_text(encoding="utf-8")
        self.assertIn("from tests.test_facility import", text)
        self.assertNotIn("from test_facility import", text)

    def test_tools_are_imported_from_the_tooling_package(self):
        text = (ROOT / "tests" / "test_tools.py").read_text(encoding="utf-8")
        self.assertIn("from valtoryn_tooling import check_config", text)
        self.assertNotIn("\nimport check_config", text)


@unittest.skipIf(tomllib is None, "tomllib needs Python 3.11+")
class PackageMetadataTests(unittest.TestCase):
    def setUp(self):
        self.tool = tomllib.loads((ROOT / "pyproject.toml").read_text(encoding="utf-8"))

    def test_pyproject_declares_the_tooling_package(self):
        setuptools = self.tool["tool"]["setuptools"]
        self.assertEqual(setuptools["packages"], ["valtoryn_tooling"])
        self.assertEqual(setuptools["package-dir"], {"valtoryn_tooling": "tools"})

    def test_ci_installs_the_workspace_packages(self):
        workflow = (ROOT / ".github" / "workflows" / "checks.yml").read_text(
            encoding="utf-8"
        )
        self.assertIn("-e ./src/valtoryn_facility", workflow)
        self.assertIn("-e ./src/valtoryn_safety -e .", workflow)


class ImportTests(unittest.TestCase):
    @unittest.skipUnless(installed("valtoryn_tooling"), "valtoryn_tooling is not installed")
    def test_tooling_package_resolves_to_the_tools_directory(self):
        module = sys.modules["valtoryn_tooling"]
        self.assertEqual(Path(module.__file__).resolve().parent, (ROOT / "tools").resolve())

    @unittest.skipUnless(installed("valtoryn_tooling"), "valtoryn_tooling is not installed")
    def test_tool_modules_import_by_package_name(self):
        for name in ("check_docs", "check_config", "gen_urdf", "simulate_kinematics"):
            with self.subTest(module=name):
                self.assertIsNotNone(importlib.import_module(f"valtoryn_tooling.{name}"))


if __name__ == "__main__":
    sys.exit(unittest.main())
