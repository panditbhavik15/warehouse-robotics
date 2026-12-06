#!/usr/bin/env python3
"""URDF inertial parameters derive from geometry (issue #83)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import gen_urdf  # noqa: E402

CONFIG = ROOT / "config" / "robots" / "ref-amr-diff-v1.yaml"


def load():
    return yaml.safe_load(CONFIG.read_text(encoding="utf-8"))


def inertial(urdf, link_name):
    link = next(l for l in urdf.findall("link") if l.get("name") == link_name)
    node = link.find("inertial")
    origin = [float(v) for v in node.find("origin").get("xyz").split()]
    mass = float(node.find("mass").get("value"))
    i = node.find("inertia")
    return origin, mass, tuple(float(i.get(k)) for k in ("ixx", "iyy", "izz"))


class FormulaTests(unittest.TestCase):
    def test_box_inertia_matches_the_closed_form(self):
        ix, iy, iz = gen_urdf.box_inertia(12.0, 1.0, 2.0, 3.0)
        self.assertAlmostEqual(ix, 13.0)   # 12/12 * (4 + 9)
        self.assertAlmostEqual(iy, 10.0)   # 12/12 * (1 + 9)
        self.assertAlmostEqual(iz, 5.0)    # 12/12 * (1 + 4)

    def test_wheel_spin_axis_inertia_is_half_m_r_squared(self):
        ix, iy, iz = gen_urdf.wheel_inertia(2.0, 0.1, 0.05)
        self.assertAlmostEqual(iy, 0.5 * 2.0 * 0.1 ** 2)
        self.assertAlmostEqual(ix, iz)


class GeneratedUrdfTests(unittest.TestCase):
    def test_base_inertia_follows_the_chassis_box_and_com_is_at_its_centre(self):
        config = load()
        params = next(
            m for m in config["modules"] if m["type"].endswith("chassis.differential")
        )["parameters"]
        urdf = gen_urdf.generate(config)
        origin, mass, (ixx, iyy, izz) = inertial(urdf, "base_link")
        sep = params["wheel_separation"]
        lx, ly, lz = 0.8, sep + 0.2, 0.25  # chassis box used by the generator
        ex, ey, ez = gen_urdf.box_inertia(mass, lx, ly, lz)
        self.assertAlmostEqual(ixx, ex, places=4)
        self.assertAlmostEqual(iyy, ey, places=4)
        self.assertAlmostEqual(izz, ez, places=4)
        self.assertAlmostEqual(origin[2], params["wheel_radius"] + lz / 2.0, places=5)
        # regression: izz used to be hard-coded 4.5 (box value is 5.33)
        self.assertGreater(izz, 5.0)

    def test_wheel_inertia_derives_from_radius_and_width(self):
        config = load()
        urdf = gen_urdf.generate(config)
        origin, mass, (ixx, iyy, izz) = inertial(urdf, "wheel_fl_link")
        params = next(
            m for m in config["modules"] if m["type"].endswith("chassis.differential")
        )["parameters"]
        ex, ey, ez = gen_urdf.wheel_inertia(mass, params["wheel_radius"], params["wheel_width"])
        self.assertAlmostEqual(iyy, ey, places=5)
        self.assertAlmostEqual(ixx, ex, places=5)

    def test_mass_is_configurable_and_scales_inertia(self):
        config = load()
        base = inertial(gen_urdf.generate(config), "base_link")
        for module in config["modules"]:
            if module["type"].endswith("chassis.differential"):
                module["parameters"]["chassis_mass"] = 100.0
        heavy = inertial(gen_urdf.generate(config), "base_link")
        self.assertAlmostEqual(heavy[1], 100.0)
        self.assertAlmostEqual(heavy[2][2] / base[2][2], 2.0, places=4)

    def test_inertia_satisfies_the_triangle_inequality(self):
        urdf = gen_urdf.generate(load())
        for name in ("base_link", "wheel_fl_link"):
            _o, _m, (a, b, c) = inertial(urdf, name)
            self.assertLessEqual(a, b + c + 1e-9)
            self.assertLessEqual(b, a + c + 1e-9)
            self.assertLessEqual(c, a + b + 1e-9)


if __name__ == "__main__":
    unittest.main()
