#!/usr/bin/env python3
"""Guards against duplicated source-of-truth files drifting apart (QA audit #90).

``worlds/`` and ``maps/`` at the repository root are the authoring copies used by
the generators and documentation; ``src/valtoryn_bringup/{worlds,maps}`` are the
copies installed with the ROS package. They must stay byte-identical. When one
changes, copy it to the other (``tools/gen_map.py`` writes the root copy).
"""
from __future__ import annotations

import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PAIRS = (
    ("worlds/warehouse.sdf", "src/valtoryn_bringup/worlds/warehouse.sdf"),
    ("maps/warehouse_map.yaml", "src/valtoryn_bringup/maps/warehouse_map.yaml"),
    ("maps/warehouse_map.pgm", "src/valtoryn_bringup/maps/warehouse_map.pgm"),
)


class DuplicatedAssetsTests(unittest.TestCase):
    def test_world_and_map_copies_are_identical(self):
        for authoring, installed in PAIRS:
            with self.subTest(file=authoring):
                a, b = ROOT / authoring, ROOT / installed
                self.assertTrue(a.is_file(), f"missing {authoring}")
                self.assertTrue(b.is_file(), f"missing {installed}")
                self.assertEqual(
                    a.read_bytes(),
                    b.read_bytes(),
                    f"{authoring} and {installed} have drifted apart; "
                    f"copy the intended version over the other",
                )


if __name__ == "__main__":
    unittest.main()
