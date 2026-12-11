#!/usr/bin/env python3
"""Zone tests along whole lanes, not one midpoint sample (QA audit #77)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

from valtoryn_facility.facility_model import (  # noqa: E402
    FacilityMap,
    segment_enters_polygon,
)

SQUARE = [(0.0, 0.0), (2.0, 0.0), (2.0, 2.0), (0.0, 2.0)]


def facility(zones):
    """Straight 10 m lane a--b plus a 10 m detour a--c--b."""
    return FacilityMap.from_dict(
        {
            "schema_version": "1.0.0",
            "name": "zones",
            "facility_map_version": 1,
            "frame": "map",
            "default_speed": 1.0,
            "nodes": [
                {"id": "a", "node_type": "junction", "pose": {"x": 0, "y": 0}},
                {"id": "b", "node_type": "junction", "pose": {"x": 10, "y": 0}},
                {"id": "c", "node_type": "junction", "pose": {"x": 5, "y": 6}},
            ],
            "edges": [
                {"id": "ab", "start_node": "a", "end_node": "b", "bidirectional": True},
                {"id": "ac", "start_node": "a", "end_node": "c", "bidirectional": True},
                {"id": "cb", "start_node": "c", "end_node": "b", "bidirectional": True},
            ],
            "zones": zones,
        }
    )


class SegmentGeometryTests(unittest.TestCase):
    def test_segment_clipping_a_corner_enters(self):
        self.assertTrue(segment_enters_polygon((-1, 1), (1, 1), SQUARE))

    def test_segment_crossing_through_enters(self):
        self.assertTrue(segment_enters_polygon((-1, 1), (3, 1), SQUARE))

    def test_segment_fully_outside_does_not_enter(self):
        self.assertFalse(segment_enters_polygon((-1, 3), (3, 3), SQUARE))

    def test_segment_touching_only_the_boundary_does_not_enter(self):
        self.assertFalse(segment_enters_polygon((-2, 0.0), (0.0, 0.0), SQUARE))
        self.assertFalse(segment_enters_polygon((2.0, -1.0), (2.0, 3.0), SQUARE))

    def test_degenerate_polygon_never_enters(self):
        self.assertFalse(segment_enters_polygon((0, 0), (1, 1), [(0, 0), (1, 1)]))


class LaneZoneTests(unittest.TestCase):
    # Zone clips the first 2 m of lane a-b: neither the midpoint (x=5) nor
    # node b is inside it, and node a only sits on its boundary.
    CLIP = [(1.0, -1.0), (3.0, -1.0), (3.0, 1.0), (1.0, 1.0)]

    def test_keep_out_clipping_a_lane_off_midpoint_blocks_the_lane(self):
        f = facility(
            [{"id": "ko", "zone_type": "keep_out", "polygon": [list(p) for p in self.CLIP]}]
        )
        self.assertFalse(f.is_traversable(f.edges["ab"]))
        self.assertTrue(f.is_traversable(f.edges["ac"]))
        route = f.shortest_path("a", "b")
        self.assertIsNotNone(route)
        self.assertNotIn("ab", route.edge_ids)  # detours around the keep-out

    def test_blocked_zone_clipping_a_lane_blocks_the_lane(self):
        f = facility(
            [{"id": "bz", "zone_type": "blocked", "polygon": [list(p) for p in self.CLIP]}]
        )
        self.assertFalse(f.is_traversable(f.edges["ab"]))

    def test_inactive_zone_does_not_block(self):
        f = facility(
            [
                {
                    "id": "ko",
                    "zone_type": "keep_out",
                    "polygon": [list(p) for p in self.CLIP],
                    "active": False,
                }
            ]
        )
        self.assertTrue(f.is_traversable(f.edges["ab"]))

    def test_speed_limit_zone_clipping_a_lane_caps_its_speed(self):
        f = facility(
            [
                {
                    "id": "slow",
                    "zone_type": "speed_limit",
                    "speed_limit": 0.4,
                    "polygon": [list(p) for p in self.CLIP],
                }
            ]
        )
        self.assertAlmostEqual(f.effective_speed(f.edges["ab"]), 0.4)
        self.assertAlmostEqual(f.effective_speed(f.edges["ac"]), 1.0)


if __name__ == "__main__":
    unittest.main()
