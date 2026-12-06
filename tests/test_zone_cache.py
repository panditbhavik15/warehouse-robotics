#!/usr/bin/env python3
"""Zone-derived routing data is cached but never stale (issue #80)."""
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

from valtoryn_facility import facility_model  # noqa: E402
from valtoryn_facility.facility_model import FacilityZone, load_facility  # noqa: E402


class ZoneCacheTests(unittest.TestCase):
    def setUp(self):
        self.f = load_facility(ROOT / "facilities" / "warehouse_ref.yaml")

    def test_repeated_routing_does_not_rescan_zones(self):
        self.f.shortest_path("pick_1", "drop_1")  # warm the cache
        with mock.patch.object(
            facility_model.FacilityMap, "zones_on_edge", side_effect=AssertionError("rescanned")
        ), mock.patch.object(
            facility_model, "segment_enters_polygon", side_effect=AssertionError("rescanned")
        ):
            for _ in range(20):
                self.assertIsNotNone(self.f.shortest_path("pick_1", "drop_1"))
                self.f.routing_blocked_nodes()
                for edge in self.f.edges.values():
                    self.f.is_traversable(edge)
                    self.f.effective_speed(edge)

    def test_replacing_a_zone_invalidates_the_cache(self):
        before = self.f.shortest_path("west_n", "east_n")
        zone = self.f.zones["zone_north_maintenance"]
        self.f.zones["zone_north_maintenance"] = FacilityZone(
            id=zone.id, zone_type=zone.zone_type, polygon=zone.polygon,
            speed_limit=zone.speed_limit, active=True,
        )
        after = self.f.shortest_path("west_n", "east_n")
        self.assertNotEqual(before.node_ids, after.node_ids)
        # and back again
        self.f.zones["zone_north_maintenance"] = zone
        self.assertEqual(self.f.shortest_path("west_n", "east_n").node_ids, before.node_ids)

    def test_replacing_an_edge_invalidates_the_cache(self):
        edge = self.f.edges["e_westn_westc"]
        slow = type(edge)(**{**edge.__dict__, "max_velocity": 0.1})
        base = self.f.effective_speed(edge)
        self.f.edges[edge.id] = slow
        self.assertAlmostEqual(self.f.effective_speed(slow), 0.1)
        self.assertNotAlmostEqual(self.f.effective_speed(slow), base)

    def test_results_match_uncached_computation(self):
        for edge in self.f.edges.values():
            direct_ok = not any(
                z.zone_type in facility_model.TRAVERSAL_BLOCKING_ZONE_TYPES
                or z.zone_type in facility_model.NO_ENTRY_ZONE_TYPES
                for z in self.f.zones_on_edge(edge)
            )
            self.assertEqual(self.f.is_traversable(edge), direct_ok)


if __name__ == "__main__":
    unittest.main()
