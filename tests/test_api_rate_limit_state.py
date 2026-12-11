#!/usr/bin/env python3
"""Rate-limit bucket eviction and restart-safe persistence (issues #49, #51)."""
from __future__ import annotations

import json
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))
sys.path.insert(0, str(ROOT / "tools"))

from run_fleet_sim import build_fleet  # noqa: E402
from valtoryn_facility.api import FleetApiServer, OrderService  # noqa: E402
from valtoryn_facility.coordinator import FleetCoordinator  # noqa: E402
from valtoryn_facility.facility_model import load_facility  # noqa: E402


def make_server(rate_limit=10.0):
    facility = load_facility()
    service = OrderService(
        facility, FleetCoordinator(facility, build_fleet()), clock=lambda: 0.0
    )
    server = FleetApiServer(("127.0.0.1", 0), service, rate_limit=rate_limit)
    return server


class EvictionTests(unittest.TestCase):
    def setUp(self):
        self.server = make_server(rate_limit=10.0)

    def tearDown(self):
        self.server.server_close()

    def test_refilled_buckets_are_evicted_and_active_ones_kept(self):
        now = 1000.0
        self.server._buckets = {
            "idle": (10.0, now - 5.0),      # full bucket: no information
            "refilled": (0.0, now - 5.0),   # 5 s * 10/s refills it
            "limited": (0.2, now - 0.01),   # still drained: must stay
        }
        self.server._bucket_evict_at = 0.0
        self.server._evict_buckets(now)
        self.assertEqual(set(self.server._buckets), {"limited"})

    def test_table_is_capped_by_dropping_the_oldest(self):
        self.server.MAX_BUCKETS = 50
        now = 1000.0
        self.server._buckets = {
            f"10.0.{i // 250}.{i % 250}": (0.0, now - 0.001 * (200 - i))
            for i in range(200)
        }
        self.server._evict_buckets(now)
        self.assertEqual(len(self.server._buckets), 50)
        # the newest 50 survive
        self.assertIn("10.0.0.199", self.server._buckets)
        self.assertNotIn("10.0.0.0", self.server._buckets)

    def test_eviction_is_throttled_between_passes(self):
        self.server._buckets = {"idle": (10.0, 0.0)}
        self.server._bucket_evict_at = 1000.0
        self.server._evict_buckets(1001.0)  # only 1 s since last pass, under the cap
        self.assertIn("idle", self.server._buckets)


class PersistenceClockTests(unittest.TestCase):
    def test_buckets_survive_a_restart_on_the_wall_clock(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "buckets.json"
            first = make_server()
            first._bucket_path = path
            mono = time.monotonic()
            first._buckets["9.9.9.9"] = (0.0, mono)  # drained right now
            first._flush_buckets(mono + 5.0)
            first.server_close()

            data = json.loads(path.read_text())
            self.assertEqual(data["version"], 2)
            saved_wall = data["buckets"]["9.9.9.9"][1]
            self.assertAlmostEqual(saved_wall, time.time() - 5.0, delta=2.0)  # 5 s old

            second = make_server()
            second.load_rate_buckets(path)
            tokens, last = second._buckets["9.9.9.9"]
            second.server_close()
            self.assertEqual(tokens, 0.0)
            # age is small and non-negative on THIS process's monotonic clock,
            # not a stale value from the previous process/boot
            age = time.monotonic() - last
            self.assertGreaterEqual(age, 0.0)
            self.assertLess(age, 10.0)

    def test_old_monotonic_format_and_garbage_are_ignored(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "buckets.json"
            for content in (
                '{"1.2.3.4": [0.5, 123456.0]}',   # pre-fix format
                "not json",
                '{"version": 2, "buckets": {"a": [1, "x"], "b": [NaN, 1.0], "c": 5}}',
                "[]",
            ):
                path.write_text(content)
                server = make_server()
                server.load_rate_buckets(path)
                self.assertEqual(server._buckets, {}, content)
                server.server_close()

    def test_wall_clock_going_backwards_never_gives_a_future_stamp(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "buckets.json"
            path.write_text(
                json.dumps({"version": 2, "buckets": {"a": [0.0, time.time() + 3600]}})
            )
            server = make_server()
            server.load_rate_buckets(path)
            _tokens, last = server._buckets["a"]
            server.server_close()
            self.assertLessEqual(last, time.monotonic())


if __name__ == "__main__":
    unittest.main()
