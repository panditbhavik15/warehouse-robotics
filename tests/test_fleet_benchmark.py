#!/usr/bin/env python3
"""Tests for the coordinator throughput benchmark harness.

These run the benchmark at tiny sizes and check its correctness accounting and
report shape. They deliberately assert no timing thresholds: wall-clock speed
belongs to the published benchmark run, not to unit tests.

Run: python -m unittest tests.test_fleet_benchmark -v
"""
from __future__ import annotations

import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_tooling.benchmark_fleet import (  # noqa: E402
    bench_api,
    bench_cycle,
    bench_dispatch,
    bench_fleet,
    bench_intake,
    percentile,
    summarize,
)


class BenchmarkTests(unittest.TestCase):
    def test_intake_records_every_order(self) -> None:
        result = bench_intake(40)
        self.assertEqual(result["orders_recorded"], 40)
        self.assertEqual(result["units"], 40)
        self.assertGreater(result["per_second"], 0)

    def test_dispatch_accounts_for_every_order(self) -> None:
        result = bench_dispatch(50)
        self.assertEqual(result["units"], 50)
        # Two reference robots start two orders; the baseline rejects the rest
        # of the backlog because every robot reads as unavailable. That is the
        # measured saturation behaviour, not a queue.
        self.assertEqual(result["orders_started"], 2)
        self.assertEqual(result["orders_pending"], 0)
        self.assertEqual(result["orders_rejected"], 48)
        self.assertEqual(result["robots"], 2)

    def test_cycle_completes_every_lifecycle(self) -> None:
        result = bench_cycle(25)
        self.assertEqual(result["orders_completed"], 25)
        self.assertEqual(result["failures"], [])

    def test_fleet_workload_converges_without_violations(self) -> None:
        result = bench_fleet(12, max_sim_seconds=3600.0)
        self.assertTrue(result["converged"])
        self.assertEqual(result["violations"], 0)
        self.assertEqual(result["orders_completed"], 12)
        self.assertEqual(result["orders_rejected"], 0)
        self.assertEqual(result["orders_stalled"], 0)
        self.assertEqual(result["rejection_reasons"], {})
        self.assertGreater(result["sim_seconds"], 0)

    def test_api_posts_distinct_orders(self) -> None:
        result = bench_api(30, concurrency=3)
        self.assertEqual(result["units"], 30)
        self.assertEqual(result["http_status_errors"], [])
        self.assertEqual(result["orders_recorded"], 30)
        self.assertLessEqual(result["p50_ms"], result["p95_ms"])

    def test_percentile_edges(self) -> None:
        sample = [1.0, 2.0, 3.0, 4.0]
        self.assertEqual(percentile(sample, 0.0), 1.0)
        self.assertEqual(percentile(sample, 1.0), 4.0)
        self.assertEqual(percentile(sample, 0.5), 2.0)
        with self.assertRaises(ValueError):
            percentile([], 0.5)

    def test_summarize_flags_incomplete_cycle(self) -> None:
        report = {
            "results": [
                {
                    "workload": "cycle",
                    "units": 10,
                    "per_second": 1.0,
                    "per_order_us": 10.0,
                    "orders_completed": 9,
                    "failures": ["9: order did not complete"],
                }
            ]
        }
        lines = summarize(report)
        self.assertTrue(any(line.startswith("FAILURE:") for line in lines))


if __name__ == "__main__":
    unittest.main()
