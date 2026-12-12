#!/usr/bin/env python3
"""Unit tests for Phase 5 commissioning tools.

Covers:
  - allan_variance: uniform-sampling check, Allan deviation of white noise
    (~tau^-1/2), bias-instability extraction, CSV/JSON loading
  - umbmark: Gauss-Newton recovery of injected systematic odometry errors
    (Kx, A on diff-drive; Ky only when lateral increments exist)
  - check_params: seed registry validates; malformed entries rejected

Run: python -m unittest tests.test_commissioning -v
"""
from __future__ import annotations

import json
import math
import random
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_tooling import allan_variance as av  # noqa: E402
from valtoryn_tooling import check_params  # noqa: E402
from valtoryn_tooling import umbmark  # noqa: E402


class AllanVarianceTests(unittest.TestCase):
    def _write_csv(self, rows: list[dict], path: Path) -> None:
        import csv

        with path.open("w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
            w.writeheader()
            w.writerows(rows)

    def test_white_noise_random_walk_coefficient(self):
        # White noise sigma=0.01 rad/s at dt=0.01 s:
        # ADEV(tau) ~ sigma*sqrt(dt)/sqrt(tau)  =>  k = sigma*sqrt(dt) = 0.001
        random.seed(42)
        n, dt, sigma = 8192, 0.01, 0.01
        rows = [
            {"t": i * dt, "gx": random.gauss(0, sigma)} for i in range(n)
        ]
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "imu.csv"
            self._write_csv(rows, p)
            report = av.analyse(p)
        ch = report["channels"]["gx"]
        expected_k = sigma * math.sqrt(dt)
        self.assertAlmostEqual(ch["random_walk"], expected_k, delta=expected_k * 0.35)
        # bias instability should be well below the raw sigma
        self.assertLess(ch["bias_instability"], sigma)
        self.assertGreater(len(ch["curve"]), 3)

    def test_nonuniform_sampling_rejected(self):
        rows = [{"t": i * 0.01 + (0.05 if i == 100 else 0.0), "gx": 0.0}
                for i in range(200)]
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.csv"
            self._write_csv(rows, p)
            with self.assertRaises(ValueError):
                av.analyse(p)

    def test_json_input_and_missing_channels(self):
        rows = [{"timestamp": i * 0.01, "ax": 0.0, "ay": 0.0} for i in range(500)]
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "imu.json"
            p.write_text(json.dumps(rows), encoding="utf-8")
            report = av.analyse(p)
        self.assertEqual(set(report["channels"]), {"ax", "ay"})

    def test_non_object_json_row_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.json"
            p.write_text(json.dumps([5]), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "row 1"):
                av.analyse(p)

    def test_non_finite_values_rejected_in_loader_and_helpers(self):
        # NaN compares False against every bound, so without explicit checks
        # non-finite timestamps or channels slip through check_uniform and
        # poison the Allan curve.
        with tempfile.TemporaryDirectory() as td:
            p_nan_t = Path(td) / "nan_t.csv"
            rows = [{"t": i * 0.01, "gx": 0.0} for i in range(20)]
            rows[5]["t"] = "nan"
            self._write_csv(rows, p_nan_t)
            with self.assertRaisesRegex(ValueError, "row 6"):
                av.analyse(p_nan_t)

            p_inf_ch = Path(td) / "inf_ch.json"
            jrows = [{"t": i * 0.01, "gx": 0.0} for i in range(20)]
            jrows[3]["gx"] = float("inf")
            p_inf_ch.write_text(json.dumps(jrows), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "row 4"):
                av.analyse(p_inf_ch)

        with self.assertRaises(ValueError):
            av.check_uniform([0.0, float("nan"), 0.02])
        with self.assertRaises(ValueError):
            av.allan_deviation([0.0] * 15 + [float("nan")], 0.01)
        with self.assertRaises(ValueError):
            av.allan_deviation([0.0] * 16, 0.0)

    def test_boolean_and_ragged_inputs_rejected(self):
        with tempfile.TemporaryDirectory() as td:
            p_bool = Path(td) / "bool.json"
            rows = [{"t": i * 0.01, "gx": 0.0} for i in range(20)]
            rows[2]["gx"] = True
            p_bool.write_text(json.dumps(rows), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "row 3"):
                av.analyse(p_bool)

            p_missing_ch = Path(td) / "missing_ch.json"
            rows2 = [{"t": i * 0.01, "gx": 0.0} for i in range(20)]
            del rows2[4]["gx"]
            p_missing_ch.write_text(json.dumps(rows2), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "row 5"):
                av.analyse(p_missing_ch)

            p_ragged = Path(td) / "ragged.csv"
            lines = ["t,gx"] + [f"{i * 0.01},0.0" for i in range(20)]
            lines[6] = "0.05,0.0,99.0"
            p_ragged.write_text("\n".join(lines) + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "row 6"):
                av.analyse(p_ragged)

            p_dup = Path(td) / "dup.csv"
            p_dup.write_text("t,T,gx\n0.0,0.0,0.1\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "duplicate column"):
                av.analyse(p_dup)

    def test_zero_and_decreasing_timestamps_rejected(self):
        with self.assertRaises(ValueError):
            av.check_uniform([1.0, 1.0, 1.0])
        with self.assertRaises(ValueError):
            av.check_uniform([0.0, 0.02, 0.01, 0.03])

    def test_cli_out_creates_parent_and_rejects_bad_input(self):
        def _reject_constant(value: str):
            raise ValueError(f"non-JSON constant in report: {value}")

        rows = [{"t": i * 0.01, "gx": 0.01 * ((i % 3) - 1)} for i in range(32)]
        with tempfile.TemporaryDirectory() as td:
            inp = Path(td) / "imu.csv"
            self._write_csv(rows, inp)
            out = Path(td) / "nested" / "allan.json"
            rc = av.main([str(inp), "--out", str(out)])
            self.assertEqual(rc, 0)
            report = json.loads(
                out.read_text(encoding="utf-8"), parse_constant=_reject_constant
            )
            self.assertEqual(report["samples"], 32)
            self.assertIn("gx", report["channels"])

            bad = Path(td) / "bad.json"
            bad.write_text("{}", encoding="utf-8")
            with self.assertRaises(SystemExit):
                av.main([str(bad)])


class UmbmarkTests(unittest.TestCase):
    def _square_run(self, name: str, direction: int = 1.0) -> dict:
        """Encoder steps for a 1 m square path with 90-degree turns."""
        steps = []
        leg = 1.0
        n = 40
        for side in range(4):
            for _ in range(n):
                steps.append({"fwd": leg / n, "lat": 0.0, "dtheta": 0.0})
            steps.append({"fwd": 0.0, "lat": 0.0, "dtheta": direction * (math.pi / 2) / n * n})
        init = {"x": 0.0, "y": 0.0, "theta": 0.0}
        return {"name": name, "initial_pose": init, "steps": steps}

    def _make_runs(self, kx, ky, a) -> list[dict]:
        """Generate runs whose actual_final embeds known error params."""
        base_paths = [
            [(0.5, 0.0, 0.0)] * 20
            + [(0.0, 0.0, math.pi / 2)]
            + [(0.5, 0.0, 0.0)] * 20
            + [(0.0, 0.0, math.pi / 2)],
            [(0.3, 0.0, 0.1)] * 30 + [(0.0, 0.0, -0.4)] + [(0.4, 0.0, 0.0)] * 10,
        ]
        runs = []
        for i, path in enumerate(base_paths):
            steps = [
                {"fwd": f, "lat": l, "dtheta": d} for f, l, d in path
            ]
            init = {"x": 0.0, "y": 0.0, "theta": 0.0}
            # actual motion = error model applied to encoder increments
            actual = umbmark.integrate(steps, init, kx, ky, a)
            runs.append({
                "name": f"run{i}",
                "initial_pose": init,
                "steps": steps,
                "actual_final": actual,
            })
        return runs

    def test_recovers_injected_params_diff_drive(self):
        # Pure diff drive: lat == 0 everywhere -> Ky unobservable (fixed 1.0)
        runs = self._make_runs(kx=1.02, ky=1.0, a=1.01)
        result = umbmark.solve(runs, estimate_ky=False)
        self.assertAlmostEqual(result["kx"], 1.02, delta=0.01)
        self.assertAlmostEqual(result["a"], 1.01, delta=0.01)
        self.assertIsNone(result["ky"])
        self.assertLess(result["rms_residual_m"], 0.02)

    def test_recovers_injected_params_with_lateral(self):
        # Add lateral increments so Ky becomes observable
        runs = self._make_runs(kx=0.98, ky=1.03, a=0.99)
        for r in runs:
            for s in r["steps"]:
                s["lat"] = 0.001 * math.sin(len(r["steps"]))
        # regenerate actuals with lateral present
        for r in runs:
            r["actual_final"] = umbmark.integrate(
                r["steps"], r["initial_pose"], 0.98, 1.03, 0.99
            )
        result = umbmark.solve(runs, estimate_ky=True)
        self.assertAlmostEqual(result["kx"], 0.98, delta=0.02)
        self.assertAlmostEqual(result["a"], 0.99, delta=0.02)
        self.assertAlmostEqual(result["ky"], 1.03, delta=0.05)

    def test_calibrate_file_roundtrip(self):
        runs = self._make_runs(kx=1.01, ky=1.0, a=1.005)
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "runs.json"
            p.write_text(json.dumps({"runs": runs}))
            result = umbmark.calibrate(p)
        self.assertAlmostEqual(result["kx"], 1.01, delta=0.01)
        self.assertAlmostEqual(result["a"], 1.005, delta=0.01)


class CheckParamsTests(unittest.TestCase):
    def test_seed_registry_validates(self):
        errors = check_params.check(
            ROOT / "config" / "parameters" / "ref-amr-diff-v1.yaml"
        )
        self.assertEqual(errors, [])

    def test_malformed_entry_rejected(self):
        bad = """
parameters:
  - name: "Bad Name!"
    value: 1.0
    unit: m
"""
        with tempfile.TemporaryDirectory() as td:
            p = Path(td) / "bad.yaml"
            p.write_text(bad)
            errors = check_params.check(p)
        self.assertTrue(errors)


if __name__ == "__main__":
    unittest.main()
