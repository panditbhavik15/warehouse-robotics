#!/usr/bin/env python3
"""Known-answer tests for the no-hardware validation pipeline.

``tools/gen_validation_log.py`` writes a synthetic log from a scenario whose
error terms are known constants, and ``tools/eval_run.py`` must recover those
constants from it. The expectation comes from the scenario formula
(``expected_metrics``); the measurement comes from the generated log piped
through the tool, so a bug in either side fails the check.

Run: python -m unittest tests.test_gen_validation_log -v
"""
from __future__ import annotations

import contextlib
import io
import json
import sys
import unittest
from pathlib import Path
from unittest import mock

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_tooling import eval_run  # noqa: E402
from valtoryn_tooling import gen_validation_log  # noqa: E402


def _report(profile: str, evidence: str = "E1") -> dict:
    """Generate a profile, pipe it through eval_run's documented stdin path."""
    records = gen_validation_log.generate(profile, evidence=evidence)
    stdin = io.StringIO("".join(json.dumps(r) + "\n" for r in records))
    out = io.StringIO()
    with mock.patch.object(sys, "stdin", stdin), contextlib.redirect_stdout(out):
        code = eval_run.main(["-", "--evidence", evidence])
    if code != 0:
        raise AssertionError(f"eval_run exited {code}")
    return json.loads(out.getvalue())


class TestPipelineRecoversInjectedValues(unittest.TestCase):
    def test_drift_profile(self):
        report = _report("drift")
        expected = gen_validation_log.expected_metrics("drift")
        overall = report["overall"]
        self.assertEqual(report["evidence"], "E1")
        self.assertEqual(overall["samples"], expected["samples"])
        self.assertAlmostEqual(
            overall["position_rmse_m"], expected["position_rmse_m"], places=9
        )
        self.assertAlmostEqual(
            overall["position_max_m"], expected["position_max_m"], places=9
        )
        # Drift is injected only along the track, so heading is exact.
        self.assertEqual(overall["yaw_rmse_rad"], 0.0)
        self.assertEqual(overall["vel_rmse_mps"], 0.0)
        # One payload value: no sensitivity can be fitted, and the tool must
        # say so by omission rather than emit a meaningless slope.
        self.assertNotIn("payload_sensitivity_m_per_kg", overall)
        self.assertGreater(overall["position_max_m"], 0.1)

    def test_payload_profile(self):
        report = _report("payload")
        expected = gen_validation_log.expected_metrics("payload")
        overall = report["overall"]
        self.assertAlmostEqual(
            overall["position_rmse_m"], expected["position_rmse_m"], places=9
        )
        self.assertAlmostEqual(
            overall["payload_sensitivity_m_per_kg"],
            gen_validation_log.PAYLOAD_GAIN_M_PER_KG,
            places=12,
        )
        bins = overall["payload_bins"]
        self.assertEqual(sorted(bins), ["0.0", "25.0", "50.0", "75.0"])
        for payload, value in bins.items():
            self.assertAlmostEqual(
                value,
                gen_validation_log.PAYLOAD_GAIN_M_PER_KG * float(payload),
                places=9,
            )

    def test_floor_profile(self):
        report = _report("floor")
        expected = gen_validation_log.expected_metrics("floor")
        overall = report["overall"]
        self.assertAlmostEqual(
            overall["position_rmse_m"], expected["position_rmse_m"], places=9
        )
        per_floor = overall["per_floor"]
        self.assertEqual(
            sorted(per_floor), sorted(label for label, _ in gen_validation_log.FLOORS)
        )
        for label, offset in gen_validation_log.FLOORS:
            self.assertEqual(per_floor[label]["samples"], expected["per_floor"][label]["samples"])
            self.assertAlmostEqual(
                per_floor[label]["position_rmse_m"], offset, places=9
            )
            self.assertAlmostEqual(
                per_floor[label]["position_max_m"], offset, places=9
            )
        self.assertAlmostEqual(
            overall["vel_rmse_mps"], gen_validation_log.FLOOR_VEL_BIAS_MPS, places=12
        )
        self.assertAlmostEqual(
            overall["wvel_rmse_rads"],
            gen_validation_log.FLOOR_WVEL_BIAS_RADS,
            places=12,
        )


class TestSyntheticLogDiscipline(unittest.TestCase):
    def test_generation_is_deterministic(self):
        for profile in gen_validation_log.PROFILES:
            self.assertEqual(
                gen_validation_log.generate(profile),
                gen_validation_log.generate(profile),
            )

    def test_records_are_self_labelled_synthetic(self):
        responses = {
            r.get("synthetic") for r in gen_validation_log.generate("drift", evidence="E0")
        }
        self.assertEqual(responses, {True})
        self.assertEqual(
            {r["evidence"] for r in gen_validation_log.generate("drift", evidence="E1")},
            {"E1"},
        )

    def test_synthetic_log_cannot_be_labelled_above_e1(self):
        records = gen_validation_log.generate("drift", evidence="E0")
        stdin = io.StringIO("".join(json.dumps(r) + "\n" for r in records))
        with mock.patch.object(sys, "stdin", stdin), contextlib.redirect_stdout(io.StringIO()):
            with self.assertRaises(SystemExit):
                eval_run.main(["-", "--evidence", "E3"])

    def test_generator_refuses_high_evidence_label(self):
        with self.assertRaises(ValueError):
            gen_validation_log.generate("drift", evidence="E3")

    def test_cli_out_writes_log_and_expected_prints_metrics(self):
        import tempfile

        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "nested" / "drift.jsonl"
            with contextlib.redirect_stderr(io.StringIO()):
                code = gen_validation_log.main(
                    ["--profile", "drift", "--out", str(out), "--evidence", "E1"]
                )
            self.assertEqual(code, 0)
            lines = out.read_text(encoding="utf-8").splitlines()
            self.assertEqual(len(lines), gen_validation_log.STEPS)
            self.assertTrue(all(json.loads(line)["synthetic"] for line in lines))

        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            gen_validation_log.main(["--profile", "floor", "--expected"])
        expected = json.loads(buf.getvalue())
        self.assertIn("expansion_joint", expected["per_floor"])


if __name__ == "__main__":
    unittest.main()
