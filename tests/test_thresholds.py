"""Tests for the F-dimension threshold registry (issue #23).

The point of these tests is the fail-closed behaviour: a threshold that was not
measured must never gate a run, and a value must never appear without a source.
"""

from __future__ import annotations

import copy
import io
import json
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent

from valtoryn_tooling import check_thresholds as ct  # noqa: E402


def _registry() -> dict:
    return ct.load_registry(ct.DEFAULT_REGISTRY)


def _write(path: Path, data: dict) -> Path:
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    return path


class RegistryValidationTest(unittest.TestCase):
    def test_registry_is_valid(self):
        self.assertEqual(ct.validate(_registry()), [])

    def test_covers_every_f_dimension(self):
        present = {row["dimension"] for row in _registry()["rows"]}
        self.assertEqual(present, {f"F{n}" for n in range(1, 21)})

    def test_no_row_claims_measurement(self):
        self.assertEqual([r["id"] for r in _registry()["rows"] if r["status"] == "MEASURED"], [])

    def test_proposed_rows_point_at_the_protocol(self):
        for row in _registry()["rows"]:
            if row["status"] == "PROPOSED":
                self.assertIn("E3_THRESHOLD_PROTOCOL", row["source"], row["id"])
                self.assertIsInstance(row["value"], (int, float), row["id"])
                self.assertIsNone(row["measured_from"], row["id"])

    def test_unresolved_rows_assert_no_value(self):
        for row in _registry()["rows"]:
            if row["status"] == "UNRESOLVED":
                self.assertIsNone(row["value"], row["id"])
                self.assertIsNone(row["evidence"], row["id"])

    def test_measured_row_without_a_log_is_rejected(self):
        reg = copy.deepcopy(_registry())
        row = next(r for r in reg["rows"] if r["status"] == "PROPOSED")
        row.update(status="MEASURED", evidence="E3", measured_from=None)
        errors = ct._semantic_errors(reg)
        self.assertTrue(any("measured_from" in e for e in errors), errors)

    def test_measured_row_from_simulation_is_rejected(self):
        reg = copy.deepcopy(_registry())
        row = next(r for r in reg["rows"] if r["status"] == "PROPOSED")
        row.update(status="MEASURED", evidence="E1", measured_from="generated/sim.jsonl")
        errors = ct._semantic_errors(reg)
        self.assertTrue(any("E2-E4" in e for e in errors), errors)

    def test_unresolved_row_with_a_value_is_rejected(self):
        reg = copy.deepcopy(_registry())
        row = next(r for r in reg["rows"] if r["status"] == "UNRESOLVED")
        row["value"] = 1.0
        errors = ct._semantic_errors(reg)
        self.assertTrue(any("value: null" in e for e in errors), errors)

    def test_missing_dimension_is_reported(self):
        reg = copy.deepcopy(_registry())
        reg["rows"] = [r for r in reg["rows"] if r["dimension"] != "F16"]
        errors = ct._semantic_errors(reg)
        self.assertTrue(any("F16" in e for e in errors), errors)

    def test_cli_exits_zero_on_valid_registry(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            code = ct.main([])
        self.assertEqual(code, 0, buf.getvalue())
        self.assertIn("0 MEASURED", buf.getvalue())


class ApplyReportTest(unittest.TestCase):
    def _report(self, evidence: str, value: float) -> dict:
        return {
            "tool": "eval_run",
            "evidence": evidence,
            "overall": {"position_rmse_m": value, "samples": 240},
        }

    def test_refuses_a_simulation_report(self):
        code, lines = ct.apply_report(_registry(), self._report("E1", 0.01))
        self.assertEqual(code, 2)
        self.assertIn("refusing to apply thresholds", lines[0])

    def test_refuses_unmeasured_thresholds_even_on_an_e3_report(self):
        code, lines = ct.apply_report(_registry(), self._report("E3", 0.01))
        self.assertEqual(code, 2)
        self.assertTrue(any("REFUSE T-F4-01" in line for line in lines), lines)
        self.assertTrue(any("issue #23" in line for line in lines), lines)

    def test_measured_threshold_passes_and_fails(self):
        reg = copy.deepcopy(_registry())
        row = next(r for r in reg["rows"] if r["metric_field"] == "position_rmse_m")
        row.update(status="MEASURED", evidence="E3", measured_from="generated/e3-run.jsonl")

        code, lines = ct.apply_report(reg, self._report("E3", 0.031))
        self.assertEqual(code, 0, lines)
        self.assertTrue(any(line.startswith("PASS T-F4-01") for line in lines), lines)

        code, lines = ct.apply_report(reg, self._report("E3", 0.4))
        self.assertEqual(code, 1, lines)
        self.assertTrue(any(line.startswith("FAIL T-F4-01") for line in lines), lines)

    def test_per_floor_spread_is_derived_from_the_report(self):
        report = {
            "evidence": "E3",
            "overall": {
                "per_floor": {
                    "concrete": {"position_rmse_m": 0.02},
                    "epoxy": {"position_rmse_m": 0.031},
                }
            },
        }
        self.assertAlmostEqual(ct._metric_value(report["overall"], "per_floor_spread_m"), 0.011)

    def test_cli_refuses_with_exit_two(self):
        with tempfile.TemporaryDirectory() as tmp:
            report = Path(tmp) / "run.metrics.json"
            report.write_text(json.dumps(self._report("E3", 0.01)), encoding="utf-8")
            buf = io.StringIO()
            with redirect_stdout(buf):
                code = ct.main(["--report", str(report)])
            self.assertEqual(code, 2, buf.getvalue())

    def test_cli_accepts_a_measured_registry(self):
        reg = copy.deepcopy(_registry())
        row = next(r for r in reg["rows"] if r["metric_field"] == "position_rmse_m")
        row.update(status="MEASURED", evidence="E3", measured_from="generated/e3-run.jsonl")
        with tempfile.TemporaryDirectory() as tmp:
            registry = _write(Path(tmp) / "registry.yaml", reg)
            report = Path(tmp) / "run.metrics.json"
            report.write_text(json.dumps(self._report("E3", 0.01)), encoding="utf-8")
            buf = io.StringIO()
            with redirect_stdout(buf):
                code = ct.main([str(registry), "--report", str(report)])
            self.assertEqual(code, 0, buf.getvalue())
            self.assertIn("PASS T-F4-01", buf.getvalue())


if __name__ == "__main__":
    unittest.main()
