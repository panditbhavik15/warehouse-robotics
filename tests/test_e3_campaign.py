"""Tests for the E3 campaign runner (issue #21 / protocol VS-1).

The log fixtures here are synthetic *test* data used to exercise arithmetic and
refusal paths only. They are never evidence and the tool will not accept a log
that is marked synthetic.
"""

from __future__ import annotations

import copy
import io
import json
import math
import statistics
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import e3_campaign as ec  # noqa: E402

TEMPLATE = ROOT / "config" / "e3" / "campaign-template.yaml"


def _write_log(path: Path, floor: str = "concrete", payload: float = 0.0,
               samples: int = 20, synthetic: bool = False,
               backwards: bool = False) -> Path:
    lines = []
    for i in range(samples):
        t = 0.05 * (samples - i) if backwards else 0.05 * i
        record = {
            "t": t,
            "gt_x": 0.0, "gt_y": 0.0, "gt_yaw": 0.0,
            "est_x": 0.01, "est_y": 0.0, "est_yaw": 0.001,
            "cmd_vx": 0.3, "act_vx": 0.31,
            "cmd_vyaw": 0.0, "act_vyaw": 0.0,
            "payload_kg": payload, "floor": floor,
        }
        if synthetic:
            record["synthetic"] = True
        lines.append(json.dumps(record))
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")
    return path


def _manifest(tmp: Path, runs_per_condition: int = 5) -> dict:
    conditions = []
    for cid, floor, payload in (("concrete-0kg", "concrete", 0.0), ("epoxy-25kg", "epoxy", 25.0)):
        runs = []
        for run in range(runs_per_condition):
            log = tmp / f"{cid}-r{run}.jsonl"
            _write_log(log, floor=floor, payload=payload)
            runs.append({"path": str(log), "run": run})
        conditions.append({
            "id": cid, "floor": floor, "payload_kg": payload,
            "speed_mps": 0.3, "manoeuvre": "straight_10m", "runs": runs,
        })
    return {
        "schema_version": "1.0.0",
        "campaign_id": "unit-test-campaign",
        "robot": "valtoryn-ref-amr",
        "variant": "diff-v1",
        "ground_truth": {"method": "motion_capture", "reference": "rig-A"},
        "conditions": conditions,
    }


def _registry(path: Path, value: float = 0.15) -> Path:
    path.write_text(yaml.safe_dump({
        "schema_version": "1.0.0",
        "proposals_doc": "docs/engineering/E3_THRESHOLD_PROTOCOL.md",
        "rows": [{
            "id": "T-F4-02", "dimension": "F4", "metric": "max position error",
            "metric_field": "position_max_m", "tool": "tools/eval_run.py",
            "unit": "m", "comparator": "<=", "value": value,
            "status": "MEASURED", "evidence": "E3",
            "source": "unit test", "measured_from": "generated/e3-run.jsonl",
        }],
    }), encoding="utf-8")
    return path


class ManifestValidationTest(unittest.TestCase):
    def test_template_validates(self):
        self.assertEqual(ec.validate_manifest(ec.load_manifest(TEMPLATE)), [])

    def test_duplicate_run_index_is_rejected(self):
        manifest = copy.deepcopy(ec.load_manifest(TEMPLATE))
        manifest["conditions"][0]["runs"][1]["run"] = 0
        errors = ec._semantic_errors(manifest)
        self.assertTrue(any("duplicate run index" in e for e in errors), errors)

    def test_duplicate_condition_id_is_rejected(self):
        manifest = copy.deepcopy(ec.load_manifest(TEMPLATE))
        manifest["conditions"][1]["id"] = manifest["conditions"][0]["id"]
        errors = ec._semantic_errors(manifest)
        self.assertTrue(any("duplicate condition id" in e for e in errors), errors)

    def test_single_payload_and_floor_is_a_warning_not_an_error(self):
        manifest = copy.deepcopy(ec.load_manifest(TEMPLATE))
        manifest["conditions"] = manifest["conditions"][:1]
        self.assertEqual(ec._semantic_errors(manifest), [])
        self.assertEqual(ec.validate_manifest(manifest), [])
        warnings = ec.manifest_warnings(manifest)
        self.assertTrue(any("single payload level" in w for w in warnings), warnings)
        self.assertTrue(any("single floor type" in w for w in warnings), warnings)

    def test_multi_floor_campaign_has_no_warnings(self):
        self.assertEqual(ec.manifest_warnings(ec.load_manifest(TEMPLATE)), [])

    def test_single_condition_campaign_is_accepted_by_the_cli(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            manifest["conditions"] = manifest["conditions"][:1]
            path = Path(tmp) / "manifest.yaml"
            path.write_text(yaml.safe_dump(manifest), encoding="utf-8")
            buf = io.StringIO()
            with redirect_stdout(buf):
                code = ec.main([str(path), "--validate-only"])
            self.assertEqual(code, 0, buf.getvalue())
            self.assertIn("WARNING:", buf.getvalue())
            self.assertIn("valid manifest", buf.getvalue())

    def test_validate_only_cli(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            code = ec.main([str(TEMPLATE), "--validate-only"])
        self.assertEqual(code, 0, buf.getvalue())
        self.assertIn("valid manifest", buf.getvalue())


class RefusalTest(unittest.TestCase):
    def test_synthetic_log_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            _write_log(Path(tmp) / "concrete-0kg-r0.jsonl", synthetic=True)
            report, code, lines = ec.evaluate(manifest)
            self.assertEqual(code, 2)
            self.assertEqual(report["status"], "incomplete")
            self.assertTrue(any("cannot be E3" in line for line in lines), lines)

    def test_floor_mismatch_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            _write_log(Path(tmp) / "concrete-0kg-r0.jsonl", floor="epoxy")
            report, code, lines = ec.evaluate(manifest)
            self.assertEqual(code, 2)
            self.assertTrue(any("but the condition says" in line for line in lines), lines)

    def test_backwards_timestamps_are_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            _write_log(Path(tmp) / "concrete-0kg-r0.jsonl", backwards=True)
            _, code, lines = ec.evaluate(manifest)
            self.assertEqual(code, 2)
            self.assertTrue(any("timestamps go backwards" in line for line in lines), lines)

    def test_too_few_repeats_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp), runs_per_condition=2)
            report, code, lines = ec.evaluate(manifest)
            self.assertEqual(code, 2)
            self.assertTrue(any("need at least 5" in line for line in lines), lines)

    def test_checksum_mismatch_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            manifest["conditions"][0]["runs"][0]["checksum"] = "sha256:" + "0" * 64
            _, code, lines = ec.evaluate(manifest)
            self.assertEqual(code, 2)
            self.assertTrue(any("checksum mismatch" in line for line in lines), lines)

    def test_missing_log_is_refused(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            Path(manifest["conditions"][0]["runs"][0]["path"]).unlink()
            _, code, lines = ec.evaluate(manifest)
            self.assertEqual(code, 2)
            self.assertTrue(any("log not found" in line for line in lines), lines)


class AggregationTest(unittest.TestCase):
    def test_t_quantile_table(self):
        self.assertAlmostEqual(ec.t95(4), 2.132)
        self.assertAlmostEqual(ec.t95(30), 1.697)
        self.assertAlmostEqual(ec.t95(40), 1.645)
        with self.assertRaises(ValueError):
            ec.t95(0)

    def test_bounds_over_repeats(self):
        stats = ec.aggregate([{"m": 1.0}, {"m": 2.0}, {"m": 3.0}])["m"]
        expected = 2.0 + 2.920 * statistics.stdev([1.0, 2.0, 3.0]) / math.sqrt(3)
        self.assertEqual(stats["n"], 3)
        self.assertAlmostEqual(stats["mean"], 2.0)
        self.assertAlmostEqual(stats["upper95"], expected)
        self.assertAlmostEqual(stats["lower95"], 2.0 - (expected - 2.0))

    def test_single_repeat_has_no_interval(self):
        stats = ec.aggregate([{"m": 1.0}])["m"]
        self.assertIsNone(stats["upper95"])

    def test_per_floor_spread_is_derived(self):
        metrics = {"per_floor": {
            "concrete": {"position_rmse_m": 0.01},
            "epoxy": {"position_rmse_m": 0.04},
        }}
        self.assertAlmostEqual(ec._scalar_metrics(metrics)["per_floor_spread_m"], 0.03)

    def test_metrics_come_from_eval_run(self):
        with tempfile.TemporaryDirectory() as tmp:
            log = _write_log(Path(tmp) / "run.jsonl")
            samples = ec.eval_run.load_jsonl(str(log))
            metrics = ec.eval_run._metrics(samples)
            self.assertAlmostEqual(metrics["position_rmse_m"], 0.01)
            self.assertAlmostEqual(metrics["yaw_rmse_rad"], 0.001, places=6)
            self.assertAlmostEqual(metrics["vel_rmse_mps"], 0.01, places=6)


class ScoringTest(unittest.TestCase):
    def test_unmeasured_thresholds_block_scoring(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            report, code, lines = ec.evaluate(
                manifest, thresholds_path=ROOT / "config" / "thresholds" / "f-dimensions.yaml"
            )
            self.assertEqual(code, 2)
            self.assertEqual(report["status"], "thresholds_unmeasured")
            self.assertTrue(any("issue #23" in line for line in lines), lines)

    def test_measured_threshold_passes(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            registry = _registry(Path(tmp) / "thresholds.yaml", value=0.15)
            report, code, _ = ec.evaluate(manifest, thresholds_path=registry)
            self.assertEqual(code, 0, report["status"])
            self.assertEqual(report["status"], "pass")
            verdicts = [t["verdict"] for c in report["conditions"] for t in c["thresholds"]]
            self.assertTrue(verdicts and all(v == "pass" for v in verdicts), verdicts)

    def test_measured_threshold_breach(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            # the fixture's max position error is 0.01 m; a 0.005 m limit breaches
            registry = _registry(Path(tmp) / "thresholds.yaml", value=0.005)
            report, code, _ = ec.evaluate(manifest, thresholds_path=registry)
            self.assertEqual(code, 1)
            self.assertEqual(report["status"], "breach")

    def test_report_is_strict_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            manifest = _manifest(Path(tmp))
            report, _, _ = ec.evaluate(manifest)
            json.dumps(report, allow_nan=False)  # raises if a NaN escaped


if __name__ == "__main__":
    unittest.main()
