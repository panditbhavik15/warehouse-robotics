#!/usr/bin/env python3
"""Phase 6 tests: second variant, C3 identity gate, VDA factsheet, E3 metrics, E4 site pilot.

Run: python -m unittest tests.test_phase6 -v
"""
from __future__ import annotations

import contextlib
import io
import json
import math
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))
sys.path.insert(0, str(ROOT / "src" / "valtoryn_facility"))

import check_config  # noqa: E402
import check_identity  # noqa: E402
import eval_run  # noqa: E402
import gen_urdf  # noqa: E402
import site_pilot_eval  # noqa: E402
import yaml  # noqa: E402
from valtoryn_facility import exporters  # noqa: E402

CONFIG_V1 = ROOT / "config" / "robots" / "ref-amr-diff-v1.yaml"
CONFIG_V2 = ROOT / "config" / "robots" / "ref-amr-diff-v2.yaml"


def _reject_constant(value: str):
    """json.loads hook: a strict JSON report must contain no NaN/Infinity."""
    raise ValueError(f"non-JSON constant in report: {value}")


def _manifests(config_path: Path) -> dict:
    cfg = yaml.safe_load(config_path.read_text(encoding="utf-8"))
    return {
        m["instance"]: yaml.safe_load(
            (ROOT / "modules" / m["type"] / "manifest.yaml").read_text(encoding="utf-8")
        )
        for m in cfg["modules"]
    }


class TestVariantConfigOnly(unittest.TestCase):
    """Variant 2 must be expressible entirely in config/ + existing modules.

    The 'zero non-config edits' claim is structural: this test only uses
    tools that take a config path, and asserts the generated artifacts
    reflect the config differences. If a platform code change were ever
    required, these assertions would have to change too.
    """

    def test_v2_passes_config_gate(self):
        config_schema = check_config.load_yaml(check_config.CONFIG_SCHEMA)
        manifest_schema = check_config.load_yaml(check_config.MANIFEST_SCHEMA)
        self.assertEqual(
            check_config.check_config(CONFIG_V2, config_schema, manifest_schema), []
        )

    def _urdf_text(self, config_path: Path, backend: str) -> str:
        import xml.etree.ElementTree as ET

        config = yaml.safe_load(config_path.read_text(encoding="utf-8"))
        urdf = gen_urdf.generate(config, backend_override=backend)
        return ET.tostring(urdf, encoding="unicode")

    def test_v2_generates_dual_lidar_urdf(self):
        text = self._urdf_text(CONFIG_V2, "gazebo")
        self.assertEqual(text.count('type="gpu_lidar"'), 2)
        self.assertIn("scan_rear", text)
        self.assertIn("rear_laser_link", text)

    def test_v1_still_single_lidar(self):
        text = self._urdf_text(CONFIG_V1, "gazebo")
        self.assertEqual(text.count('type="gpu_lidar"'), 1)
        self.assertNotIn("scan_rear", text)

    def test_v2_mounts_unique(self):
        # covered by check_config gate C2, asserted explicitly for clarity
        cfg = yaml.safe_load(CONFIG_V2.read_text(encoding="utf-8"))
        mounts = [
            m2
            for mod in cfg["modules"]
            for m2 in (mod.get("mount") or {}).get("occupied_mounts", [])
        ]
        self.assertEqual(len(mounts), len(set(mounts)))


class TestC3Identity(unittest.TestCase):
    def test_mock_probe_passes_v1(self):
        observed = check_identity.emit_mock(CONFIG_V1)
        results, code = check_identity.verify_identity(CONFIG_V1, observed)
        self.assertEqual(code, 0)
        self.assertTrue(all(r["verdict"] == "PASS" for r in results))

    def test_firmware_out_of_range_fails_closed(self):
        observed = check_identity.emit_mock(CONFIG_V1)
        observed["modules"][0]["firmware"] = "9.9.9"  # chassis on motion path
        results, code = check_identity.verify_identity(CONFIG_V1, observed)
        self.assertEqual(code, 1)
        chassis = next(r for r in results if r["instance"] == "base")
        self.assertEqual(chassis["verdict"], "FAIL")
        self.assertTrue(chassis["motion_path"])

    def test_vendor_mismatch_fails(self):
        observed = check_identity.emit_mock(CONFIG_V1)
        observed["modules"][2]["vendor"] = "evil-corp"  # lidar: informational
        results, code = check_identity.verify_identity(CONFIG_V1, observed)
        lidar = next(r for r in results if r["instance"] == "nav_lidar")
        self.assertEqual(lidar["verdict"], "DEGRADED")
        self.assertEqual(code, 0)  # informational mismatch warns, does not block

    def test_undeclared_module_fails(self):
        observed = check_identity.emit_mock(CONFIG_V1)
        observed["modules"].append(
            {"instance": "rogue", "type": "com.valtoryn.chassis.differential",
             "vendor": "x", "product": "y", "firmware": "1.0.0"}
        )
        _, code = check_identity.verify_identity(CONFIG_V1, observed)
        self.assertEqual(code, 1)

    def test_missing_module_fails_on_motion_path(self):
        observed = check_identity.emit_mock(CONFIG_V1)
        observed["modules"] = [
            m for m in observed["modules"] if m["instance"] != "base"
        ]
        results, code = check_identity.verify_identity(CONFIG_V1, observed)
        self.assertEqual(code, 1)
        base = next(r for r in results if r["instance"] == "base")
        self.assertEqual(base["verdict"], "FAIL")


class TestVdaFactsheet(unittest.TestCase):
    def test_factsheet_identity_and_topics(self):
        cfg = yaml.safe_load(CONFIG_V1.read_text(encoding="utf-8"))
        mans = _manifests(CONFIG_V1)
        fs = exporters.vehicle_factsheet(cfg, mans, serial_number="SN-001")
        self.assertEqual(fs["documentType"], "valtoryn.vehicleFactsheet")
        self.assertEqual(fs["manufacturer"], "valtoryn")
        self.assertEqual(fs["serialNumber"], "SN-001")
        self.assertEqual(fs["variant"], "diff-v1")
        self.assertIn("vda5050/v3/valtoryn/SN-001/order", fs["topics"]["order"])
        self.assertEqual(len(fs["modules"]), 3)
        self.assertTrue(any("diff_drive_hw" in c for c in fs["capabilities"]))

    def test_factsheet_simulation_labelled(self):
        cfg = yaml.safe_load(CONFIG_V1.read_text(encoding="utf-8"))
        fs = exporters.vehicle_factsheet(cfg, _manifests(CONFIG_V1))
        self.assertEqual(fs["evidence"], "simulated")

    def test_v2_factsheet_has_two_lidars(self):
        cfg = yaml.safe_load(CONFIG_V2.read_text(encoding="utf-8"))
        fs = exporters.vehicle_factsheet(cfg, _manifests(CONFIG_V2))
        types = [m["type"] for m in fs["modules"]]
        self.assertEqual(types.count("com.valtoryn.sensor.lidar_2d"), 2)


class TestEvalRun(unittest.TestCase):
    def _write_log(self, rows: list[dict]) -> Path:
        f = tempfile.NamedTemporaryFile(
            "w", suffix=".jsonl", delete=False, encoding="utf-8"
        )
        for r in rows:
            f.write(json.dumps(r) + "\n")
        f.close()
        return Path(f.name)

    def test_metrics_perfect_tracking(self):
        rows = [
            {"t": i * 0.1, "gt_x": i, "gt_y": 0.0, "est_x": i, "est_y": 0.0,
             "gt_yaw": 0.0, "est_yaw": 0.0,
             "cmd_vx": 1.0, "act_vx": 1.0, "cmd_vyaw": 0.0, "act_vyaw": 0.0}
            for i in range(10)
        ]
        path = self._write_log(rows)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            eval_run.main([str(path), "--evidence", "E3"])
        report = json.loads(buf.getvalue())
        m = report["overall"]
        self.assertEqual(report["evidence"], "E3")
        self.assertEqual(m["position_rmse_m"], 0.0)
        self.assertEqual(m["vel_rmse_mps"], 0.0)
        self.assertEqual(m["samples"], 10)

    def test_metrics_detect_drift_and_payload_sensitivity(self):
        rows = []
        for i in range(20):
            payload = 0.0 if i < 10 else 50.0
            drift = 0.0 if i < 10 else 0.1 * (i - 10) / 10
            rows.append(
                {"t": i * 0.1, "gt_x": float(i), "gt_y": 0.0,
                 "est_x": float(i) + drift, "est_y": 0.0,
                 "payload_kg": payload,
                 "cmd_vx": 1.0, "act_vx": 1.0 + 0.05}
            )
        path = self._write_log(rows)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            eval_run.main([str(path), "--evidence", "E3"])
        report = json.loads(buf.getvalue())
        m = report["overall"]
        self.assertGreater(m["position_max_m"], 0.0)
        self.assertAlmostEqual(m["vel_rmse_mps"], 0.05, places=6)
        self.assertGreater(m["payload_sensitivity_m_per_kg"], 0.0)
        self.assertIn("0.0", m["payload_bins"])
        self.assertIn("50.0", m["payload_bins"])

    def test_floor_grouping(self):
        rows = [
            {"t": 0, "gt_x": 0, "gt_y": 0, "est_x": 0.01, "est_y": 0, "floor": "concrete"},
            {"t": 1, "gt_x": 1, "gt_y": 0, "est_x": 1.05, "est_y": 0, "floor": "asphalt"},
        ]
        path = self._write_log(rows)
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            eval_run.main([str(path), "--evidence", "E2"])
        report = json.loads(buf.getvalue())
        self.assertIn("concrete", report["overall"]["per_floor"])
        self.assertIn("asphalt", report["overall"]["per_floor"])

    def test_missing_pose_reports_null_not_nan(self):
        # A log without ground-truth pose cannot yield position metrics; the
        # report must stay strict JSON rather than emitting NaN.
        path = self._write_log([{"t": 0.0}])
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            eval_run.main([str(path), "--evidence", "E3"])
        report = json.loads(buf.getvalue(), parse_constant=_reject_constant)
        self.assertIsNone(report["overall"]["position_rmse_m"])
        self.assertEqual(report["overall"]["samples"], 1)

    def test_non_object_log_line_is_rejected(self):
        with tempfile.NamedTemporaryFile(
            "w", suffix=".jsonl", delete=False, encoding="utf-8"
        ) as f:
            f.write("5\n")
        with self.assertRaises(SystemExit):
            eval_run.main([f.name, "--evidence", "E3"])

    def test_non_numeric_payload_is_rejected(self):
        path = self._write_log([{"t": 0, "payload_kg": "heavy"}])
        with self.assertRaises(SystemExit):
            eval_run.main([str(path), "--evidence", "E3"])

    def test_out_creates_parent_directory(self):
        path = self._write_log([
            {"t": 0, "gt_x": 0.0, "gt_y": 0.0, "est_x": 0.0, "est_y": 0.0}
        ])
        with tempfile.TemporaryDirectory() as tmp:
            out = Path(tmp) / "nested" / "metrics.json"
            with contextlib.redirect_stdout(io.StringIO()):
                eval_run.main([str(path), "--evidence", "E3", "--out", str(out)])
            report = json.loads(
                out.read_text(encoding="utf-8"), parse_constant=_reject_constant
            )
            self.assertEqual(report["evidence"], "E3")
            self.assertEqual(report["overall"]["position_rmse_m"], 0.0)


def _write_jsonl(rows: list[dict]) -> Path:
    f = tempfile.NamedTemporaryFile("w", suffix=".jsonl", delete=False, encoding="utf-8")
    for row in rows:
        f.write(json.dumps(row) + "\n")
    f.close()
    return Path(f.name)


class TestE4SitePilot(unittest.TestCase):
    """E4 site claims are fail-closed and never derived from simulation data."""

    def _missions(self, source: str, durations: list[float], wait: float = 0.0) -> list[dict]:
        return [
            {"task_id": f"task-{i}", "source": source, "duration_s": d,
             "success": True, "wait_s": wait, "deadlocks": 0}
            for i, d in enumerate(durations)
        ]

    def test_matching_logs_produce_e4_claim(self):
        site = self._missions("site", [100.0, 102.0, 101.0])
        sim = self._missions("simulated", [101.0, 101.0, 100.0])
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertTrue(report["claim_allowed"], report["claim_blockers"])
        self.assertEqual(report["verdict"], "match")
        self.assertAlmostEqual(report["kpis"]["duration_s"]["site"]["mean"], 101.0)
        self.assertTrue(report["kpis"]["success"]["intervals_overlap"])
        self.assertEqual(report["paired"]["paired_groups"], 3)
        self.assertTrue(report["paired"]["duration_s_delta"]["spans_zero"])

    def test_simulation_log_in_site_slot_is_refused(self):
        site = self._missions("simulated", [100.0, 101.0])
        sim = self._missions("simulated", [100.0, 101.0])
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertFalse(report["claim_allowed"])
        self.assertNotIn("kpis", report)
        self.assertTrue(any("labelled 'simulated'" in b for b in report["claim_blockers"]))

    def test_sim_log_in_site_slot_is_refused(self):
        site = self._missions("sim", [100.0])
        sim = self._missions("sim", [100.0])
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertFalse(report["claim_allowed"])

    def test_missing_safety_case_is_refused(self):
        site = self._missions("site", [100.0, 101.0])
        sim = self._missions("sim", [100.0, 101.0])
        report = site_pilot_eval.evaluate(site, sim, evidence="E4")
        self.assertFalse(report["claim_allowed"])
        self.assertTrue(any("safety-case" in b for b in report["claim_blockers"]))

    def test_lower_evidence_level_is_refused(self):
        site = self._missions("site", [100.0, 101.0])
        sim = self._missions("sim", [100.0, 101.0])
        report = site_pilot_eval.evaluate(site, sim, evidence="E3", safety_case="SC-001")
        self.assertFalse(report["claim_allowed"])
        self.assertTrue(any("E3" in b for b in report["claim_blockers"]))

    def test_divergence_is_reported_not_hidden(self):
        site = self._missions("site", [300.0, 305.0, 310.0])
        sim = self._missions("sim", [100.0, 101.0, 99.0])
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertTrue(report["claim_allowed"])
        self.assertEqual(report["verdict"], "divergent")
        self.assertFalse(report["kpis"]["duration_s"]["intervals_overlap"])
        self.assertFalse(report["paired"]["duration_s_delta"]["spans_zero"])

    def test_duplicate_mission_keys_are_refused(self):
        site = self._missions("site", [100.0, 100.0])
        site.append(dict(site[0]))
        sim = [self._missions("sim", [100.0])[0]]
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertFalse(report["claim_allowed"])
        self.assertTrue(any("duplicate" in b for b in report["claim_blockers"]))

    def test_paired_deltas_need_shared_tasks(self):
        site = self._missions("site", [100.0, 100.0])
        sim = [{"task_id": "other-task", "source": "sim", "duration_s": 100.0,
                "success": True}]
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertEqual(report["paired"]["paired_groups"], 0)
        self.assertNotIn("duration_s_delta", report["paired"])

    def _repeated(self, source: str, offsets: dict[str, float], repeats: int) -> list[dict]:
        return [
            {"task_id": task, "robot": "amr01", "run": run, "source": source,
             "duration_s": 100.0 + offset + run, "success": True}
            for task, offset in offsets.items()
            for run in range(repeats)
        ]

    def test_repeated_runs_are_representable(self):
        site = self._repeated("site", {"t1": 0.0, "t2": 5.0}, repeats=3)
        sim = self._repeated("sim", {"t1": 0.0, "t2": 5.0}, repeats=3)
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertTrue(report["claim_allowed"], report["claim_blockers"])
        self.assertEqual(report["paired"]["paired_groups"], 2)
        self.assertEqual(report["paired"]["repeats_per_group"]["site"], {"min": 3, "max": 3})
        self.assertEqual(report["paired"]["repeats_per_group"]["sim"], {"min": 3, "max": 3})
        self.assertTrue(report["paired"]["duration_s_delta"]["spans_zero"])
        self.assertEqual(report["verdict"], "match")

    def test_paired_difference_overrides_overlapping_intervals(self):
        # Wide repeat spread makes the marginal intervals overlap, but every
        # paired task differs by exactly 5 s, so the comparison is divergent.
        site = self._repeated("site", {"t1": 0.0, "t2": 20.0}, repeats=2)
        sim = [dict(r, source="sim", duration_s=r["duration_s"] - 5.0)
               for r in site]
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertTrue(report["kpis"]["duration_s"]["intervals_overlap"])
        self.assertFalse(report["paired"]["duration_s_delta"]["spans_zero"])
        self.assertEqual(report["verdict"], "divergent")
        self.assertTrue(any("paired duration_s_delta" in r for r in report["verdict_reasons"]))

    def test_one_repeat_per_task_is_insufficient_data(self):
        site = self._repeated("site", {"t1": 0.0}, repeats=1)
        sim = self._repeated("sim", {"t1": 2.0}, repeats=1)
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertTrue(report["claim_allowed"])
        self.assertEqual(report["verdict"], "insufficient_data")
        self.assertTrue(any("two repeats" in r for r in report["verdict_reasons"]))

    def test_non_object_record_is_rejected(self):
        path = _write_jsonl([5])
        with self.assertRaises(SystemExit):
            site_pilot_eval.load_jsonl(str(path))

    def test_non_finite_duration_is_rejected(self):
        # NaN parses as JSON in Python and compares False against every bound,
        # so without an explicit check it slips through the fail-closed gate
        # and poisons every KPI mean and interval.
        path = _write_jsonl([{"task_id": "t", "source": "site",
                              "duration_s": float("nan"), "success": True}])
        with self.assertRaises(SystemExit):
            site_pilot_eval.load_jsonl(str(path))

    def test_evaluate_refuses_non_finite_without_loader(self):
        site = [{"task_id": "t", "source": "site", "duration_s": float("nan"),
                 "success": True}]
        sim = [{"task_id": "t", "source": "sim", "duration_s": 1.0,
                "success": True}]
        report = site_pilot_eval.evaluate(site, sim, evidence="E4", safety_case="SC-001")
        self.assertFalse(report["claim_allowed"])
        self.assertNotIn("kpis", report)
        self.assertTrue(any("non-finite" in b for b in report["claim_blockers"]))

    def test_invalid_run_index_rejected(self):
        for bad_run in (-1, 1.5, "0"):
            path = _write_jsonl([{"task_id": "t", "source": "site", "run": bad_run,
                                  "duration_s": 1.0, "success": True}])
            with self.assertRaises(SystemExit):
                site_pilot_eval.load_jsonl(str(path))

    def test_cli_exit_codes_and_schema_errors(self):
        site = _write_jsonl(self._missions("site", [100.0, 101.0]))
        sim = _write_jsonl(self._missions("sim", [100.0, 101.0]))
        buf = io.StringIO()
        with contextlib.redirect_stdout(buf):
            code = site_pilot_eval.main([str(site), "--sim", str(sim),
                                         "--evidence", "E4"])
        self.assertEqual(code, 2)  # no safety-case reference
        with contextlib.redirect_stdout(io.StringIO()):
            code = site_pilot_eval.main([str(site), "--sim", str(sim),
                                         "--evidence", "E4",
                                         "--safety-case", "SC-001"])
        self.assertEqual(code, 0)

        bad = _write_jsonl([{"task_id": "t", "source": "site", "duration_s": 1.0}])
        with self.assertRaises(SystemExit):
            site_pilot_eval.load_jsonl(str(bad))


if __name__ == "__main__":
    unittest.main()
