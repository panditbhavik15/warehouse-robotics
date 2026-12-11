"""Tests for the E4 site-pilot readiness gate (issue #22, SP-G1).

The gate must refuse a pilot on incomplete evidence or outside the E3-validated
domain, and must never claim the safety case itself was verified.
"""

from __future__ import annotations

import copy
import io
import json
import sys
import tempfile
import unittest
from contextlib import redirect_stdout
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "tools"))

import site_pilot_readiness as spr  # noqa: E402

TEMPLATE = ROOT / "config" / "e4" / "site-pilot-template.yaml"


def _e3_report(status: str = "pass", tool: str = "e3_campaign",
               evidence: str = "E3") -> dict:
    return {
        "tool": tool,
        "evidence": evidence,
        "status": status,
        "domain": {
            "floors": ["concrete", "epoxy"],
            "payloads_kg": [0.0, 25.0, 50.0],
            "speeds_mps": [0.3, 0.6],
        },
    }


def _record(tmp: Path, e3: dict | None = None, **overrides) -> dict:
    e3_path = tmp / "e3_campaign.json"
    e3_path.write_text(json.dumps(e3 if e3 is not None else _e3_report()), encoding="utf-8")
    record = {
        "schema_version": "1.0.0",
        "pilot_id": "pilot-unit-test",
        "site": "warehouse-A",
        "phase5_closure": "phase5-closure-2026-12",
        "e3_report": str(e3_path),
        "site_agreement": "agreement-2026-12",
        "safety_case": "iso-3691-4-case-ref",
        "site_survey": "survey-2026-12",
        "logging_plan": "both logs JSONL per SITE_PILOT section 3",
        "domain": {
            "floors": ["concrete", "epoxy"],
            "max_payload_kg": 50,
            "max_speed_mps": 0.6,
        },
        "task_mix": [
            {"class": "pick_drop", "missions": 4, "repeats": 5},
            {"class": "aisle_transit", "missions": 3, "repeats": 5},
            {"class": "cross_aisle", "missions": 3, "repeats": 5},
        ],
    }
    record.update(overrides)
    return record


def _checks(report: dict, cid: str) -> dict:
    return next(c for c in report["checks"] if c["id"] == cid)


class RecordValidationTest(unittest.TestCase):
    def test_template_is_structurally_valid(self):
        self.assertEqual(spr.validate_record(spr.load_record(TEMPLATE)), [])

    def test_duplicate_floors_are_rejected(self):
        record = copy.deepcopy(spr.load_record(TEMPLATE))
        record["domain"]["floors"] = ["concrete", "concrete"]
        self.assertTrue(any("duplicates" in e for e in spr._semantic_errors(record)))

    def test_duplicate_task_classes_are_rejected(self):
        record = copy.deepcopy(spr.load_record(TEMPLATE))
        record["task_mix"][1]["class"] = record["task_mix"][0]["class"]
        self.assertTrue(any("duplicate task classes" in e for e in spr._semantic_errors(record)))

    def test_validate_only_cli(self):
        buf = io.StringIO()
        with redirect_stdout(buf):
            code = spr.main([str(TEMPLATE), "--validate-only"])
        self.assertEqual(code, 0, buf.getvalue())
        self.assertIn("valid readiness record", buf.getvalue())


class ReadinessTest(unittest.TestCase):
    def test_complete_record_on_a_passing_e3_is_ready(self):
        with tempfile.TemporaryDirectory() as tmp:
            report, code, lines = spr.evaluate(_record(Path(tmp)))
            self.assertEqual(code, 0, lines)
            self.assertEqual(report["status"], "ready")
            self.assertTrue(all(c["status"] == "pass" for c in report["checks"]),
                            report["checks"])
            self.assertEqual(report["warnings"], [])

    def test_template_is_blocked_by_placeholders(self):
        report, code, lines = spr.evaluate(spr.load_record(TEMPLATE))
        self.assertEqual(code, 2)
        self.assertEqual(report["status"], "blocked")
        self.assertTrue(any("placeholder" in line for line in lines), lines)
        self.assertTrue(any(c["id"] == "SP-2a" for c in report["checks"]) is False,
                        "a placeholder E3 path must not be opened")

    def test_unmeasured_e3_campaign_blocks_the_pilot(self):
        with tempfile.TemporaryDirectory() as tmp:
            report, code, lines = spr.evaluate(
                _record(Path(tmp), e3=_e3_report(status="thresholds_unmeasured"))
            )
            self.assertEqual(code, 2)
            self.assertEqual(_checks(report, "SP-2a")["status"], "blocked")
            self.assertTrue(any("SP-2a" in line for line in lines), lines)

    def test_missing_e3_report_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp))
            Path(record["e3_report"]).unlink()
            report, code, _ = spr.evaluate(record)
            self.assertEqual(code, 2)
            self.assertEqual(_checks(report, "DOM-0")["status"], "blocked")

    def test_wrong_report_type_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            for kwargs in ({"tool": "eval_run"}, {"evidence": "E1"}):
                report, code, _ = spr.evaluate(_record(Path(tmp), e3=_e3_report(**kwargs)))
                self.assertEqual(code, 2, kwargs)
                self.assertEqual(_checks(report, "DOM-0")["status"], "blocked", kwargs)

    def test_floor_outside_the_e3_domain_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp))
            record["domain"]["floors"] = ["concrete", "expansion_joint"]
            report, code, _ = spr.evaluate(record)
            self.assertEqual(code, 2)
            detail = _checks(report, "DOM-1")["detail"]
            self.assertIn("expansion_joint", detail)

    def test_payload_above_the_e3_domain_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp))
            record["domain"]["max_payload_kg"] = 75
            report, code, _ = spr.evaluate(record)
            self.assertEqual(code, 2)
            self.assertEqual(_checks(report, "DOM-2")["status"], "blocked")

    def test_speed_above_the_e3_domain_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp))
            record["domain"]["max_speed_mps"] = 1.0
            report, code, _ = spr.evaluate(record)
            self.assertEqual(code, 2)
            self.assertEqual(_checks(report, "DOM-3")["status"], "blocked")

    def test_small_task_mix_is_a_warning_not_a_blocker(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp))
            record["task_mix"] = [{"class": "pick_drop", "missions": 2, "repeats": 3}]
            report, code, _ = spr.evaluate(record)
            self.assertEqual(code, 0)
            self.assertEqual(report["status"], "ready")
            self.assertEqual(len(report["warnings"]), 3, report["warnings"])

    def test_e3_report_without_domain_blocks(self):
        with tempfile.TemporaryDirectory() as tmp:
            e3 = _e3_report()
            e3["domain"] = {}
            report, code, _ = spr.evaluate(_record(Path(tmp), e3=e3))
            self.assertEqual(code, 2)
            self.assertEqual(_checks(report, "DOM-2")["status"], "blocked")
            self.assertEqual(_checks(report, "DOM-3")["status"], "blocked")

    def test_report_is_deterministic_and_strict_json(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp))
            first, _, _ = spr.evaluate(record)
            second, _, _ = spr.evaluate(record)
            self.assertEqual(json.dumps(first, sort_keys=True), json.dumps(second, sort_keys=True))
            json.dumps(first, allow_nan=False)

    def test_cli_blocked_exits_two(self):
        with tempfile.TemporaryDirectory() as tmp:
            record = _record(Path(tmp), e3=_e3_report(status="thresholds_unmeasured"))
            path = Path(tmp) / "record.yaml"
            path.write_text(yaml.safe_dump(record), encoding="utf-8")
            buf = io.StringIO()
            with redirect_stdout(buf):
                code = spr.main([str(path)])
            self.assertEqual(code, 2, buf.getvalue())
            self.assertIn("status: blocked", buf.getvalue())

    def test_note_never_claims_safety_verification(self):
        with tempfile.TemporaryDirectory() as tmp:
            report, _, _ = spr.evaluate(_record(Path(tmp)))
            self.assertIn("cannot verify", report["note"])


if __name__ == "__main__":
    unittest.main()
