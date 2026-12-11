#!/usr/bin/env python3
"""E3 vehicle-validation campaign runner (issue #21, protocol VS-1).

``tools/eval_run.py`` computes metrics for one log. A physical E3 campaign is
a *matrix* of conditions — floor type, payload, speed, manoeuvre — each
repeated several times, and the acceptance rule in
``docs/engineering/E3_THRESHOLD_PROTOCOL.md`` is stated over the repeats, not
over a single run. This tool executes that procedure on an already-recorded
campaign: it validates the manifest, refuses logs that cannot be E3 evidence,
aggregates each condition with a one-sided 95% Student-t bound, and compares
the bound against the F-dimension threshold registry.

It does not record data and it cannot make a campaign exist. With no hardware
logs and no measured thresholds it produces a report whose status is
``thresholds_unmeasured``, which is the honest description of the repository's
current state.

Refusal rules (exit 2):

* a log containing ``"synthetic": true`` records — generated logs are E0/E1
  tooling fixtures and can never be labelled E3;
* a record whose ``floor`` or ``payload_kg`` contradicts its condition, or a
  log whose timestamps are missing or go backwards;
* a condition with fewer than ``--min-runs`` repeats (default 5, protocol
  section 5), or a checksum mismatch when one is declared;
* any applied threshold that is not ``MEASURED`` in the registry (issue #23).

Exit status: 0 every applied measured threshold met, 1 a measured threshold was
breached, 2 refused or incomplete.

Usage::

    python tools/e3_campaign.py campaign.yaml --out generated/e3_campaign.json
    python tools/e3_campaign.py config/e3/campaign-template.yaml --validate-only
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import statistics
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))

import eval_run  # noqa: E402

SCHEMA_PATH = ROOT / "schemas" / "e3-campaign.schema.json"
DEFAULT_THRESHOLDS = ROOT / "config" / "thresholds" / "f-dimensions.yaml"

# One-sided 95% Student-t quantiles, df 1..30. Beyond 30 the normal value is
# used; the protocol caps N at 30 (raise N or narrow the domain instead).
_T95 = {
    1: 6.314, 2: 2.920, 3: 2.353, 4: 2.132, 5: 2.015, 6: 1.943, 7: 1.895,
    8: 1.860, 9: 1.833, 10: 1.812, 11: 1.796, 12: 1.782, 13: 1.771, 14: 1.761,
    15: 1.753, 16: 1.746, 17: 1.740, 18: 1.734, 19: 1.729, 20: 1.725,
    21: 1.721, 22: 1.717, 23: 1.714, 24: 1.711, 25: 1.708, 26: 1.706,
    27: 1.703, 28: 1.701, 29: 1.699, 30: 1.697,
}
_Z95 = 1.645
SITE_ONLY_FIELDS = {
    "success_rate", "wait_s_mean", "deadlocks_per_100",
    "paired_duration_delta_s", "paired_missions",
}


def t95(df: int) -> float:
    """One-sided 95% Student-t multiplier for ``df`` degrees of freedom."""
    if df <= 0:
        raise ValueError("degrees of freedom must be positive")
    return _T95.get(df, _Z95)


def load_manifest(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise SystemExit(f"{path}: manifest must be a mapping")
    return data


def _semantic_errors(manifest: dict) -> list[str]:
    errors: list[str] = []
    conditions = manifest.get("conditions")
    if not isinstance(conditions, list) or not conditions:
        return ["manifest has no 'conditions' list"]

    run_paths: set[str] = set()
    seen_ids: set[str] = set()
    seen_pairs: set[tuple[str, int]] = set()
    payloads, floors = set(), set()
    for cond in conditions:
        if not isinstance(cond, dict):
            errors.append("condition is not a mapping")
            continue
        cid = str(cond.get("id", ""))
        if cid in seen_ids:
            errors.append(f"duplicate condition id {cid!r}")
        seen_ids.add(cid)
        payloads.add(cond.get("payload_kg"))
        floors.add(str(cond.get("floor")))
        runs = cond.get("runs")
        if not isinstance(runs, list) or not runs:
            errors.append(f"{cid}: no runs")
            continue
        for run in runs:
            if not isinstance(run, dict):
                errors.append(f"{cid}: run entry is not a mapping")
                continue
            index = run.get("run")
            key = (cid, index if isinstance(index, int) else -1)
            if key in seen_pairs:
                errors.append(f"{cid}: duplicate run index {index!r}")
            seen_pairs.add(key)
            path = str(run.get("path") or "")
            if not path:
                errors.append(f"{cid}: run {index!r} has no path")
            elif path in run_paths:
                errors.append(f"{cid}: log {path!r} is listed twice")
            run_paths.add(path)

    if not manifest.get("ground_truth", {}).get("reference"):
        errors.append("ground_truth.reference is required (VS-2)")
    return errors


def _semantic_warnings(manifest: dict) -> list[str]:
    """Conditions that narrow the validated domain but do not invalidate it."""
    warnings: list[str] = []
    conditions = manifest.get("conditions")
    if not isinstance(conditions, list) or not conditions:
        return warnings
    payloads = {c.get("payload_kg") for c in conditions if isinstance(c, dict)}
    floors = {str(c.get("floor")) for c in conditions if isinstance(c, dict)}
    if len(payloads) < 2:
        warnings.append(
            "campaign uses a single payload level: F9 payload sensitivity cannot be "
            "estimated, so the validated domain covers only that payload"
        )
    if len(floors) < 2:
        warnings.append(
            "campaign uses a single floor type: per-floor comparison (F18/F4) is not "
            "available, so the validated domain covers only that floor"
        )
    return warnings


def validate_manifest(manifest: dict) -> list[str]:
    """Errors that make a manifest invalid; see manifest_warnings for narrowing."""
    errors: list[str] = []
    try:
        import jsonschema
    except ImportError:
        jsonschema = None
    if jsonschema is not None:
        schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        validator = jsonschema.Draft202012Validator(schema)
        for err in sorted(validator.iter_errors(manifest), key=lambda e: list(e.path)):
            path = "/".join(str(p) for p in err.path) or "<root>"
            errors.append(f"schema: {path}: {err.message}")
    errors += _semantic_errors(manifest)
    return errors


def manifest_warnings(manifest: dict) -> list[str]:
    """Valid but narrow: printed, never treated as an error."""
    return _semantic_warnings(manifest)


def _sha256(path: Path) -> str:
    return "sha256:" + hashlib.sha256(path.read_bytes()).hexdigest()


def _check_log(path: Path, condition: dict) -> tuple[list[dict], list[str]]:
    """Load one run log and refuse anything that cannot be E3 hardware evidence."""
    problems: list[str] = []
    if not path.exists():
        return [], [f"{condition['id']}: log not found: {path}"]
    try:
        samples = eval_run.load_jsonl(str(path))
    except SystemExit as exc:
        return [], [f"{condition['id']}: {exc}"]
    if not samples:
        return [], [f"{condition['id']}: {path} is empty"]

    for i, sample in enumerate(samples, 1):
        if sample.get("synthetic") is True:
            return [], [
                f"{condition['id']}: {path} contains synthetic records (line {i}); "
                "generated logs are E0/E1 fixtures and cannot be E3"
            ]
        if "floor" in sample and str(sample["floor"]) != str(condition["floor"]):
            problems.append(
                f"{condition['id']}: {path} line {i} floor={sample['floor']!r} "
                f"but the condition says {condition['floor']!r}"
            )
        if "payload_kg" in sample and not math.isclose(
            float(sample["payload_kg"]), float(condition["payload_kg"]), abs_tol=1e-6
        ):
            problems.append(
                f"{condition['id']}: {path} line {i} payload_kg={sample['payload_kg']} "
                f"but the condition says {condition['payload_kg']}"
            )

    times = [sample.get("t") for sample in samples]
    if any(not isinstance(t, (int, float)) or isinstance(t, bool) for t in times):
        problems.append(f"{condition['id']}: {path} has records without a numeric timestamp")
    elif any(b < a for a, b in zip(times, times[1:])):
        problems.append(f"{condition['id']}: {path} timestamps go backwards")
    return samples, problems


def _scalar_metrics(metrics: dict) -> dict[str, float]:
    out = {
        key: float(value)
        for key, value in metrics.items()
        if isinstance(value, (int, float))
        and not isinstance(value, bool)
        and key != "samples"
    }
    per_floor = metrics.get("per_floor")
    if isinstance(per_floor, dict):
        values = [
            m["position_rmse_m"]
            for m in per_floor.values()
            if isinstance(m, dict) and isinstance(m.get("position_rmse_m"), (int, float))
        ]
        if len(values) >= 2:
            out["per_floor_spread_m"] = max(values) - min(values)
    return out


def aggregate(run_metrics: list[dict[str, float]]) -> dict[str, dict]:
    """Per-metric mean, spread and one-sided 95% bound over the repeats."""
    fields = sorted({field for metrics in run_metrics for field in metrics})
    out: dict[str, dict] = {}
    for field in fields:
        values = [m[field] for m in run_metrics if field in m]
        if not values:
            continue
        n = len(values)
        mean = statistics.fmean(values)
        if n < 2:
            out[field] = {"n": n, "mean": mean, "stdev": None, "upper95": None, "lower95": None}
            continue
        sd = statistics.stdev(values)
        half = t95(n - 1) * sd / math.sqrt(n)
        out[field] = {
            "n": n,
            "mean": mean,
            "stdev": sd,
            "upper95": mean + half,
            "lower95": mean - half,
        }
    return out


def _load_threshold_rows(path: Path) -> list[dict]:
    data = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
    rows = data.get("rows") if isinstance(data, dict) else None
    return rows if isinstance(rows, list) else []


def evaluate(
    manifest: dict,
    min_runs: int = 5,
    thresholds_path: Path = DEFAULT_THRESHOLDS,
) -> tuple[dict, int, list[str]]:
    """Run the campaign procedure. Returns (report, exit_code, printed lines)."""
    lines: list[str] = []
    report: dict = {
        "tool": "e3_campaign",
        "campaign_id": manifest.get("campaign_id"),
        "robot": manifest.get("robot"),
        "variant": manifest.get("variant"),
        "ground_truth": manifest.get("ground_truth"),
        "evidence": "E3",
        "evidence_note": (
            "E3 requires hardware logs. This report is only as good as the logs it "
            "points at; generated logs are refused, not relabelled."
        ),
        "conditions": [],
        "status": None,
    }
    blockers: list[str] = []
    rows = _load_threshold_rows(thresholds_path)
    by_field: dict[str, list[dict]] = {}
    for row in rows:
        if isinstance(row, dict):
            by_field.setdefault(str(row.get("metric_field")), []).append(row)

    breaches = 0
    unmeasured = 0
    for condition in manifest.get("conditions", []):
        cid = condition["id"]
        run_metrics: list[dict[str, float]] = []
        for run in condition["runs"]:
            path = Path(run["path"])
            if run.get("checksum"):
                if not path.exists():
                    blockers.append(f"{cid}: log not found: {path}")
                    continue
                actual = _sha256(path)
                if actual != run["checksum"]:
                    blockers.append(
                        f"{cid}: checksum mismatch for {path} (declared {run['checksum']}, got {actual})"
                    )
                    continue
            samples, problems = _check_log(path, condition)
            blockers.extend(problems)
            if problems or not samples:
                continue
            run_metrics.append(_scalar_metrics(eval_run._metrics(samples)))

        entry = {
            "id": cid,
            "floor": condition["floor"],
            "payload_kg": condition["payload_kg"],
            "speed_mps": condition["speed_mps"],
            "manoeuvre": condition["manoeuvre"],
            "runs": len(run_metrics),
            "metrics": aggregate(run_metrics),
            "thresholds": [],
        }
        if len(run_metrics) < min_runs:
            blockers.append(
                f"{cid}: {len(run_metrics)} usable run(s), need at least {min_runs} "
                "(protocol section 5)"
            )

        for field, stats in entry["metrics"].items():
            if field in SITE_ONLY_FIELDS:
                continue
            for row in by_field.get(field, []):
                if row.get("status") != "MEASURED":
                    unmeasured += 1
                    entry["thresholds"].append(
                        {
                            "id": row.get("id"),
                            "field": field,
                            "status": row.get("status"),
                            "value": row.get("value"),
                            "comparator": row.get("comparator"),
                            "verdict": "unmeasured",
                        }
                    )
                    continue
                limit = float(row["value"])
                bound = stats["upper95"] if row.get("comparator") == "<=" else stats["lower95"]
                if bound is None:
                    entry["thresholds"].append(
                        {"id": row.get("id"), "field": field, "verdict": "insufficient_repeats"}
                    )
                    continue
                ok = bound <= limit if row.get("comparator") == "<=" else bound >= limit
                breaches += 0 if ok else 1
                entry["thresholds"].append(
                    {
                        "id": row.get("id"),
                        "field": field,
                        "status": "MEASURED",
                        "value": limit,
                        "comparator": row.get("comparator"),
                        "tested": round(bound, 9),
                        "verdict": "pass" if ok else "breach",
                    }
                )
        report["conditions"].append(entry)

    report["domain"] = {
        "floors": sorted({str(c["floor"]) for c in manifest.get("conditions", [])}),
        "payloads_kg": sorted({c["payload_kg"] for c in manifest.get("conditions", [])}),
        "speeds_mps": sorted({c["speed_mps"] for c in manifest.get("conditions", [])}),
        "manoeuvres": sorted({c["manoeuvre"] for c in manifest.get("conditions", [])}),
    }
    report["blockers"] = blockers

    if blockers:
        report["status"] = "incomplete"
        lines.extend(f"BLOCK {b}" for b in blockers)
        return report, 2, lines
    if unmeasured:
        report["status"] = "thresholds_unmeasured"
        lines.append(
            f"{unmeasured} threshold comparison(s) skipped: the registry row is not "
            "MEASURED, so no pass/fail claim is available (issue #23)"
        )
        return report, 2, lines
    if breaches:
        report["status"] = "breach"
        lines.append(f"{breaches} measured threshold(s) breached")
        return report, 1, lines
    if not any(entry["thresholds"] for entry in report["conditions"]):
        report["status"] = "no_threshold_match"
        lines.append("no registry metric matched the campaign metrics; nothing was scored")
        return report, 2, lines
    report["status"] = "pass"
    return report, 0, lines


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path, help="campaign manifest YAML")
    parser.add_argument("--out", type=Path, help="write the campaign report here (default stdout)")
    parser.add_argument("--min-runs", type=int, default=5,
                        help="minimum usable repeats per condition (default 5)")
    parser.add_argument("--thresholds", type=Path, default=DEFAULT_THRESHOLDS,
                        help="threshold registry to score against")
    parser.add_argument("--validate-only", action="store_true",
                        help="validate the manifest structure and stop (no logs read)")
    args = parser.parse_args(argv)

    manifest = load_manifest(args.manifest)
    warnings = manifest_warnings(manifest)
    for warning in warnings:
        print("WARNING:", warning)
    errors = validate_manifest(manifest)
    if errors:
        for err in errors:
            print("ERROR:  ", err)
        print(f"{len(errors)} error(s)")
        return 1
    if args.validate_only:
        print(
            f"{args.manifest}: valid manifest ({len(manifest['conditions'])} condition(s)); "
            "no logs read"
        )
        return 0

    report, code, lines = evaluate(manifest, min_runs=args.min_runs,
                                   thresholds_path=args.thresholds)
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
        print(f"wrote {args.out}")
    else:
        print(text)
    for line in lines:
        print(line)
    print(f"status: {report['status']}")
    return code


if __name__ == "__main__":
    sys.exit(main())
