#!/usr/bin/env python3
"""E4 site-pilot readiness gate (issue #22, SITE_PILOT.md SP-G1).

``docs/engineering/SITE_PILOT.md`` says a pilot "does not start" if any of its
six prerequisites is missing, and that E4 claims are limited to the validated
domain. Both statements were prose only. This tool makes SP-G1 executable: it
checks the recorded prerequisites, then checks that the site conditions fall
inside the domain the E3 campaign actually validated.

It cannot verify the safety case, the site agreement, or anything physical. It
checks that the owner has supplied a reference and that the evidence package is
internally consistent; the safety-case judgement stays with that workstream.

Blocked (exit 2) when:

* any of SP-1..SP-6 is missing or still a ``<placeholder>``;
* the E3 report is absent, is not an ``e3_campaign`` report, is not labelled E3,
  or is not a ``pass`` — an E3 campaign that ended ``thresholds_unmeasured``
  (the current state, issue #23) cannot support a pilot;
* the site uses a floor the E3 campaign did not test, or a payload/speed above
  the E3-validated maximum.

Exit status: 0 ready, 1 invalid record, 2 blocked.

Usage::

    python tools/site_pilot_readiness.py pilot.yaml --out generated/readiness.json
    python tools/site_pilot_readiness.py config/e4/site-pilot-template.yaml --validate-only
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
SCHEMA_PATH = ROOT / "schemas" / "site-pilot-conditions.schema.json"

PREREQUISITES = (
    ("SP-1", "phase5_closure", "Phase 5 closure record"),
    ("SP-2", "e3_report", "E3 vehicle validation for this variant"),
    ("SP-3", "site_agreement", "signed site agreement"),
    ("SP-4", "safety_case", "ISO 3691-4 safety-case reference"),
    ("SP-5", "site_survey", "site survey"),
    ("SP-6", "logging_plan", "logging plan for both logs"),
)


def load_record(path: Path) -> dict:
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise SystemExit(f"{path}: record must be a mapping")
    return data


def _semantic_errors(record: dict) -> list[str]:
    errors: list[str] = []
    domain = record.get("domain") or {}
    floors = domain.get("floors")
    if isinstance(floors, list):
        if len(set(map(str, floors))) != len(floors):
            errors.append("domain.floors contains duplicates")
        if any(not str(f).strip() for f in floors):
            errors.append("domain.floors contains an empty label")

    mix = record.get("task_mix")
    if isinstance(mix, list):
        classes = [str(item.get("class")) for item in mix if isinstance(item, dict)]
        if len(set(classes)) != len(classes):
            errors.append("task_mix contains duplicate task classes")
    return errors


def validate_record(record: dict) -> list[str]:
    """Structural validity of the readiness record itself."""
    errors: list[str] = []
    try:
        import jsonschema
    except ImportError:
        jsonschema = None
    if jsonschema is not None:
        schema = json.loads(SCHEMA_PATH.read_text(encoding="utf-8"))
        validator = jsonschema.Draft202012Validator(schema)
        for err in sorted(validator.iter_errors(record), key=lambda e: list(e.path)):
            path = "/".join(str(p) for p in err.path) or "<root>"
            errors.append(f"schema: {path}: {err.message}")
    errors += _semantic_errors(record)
    return errors


def _is_placeholder(value) -> bool:
    text = str(value or "").strip()
    return not text or text.startswith("<") or "TEMPLATE" in text


def _load_e3_report(path: Path) -> tuple[dict | None, str | None]:
    if not path.exists():
        return None, f"E3 report not found: {path}"
    try:
        report = json.loads(path.read_text(encoding="utf-8"))
    except json.JSONDecodeError as exc:
        return None, f"E3 report is not valid JSON: {exc}"
    if not isinstance(report, dict):
        return None, "E3 report is not a JSON object"
    return report, None


def evaluate(record: dict) -> tuple[dict, int, list[str]]:
    """Check readiness. Returns (report, exit_code, printed lines)."""
    checks: list[dict] = []
    lines: list[str] = []

    def add(cid: str, ok: bool, detail: str) -> None:
        checks.append({"id": cid, "status": "pass" if ok else "blocked", "detail": detail})
        if not ok:
            lines.append(f"BLOCK {cid}: {detail}")

    for cid, field, label in PREREQUISITES:
        value = record.get(field)
        if _is_placeholder(value):
            add(cid, False, f"{label} is missing or still a placeholder ({field})")
        else:
            add(cid, True, f"{label}: {value}")

    report_path = Path(str(record.get("e3_report") or ""))
    e3, load_error = (None, None)
    if not _is_placeholder(report_path):
        e3, load_error = _load_e3_report(report_path)

    e3_summary: dict = {"path": str(report_path)}
    if load_error or e3 is None:
        add("DOM-0", False, load_error or "E3 report unavailable")
    else:
        e3_summary.update(
            {
                "tool": e3.get("tool"),
                "evidence": e3.get("evidence"),
                "status": e3.get("status"),
                "domain": e3.get("domain"),
            }
        )
        ok = e3.get("tool") == "e3_campaign" and e3.get("evidence") == "E3"
        add(
            "DOM-0",
            ok,
            "E3 report is an e3_campaign report labelled E3"
            if ok
            else f"unexpected report (tool={e3.get('tool')!r}, evidence={e3.get('evidence')!r})",
        )
        status = e3.get("status")
        add(
            "SP-2a",
            status == "pass",
            "E3 campaign status is pass"
            if status == "pass"
            else f"E3 campaign status is {status!r}; SP-2 needs a completed validation, "
            "not an incomplete or unmeasured campaign",
        )

        e3_domain = e3.get("domain") if isinstance(e3.get("domain"), dict) else {}
        site_domain = record.get("domain") or {}
        e3_floors = {str(f) for f in (e3_domain.get("floors") or [])}
        site_floors = {str(f) for f in (site_domain.get("floors") or [])}
        untested = sorted(site_floors - e3_floors)
        add(
            "DOM-1",
            not untested,
            "site floors are inside the E3 domain"
            if not untested
            else f"site floor(s) not validated at E3: {', '.join(untested) or '<none recorded>'}",
        )

        e3_payloads = [float(p) for p in (e3_domain.get("payloads_kg") or [])]
        site_payload = float(site_domain.get("max_payload_kg") or 0.0)
        add(
            "DOM-2",
            bool(e3_payloads) and site_payload <= max(e3_payloads),
            f"site payload {site_payload:g} kg <= E3 maximum {max(e3_payloads):g} kg"
            if e3_payloads and site_payload <= max(e3_payloads)
            else f"site payload {site_payload:g} kg exceeds the E3-validated maximum "
            f"{max(e3_payloads):g} kg" if e3_payloads else "E3 report records no payload levels",
        )

        e3_speeds = [float(s) for s in (e3_domain.get("speeds_mps") or [])]
        site_speed = float(site_domain.get("max_speed_mps") or 0.0)
        add(
            "DOM-3",
            bool(e3_speeds) and site_speed <= max(e3_speeds),
            f"site speed {site_speed:g} m/s <= E3 maximum {max(e3_speeds):g} m/s"
            if e3_speeds and site_speed <= max(e3_speeds)
            else f"site speed {site_speed:g} m/s exceeds the E3-validated maximum "
            f"{max(e3_speeds):g} m/s" if e3_speeds else "E3 report records no speed points",
        )

    mix = record.get("task_mix") or []
    classes = len(mix)
    missions = sum(int(item.get("missions", 0)) for item in mix)
    repeats = min((int(item.get("repeats", 0)) for item in mix), default=0)
    warnings = []
    if classes < 3:
        warnings.append(f"{classes} task class(es); E4-T5 proposes at least 3")
    if missions < 10:
        warnings.append(f"{missions} paired mission(s); E4-T5 proposes at least 10")
    if repeats < 5:
        warnings.append(f"fewest repeats per class is {repeats}; E4-T5 proposes at least 5")

    blocked = any(c["status"] == "blocked" for c in checks)
    report = {
        "tool": "site_pilot_readiness",
        "pilot_id": record.get("pilot_id"),
        "site": record.get("site"),
        "status": "blocked" if blocked else "ready",
        "checks": checks,
        "warnings": warnings,
        "e3": e3_summary,
        "domain": record.get("domain"),
        "task_mix": {
            "classes": classes,
            "missions": missions,
            "min_repeats": repeats,
        },
        "note": (
            "Ready means the recorded evidence package is complete and in-domain. It is "
            "not a safety judgement: SP-4 is a reference supplied by the safety-case "
            "workstream, and this tool cannot verify it."
        ),
    }
    return report, (2 if blocked else 0), lines


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("record", type=Path, help="site-pilot readiness record YAML")
    parser.add_argument("--out", type=Path, help="write the readiness report here (default stdout)")
    parser.add_argument("--validate-only", action="store_true",
                        help="validate the record structure and stop")
    args = parser.parse_args(argv)

    record = load_record(args.record)
    errors = validate_record(record)
    if errors:
        for err in errors:
            print("ERROR:  ", err)
        print(f"{len(errors)} error(s)")
        return 1
    if args.validate_only:
        print(f"{args.record}: valid readiness record ({record.get('pilot_id')}); nothing evaluated")
        return 0

    report, code, lines = evaluate(record)
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
        print(f"wrote {args.out}")
    else:
        print(text)
    for line in lines:
        print(line)
    for warning in report["warnings"]:
        print("WARNING:", warning)
    print(f"status: {report['status']}")
    return code


if __name__ == "__main__":
    sys.exit(main())
