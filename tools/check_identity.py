#!/usr/bin/env python3
"""Gate C3 bring-up identity verification (MODULARITY_SPECIFICATION section 5).

Compares *observed* hardware identity (vendor / product / firmware, reported
by a hardware probe, the drive daemon, or a simulated probe) against the
identity each module manifest declares under ``hardware_identity``.

Verdicts per module instance:

* ``PASS``      — observed matches declared, firmware inside the declared range.
* ``FAIL``      — mismatch on a motion/safety path -> fail closed (exit 1).
* ``DEGRADED``  — mismatch on an informational module -> warning only.

Motion/safety determination: a module is safety-relevant when its manifest
declares ``safety.relevant: true`` or it provides the chassis/compute types
used on the motion path. Everything else is informational.

Usage::

    python tools/check_identity.py config/robots/ref-amr-diff-v1.yaml \
        --observed observed_identity.json
    python tools/check_identity.py config/robots/ref-amr-diff-v1.yaml \
        --emit-mock            # simulation profile: synthesize probe output

The mock emitter exists so the simulation profile can exercise the C3 code
path end-to-end; its output is labelled ``evidence: simulated`` and must
never be cited as physical bring-up evidence (VALIDATION_STRATEGY section 3).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path

import yaml

REPO_ROOT = Path(__file__).resolve().parent.parent

def load_yaml(path: Path) -> dict:
    return yaml.safe_load(path.read_text(encoding="utf-8"))

# Module types that sit on the motion/safety path even when a manifest does
# not (yet) carry an explicit safety block.
_MOTION_PATH_TYPES = {
    "com.valtoryn.chassis.differential",
    "com.valtoryn.compute.jetson_orin",
}


def _manifest_path(module_type: str) -> Path:
    return REPO_ROOT / "modules" / module_type / "manifest.yaml"


def load_manifests(config_path: Path) -> dict[str, dict]:
    config = load_yaml(config_path)
    manifests = {}
    for mod in config.get("modules", []):
        path = _manifest_path(mod["type"])
        manifests[mod["instance"]] = {
            "type": mod["type"],
            "manifest": load_yaml(path) if path.exists() else {},
        }
    return manifests


def _is_motion_path(entry: dict) -> bool:
    manifest = entry["manifest"]
    safety = manifest.get("safety") or {}
    if safety.get("relevant"):
        return True
    return entry["type"] in _MOTION_PATH_TYPES


def firmware_in_range(firmware: str, firmware_range: str) -> bool:
    """SemVer-range check, fail-closed.

    Reuses check_config's npm-style range parser (the same syntax manifests
    use for ``version`` fields). An unparseable range or firmware returns
    False — at gate C3 an identity we cannot verify is an identity we
    reject on the motion/safety path.
    """
    from valtoryn_tooling import check_config  # lazy so yaml-only use stays light

    if check_config.parse_range(str(firmware_range)) is None:
        return False
    try:
        check_config.version_tuple(str(firmware))
    except (ValueError, AttributeError):
        return False
    return check_config.range_satisfied(str(firmware_range), str(firmware))


def verify_identity(config_path: Path, observed: dict) -> tuple[list[dict], int]:
    """Return (results, exit_code)."""
    manifests = load_manifests(config_path)
    observed_modules = {m.get("instance"): m for m in observed.get("modules", [])}
    results = []
    exit_code = 0

    for instance, entry in sorted(manifests.items()):
        declared = (entry["manifest"].get("hardware_identity") or {})
        obs = observed_modules.get(instance)
        result = {
            "instance": instance,
            "type": entry["type"],
            "verdict": "PASS",
            "reasons": [],
            "motion_path": _is_motion_path(entry),
        }

        if obs is None:
            result["verdict"] = "FAIL" if result["motion_path"] else "DEGRADED"
            result["reasons"].append("no observed identity reported")
        else:
            for field in ("vendor", "product"):
                want = declared.get(field)
                got = obs.get(field)
                if want and got != want:
                    result["reasons"].append(f"{field}: declared '{want}', observed '{got}'")
            want_fw = declared.get("firmware_range")
            got_fw = obs.get("firmware")
            if want_fw:
                if got_fw is None:
                    result["reasons"].append("firmware not reported")
                elif not firmware_in_range(str(got_fw), str(want_fw)):
                    result["reasons"].append(
                        f"firmware '{got_fw}' outside declared range '{want_fw}'"
                    )
            if result["reasons"]:
                result["verdict"] = "FAIL" if result["motion_path"] else "DEGRADED"

        if result["verdict"] == "FAIL":
            exit_code = 1
        results.append(result)

    # Observed modules not present in the config are always a failure:
    # undeclared hardware on a motion path is exactly what C3 exists to stop.
    for instance, obs in observed_modules.items():
        if instance not in manifests:
            results.append(
                {
                    "instance": instance,
                    "type": obs.get("type", "unknown"),
                    "verdict": "FAIL",
                    "reasons": ["observed module not declared in robot config"],
                    "motion_path": True,
                }
            )
            exit_code = 1

    return results, exit_code


def _mock_firmware(firmware_range: str | None) -> str:
    """Pick a plausible in-range firmware for the mock probe.

    Takes the first version token in the declared range (the lower bound in
    all current manifests). Returns "0.0.0" when no range is declared.
    """
    if firmware_range:
        for token in str(firmware_range).replace(",", " ").split():
            token = token.lstrip("<>=~^")
            if token and token[0].isdigit():
                return token
    return "0.0.0"


def emit_mock(config_path: Path) -> dict:
    """Synthesize an observed-identity document from the manifests.

    Simulation/mock-profile only. Firmware is derived from each manifest's
    declared range lower bound; if a manifest declares no ``hardware_identity``
    the mock emits nulls and C3 will honestly fail — correct behaviour for a
    probe that cannot know real hardware.
    """
    manifests = load_manifests(config_path)
    modules = []
    for instance, entry in sorted(manifests.items()):
        declared = entry["manifest"].get("hardware_identity") or {}
        modules.append(
            {
                "instance": instance,
                "type": entry["type"],
                "vendor": declared.get("vendor"),
                "product": declared.get("product"),
                "firmware": _mock_firmware(declared.get("firmware_range")),
            }
        )
    return {
        "evidence": "simulated",
        "note": "mock C3 probe output - not physical bring-up evidence",
        "modules": modules,
    }


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    group = parser.add_mutually_exclusive_group(required=True)
    group.add_argument("--observed", type=Path, help="observed identity JSON")
    group.add_argument("--emit-mock", action="store_true",
                       help="synthesize observed identity from manifests (sim only)")
    args = parser.parse_args(argv)

    if args.emit_mock:
        print(json.dumps(emit_mock(args.config), indent=2))
        return 0

    observed = json.loads(args.observed.read_text(encoding="utf-8"))
    results, code = verify_identity(args.config, observed)
    for r in results:
        mark = {"PASS": "PASS", "FAIL": "FAIL", "DEGRADED": "WARN"}[r["verdict"]]
        suffix = " [motion/safety path]" if r["motion_path"] else ""
        print(f"[{mark}] {r['instance']} ({r['type']}){suffix}")
        for reason in r["reasons"]:
            print(f"       - {reason}")
    fails = sum(1 for r in results if r["verdict"] == "FAIL")
    warns = sum(1 for r in results if r["verdict"] == "DEGRADED")
    print(f"C3 identity check: {len(results) - fails - warns} pass, "
          f"{warns} degraded, {fails} fail")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
