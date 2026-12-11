#!/usr/bin/env python3
"""E3 vehicle-validation metrics (VALIDATION_STRATEGY E0-E4 evidence ladder).

Consumes a JSONL run log — one JSON object per line — and computes the
F-dimension metrics needed to set validation thresholds from *measured*
data rather than estimates. Input record fields (all optional except ``t``):

    t          timestamp (s)
    gt_x/y/yaw ground-truth pose (m, rad)          — motion-capture / total station
    est_x/y/yaw estimated pose (odometry/SLAM)     — robot-reported
    cmd_vx/vyaw commanded body velocities (m/s, rad/s)
    act_vx/vyaw actual body velocities             — encoders/drive telemetry
    payload_kg payload on board for this sample     — payload series
    floor      floor surface label                  — floor-type series

Metrics emitted (all labelled with the caller-supplied evidence level):

    position_rmse_m / position_max_m   est-vs-ground-truth translational error
    yaw_rmse_rad / yaw_max_rad         heading error
    vel_rmse_mps / vel_max_mps         commanded-vs-actual linear velocity error
    wvel_rmse_rads / wvel_max_rads     commanded-vs-actual angular velocity error
    payload_sensitivity_m_per_kg       d(position_rmse)/d(payload) via least squares
    per_floor / payload_bins           the same core metrics grouped by label

A metric that cannot be computed from the log (for example position error
when the log carries no ground-truth pose) is emitted as ``null`` rather than
``NaN``, so the report is always strict, parseable JSON. A log line that is
not a JSON object is rejected with the line number.

Evidence labelling is mandatory: ``--evidence`` must be one of E0..E4 and is
copied verbatim into the output. Simulation logs (E0/E1) can never be cited
as physical validation — the label travels with the numbers.

Usage::

    python tools/eval_run.py run.jsonl --evidence E3 --out metrics.json
    cat run.jsonl | python tools/eval_run.py - --evidence E2
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from collections import defaultdict
from pathlib import Path

EVIDENCE_LEVELS = ("E0", "E1", "E2", "E3", "E4")


def _wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def _mean(xs: list[float]) -> float:
    return sum(xs) / len(xs) if xs else float("nan")


def _rmse(xs: list[float]) -> float:
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else float("nan")


def _max(xs: list[float]) -> float:
    return max(xs) if xs else float("nan")


def _num(x: float) -> float | None:
    """A metric as strict-JSON data: non-finite values become ``null``."""
    return x if math.isfinite(x) else None


def _core_metrics(samples: list[dict]) -> dict:
    """Scalar error metrics for a set of samples (no groupings)."""
    pos_err, yaw_err, vel_err, wvel_err = [], [], [], []

    for s in samples:
        if all(k in s for k in ("gt_x", "gt_y", "est_x", "est_y")):
            pos_err.append(math.hypot(s["est_x"] - s["gt_x"], s["est_y"] - s["gt_y"]))
        if all(k in s for k in ("gt_yaw", "est_yaw")):
            yaw_err.append(abs(_wrap(s["est_yaw"] - s["gt_yaw"])))
        if all(k in s for k in ("cmd_vx", "act_vx")):
            vel_err.append(abs(s["act_vx"] - s["cmd_vx"]))
        if all(k in s for k in ("cmd_vyaw", "act_vyaw")):
            wvel_err.append(abs(s["act_vyaw"] - s["cmd_vyaw"]))

    return {
        "samples": len(samples),
        "position_rmse_m": _num(_rmse(pos_err)),
        "position_max_m": _num(_max(pos_err)),
        "yaw_rmse_rad": _num(_rmse(yaw_err)),
        "yaw_max_rad": _num(_max(yaw_err)),
        "vel_rmse_mps": _num(_rmse(vel_err)),
        "vel_max_mps": _num(_max(vel_err)),
        "wvel_rmse_rads": _num(_rmse(wvel_err)),
        "wvel_max_rads": _num(_max(wvel_err)),
    }


def _metrics(samples: list[dict]) -> dict:
    out = _core_metrics(samples)
    payloads, pos_by_payload = [], defaultdict(list)
    floors = defaultdict(list)

    for s in samples:
        if all(k in s for k in ("gt_x", "gt_y", "est_x", "est_y")):
            if "payload_kg" in s:
                payloads.append(float(s["payload_kg"]))
                pos_by_payload[float(s["payload_kg"])].append(s)
        if "floor" in s:
            floors[str(s["floor"])].append(s)

    # Payload sensitivity: least-squares slope of position error vs payload.
    pairs = [
        (float(s["payload_kg"]), math.hypot(s["est_x"] - s["gt_x"], s["est_y"] - s["gt_y"]))
        for s in samples
        if all(k in s for k in ("gt_x", "gt_y", "est_x", "est_y", "payload_kg"))
    ]
    if len(set(payloads)) >= 2 and pairs:
        xs = [p[0] for p in pairs]
        ys = [p[1] for p in pairs]
        mx, my = _mean(xs), _mean(ys)
        denom = sum((x - mx) ** 2 for x in xs)
        slope = (
            sum((x - mx) * (y - my) for x, y in pairs) / denom
            if denom
            else float("nan")
        )
        out["payload_sensitivity_m_per_kg"] = _num(slope)
        out["payload_bins"] = {
            str(k): _core_metrics(v)["position_rmse_m"]
            for k, v in sorted(pos_by_payload.items())
        }
    if floors:
        out["per_floor"] = {k: _core_metrics(v) for k, v in sorted(floors.items())}
    return out


def load_jsonl(path: str) -> list[dict]:
    if path == "-":
        text = sys.stdin.read()
    else:
        text = Path(path).read_text(encoding="utf-8")
    samples = []
    for i, line in enumerate(text.splitlines(), 1):
        line = line.strip()
        if not line:
            continue
        try:
            record = json.loads(line)
        except json.JSONDecodeError as exc:
            raise SystemExit(f"line {i}: invalid JSON: {exc}")
        if not isinstance(record, dict):
            raise SystemExit(
                f"line {i}: expected a JSON object, got {type(record).__name__}"
            )
        if "payload_kg" in record:
            try:
                record["payload_kg"] = float(record["payload_kg"])
            except (TypeError, ValueError):
                raise SystemExit(f"line {i}: payload_kg must be a number")
        samples.append(record)
    return samples


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", help="JSONL run log path, or '-' for stdin")
    parser.add_argument("--evidence", required=True, choices=EVIDENCE_LEVELS,
                        help="evidence level label copied into the output")
    parser.add_argument("--out", type=Path, help="write JSON report here (default stdout)")
    args = parser.parse_args(argv)

    samples = load_jsonl(args.log)
    if not samples:
        raise SystemExit("empty log")
    synthetic = sum(1 for s in samples if s.get("synthetic") is True)
    if synthetic and args.evidence not in ("E0", "E1"):
        raise SystemExit(
            f"{synthetic} synthetic record(s) in {args.log}: generated logs are "
            f"E0/E1 tooling fixtures and cannot be labelled {args.evidence}"
            " (see tools/gen_validation_log.py)"
        )
    report = {
        "tool": "eval_run",
        "evidence": args.evidence,
        "evidence_note": (
            "E0/E1 are simulation-only; they can never be cited as physical "
            "validation or safety evidence (VALIDATION_STRATEGY section 3)."
        ),
        "overall": _metrics(samples),
    }
    text = json.dumps(report, indent=2, allow_nan=False)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text + "\n", encoding="utf-8")
        print(f"wrote {args.out}")
    else:
        print(text)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
