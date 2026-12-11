# VS-1 — E3 threshold and site-validation protocol

> **Status: proposed protocol. No measured results.** Every numerical limit in this document is a
> **[REC]** engineering proposal. None was derived from a hardware measurement, and none may be quoted
> as an achieved robot performance figure. The protocol exists so that the first E3 campaign produces
> data that can *confirm, revise or reject* these limits instead of setting them after the fact.
> Last updated: 2026-12-05.
> **Basis:** [VALIDATION_STRATEGY.md](VALIDATION_STRATEGY.md) §4 (hardware campaign) and §6 (open item
> VS-1), [SITE_PILOT.md](SITE_PILOT.md) §4 and §6, the R05 §8 acceptance form, and the metric set
> emitted by `tools/eval_run.py`.

## 1. Purpose and scope

VS-1 in [VALIDATION_STRATEGY.md](VALIDATION_STRATEGY.md#6-open-items) is "N (repeat count) and
tolerance bands per scenario — set from measured hardware spread". This document turns that open item
into something executable:

1. a **proposed** acceptance limit for each metric `eval_run` already computes, with its derivation;
2. the **measurement procedure** that produces the E3 data (conditions, ground truth, repeats,
   logging, processing, records);
3. the **rule that confirms or rejects** each proposed limit once data exist;
4. the **proposed acceptance limits for the E4 site pilot** that consume the E3 result.

Scope of v0: pose and velocity error metrics (F4, F5, F9, F14), floor-type effect (F18 prerequisite)
and the site KPIs of F19/F20. Metrics the current tooling does not compute — stopping distance (F6),
latency percentiles (F13), energy (F15) — are **out of scope** and remain open (§10).

## 2. What this document is not

- It is **not** evidence. No E3 or E4 data exists in this repository; the tables below are proposals.
- It is **not** a safety protocol. Protective functions, stopping-distance verification and the
  L0–L4 ladder belong to the independent safety workstream (R08). Nothing here certifies anything
  against ISO 3691-4.
- It is **not** satisfied by simulation. Synthetic or Gazebo logs are E0/E1 fixtures; `eval_run`
  refuses to label a log containing `"synthetic": true` above E1.
- It does **not** authorize a deployment. A pilot claim additionally needs the SP-4 safety-case
  reference and the gates in [SITE_PILOT.md](SITE_PILOT.md#5-gates).

## 3. Acceptance rule and terms

For a metric `M`, a condition set `C` (speed, payload, floor, manoeuvre) and a proposed limit `L`:

| Term | Meaning |
|---|---|
| `M` | One metric emitted by `tools/eval_run.py` (e.g. `position_rmse_m`) |
| `C` | The measured conditions; a limit applies only inside the conditions actually tested |
| `U(M,C)` | One-sided upper 95 % bound of `M` over the repeats: `mean + t(0.95, N−1) · s / √N` |
| `L(M,C)` | The acceptance limit: the largest value of `M` the downstream decision still tolerates |
| `D` | The downstream decision tolerance `L` is derived from (aisle clearance, dock window, planner tolerance) |

A condition set **passes** when `U(M,C) ≤ L(M,C)` for every metric in the set. The point estimate never
decides a pass, because with five repeats a mean can sit below a limit while the plausible upper bound
is above it.

Two clarifications that matter for honest reporting:

- `tools/eval_run.py` reports per-log metrics, not intervals, and `tools/site_pilot_eval.py` uses a
  normal `1.96·s/√n` multiplier. This protocol's decision rule uses Student-`t`, computed from the
  mean and standard deviation of the per-run metrics. The tool's intervals stay descriptive.
- A metric that cannot be computed is `null` in the tool's report. `null` is **not** a pass: a
  condition set with a missing metric is `incomplete`, and an incomplete set cannot close VS-1.

Proposed limits below are marked `[REC]` with the derivation shown; the geometric inputs are `[CALC]`
from the reference world and the reference robot configuration, and each input that is itself an
estimate is flagged.

## 4. Proposed E3 acceptance limits

### 4.1 Geometric budget the limits are derived from

- Rack rows in `facilities/warehouse_ref.yaml` are 0.9 m wide, centred at `y = ±1.6` and `y = ±4.2`,
  which puts the central aisle at 2.30 m clear and the outer aisles at 1.70 m clear `[CALC]`.
- `worlds/warehouse.sdf` comments describe the rack rows as leaving aisles between `Y = 1.2–3.5` and
  `−1.2–1.2`, i.e. 2.30 m and 2.40 m. The two files therefore disagree on the outer aisle centrelines
  (2.9 m in the YAML, 2.35 m in the world comment) `[UNRESOLVED]`. **This protocol uses the
  conservative 1.70 m outer-aisle width**; F18 (surveyed geometry vs world) must settle the value
  before any limit in this table becomes binding.
- Robot envelope: tracked width from the configuration is 0.60 m separation + 0.05 m wheel width =
  0.65 m `[CALC]`; the chassis body width is not specified in `config/robots/ref-amr-diff-v1.yaml`
  `[UNRESOLVED]`. The budget assumes a 0.70 m envelope `[EST]`.
- Narrow-aisle half-clearance: `(1.70 − 0.70) / 2 = 0.50 m` per side `[CALC]`.

### 4.2 Limits

Condition set `C` for every row: reference vehicle, payload series {0, 25, 50, 75 kg} `[REC]` (subject
to the rated payload, `[UNRESOLVED]`), floors {concrete, epoxy, expansion joint} `[REC]` as labelled
in the site survey, commanded speeds {0.3, 0.6, 1.0} m/s `[REC]` (below the 1.2 m/s `[EST]` configured
maximum), manoeuvres {10 m straight, 360° in place, 4 × 10 m closed square, narrow-aisle transit,
stop-and-restart}.

| ID | `eval_run` metric | Proposed limit `L` | Derivation |
|---|---|---|---|
| E3-T1 | `position_rmse_m` | ≤ 0.05 m | 10 % of the 0.50 m half-clearance `[CALC]`; leaves 90 % of the margin to controller and obstacle avoidance `[REC]` |
| E3-T2 | `position_max_m` | ≤ 0.15 m | 30 % of the half-clearance `[CALC]`; a single excursion may consume a third of the margin, not more `[REC]` |
| E3-T3 | `yaw_rmse_rad` | ≤ 0.02 rad | over a 1.0 m planner look-ahead a 0.02 rad heading error is 0.02 m lateral, i.e. 40 % of E3-T1 `[CALC]`/`[REC]` |
| E3-T4 | `yaw_max_rad` | ≤ 0.05 rad | 0.05 m lateral at 1.0 m look-ahead, one third of E3-T2 `[CALC]`/`[REC]` |
| E3-T5 | `vel_rmse_mps` | ≤ 0.02 m/s | 2 % of the 1.0 m/s reference cruise `[REC]` |
| E3-T6 | `vel_max_mps` | ≤ 0.05 m/s | 5 % of reference cruise; above this a velocity limiter in the controller is masking a drive fault `[REC]` |
| E3-T7 | `wvel_rmse_rads` | ≤ 0.02 rad/s | 1.3 % of the 1.5 rad/s configured maximum `[CALC]`/`[REC]` |
| E3-T8 | `wvel_max_rads` | ≤ 0.05 rad/s | 3.3 % of the configured maximum `[CALC]`/`[REC]` |
| E3-T9 | `payload_sensitivity_m_per_kg` | ≤ 0.002 m/kg, and sign must match the identified plant | at the 75 kg top of the series this adds ≤ 0.15 m, i.e. E3-T2 `[CALC]`; F9 requires the *sign and magnitude* to be reproduced `[REC]` |
| E3-T10 | spread of `per_floor.*.position_rmse_m` | max − min ≤ 0.03 m | 60 % of E3-T1; a larger spread means the floor model, not the localiser, dominates `[REC]` |
| E3-T11 | run-to-run spread of `position_rmse_m` | coefficient of variation ≤ 0.25 | guards against a limit passed by one lucky run `[REC]` |
| E3-T12 | `null` count | 0 within the declared condition set | an incomplete set cannot be evaluated (§3) `[REC]` |

Every limit is **provisional**. None has been measured, and §7 defines how each is confirmed.

### 4.3 Machine-readable registry

The rows above are mirrored in [`config/thresholds/f-dimensions.yaml`](../../config/thresholds/f-dimensions.yaml),
one row per (F-dimension, metric), with the status `PROPOSED`, `MEASURED` or
`UNRESOLVED` and the provenance that justifies the value. `tools/check_thresholds.py`
validates it against [`schemas/f-dimension-thresholds.schema.json`](../../schemas/f-dimension-thresholds.schema.json)
and enforces the rule this protocol depends on: a `MEASURED` row needs evidence
E2–E4 and the log it came from, and a run may only be passed or failed against a
`MEASURED` row. With every row `PROPOSED`/`UNRESOLVED` — the current state — the
tool refuses to judge a report, which is what keeps issue #23 open rather than
quietly satisfied by a proposal.

## 5. Repeat count (N)

- `N_min = 5` independent runs per condition set `[REC]` provisional floor.
- `N` must additionally satisfy: `t(0.95, N−1) · s / √N ≤ 0.25 · L` for the governing metric, i.e.
  the interval must be narrow enough to decide against the limit with margin `[REC]`.
- If satisfying that needs `N > 30`, do not keep running: reduce variance (fix a fault), or narrow
  the validated domain (lower speed, fewer floors) and record the narrowed domain `[REC]`.
- Repeats are independent processes/runs with the seed logged for any simulated comparator. A repeat
  is not independent if it reuses the same robot state without re-initialising.
- The final `N` per condition is written into the revision table (§11) when VS-1 closes, replacing the
  provisional 5. Until then `N = 5` is an assumption, not a measured finding.

## 6. E3 measurement procedure

Prerequisites: Phase 5 acceptance (SP-1), VS-2 ground-truth method selected and calibrated, the
parameter registry updated with the measured component data, and a signed test plan naming the
operating domain. If any is missing, the campaign does not start.

### 6.1 Ground truth

1. Record the method (motion capture or surveyed marks) per VS-2, with the transformation from the
   ground-truth frame to `map`, the residuals of that fit, and the timestamp source used for both
   streams.
2. Ground-truth pose and robot pose must share a clock; record the measured offset and its drift over
   the session. An unsynchronised stream invalidates `position_rmse_m` and `yaw_rmse_rad`.
3. Record the ground-truth uncertainty. `U(M)` in §3 is the run-to-run bound only; the report must
   state the measurement uncertainty separately, because a limit below the measurement uncertainty
   cannot be verified.

### 6.2 Run book (one row per executed condition)

| Step | Action | Recorded |
|---|---|---|
| 1 | Confirm floor, payload, speed, manoeuvre against the matrix in §4.2 | condition ID |
| 2 | Zero/initialise the robot at the defined start pose; record the pose used | start pose, timestamp |
| 3 | Execute the manoeuvre from the fixed command sequence (no manual jogging) | command log |
| 4 | Stop, log to `generated/vs1/<date>-<robot>-<condition>-r<run>.jsonl` | file name, checksum |
| 5 | Note anything anomalous (bump, slip, person crossing, floor debris) | free-text note, kept |
| 6 | Log the run even if aborted; an aborted run is a data point, not a deletion | abort reason |

### 6.3 Log schema

The log is the JSONL schema documented in `tools/eval_run.py`: `t`, `gt_x/gt_y/gt_yaw`,
`est_x/est_y/est_yaw`, `cmd_vx/cmd_vyaw`, `act_vx/act_vyaw`, `payload_kg`, `floor`. Rules:

- ground truth in the `map` frame; robot estimate in the same frame (transform recorded, not applied
  silently);
- `floor` uses the survey's label, unchanged across the campaign;
- sampling ≥ 20 Hz for robot pose/velocity and ≥ 50 Hz for ground truth `[REC]`;
- no rows added, dropped, interpolated or smoothed after capture; a gap in ground truth is a gap.

### 6.4 Processing

```
python tools/eval_run.py generated/vs1/<log>.jsonl --evidence E3 \
    --out generated/vs1/<log>.metrics.json
```

`--evidence E3` is mandatory for hardware logs and is refused for synthetic ones. Then, per condition
set, compute `U(M)` across the per-run metrics and compare with §4.2. Processing is a scripted step so
the same reduction is applied to every run; a hand-picked subset is not a result.

The campaign-level reduction is `tools/e3_campaign.py`. It takes a manifest declaring the condition
matrix and one log per repeat ([schema](../../schemas/e3-campaign.schema.json); start from
[`config/e3/campaign-template.yaml`](../../config/e3/campaign-template.yaml)), validates each log
against its condition, aggregates the repeats with the one-sided bound `U(M)`, and scores the result
against `config/thresholds/f-dimensions.yaml`. It refuses a log containing `"synthetic": true`, a
condition with fewer than `N_min` usable repeats, a floor or payload that contradicts the manifest, a
checksum mismatch, and — the point of the exercise — any comparison against a threshold that is not
`MEASURED` in the registry. A campaign whose logs exist but whose thresholds do not yet produces
`status: thresholds_unmeasured`, not a pass.

## 7. Confirming the limits (closing VS-1)

For each metric and condition set, after the campaign:

| Outcome | Condition | Action |
|---|---|---|
| **Confirmed** | `U(M,C) ≤ L` | record the measured distribution and the confirmed `L`; the metric may be cited inside the tested domain at E3 |
| **Limit not met** | `U(M,C) > L` | engineering action (fix the robot) or narrow the domain (lower speed/payload, fewer floors) and re-measure; the original limit stays on record |
| **Limit too loose** | `U(M,C) ≤ L` but `L` unused, i.e. `D` is tighter than assumed | set `L = D` with the derivation recorded; a tighter limit is always allowed |
| **Limit unachievable and `D` genuinely larger** | the aisle/dock tolerance was mis-derived | revise `D` **with a written derivation and owner approval**, then revise `L`; never raise `L` merely because the robot missed it |

Two prohibitions:

- No limit may be changed after seeing results without a written derivation of the new `D`. "The robot
  needed more room" is not a derivation.
- No run may be discarded because it failed a limit. A failed run is the finding.

VS-1 closes when every metric in §4.2 that applies to the tested domain has an outcome row above, the
final `N` is recorded, and the validated domain (speed, payload, floors, aisle geometry) is written
into the revision table. Until then VS-1 stays open and #23 stays open.

## 8. Proposed E4 site-pilot acceptance limits

These consume the confirmed E3 limits and the pilot design in [SITE_PILOT.md](SITE_PILOT.md) §4.
Thresholds are applied by the reviewer to the report `tools/site_pilot_eval.py` produces; the tool
never invents a tolerance, and its `match` verdict is not by itself an acceptance decision.

| ID | KPI | Proposed limit | Derivation |
|---|---|---|---|
| E4-T1 | Mission success rate | site ≥ 0.90 overall, ≥ 0.80 per task class, and not more than 0.05 below the simulation point estimate | 0.90 is 9 of 10 missions at the minimum useful pilot size `[REC]`; a per-class floor stops one class hiding behind an easy mix |
| E4-T2 | Mission duration (paired) | `|site − sim| + interval half-width ≤ max(0.10 × sim mean, 30 s)` | 10 % covers unmodelled site friction and traffic `[EST]`; the 30 s floor stops a short task failing on seconds |
| E4-T3 | Lane/reservation wait | site mean ≤ 30 s per mission, and paired difference ≤ 30 s | one dispatch cycle at the reference fleet size `[EST]`/`[REC]` |
| E4-T4 | Deadlocks | ≤ 1 per 100 missions, and zero unrecovered (not cleared within 120 s) | a single unrecovered deadlock needs human intervention, which a pilot claim cannot assume `[REC]` |
| E4-T5 | Coverage | ≥ 10 paired missions across ≥ 3 task classes, ≥ 5 repeats per mission | below this no interval is meaningful; matches §5 `[REC]` |
| E4-T6 | Log completeness | every executed mission present, exclusions listed with a reason | capture, do not curate (SITE_PILOT §4.5) `[REC]` |

Under `SITE_PILOT.md` §6 the verdict `divergent` is a *finding*: it blocks the acceptance decision, it
does not invalidate the evidence label. The report is still filed with E4 and the safety-case reference.

## 9. Site-pilot measurement procedure

1. **SP-G1** — confirm SP-1..SP-6, including the confirmed E3 report for the exact variant and the
   signed site agreement. No pilot date before this.
2. Fix the task mix and task identifiers before the first run; derive the simulation counterpart from
   the surveyed facility model, the same start poses and the same identifiers (F20).
3. Record the domain bounds actually used: speed limit, payload range, floor types, aisle widths,
   hours, supervision. These bound everything a later claim may cite.
4. Execute repeats as `run = 0..N−1` per `(task_id, robot)`, with `source` set to `site`/`physical`.
   Every execution gets its own record; a re-run after a modification is a new campaign with a new log
   and a note, not an overwrite.
5. Replay the site traffic parameters in the simulation run (F17) and record the parameters used.
6. Evaluate:

```
python tools/site_pilot_eval.py site_missions.jsonl --sim sim_missions.jsonl \
    --evidence E4 --safety-case <iso-3691-4-case-ref> \
    --out generated/site_pilot_report.json
```

Exit 2 means the gate refused the claim; fix the gate, do not lower it. Exit 0 means a valid E4 report
exists, then apply §8 and record the outcome per threshold.
7. **SP-G4** — safety workstream and owner review the report, its verdict, the domain bounds and the
   claim wording. A claim may not exceed the recorded domain.

## 10. Open items and known gaps

| ID | Item | Status |
|---|---|---|
| VS-1-a | Narrow-aisle clear width: `warehouse_ref.yaml` (1.70 m) vs `worlds/warehouse.sdf` comments (2.30 m) | `[UNRESOLVED]` — F18 survey decides |
| VS-1-b | Chassis body width / turning envelope | `[UNRESOLVED]` — `config/robots/ref-amr-diff-v1.yaml` has track width only |
| VS-1-c | Rated payload and centre-of-mass limits | `[UNRESOLVED]` — sets the top of the payload series |
| VS-1-d | Ground-truth method (VS-2) and its uncertainty | `[UNRESOLVED]` — required before `U(M)` means anything |
| VS-1-e | Braking/stopping distance (F6) limits | not computed by `eval_run`; out of scope of v0, stays open |
| VS-1-f | Latency percentiles (F13), energy (F15) limits | not computed by `eval_run`; out of scope of v0, stays open |
| VS-1-g | Site-specific safety limits (ISO 3691-4, VS-3) | owned by the safety workstream; this protocol never sets them |

## 11. Revision history

| Version | Date | Change | Evidence behind it |
|---|---|---|---|
| v0 | 2026-12-05 | Initial proposed protocol: E3 limits, N rule, E3 and E4 measurement procedures, confirmation rule | None measured. Proposals derived from the reference-world geometry and configured limits only. |

When VS-1 closes, this table gains a row recording the campaign, the confirmed or revised limits, the
final `N`, and the validated domain. A limit changed without such a row is not a protocol revision.

## 12. Traceability

| F-dimension | Metric | Limit rows |
|---|---|---|
| F4 kinematics/odometry | `position_rmse_m`, `yaw_rmse_rad`, `position_max_m`, `yaw_max_rad` | E3-T1..T4 |
| F5 longitudinal/yaw dynamics | `vel_rmse_mps`, `wvel_rmse_rads`, `vel_max_mps`, `wvel_max_rads` | E3-T5..T8 |
| F9 payload effects | `payload_sensitivity_m_per_kg`, `payload_bins` | E3-T9 |
| F14 localisation | the position/yaw rows above, per floor | E3-T1..T4, T10 |
| F18 environment geometry | prerequisite for every E3 row | §4.1 |
| F19 multi-robot throughput | success rate, duration, wait, deadlocks | E4-T1..T4 |
| F20 paired task validation | paired mission comparison, coverage | E4-T2, T5 |
