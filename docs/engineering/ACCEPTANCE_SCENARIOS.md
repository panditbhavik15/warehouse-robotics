# Acceptance scenarios — traffic coordination under plan/reality drift

> **Status:** Implemented software artefacts (unit level) and one unrun Gazebo
> variant. Nothing here is physical validation and nothing is a safety claim.
> **Scope:** QA audit issue #111 (parent), scenario #116 (single_lane_stall).

Simulation is a validation environment, not the product. Every result below
carries its evidence level and the level of the run it came from; a unit-level
result is never promoted to simulation or site evidence.

## 1. Single-lane stall (SLS-1)

**Scenario.** One corridor with no alternative path. Robot A is stopped
mid-corridor beyond its expected leg time; robot B is dispatched on schedule
into the same corridor.

**Pass criteria (from #116)**

| ID | Criterion |
|---|---|
| C1 | B holds outside the corridor until A is observed clear (occupancy based, P15.1) |
| C2 | Occupancy and reservation-release events are logged with timestamps |
| C3 | B resumes without manual intervention once A clears |
| C4 | If A never clears, the system escalates within a bounded time instead of releasing the lane |

**Implementation**

- `facilities/single_lane_corridor.yaml` — scenario fixture. Both bays are
  connected only through `lane_w`–`lane_mid`–`lane_e`, so a blocked corridor
  cannot be bypassed. The reference warehouse has three parallel aisles; it
  cannot express this premise.
- `tools/single_lane_stall.py` — runs the scenario over the real coordinator,
  goal tracker and stall detector with **mocked Nav2 goal futures** (no rclpy,
  no Gazebo). The mocked action server accepts a goal and never produces a
  result; `GoalTracker` expires the leg, retries with backoff, then gives up,
  and the failed outcome makes the coordinator hold A and keep its lane.
- `tests/test_single_lane_stall.py` — asserts the recorded evidence is not
  vacuous, that the fixture really has no detour, and that the report is
  deterministic and strict JSON.

**Result — unit level, mocked Nav2 futures.** `evidence: simulated`.
`python tools/single_lane_stall.py --out generated/single_lane_stall_report.json`
exits 0 with C1–C4 pass on the current code: three legs expire (30 s timeout,
3 failures), the bridge gives up at t = 107 s, B stays `PENDING` at
`bay_east` with zero occupancy violations through t = 409 s, confirmation at
t = 427 s releases `lane_mid`/`lane_e` and `e_lanemid_lanee`, B starts at
t = 428 s, and in the never-clears branch the first `HOLD_ESCALATION` arrives
at t = 108 s while the lane is still reserved at the horizon.

**Result — Gazebo.** **Not run.** The scenario is not implemented as a Gazebo
launch: it needs two namespaced Nav2 stacks in the same corridor, a controlled
mid-corridor stop for A (cancel the goal and hold zero velocity), and a log of
the reservation events. `tools/run_multi_robot_check.py` proves the two-stack
bring-up only. Until that run exists, no Gazebo or physical result for SLS-1
may be claimed.

**Interpretation limits**

- The lane is held by software reservations in the coordinator. No physical
  traffic controller, safety PLC or certified safety function was involved.
- Confirming A is clear needs a positive position report; a timeout alone
  never releases the corridor (see `docs/engineering/FAULT_REACTION_MATRIX.md`).
- Go-around detouring in a multi-aisle facility is out of scope: the fixture
  has one lane by construction, and the reference facility routes around
  occupied nodes instead.

## 2. Adding another scenario

Keep the pattern: a scenario fixture if the premise needs its own topology, a
runner that labels its evidence level, a test that checks the evidence is not
vacuous, and a row in this document. Do not add a scenario that only restates
an existing unit test without recording criteria and evidence.
