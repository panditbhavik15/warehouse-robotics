# Implementation status

> **Current baseline: 3 December 2026.** This document is the authoritative summary of what is present in the repository, what CI has exercised, and what remains unvalidated. It supersedes older status snapshots in the work log and architecture-milestone report.

## Executive summary

Valtoryn Warehouse Robotics is an active robotics software and simulation project. It is substantially beyond a documentation-only prototype: the repository contains ROS 2 packages, configuration and URDF generation, a Gazebo Harmonic warehouse simulation, Nav2 autonomy, a two-robot Gazebo fleet bridge, a Python fleet coordinator, an HTTP order API, a VDA 5050 v3 MQTT gateway, drive-daemon software, and unit/integration test tooling.

The current evidence is still software and simulation evidence. **No physical robot has been validated, no safety function is certified, and the repository is not ready for production warehouse operation.** In particular, the SocketCAN/CiA 402 drive path exists in software (master, transport, bench harness) but has only been exercised on the virtual bus and never against a physical drive; the drive daemon must be used only with its virtual bus except for supervised bench bring-up.

## Verification evidence

The latest verified default-branch commit at the time of this update is `789efb46162b9b2483a23694bd2b74824432f343` (after the QA-audit fix series, 6 December 2026).

GitHub Actions run [47658778059](https://github.com/valtoryn/warehouse-robotics/actions/runs/47658778059), triggered by a push to the default branch, completed successfully (all three jobs below). The workflow now also runs a pyflakes lint step and uses cancel-in-progress concurrency, so only the last push of a burst of merges gets a completed run.

| CI job | What it covers | Result |
|---|---|---|
| `static-and-unit-checks` | Documentation/config/interface checks, facility model, software fleet simulation, HTTP API smoke test, benchmark smoke test, generators, kinematics and offline unit tests | Passed |
| `ros-jazzy-build-and-test` | ROS 2 Jazzy workspace build and integration spike | Passed |
| `gazebo-harmonic-nav2-simulation` | Colcon build, Gazebo Harmonic/Nav2 scenario suite and two-robot fleet bring-up check | Passed |

This establishes that the committed software builds and the configured CI simulations/tests pass on the CI environment. It does not establish physical performance, hardware compatibility, functional safety, live VDA 5050 interoperability, or site readiness.

## Component status

| Area | Present implementation | Evidence and boundary |
|---|---|---|
| Configuration and modularity | Versioned robot configuration, module manifests and schemas; URDF/launch/parameter generators; a second dual-LiDAR variant | Static/configuration checks and generation tests pass. This is configuration-driven modularity, not a general runtime hot-swap system. |
| ROS 2 platform | `valtoryn_interfaces`, `valtoryn_diff_drive`, `valtoryn_lifecycle`, `valtoryn_task_bt`, `valtoryn_bringup` | Builds in the Jazzy CI workspace. Some interface definitions remain proposed contracts, and several lifecycle/safety integrations are incomplete. |
| Single-robot autonomy | Gazebo Harmonic, `gz_ros2_control`, LiDAR simulation, Nav2, AMCL/SLAM configuration, behavior-tree navigation | Physics-based scenarios run in CI. Docking and payload pick/drop behavior-tree nodes are explicit fail-closed stubs. |
| Multi-robot simulation | Two namespaced AMRs in Gazebo, facility/fleet ROS bridge, coordinated Nav2 goals | Two-robot bring-up check passes in the current CI job. This is a simulation result, not physical fleet validation. |
| Facility and coordination | Internal versioned facility graph, Dijkstra routing, zones, asset model, capability dispatch, reservation/queue coordinator, charging model, deterministic fleet simulator | Offline tests and software simulation pass. Whole-route reservations intentionally trade concurrency for a simple deadlock-free baseline. Reservations carry no time window. A robot-gateway progress/ETA report (`POST /robots/{id}/progress`) is stored per robot and exposed as `progress` and a lower-bound `wait_estimate`; it does not release, reorder or re-time a reservation, and operator cancellation is not implemented ([ADR-015](../architecture/ARCHITECTURE_DECISION_RECORDS.md)). |
| Order API | Standard-library HTTP API with idempotent intake, query, outcome/verification callbacks, optional bearer token, TLS, rate limiting, audit logging and optional atomic JSON state persistence | Exercised over loopback HTTP in tests and CI. It is not a production WMS service or replicated database. |
| VDA 5050 v3 | JSON exporters/state builder and a thin pluggable MQTT gateway prototype | Unit tests use a fake MQTT client. The gateway plays the vehicle side: topics are `vda5050/v3/{manufacturer}/{serialNumber}/{order,instantActions,state}` as the project reads v3.0.0 §4.3 (the specification text itself was not inspected for this change), `instantActions` is subscribed to (never published) and not yet executed, and inbound orders are validated against the vendored order schema. Not yet done: full horizon execution, vehicle addressing/`orderUpdateId` (#60), `connection`/last-will/header ids (#61), and any live-master interoperability. No conformance certification is claimed. |
| Drive software | CiA 402 codec, virtual CAN bus and virtual drive model, TCP JSON-lines daemon, C++ `ros2_control` client | Virtual-drive tests and software HIL test tooling exist. On the virtual bus the daemon hosts simulated slave drives; on any other bus it acts as the CiA 402 master of the drives (`PhysicalCiA402Drive`). The master path is tested only against virtual drives (E1). |
| Physical drive backend | C++ daemon client and generated physical-backend URDF configuration exist | **Implemented in software; not validated on real hardware.** `SocketCanBus` (per-COB-ID subscription and receive dispatch), the master-side `PhysicalCiA402Drive` and the bench harness `tools/run_drive_bench_check.py` exist; the hardware-only receive path is not covered by tests, the EDS mapping is a placeholder (`model: unconfigured`), and no physical run has been recorded. The daemon refuses a `socketcan:` bus unless `--allow-unvalidated-physical-bus` is passed. |
| Safety software | Pure decision gate, ROS adapter consuming a `SafetyStatus` message, and a fail-closed velocity gate | Unit tests cover allow/degraded/deny logic. The monitor publishes the three-way verdict, its reasons and `motion_allowed` on `/safety_gate_status` (the `Bool` on `/safety_gate` is kept for compatibility). The `safety_gate_consumer` node consumes the verdict and republishes the requested velocity: no fresh verdict, a stale verdict, or `DENY` gives zero, and `ALLOW_DEGRADED` scales the request. `safety_gate.launch.py` starts both nodes. Simulation starts them only with `safety_gate:=True`, and in that mode a clearly labelled `simulated_safety_status` node feeds the monitor; the scenario suite runs once with the gate on in CI (`tools/run_scenarios.py --safety-gate`). The simulated source is not a safety domain. A ROS-level check with a synthetic status also runs in CI. This is not the independent safety controller or physical safety channel, and it is not a safety-rated stop path. |
| Physical validation | Hardware procurement/bench/site evidence | Not demonstrated in this repository. See open issues #18–#23. |

## Hardware and safety boundaries

The current robot configuration values include estimates and recommendations. They are not a frozen bill of materials or measured robot specification.

The physical drive chain must not be treated as available: although the ROS 2 hardware plugin contains a TCP client for the daemon, on the virtual bus the Python daemon hosts `VirtualCiA402Drive` slaves, and on a SocketCAN bus it would act as master through `PhysicalCiA402Drive`. That master path has been exercised only against virtual drives, so it is unvalidated software: the daemon refuses a `socketcan:` bus unless `--allow-unvalidated-physical-bus` is given, and even then there is no safety channel, no validated drive EDS and no hardware evidence.

The safety architecture deliberately separates protective functions from ROS. The safety-gate Python logic is useful software-side groundwork, but it does not implement or replace a safety-rated controller, protective scanner wiring, STO, brakes, emergency stop, risk assessment, or conformity assessment. A Boolean ROS topic is not a safety channel.

No robot should be operated near people or property on the basis of this repository alone.

## Open engineering work

The following GitHub issues track the principal physical-validation blockers:

| Issue | Scope |
|---|---|
| [#18](https://github.com/valtoryn/warehouse-robotics/issues/18) | Physical CAN bench validation of the drive-daemon/CiA 402 hardware path (software and harness exist; reopened because no physical run is recorded) |
| [#19](https://github.com/valtoryn/warehouse-robotics/issues/19) | IMU driver integration and Allan-variance measurement on a real sensor |
| [#20](https://github.com/valtoryn/warehouse-robotics/issues/20) | Physical safety-domain channel and MCU-link decision |
| [#21](https://github.com/valtoryn/warehouse-robotics/issues/21) | Physical E3 vehicle validation with ground truth, payload series and floor types |
| [#22](https://github.com/valtoryn/warehouse-robotics/issues/22) | E4 operating-site pilot; protocol/tooling exist, pilot data does not |
| [#23](https://github.com/valtoryn/warehouse-robotics/issues/23) | F-dimension thresholds derived from measured data |

Other external validation remains open: live VDA 5050 master interoperability, importing RMF/LIF exports into upstream tools, validation against a real WMS, multi-host fleet throughput, physical floor/supplier measurements, and site-specific safety-case work.

## Evidence vocabulary

Use the following terms precisely:

- **Implemented:** code or configuration exists in the repository.
- **Build-tested:** compiled or built by the stated toolchain.
- **Simulated:** behavior exercised in a software or physics simulator; record the simulator and scenario.
- **Physically validated:** tested on the identified real hardware with retained measurement/evidence.
- **Safety-validated/certified:** only when a qualified assessment and traceable safety-case evidence support that exact claim.

The E0–E4 engineering evidence ladder and L0–L4 safety evidence ladder are separate. Simulation evidence never substitutes for physical validation or safety certification.

## Related documents

- [Development roadmap](DEVELOPMENT_ROADMAP.md)
- [Validation strategy](VALIDATION_STRATEGY.md)
- [Site pilot protocol](SITE_PILOT.md)
- [E3 threshold protocol (VS-1)](E3_THRESHOLD_PROTOCOL.md)
- [Fault-reaction matrix](FAULT_REACTION_MATRIX.md)
- [Hardware abstraction](../architecture/HARDWARE_ABSTRACTION.md)
- [Facility and fleet layer](../architecture/FACILITY_AND_FLEET_LAYER.md)
- [Work progress log](../WORK_PROGRESS.md)
