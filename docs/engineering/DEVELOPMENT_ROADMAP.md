# Development roadmap — Valtoryn platform

> **Status:** Active. This roadmap reflects the current repository state as of 3 December 2026. The [implementation status](IMPLEMENTATION_STATUS.md) is the source of truth for verified software and simulation evidence; earlier work-log entries are historical checkpoints.

## Phase 0 — Research, requirements and architecture

**Objective:** establish requirements, evidence discipline, interface boundaries, and a modular platform architecture.

**Status:** Baseline established. Research, architecture decision records, product requirements, hardware/interface specifications, and source registers are maintained under `docs/`. Requirements and design documents remain living specifications; a design statement is not proof of implementation.

## Phase 1 — Platform decisions and compatibility gates

| Gate | Current status | Remaining evidence |
|---|---|---|
| G-A — compute BSP and ROS distribution | **Decided:** ROS 2 Jazzy on Ubuntu 24.04 is the maintained baseline | Revisit only when the compute BSP or support window changes |
| G-B — driver availability | Jazzy baseline checked; candidate drivers identified | Final component selection and physical driver tests |
| G-C — integration spike | ROS 2 Jazzy integration spike passes in CI | Local host may still require a compatible Linux/ROS environment |
| G-D — ros2_control compatibility | Jazzy API selected and used by the current build | Reassess before changing ROS distribution |
| G-E — VDA 5050 v3 support | Thin JSON/MQTT gateway implemented as a prototype | Live-master interoperability and full semantics |
| G-F — floor and wheel data | **Open** | Site measurements and supplier derating data |

## Phase 2 — Platform skeleton and hardware abstraction

**Objective:** provide a ROS-native platform boundary, repeatable configuration generation, and testable software/hardware interfaces.

**Status:** Core software and CI coverage are implemented. The repository contains Valtoryn interfaces, a differential-drive `ros2_control` plugin, lifecycle-supervision logic, task behavior-tree nodes, robot configuration/manifests, URDF/launch/parameter generation, and mock/Gazebo backends.

**Verified:** static/configuration checks, offline unit tests, ROS 2 Jazzy workspace build, integration spike, and Gazebo-related builds in CI.

**Remaining:** complete hardware-specific adapters and validation. The physical drive path is not operational: the drive daemon currently instantiates virtual CiA 402 drives only, and SocketCAN is an incomplete transport scaffold. See [Hardware abstraction](../architecture/HARDWARE_ABSTRACTION.md) and issue [#18](https://github.com/valtoryn/warehouse-robotics/issues/18).

## Phase 3 — Single-robot autonomy in simulation

**Objective:** demonstrate the reference robot's sensing, localization, navigation, and task orchestration in the authored warehouse digital twin.

**Status:** Simulation scope completed and exercised in CI. The stack includes Gazebo Harmonic, `ros_gz`, `gz_ros2_control`, simulated LiDAR, Nav2, localization/SLAM configuration, and BehaviorTree.CPP navigation actions. CI executes the scenario suite, including corridor navigation, turning, static/dynamic obstacle response, and waypoint missions.

Docking and physical payload pick/drop remain explicit fail-closed stubs. The simulation does not prove their functionality.

## Phase 4 — Facility and fleet software

**Objective:** add a shared facility model, capability-based dispatch, traffic reservations, multi-robot coordination, external order surfaces, and integration hooks.

**Status:** Software scope is implemented and exercised in CI:
- Versioned internal facility graph, zones, assets, validation, and route-cost calculation.
- Nav2 GeoJSON round-trip and structural RMF/LIF exports.
- Capability dispatch with default-deny behavior.
- Whole-route reservation/queue coordinator, order lifecycle, idempotency, ambiguous-outcome verification, charging, and simulated store-and-forward behavior.
- Deterministic software fleet simulation.
- ROS fleet bridge and two-robot Gazebo/Nav2 bring-up check.
- HTTP order API with optional bearer-token authentication, TLS, rate limiting, audit logging, optional atomic JSON persistence, and a runtime-only robot progress/ETA report with a lower-bound queue wait estimate.
- VDA 5050 v3 JSON/state builders and a thin pluggable MQTT gateway.

**Remaining:** live VDA 5050 master interoperability; upstream RMF/LIF import validation; real WMS contract validation; operator cancellation and time-windowed reservations, both deferred (ADR-015; the progress/ETA report exists, but delay and ETA do not propagate into reservations); production-grade persistence, authorization scopes and deployment hardening; multi-host throughput; richer horizon/action semantics; and physical fleet testing.

See [Facility and fleet layer](../architecture/FACILITY_AND_FLEET_LAYER.md).

## Phase 5 — First physical robot

**Objective:** complete the physical drive, sensing, power, compute, and independent safety interfaces, then collect component-level evidence.

**Software work present:** CiA 402 codec and virtual-drive model; drive daemon and TCP protocol; C++ `ros2_control` daemon client; software HIL runner; parameter registry; safety-gate decision core, ROS adapter that keeps the three-way verdict, and a fail-closed velocity-gate consumer with a launch entry (issue #88).

**Not yet achieved:** physical CAN bench validation, real IMU driver/Allan variance, physical safety-domain channel, real-drive HIL, and E2 component measurements. The physical CAN path is blocked until a physical CiA 402 drive adapter and SocketCAN receive/dispatch are implemented and validated.

Tracked work: [#18](https://github.com/valtoryn/warehouse-robotics/issues/18), [#19](https://github.com/valtoryn/warehouse-robotics/issues/19), and [#20](https://github.com/valtoryn/warehouse-robotics/issues/20).

## Phase 6 — Physical validation and second variant

**Software scope present:** a second dual-LiDAR robot variant configured without platform source changes; C3 identity-check tooling with simulation evidence labels; VDA-aligned vehicle factsheet export; E3 metric evaluation tooling; E4 site-pilot protocol and fail-closed site-vs-simulation evaluation tooling.

**Not yet achieved:** physical E3 vehicle data, an executed E4 site pilot, measured F-dimension thresholds, site agreement, and the required safety-case inputs. Software tooling does not constitute site or physical evidence.

Tracked work: [#21](https://github.com/valtoryn/warehouse-robotics/issues/21), [#22](https://github.com/valtoryn/warehouse-robotics/issues/22), and [#23](https://github.com/valtoryn/warehouse-robotics/issues/23).

## Phase 7 — Modularity expansion

**Objective:** expand beyond the reference differential-drive chassis, formalize mechanical/electrical module interfaces, and implement controlled reconfiguration for non-safety modules.

**Status:** Planned. No claim of omnidirectional, swerve, hot-swap, or general mechanical modularity is made today.

## Current engineering priorities

1. Complete and bench-validate the physical drive path before describing it as a usable hardware backend.
2. Define and validate the independent safety-domain channel with the safety workstream; preserve degraded/deny semantics across software interfaces without treating ROS as the protective function.
3. Integrate a real IMU and collect measured calibration data.
4. Execute physical E3 validation with traceable ground truth, payload and floor coverage.
5. Only after prerequisite evidence exists, execute the bounded E4 site pilot.
6. Close external interoperability gaps (VDA 5050 master, RMF/LIF upstream tools, and WMS contract).

## Explicit non-goals and release constraints

- No physical validation, safety certification, or production-readiness claim without traceable evidence.
- No safety-rated stop path implemented through ROS.
- No claim that simulation, mock hardware, or software HIL substitutes for physical testing.
- No general-purpose runtime hot-plug or hot-reconfiguration of motion/safety modules.
- No public release should imply supported hardware until the hardware compatibility and safety evidence have been reviewed.

