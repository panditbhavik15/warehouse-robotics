# Dependency compatibility matrix

> **Status:** Living compatibility record. The maintained software baseline is ROS 2 Jazzy on Ubuntu 24.04 with Gazebo Harmonic. This matrix records CI/build evidence separately from physical hardware readiness. Last reviewed: 3 December 2026.

## Matrix

| Component | Maintained baseline | Status | Notes |
|---|---|---|---|
| ROS 2 | Jazzy Jalisco | **Active and CI-built** | Ubuntu 24.04 baseline; decision recorded in ADR-013 / Gate G-A |
| Gazebo | Harmonic (gz-sim 8) | **CI-built and simulated** | Used by the headless Gazebo/Nav2 workflow |
| `ros_gz` / `gz_ros2_control` | Jazzy/Harmonic-matched packages | **CI-built** | Simulation bridge and ros2_control Gazebo plugin |
| `ros2_control` / `ros2_controllers` | Jazzy 4.x line | **CI-built** | Current hardware plugin uses the Jazzy API |
| Nav2 | Jazzy release | **CI-built and simulated** | Navigation, AMCL, costmaps, controller/planner servers and multi-robot test |
| `slam_toolbox` | Jazzy release | **Dependency configured** | Physical mapping and sensor validation remain open |
| `robot_localization` | Jazzy-compatible release | **Proposed/integration incomplete** | Final fusion configuration and physical IMU data remain open |
| BehaviorTree.CPP | ROS Jazzy package (4.x) | **CI-built** | `valtoryn_task_bt` provides navigation action and fail-closed material-handling stubs |
| RMW | `rmw_fastrtps_cpp` | **Configured baseline** | Selected in robot config; alternate RMW is not a release baseline |
| VDA 5050 | v3 JSON/MQTT thin gateway | **Prototype; interoperability open** | Upstream ROS interfaces package targets v2.0.0; Valtoryn v3 transport is tested with fake MQTT client only |
| Open-RMF | Optional future adapter | **Deferred** | Export shape exists; upstream import/traffic negotiation not verified |
| Navigation LiDAR | `rplidar_ros` / `sllidar_ros2` candidate packages | **Jazzy availability checked** | Final sensor model and physical driver acceptance remain open |
| Safety scanner telemetry | `sick_safetyscanners2` / `urg_node2` candidates | **Telemetry path identified** | ROS telemetry is not a protective safety function; safety outputs remain independent |
| RGB-D cameras | `realsense2_camera`, `orbbec_camera`, `depthai-ros` candidates | **Jazzy availability checked** | No final camera selection or physical integration claim |
| Motor drive software | `valtoryn_diff_drive`, CiA 402 codec, virtual drive and daemon client | **Software prototype** | Virtual bus tests pass. The SocketCAN transport and master-side drive adapter exist but have never run against hardware; the daemon refuses a `socketcan:` bus without `--allow-unvalidated-physical-bus`. Do not use as a physical backend until the bench run (issue #18) is recorded. |
| IMU | MCU/serial/CAN bridge concept | **Open** | Driver integration and Allan-variance measurements tracked in issue #19 |
| Safety domain | Independent controller/scanner/STO path | **Open physical integration** | Physical channel and MCU link tracked in issue #20 |

## Rules

1. Pin ROS 2, Ubuntu, Gazebo and `ros_gz` as a compatible set. Do not infer compatibility from package names alone.
2. Use separate evidence labels for dependency availability, CI build, simulation, and physical hardware integration.
3. Update this matrix when a decision gate passes, a version changes, or a dependency is added or removed.
4. Significant dependencies and architecture changes require an ADR.
5. Audit third-party licenses before release. The current repository records SLAM Toolbox as LGPL-2.1; verify the full dependency/license inventory before distributing binaries.

## Remaining dependency evidence

- Physical drive model, firmware, bus settings, SocketCAN and CiA 402 conformance: issue #18.
- IMU and MCU link selection/integration: issues #19 and #20.
- Final sensor, compute carrier, BMS, charger and motor supplier choices: hardware selection and site/supplier measurements.
- VDA 5050 live-master interoperability and RMF upstream import: Phase 4 external validation.
