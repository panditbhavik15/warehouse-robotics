# Valtoryn Warehouse Robotics

[![checks-and-ros-build](https://github.com/valtoryn/warehouse-robotics/actions/workflows/checks.yml/badge.svg?branch=main)](https://github.com/valtoryn/warehouse-robotics/actions/workflows/checks.yml)

Valtoryn Warehouse Robotics is an open engineering project for a modular autonomous warehouse robotics platform. The long-term objective is one reusable software platform that can support different chassis, locomotion systems, sensor configurations, and payload modules.

> **Project status — 3 December 2026:** substantial ROS 2 and fleet software is implemented, and the reference warehouse has a passing Gazebo Harmonic/Nav2 two-robot simulation in CI. The repository is still a research and engineering prototype. It has no demonstrated physical robot validation, no safety certification, and no production deployment claim.

## What is in the repository

- **Configuration and modularity:** versioned robot configurations, module manifests, JSON schemas, and generators for URDF, launch files, and parameters.
- **ROS 2 platform:** interface packages, a differential-drive `ros2_control` component, lifecycle-supervision logic, behavior-tree task execution, and bring-up packages.
- **Autonomy simulation:** an authored warehouse world in Gazebo Harmonic, Nav2 navigation, localization/SLAM configuration, obstacle scenarios, and repeatable CI tests.
- **Fleet intelligence:** an internal versioned facility graph, route planning, capability-based dispatch, lane/node reservations, charging behavior, order lifecycle management, and a deterministic software fleet simulator.
- **Multi-robot simulation:** a ROS fleet bridge connecting the facility coordinator to two namespaced Nav2 robots in Gazebo.
- **Order integration:** a standard-library HTTP API with idempotency, optional bearer-token authentication, TLS, rate limiting, audit logging, and optional restart-safe JSON state persistence.
- **External fleet integration:** VDA 5050 v3 JSON exporters and a thin MQTT gateway prototype. Its current MQTT topic ordering and `instantActions` direction still need v3.0.0 conformance fixes; live-master interoperability and full horizon execution are not demonstrated.
- **Drive development:** a CiA 402 codec, virtual CAN bus and virtual drive model, TCP drive daemon, and C++ ROS hardware client.

See the [implementation status](docs/engineering/IMPLEMENTATION_STATUS.md) for the component-by-component evidence, current limitations, and open work.

## Verification

The latest recorded CI run on 3 December 2026 is [run 47046295023](https://github.com/valtoryn/warehouse-robotics/actions/runs/47046295023). All three jobs passed:

1. Static checks, configuration/interface validation, offline unit tests, fleet software simulation and API smoke tests.
2. ROS 2 Jazzy workspace build and integration spike.
3. Gazebo Harmonic/Nav2 scenario verification and a two-robot fleet bring-up check.

CI results apply to the tested software revision and environment. They are not evidence of physical robot performance or safety.

## Important hardware and safety limitations

**Do not use this repository as a production or safety-rated robot controller.**

The drive daemon hosts virtual CiA 402 drives on its virtual CAN bus. The repository also contains a software CiA 402 master and a python-can SocketCAN transport; they are exercised only against the virtual bus (simulated, E1) and have **never been run against a physical drive** or CAN adapter, the per-drive EDS mapping is a placeholder, and there is no physical safety channel. The daemon therefore refuses a `socketcan:` bus unless `--allow-unvalidated-physical-bus` is given, and doing so (which also needs a real drive EDS model, or `--allow-placeholder-eds`) is for supervised bench bring-up only (see `docs/engineering/CAN_BENCH_VALIDATION.md`). The C++ ROS hardware plugin's daemon client does not change that limitation.

The safety-gate code is software-side groundwork only. It does not replace an independent safety controller, protective scanner, emergency-stop circuit, STO, risk assessment, or qualified conformity assessment. The behavior-tree docking and payload pick/drop nodes intentionally fail closed because the corresponding physical mechanisms have not been implemented and validated.

Robot geometry, drivetrain parameters, and component choices include estimates and recommendations. They must not be treated as measured specifications.

## Repository guide

| Document | Purpose |
|---|---|
| [Implementation status](docs/engineering/IMPLEMENTATION_STATUS.md) | Authoritative current implementation and evidence summary |
| [Development roadmap](docs/engineering/DEVELOPMENT_ROADMAP.md) | Phases, dependencies, acceptance criteria, and remaining work |
| [Validation strategy](docs/engineering/VALIDATION_STRATEGY.md) | E0–E4 engineering evidence and separate L0–L4 safety evidence |
| [Fault-reaction matrix](docs/engineering/FAULT_REACTION_MATRIX.md) | What software does on each fault today, and the hardware reactions still undefined |
| [Site pilot protocol](docs/engineering/SITE_PILOT.md) | Requirements and evidence gate for a future E4 site pilot |
| [E3 threshold protocol (VS-1)](docs/engineering/E3_THRESHOLD_PROTOCOL.md) | Proposed acceptance thresholds and measurement procedure for E3 and the site pilot |
| [System architecture](docs/architecture/SYSTEM_ARCHITECTURE.md) | Platform layers and subsystem boundaries |
| [Hardware abstraction](docs/architecture/HARDWARE_ABSTRACTION.md) | ROS 2 hardware boundary and backend status |
| [Facility and fleet layer](docs/architecture/FACILITY_AND_FLEET_LAYER.md) | Facility model, dispatch, reservations, API, MQTT and simulation |
| [Work progress](docs/WORK_PROGRESS.md) | Chronological engineering log; older entries are historical snapshots |
| [Contributing](CONTRIBUTING.md) | Development workflow and evidence standards |
| [Security policy](SECURITY.md) | Vulnerability reporting and safety disclaimer |
| [License](LICENSE) | Apache License 2.0 |

## Local checks

**Requirements.** Python 3.10 or newer for the offline tools and tests (CI uses 3.12; ROS 2 Jazzy ships 3.12; a static scan with `vermin` put the code's minimum at 3.9, and 3.10 is the supported floor). `pyproject.toml` declares that floor and the dependency ranges; `requirements.txt` pins the runtime versions and `requirements-ci.txt` adds the linter: `pip install -r requirements-ci.txt`. `paho-mqtt` is needed only to run the VDA 5050 gateway against a real broker (the `vda-mqtt` extra), and `python-can` only for a SocketCAN bus.

Install the workspace packages once, so the tools and tests import by package name. No `sys.path` edits are needed:

```bash
pip install --no-deps -e ./src/valtoryn_facility -e ./src/valtoryn_drive \
  -e ./src/valtoryn_lifecycle -e ./src/valtoryn_safety -e .
```

From the repository root:

```bash
python tools/check_docs.py
python tools/check_config.py
python tools/check_interfaces.py
python tools/check_facility.py
python tools/run_fleet_sim.py
python -m unittest discover -s tests -p "test_*.py" -v
```

The ROS 2 Jazzy and Gazebo Harmonic integration suites require a compatible Linux environment with the project dependencies installed. The canonical automated path is the repository's GitHub Actions workflow.

## License

Apache License 2.0. See [LICENSE](LICENSE). Third-party dependencies retain their own licenses; the dependency/license audit remains a release task.
