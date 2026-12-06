# Security and Safety Policy

## Project maturity and supported use

Valtoryn Warehouse Robotics is an active research and engineering prototype. Its software is exercised by unit tests, ROS 2 integration tests, and Gazebo Harmonic simulation in CI. **No production release or physical robot deployment is supported by this repository.** See the [implementation status](docs/engineering/IMPLEMENTATION_STATUS.md) for current capabilities and explicit limitations.

The project includes network-facing development services and a drive-daemon TCP endpoint. Optional security controls on the fleet HTTP API do not make the entire platform production-secure. The drive daemon currently defaults to loopback; do not expose it to an untrusted network. Its SocketCAN/CiA 402 master path is implemented in software but has never been run against a physical drive, and the daemon refuses a `socketcan:` bus unless `--allow-unvalidated-physical-bus` is passed; the TCP endpoint itself has no authentication.

## Reporting a security vulnerability

Please do not open a public issue for a suspected vulnerability.

- Use GitHub's private vulnerability reporting for this repository (the **Report a vulnerability** button under the repository's Security tab), if it is enabled.
- If private reporting is unavailable, contact the repository owner through [their GitHub profile](https://github.com/bhogesararam23) and request a private channel.
- Do not include exploit details, credentials, or private operational data in a public issue or pull request.

A dedicated security contact address has not been established. Reports are handled on a best-effort basis; no response-time commitment is made.

## Safety disclaimer

Warehouse robots can injure people and damage property. Nothing in this repository is certified, safety-rated, or validated for operation near people. In particular:

- Simulation, mock hardware, and software HIL tests are not physical validation.
- The ROS safety-gate logic is not a safety controller and does not operate a certified protective function.
- ROS must not command the independent safety domain. Protective functions, emergency-stop circuits, scanner safety outputs, STO/brakes, and BMS protections must be implemented and validated independently.
- Docking and payload pick/drop nodes are non-functional stubs that fail closed.
- Any real deployment requires a documented risk assessment, suitable safety-rated hardware, physical validation, and conformity assessment by qualified parties under the regulations applicable to the deployment jurisdiction.

Do not use this repository alone to operate a robot around people or property.

The software is provided "AS IS" without warranty, as stated in the [Apache License 2.0](LICENSE).
