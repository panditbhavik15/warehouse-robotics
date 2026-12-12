# Third-party notices

This file lists the third-party software this repository depends on and its license. The dependency and license audit is still a release task; entries below reflect the dependencies named in the repository today. Versions are pinned where the repository pins them.

## Python (offline tools and tests)

| Package | Version | License | Source |
|---|---|---|---|
| PyYAML | 6.0.3 (pinned in `requirements-ci.txt`) | MIT | https://github.com/yaml/pyyaml |
| jsonschema | 4.26.0 (pinned in `requirements-ci.txt`) | MIT | https://github.com/python-jsonschema/jsonschema |
| ruff | 0.16.9 (pinned in `requirements-ci.txt`, dev only) | MIT | https://github.com/astral-sh/ruff |

## Python (optional runtime extras)

| Package | Version constraint | License | Source |
|---|---|---|---|
| paho-mqtt | >=2.0,<3.0 (`vda-mqtt` extra) | EPL-2.0 / EDL-1.0 | https://github.com/eclipse/paho.mqtt.python |
| python-can | not pinned (SocketCAN only) | LGPL-3.0 | https://github.com/hardbyte/python-can |

## ROS 2 / system dependencies (Jazzy on Ubuntu 24.04)

Installed through `rosdep` and the ROS 2 distribution. These include, but are not limited to:

- ROS 2 Jazzy (`rclpy`, `std_msgs`, `geometry_msgs`, `nav_msgs`, `sensor_msgs`, `tf2_ros`, `tf2_geometry_msgs`, `launch`, `launch_ros`)
- Nav2 (navigation stack)
- Gazebo Harmonic (`ros_gz_sim`, `ros_gz_bridge`)
- `python3-yaml`, `python3-jsonschema` (system packages)

Each ROS package keeps its own license. See the `package.xml` of each package under `src/` and the upstream ROS 2 / Nav2 / Gazebo distributions for the exact license terms.

## Standards and trademarks

This project references industrial and robotics standards and platforms (VDA 5050, CiA 402, ROS 2, Gazebo, Nav2). Those names and marks belong to their respective owners. See TRADEMARKS.md.

## Note

This notice file is a best-effort summary, not a complete Software Bill of Materials. Run a dependency audit before any release.
