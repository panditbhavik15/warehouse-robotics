#!/usr/bin/env python3
"""Safety gate bringup: monitor plus fail-closed velocity gate (issue #88).

Starts:
  1. ``valtoryn-safety-monitor``: turns ``SafetyStatus`` into the three-way
     ``SafetyGateStatus`` verdict on ``/safety_gate_status``.
  2. ``valtoryn-safety-gate``: consumes that verdict and republishes the
     requested velocity from ``cmd_vel_in`` to ``cmd_vel_out``. No fresh
     verdict, a stale verdict, or DENY publishes zero.

Routing: the gate must be the only publisher of ``cmd_vel_out``. In the
shipped simulation configuration the Nav2 collision monitor also writes
``/diff_drive_controller/cmd_vel``, so either

- turn the collision monitor off (``warehouse_sim.launch.py`` does this when
  ``safety_gate:=True``), or
- keep it and set its ``cmd_vel_out_topic`` to this file's ``cmd_vel_in``.

A bringup that uses this file must supply a ``SafetyStatus`` source; without
one the monitor never receives a status and the gate stays closed at zero
velocity. That is the intended fail-closed behaviour.

For simulation only, ``simulated_status:=True`` starts the clearly labelled
``simulated_safety_status`` node, which publishes healthy samples so the gate
can be exercised in Gazebo. That node is not a safety domain.

This is not a safety-rated stop path.
"""
from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    cmd_vel_in = LaunchConfiguration("cmd_vel_in")
    cmd_vel_out = LaunchConfiguration("cmd_vel_out")
    gate_timeout = LaunchConfiguration("gate_timeout")
    degraded_speed_scale = LaunchConfiguration("degraded_speed_scale")
    publish_rate = LaunchConfiguration("publish_rate")
    use_sim_time = LaunchConfiguration("use_sim_time")
    simulated_status = LaunchConfiguration("simulated_status")

    monitor = Node(
        package="valtoryn_safety",
        executable="valtoryn-safety-monitor",
        name="safety_monitor",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
    )

    velocity_gate = Node(
        package="valtoryn_safety",
        executable="valtoryn-safety-gate",
        name="safety_gate_consumer",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "gate_timeout": gate_timeout,
                "degraded_speed_scale": degraded_speed_scale,
                "publish_rate": publish_rate,
                "input_topic": cmd_vel_in,
                "output_topic": cmd_vel_out,
            }
        ],
        output="screen",
    )

    simulated_status_source = Node(
        package="valtoryn_safety",
        executable="valtoryn-sim-safety-status",
        name="simulated_safety_status",
        parameters=[{"use_sim_time": use_sim_time}],
        output="screen",
        condition=IfCondition(simulated_status),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "cmd_vel_in",
                default_value="/cmd_vel_smoothed",
                description="Requested velocity the gate may pass through",
            ),
            DeclareLaunchArgument(
                "cmd_vel_out",
                default_value="/diff_drive_controller/cmd_vel",
                description="Drive command topic; the gate is its only publisher",
            ),
            DeclareLaunchArgument(
                "gate_timeout",
                default_value="0.5",
                description="Maximum age of a gate verdict before motion stops",
            ),
            DeclareLaunchArgument(
                "degraded_speed_scale",
                default_value="0.5",
                description="Speed factor applied for an ALLOW_DEGRADED verdict",
            ),
            DeclareLaunchArgument(
                "publish_rate",
                default_value="20.0",
                description="Rate of the gate output stream, in Hz",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="False",
                description="Use the simulation clock",
            ),
            DeclareLaunchArgument(
                "simulated_status",
                default_value="False",
                description=(
                    "SIMULATION ONLY: publish healthy SafetyStatus samples from "
                    "the simulated_safety_status node"
                ),
            ),
            monitor,
            velocity_gate,
            simulated_status_source,
        ]
    )
