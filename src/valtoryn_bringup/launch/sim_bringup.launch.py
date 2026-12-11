#!/usr/bin/env python3
"""Simulation bringup launch for Valtoryn Reference AMR in Gazebo Harmonic.

Launches:
  1. Gazebo Harmonic with worlds/warehouse.sdf (headless or GUI)
  2. Robot model spawn via ros_gz_sim create
  3. robot_state_publisher
  4. ros_gz_bridge (/clock, /scan)
  5. Controller spawners (joint_state_broadcaster, diff_drive_controller)
"""
from __future__ import annotations

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def find_file(relative_path: str) -> str:
    # Look in package share first, then source workspace
    try:
        share = get_package_share_directory("valtoryn_bringup")
        p = Path(share) / relative_path
        if p.exists():
            return str(p)
    except Exception:
        pass
    ws_p = Path(__file__).resolve().parent.parent / relative_path
    if ws_p.exists():
        return str(ws_p)
    root_p = Path(__file__).resolve().parent.parent.parent.parent / relative_path
    return str(root_p)


def find_generated(filename: str) -> str:
    # generated/ is a build artifact at the repository root and is not
    # installed into the share space, so walk up from this file (which may
    # live under install/.../share/) until a generated/ dir contains it.
    for base in Path(__file__).resolve().parents:
        cand = base / "generated" / filename
        if cand.exists():
            return str(cand)
    return str(Path(__file__).resolve().parents[3] / "generated" / filename)


def launch_setup(context, *args, **kwargs):
    headless = LaunchConfiguration("headless").perform(context).lower() == "true"
    x_pose = LaunchConfiguration("x_pose").perform(context)
    y_pose = LaunchConfiguration("y_pose").perform(context)
    z_pose = LaunchConfiguration("z_pose").perform(context)
    yaw = LaunchConfiguration("yaw").perform(context)
    world_path = LaunchConfiguration("world").perform(context)

    # Resolve world path if not absolute
    if not os.path.isabs(world_path):
        world_path = find_file(world_path)

    # URDF generation or load
    urdf_path = LaunchConfiguration("urdf_path").perform(context)
    if not urdf_path or not os.path.exists(urdf_path):
        # Fall back to generated or default location
        candidate = find_generated("ref-amr-diff-v1_gazebo.urdf")
        if os.path.exists(candidate):
            urdf_path = candidate
        else:
            urdf_path = find_generated("spike_robot.urdf")

    with open(urdf_path, "r", encoding="utf-8") as f:
        robot_description = f.read()

    # 1. Gazebo Harmonic Launch
    gz_args = f"-r {world_path}"
    if headless:
        gz_args = f"-s -r {world_path}"

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        ),
        launch_arguments={"gz_args": gz_args}.items(),
    )

    # 2. Spawn AMR model in Gazebo
    spawn_robot = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-name", "valtoryn_ref_amr",
            "-string", robot_description,
            "-x", x_pose,
            "-y", y_pose,
            "-z", z_pose,
            "-Y", yaw,
        ],
        output="screen",
    )

    # 3. Robot State Publisher
    robot_state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True,
        }],
        output="screen",
    )

    # 4. ROS-Gazebo Parameter Bridge (/clock, /scan, dynamic obstacle cmd_vel)
    gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=[
            "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
            "/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            "/model/moving_obstacle/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    # 5. Controller Spawners
    spawner_jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    spawner_ddc = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "diff_drive_controller",
            "--controller-manager", "/controller_manager",
            "--controller-manager-timeout", "30",
        ],
        parameters=[{"use_sim_time": True}],
        output="screen",
    )

    # Launch diff drive controller after joint state broadcaster
    delayed_ddc = RegisterEventHandler(
        OnProcessExit(
            target_action=spawner_jsb,
            on_exit=[spawner_ddc],
        )
    )

    actions = [
        gz_sim,
        spawn_robot,
        robot_state_publisher,
        gz_bridge,
        spawner_jsb,
        delayed_ddc,
    ]

    # Optional safety gate (issue #88). Off by default: no SafetyStatus
    # publisher exists in simulation, so the fail-closed gate would hold the
    # robot at zero velocity. When enabled, warehouse_sim.launch.py also turns
    # the collision monitor off so the gate is the only publisher of the drive
    # command topic.
    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("valtoryn_bringup"),
                    "launch",
                    "safety_gate.launch.py",
                )
            ),
            launch_arguments={
                "cmd_vel_in": "/cmd_vel_smoothed",
                "cmd_vel_out": "/diff_drive_controller/cmd_vel",
                "use_sim_time": "True",
                # Simulation has no safety domain, so the gate is fed by a
                # clearly labelled simulated source. Never use it on hardware.
                "simulated_status": "True",
            }.items(),
            condition=IfCondition(LaunchConfiguration("safety_gate")),
        )
    )

    # Optional second robot (multi-robot fleet simulation). Its URDF is
    # generated with --namespace so all frames/topics are prefixed; its
    # gz_ros2_control plugin joins the amr02 namespace.
    second_robot = LaunchConfiguration("second_robot").perform(context)
    if second_robot.lower() == "true":
        robot2_urdf_path = LaunchConfiguration("robot2_urdf_path").perform(context)
        if not robot2_urdf_path or not os.path.exists(robot2_urdf_path):
            robot2_urdf_path = find_generated("ref-amr02_gazebo.urdf")
        with open(robot2_urdf_path, "r", encoding="utf-8") as f:
            robot2_description = f.read()

        x2 = LaunchConfiguration("robot2_x_pose").perform(context)
        y2 = LaunchConfiguration("robot2_y_pose").perform(context)
        z2 = LaunchConfiguration("robot2_z_pose").perform(context)
        yaw2 = LaunchConfiguration("robot2_yaw").perform(context)

        spawn_robot2 = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=[
                "-name", "valtoryn_ref_amr_02",
                "-string", robot2_description,
                "-x", x2, "-y", y2, "-z", z2, "-Y", yaw2,
            ],
            output="screen",
        )
        rsp2 = Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": robot2_description,
                "use_sim_time": True,
            }],
            remappings=[
                ("joint_states", "/amr02/joint_states"),
                # gz_ros2_control's namespaced controller_manager subscribes
                # /amr02/robot_description; without this remap both RSPs would
                # publish competing descriptions on /robot_description.
                ("robot_description", "/amr02/robot_description"),
                # Keep amr02's TF tree on the namespaced topics its Nav2 stack
                # subscribes to; otherwise it pollutes the global /tf tree.
                ("tf", "/amr02/tf"),
                ("tf_static", "/amr02/tf_static"),
            ],
            output="screen",
        )
        bridge2 = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[
                "/amr02/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
            ],
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
        spawner2_jsb = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "joint_state_broadcaster",
                "--controller-manager", "/amr02/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
        spawner2_ddc = Node(
            package="controller_manager",
            executable="spawner",
            arguments=[
                "diff_drive_controller",
                "--controller-manager", "/amr02/controller_manager",
                "--controller-manager-timeout", "30",
            ],
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
        delayed_ddc2 = RegisterEventHandler(
            OnProcessExit(
                target_action=spawner2_jsb,
                on_exit=[spawner2_ddc],
            )
        )
        # diff_drive_controller hardcodes its odom->base_link TF broadcast to
        # the absolute /tf topic, so the namespaced Nav2 stack never sees it.
        # Relay the global /tf stream onto /amr02/tf; the amr02_* frame names
        # are disjoint from robot1's, so forwarding the whole stream is safe.
        tf_relay = Node(
            package="topic_tools",
            executable="relay",
            arguments=[
                "/tf", "/amr02/tf",
                "--qos-reliability", "reliable",
                "--qos-durability", "volatile",
                "--qos-history", "keep_last",
                "--qos-depth", "100",
            ],
            parameters=[{"use_sim_time": True}],
            output="screen",
        )
        actions += [spawn_robot2, rsp2, bridge2, spawner2_jsb, delayed_ddc2, tf_relay]

    return actions


def generate_launch_description() -> LaunchDescription:
    default_world = find_file("worlds/warehouse.sdf")
    default_controllers = find_file("config/controllers.yaml")

    return LaunchDescription([
        DeclareLaunchArgument("headless", default_value="True", description="Run Gazebo headlessly (-s)"),
        DeclareLaunchArgument("world", default_value=default_world, description="Path to warehouse SDF world"),
        DeclareLaunchArgument("x_pose", default_value="-7.0", description="Spawn X coordinate (meters)"),
        DeclareLaunchArgument("y_pose", default_value="4.0", description="Spawn Y coordinate (meters)"),
        DeclareLaunchArgument("z_pose", default_value="0.10", description="Spawn Z coordinate (meters)"),
        DeclareLaunchArgument("yaw", default_value="-1.570796", description="Spawn Yaw orientation (radians)"),
        DeclareLaunchArgument("urdf_path", default_value="", description="Path to generated URDF description"),
        DeclareLaunchArgument("controllers_file", default_value=default_controllers, description="Path to controllers YAML"),
        DeclareLaunchArgument(
            "safety_gate",
            default_value="False",
            description="Start the safety monitor and fail-closed velocity gate (needs a SafetyStatus source)",
        ),
        DeclareLaunchArgument("second_robot", default_value="False", description="Spawn a second namespaced AMR"),
        DeclareLaunchArgument("robot2_urdf_path", default_value="", description="Path to namespaced URDF for robot 2"),
        DeclareLaunchArgument("robot2_x_pose", default_value="-7.0", description="Robot 2 spawn X"),
        DeclareLaunchArgument("robot2_y_pose", default_value="-4.0", description="Robot 2 spawn Y"),
        DeclareLaunchArgument("robot2_z_pose", default_value="0.10", description="Robot 2 spawn Z"),
        DeclareLaunchArgument("robot2_yaw", default_value="1.570796", description="Robot 2 spawn yaw"),
        OpaqueFunction(function=launch_setup),
    ])

