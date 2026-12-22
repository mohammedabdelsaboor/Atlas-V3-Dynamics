#!/usr/bin/env python3
"""
atlas_bringup.launch.py — one-command bringup for Atlas v3.

Starts (all optional via arguments):
  * Gazebo Sim (Harmonic)             — rigid-body physics
  * ros_gz_bridge                     — bridges GZ <-> ROS 2 topics (if installed)
  * joint_state_publisher             — fallback source of /joint_states when the
                                        bridge is absent, so RViz/TF stay valid
  * robot_state_publisher             — URDF -> TF (meshes resolved for RViz)
  * RViz2                             — kinematic visualization
  * atlas_walker_node.py              — open-loop gait controller

Examples:
  ros2 launch atlas_description atlas_bringup.launch.py
  ros2 launch atlas_description atlas_bringup.launch.py world:=fixed walk:=false
  ros2 launch atlas_description atlas_bringup.launch.py gz:=true rviz:=false
  ros2 launch atlas_description atlas_bringup.launch.py rviz:=true gz:=false   # RViz only
  ros2 launch atlas_description atlas_bringup.launch.py world:=sensors   # lidar + depth camera room
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    SetEnvironmentVariable,
    LogInfo,
)
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _bridge_available() -> bool:
    try:
        get_package_share_directory("ros_gz_bridge")
        return True
    except Exception:
        return False


WORLD_FILES = {
    "fixed": "atlas_world_fixed.sdf",
    "free": "atlas_world.sdf",
    "walk": "atlas_world_walk.sdf",
    "sensors": "atlas_world_sensors.sdf",
}


def _setup(context, *args, **kwargs):
    # Resolve this package share directory (works installed or from source tree).
    try:
        pkg_dir = get_package_share_directory("atlas_description")
    except Exception:
        pkg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))

    sdf_dir = os.path.join(pkg_dir, "sdf")
    scripts_dir = os.path.join(pkg_dir, "scripts")
    rviz_config = os.path.join(pkg_dir, "rviz", "atlas_v3.rviz")
    rviz_sensors = os.path.join(pkg_dir, "rviz", "atlas_sensors.rviz")
    urdf_path = os.path.join(pkg_dir, "urdf", "atlas_v3.urdf")
    bridge_config = os.path.join(scripts_dir, "ros_gz_bridge.yaml")
    walker_script = os.path.join(scripts_dir, "atlas_walker_node.py")
    workspace_root = os.path.dirname(pkg_dir)

    # Resolved launch argument values.
    world_key = context.perform_substitution(LaunchConfiguration("world"))
    world_file = os.path.join(sdf_dir, "worlds", WORLD_FILES.get(world_key, WORLD_FILES["fixed"]))
    if world_key == "sensors":
        rviz_config = rviz_sensors          # point clouds and camera images

    has_bridge = _bridge_available()
    use_sim_time = has_bridge  # only meaningful when the bridge forwards /clock

    # robot_description: rewrite package:// -> file:// so RViz opens meshes directly.
    with open(urdf_path, "r") as f:
        robot_description = f.read().replace(
            "package://atlas_description/", f"file://{pkg_dir}/"
        )

    actions = []

    # --- Gazebo resource paths (mesh / model resolution) ---
    actions += [
        SetEnvironmentVariable("SDF_PATH", f"{sdf_dir}:{workspace_root}"),
        SetEnvironmentVariable("GZ_SIM_RESOURCE_PATH", f"{sdf_dir}:{workspace_root}"),
        SetEnvironmentVariable(
            "AMENT_PREFIX_PATH",
            ":".join(
                p for p in [os.path.join(pkg_dir, ".ament_prefix"),
                            os.environ.get("AMENT_PREFIX_PATH", "")] if p
            ),
        ),
    ]

    # --- 1. Gazebo Sim ---
    actions.append(
        ExecuteProcess(
            cmd=["gz", "sim", "-r", world_file],
            output="screen",
            condition=IfCondition(LaunchConfiguration("gz")),
        )
    )

    # --- 2. ROS <-> GZ bridge, or joint_state_publisher fallback ---
    if has_bridge:
        actions.append(
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                arguments=["--ros-args", "-p", f"config_file:={bridge_config}"],
                output="screen",
            )
        )
    else:
        actions.append(
            LogInfo(msg=(
                "[atlas_bringup] 'ros_gz_bridge' not found — RViz will show the robot "
                "from joint_state_publisher (stand-in /joint_states). Install with "
                "'sudo apt install ros-jazzy-ros-gz-bridge' to drive/observe the live sim."
            ))
        )
        # Without the bridge, nothing feeds /joint_states. Publish them here (with
        # correct timestamps) so robot_state_publisher produces valid TF and the
        # model renders fully connected in RViz.
        actions.append(
            Node(
                package="joint_state_publisher",
                executable="joint_state_publisher",
                parameters=[{"robot_description": robot_description}],
                output="screen",
                condition=IfCondition(LaunchConfiguration("rviz")),
            )
        )

    # --- 3. robot_state_publisher (URDF -> TF) ---
    actions.append(
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            parameters=[{
                "robot_description": robot_description,
                "use_sim_time": use_sim_time,
            }],
            output="screen",
        )
    )

    # --- 4. RViz2 ---
    actions.append(
        Node(
            package="rviz2",
            executable="rviz2",
            arguments=["-d", rviz_config],
            parameters=[{"use_sim_time": use_sim_time}],
            output="screen",
            condition=IfCondition(LaunchConfiguration("rviz")),
        )
    )

    # --- 5. Walking controller ---
    actions.append(
        ExecuteProcess(
            cmd=[
                "python3", walker_script,
                "--ros-args",
                "-p", ["mode:=", LaunchConfiguration("mode")],
            ],
            output="screen",
            condition=IfCondition(LaunchConfiguration("walk")),
        )
    )

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "world", default_value="fixed",
            description="World: 'fixed' (pelvis harness), 'free' (ground plane), 'walk' (walking "
                        "rail), 'sensors' (harness in a room with lidar/camera targets)",
        ),
        DeclareLaunchArgument("gz", default_value="true", description="Launch Gazebo Sim"),
        DeclareLaunchArgument("rviz", default_value="true", description="Launch RViz2"),
        DeclareLaunchArgument("walk", default_value="false", description="Auto-start the walking node"),
        DeclareLaunchArgument(
            "mode", default_value="step",
            description="Initial gait mode when walk:=true — 'step' (march) or 'walk' (forward)",
        ),
        OpaqueFunction(function=_setup),
    ])
