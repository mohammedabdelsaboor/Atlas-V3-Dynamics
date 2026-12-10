import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    sdf_dir = os.path.join(pkg_dir, "sdf")
    scripts_dir = os.path.join(pkg_dir, "scripts")
    urdf_path = os.path.join(pkg_dir, "urdf", "atlas_v3.urdf")
    bridge_config = os.path.join(scripts_dir, "ros_gz_bridge.yaml")

    # Arguments
    use_fixed_arg = DeclareLaunchArgument(
        "fixed",
        default_value="true",
        description="Launch with pelvis fixed to world (true) or freestanding (false)",
    )

    # Set Gazebo environment variables
    set_sdf_path = SetEnvironmentVariable(
        name="SDF_PATH",
        value=f"{sdf_dir}:{os.path.dirname(pkg_dir)}",
    )
    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=f"{sdf_dir}:{os.path.dirname(pkg_dir)}",
    )

    # World selection
    world_name = "atlas_world_fixed.sdf"
    world_path = os.path.join(sdf_dir, "worlds", world_name)

    # Read URDF for robot_state_publisher
    with open(urdf_path, "r") as f:
        robot_desc = f.read()

    # Launch Gazebo Sim
    gz_sim_proc = ExecuteProcess(
        cmd=["gz", "sim", "-r", world_path],
        output="screen",
    )

    # Launch ROS-GZ Parameter Bridge
    ros_gz_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        arguments=["--ros-args", "-p", f"config_file:={bridge_config}"],
        output="screen",
    )

    # Launch robot_state_publisher
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_desc, "use_sim_time": True}],
        output="screen",
    )

    return LaunchDescription([
        use_fixed_arg,
        set_sdf_path,
        set_gz_resource_path,
        gz_sim_proc,
        ros_gz_bridge,
        robot_state_pub,
    ])
