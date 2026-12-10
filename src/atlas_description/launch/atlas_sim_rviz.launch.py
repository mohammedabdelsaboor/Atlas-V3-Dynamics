import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Check if ros_gz_bridge is installed
has_ros_gz_bridge = False
try:
    from ament_index_python.packages import get_package_share_directory
    try:
        get_package_share_directory("ros_gz_bridge")
        has_ros_gz_bridge = True
    except Exception:
        has_ros_gz_bridge = False
except Exception:
    has_ros_gz_bridge = False


def generate_launch_description():
    pkg_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
    sdf_dir = os.path.join(pkg_dir, "sdf")
    scripts_dir = os.path.join(pkg_dir, "scripts")
    rviz_config = os.path.join(pkg_dir, "rviz", "atlas_v3.rviz")
    urdf_path = os.path.join(pkg_dir, "urdf", "atlas_v3.urdf")
    bridge_config = os.path.join(scripts_dir, "ros_gz_bridge.yaml")
    walker_script = os.path.join(scripts_dir, "atlas_walker_node.py")

    # Launch Configurations
    fixed_arg = DeclareLaunchArgument(
        "fixed", default_value="true",
        description="Launch Gazebo with pelvis fixed harness (true) or free (false)"
    )
    rviz_arg = DeclareLaunchArgument(
        "rviz", default_value="true",
        description="Launch RViz2 (true/false)"
    )
    gz_arg = DeclareLaunchArgument(
        "gz", default_value="true",
        description="Launch Gazebo Sim (true/false)"
    )
    walk_arg = DeclareLaunchArgument(
        "walk", default_value="true",
        description="Auto-start the walking node (true/false)"
    )
    mode_arg = DeclareLaunchArgument(
        "mode", default_value="walk",
        description="Initial walking mode: 'walk' (forward movement) or 'step' (march in place)"
    )
    world_arg = DeclareLaunchArgument(
        "world", default_value="walk",
        description="Simulation world: 'walk' (forward walking with rail), 'fixed' (march in place), 'free' (ground)"
    )

    # Environment variables for Gazebo model & mesh resolution
    workspace_root = os.path.dirname(pkg_dir)
    set_sdf_path = SetEnvironmentVariable(
        name="SDF_PATH",
        value=f"{sdf_dir}:{workspace_root}",
    )
    set_gz_resource_path = SetEnvironmentVariable(
        name="GZ_SIM_RESOURCE_PATH",
        value=f"{sdf_dir}:{workspace_root}",
    )

    # Auto-register atlas_description in AMENT_PREFIX_PATH so RViz2 resolves package://atlas_description
    ament_prefix_dir = os.path.join(pkg_dir, ".ament_prefix")
    current_ament_prefix = os.environ.get("AMENT_PREFIX_PATH", "")
    new_ament_prefix = f"{ament_prefix_dir}:{current_ament_prefix}" if current_ament_prefix else ament_prefix_dir
    set_ament_prefix = SetEnvironmentVariable(
        name="AMENT_PREFIX_PATH",
        value=new_ament_prefix,
    )

    # World selection based on 'world' argument
    world_conf = LaunchConfiguration("world")
    from launch.substitutions import PythonExpression
    world_file = PythonExpression([
        f"'{sdf_dir}/worlds/atlas_world_walk.sdf' if '", world_conf, "' == 'walk' else ",
        f"('{sdf_dir}/worlds/atlas_world_fixed.sdf' if '", world_conf, "' == 'fixed' else '{sdf_dir}/worlds/atlas_world.sdf')"
    ])

    # Read robot URDF and resolve package:// to file:// so RViz2 opens meshes directly
    with open(urdf_path, "r") as f:
        raw_urdf = f.read()

    robot_description_content = raw_urdf.replace(
        "package://atlas_description/",
        f"file://{pkg_dir}/"
    )

    # Nodes and actions list
    actions = [
        fixed_arg,
        rviz_arg,
        gz_arg,
        walk_arg,
        mode_arg,
        world_arg,
        set_sdf_path,
        set_gz_resource_path,
        set_ament_prefix,
    ]

    # 1. Gazebo Sim Process
    gz_sim_cmd = ["gz", "sim", "-r", world_file]
    gz_sim_proc = ExecuteProcess(
        cmd=gz_sim_cmd,
        output="screen",
        condition=IfCondition(LaunchConfiguration("gz")),
    )
    actions.append(gz_sim_proc)

    # 2. ROS-GZ Parameter Bridge (only if package is installed)
    if has_ros_gz_bridge:
        ros_gz_bridge = Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=["--ros-args", "-p", f"config_file:={bridge_config}"],
            output="screen",
        )
        actions.append(ros_gz_bridge)
    else:
        bridge_notice = LogInfo(
            msg="[NOTICE] 'ros_gz_bridge' package is not installed. To bridge ROS 2 and Gazebo topics natively, install it via: 'sudo apt install ros-jazzy-ros-gz-bridge'. Running simulation and RViz with direct joint state synchronization."
        )
        actions.append(bridge_notice)

    # 3. Robot State Publisher (publishes TF from /joint_states)
    robot_state_pub = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description_content,
            "use_sim_time": False if not has_ros_gz_bridge else True,
        }],
        output="screen",
    )
    actions.append(robot_state_pub)

    # 4. RViz2
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        arguments=["-d", rviz_config],
        parameters=[{"use_sim_time": False if not has_ros_gz_bridge else True}],
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    actions.append(rviz_node)

    # 5. Atlas Walker Node
    walker_node = ExecuteProcess(
        cmd=[
            "python3", walker_script,
            "--ros-args",
            "-p", ["mode:=", LaunchConfiguration("mode")],
            "-p", ["auto_start:=", LaunchConfiguration("walk")],
        ],
        output="screen",
        condition=IfCondition(LaunchConfiguration("walk")),
    )
    actions.append(walker_node)

    return LaunchDescription(actions)
