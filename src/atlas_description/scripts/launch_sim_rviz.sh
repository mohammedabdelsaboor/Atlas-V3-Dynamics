#!/usr/bin/env bash
# ==============================================================================
# One-Command Launcher: Gazebo Sim + RViz2 + Atlas Walker Node
# Usage:
#   ./launch_sim_rviz.sh           # Launch GZ, RViz2, and Walker (stepping in place)
#   ./launch_sim_rviz.sh walk      # Launch GZ, RViz2, and Walker (forward walking)
#   ./launch_sim_rviz.sh no-walk   # Launch GZ and RViz2 only (robot idle in stand pose)
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
ATLAS_DIR="${PKG_ROOT}/atlas_description"
SDF_DIR="${ATLAS_DIR}/sdf"

# Source ROS 2 if available
if [ -f "/opt/ros/jazzy/setup.bash" ]; then
    source /opt/ros/jazzy/setup.bash
fi

# Set Gazebo environment variables
export SDF_PATH="${SDF_DIR}:${PKG_ROOT}:${SDF_PATH}"
export GZ_SIM_RESOURCE_PATH="${SDF_DIR}:${PKG_ROOT}:${GZ_SIM_RESOURCE_PATH}"
export AMENT_PREFIX_PATH="${ATLAS_DIR}/.ament_prefix:${AMENT_PREFIX_PATH}"

MODE="step"
RUN_WALK=true

for arg in "$@"; do
    if [ "$arg" == "walk" ]; then
        MODE="walk"
    elif [ "$arg" == "step" ]; then
        MODE="step"
    elif [ "$arg" == "no-walk" ]; then
        RUN_WALK=false
    fi
done

WORLD_FILE="${SDF_DIR}/worlds/atlas_world_fixed.sdf"
RVIZ_CONFIG="${ATLAS_DIR}/rviz/atlas_v3.rviz"
URDF_FILE="${ATLAS_DIR}/urdf/atlas_v3.urdf"
BRIDGE_CONFIG="${ATLAS_DIR}/scripts/ros_gz_bridge.yaml"

echo "=================================================================="
echo " Launching Atlas v3 Simulation + RViz2 + Walker Node"
echo " Mode: ${MODE} | Walking Auto-Start: ${RUN_WALK}"
echo "=================================================================="

PIDS=()

cleanup() {
    echo -e "\nShutting down all processes..."
    for pid in "${PIDS[@]}"; do
        kill "$pid" 2>/dev/null
    done
    wait 2>/dev/null
    echo "Done."
    exit 0
}

trap cleanup SIGINT SIGTERM EXIT

# 1. Start Gazebo Sim
echo "[1/4] Starting Gazebo Sim (Harmonic)..."
gz sim -r "${WORLD_FILE}" &
PIDS+=($!)
sleep 2

# 2. Start ROS-GZ Bridge (if ros2 is available)
if which ros2 &>/dev/null; then
    if ros2 pkg prefix ros_gz_bridge &>/dev/null; then
        echo "[2/4] Starting ROS-GZ Bridge..."
        ros2 run ros_gz_bridge parameter_bridge --ros-args -p "config_file:=${BRIDGE_CONFIG}" &
        PIDS+=($!)
    else
        echo "[2/4] 'ros_gz_bridge' not installed. Walker node will synchronize Gazebo and RViz2 directly."
        echo "      To install bridge: sudo apt install ros-jazzy-ros-gz-bridge"
    fi

    echo "[3/4] Starting robot_state_publisher..."
    URDF_RESOLVED=$(sed "s|package://atlas_description/|file://${ATLAS_DIR}/|g" "${URDF_FILE}")
    ros2 run robot_state_publisher robot_state_publisher --ros-args -p "robot_description:=${URDF_RESOLVED}" -p "use_sim_time:=true" &
    PIDS+=($!)

    echo "[4/4] Starting RViz2..."
    rviz2 -d "${RVIZ_CONFIG}" &
    PIDS+=($!)
else
    echo "Note: ROS 2 environment not sourced. Running Gazebo Sim standalone."
fi

# 5. Start Walker Node
if [ "$RUN_WALK" = true ]; then
    echo "Starting Walker Node in mode: ${MODE}..."
    sleep 2
    python3 "${ATLAS_DIR}/scripts/atlas_walker_node.py" --ros-args -p "mode:=${MODE}" &
    PIDS+=($!)
fi

echo "=================================================================="
echo " All systems active! Press Ctrl+C in this terminal to exit."
echo "=================================================================="

# Wait for children
wait
