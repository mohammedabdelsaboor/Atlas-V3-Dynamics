#!/usr/bin/env bash
# ==============================================================================
# Launch Atlas v3 in Gazebo Sim (Harmonic / gz sim)
# Usage:
#   ./launch_sim.sh           # Launch with GUI (default: freestanding)
#   ./launch_sim.sh fixed     # Launch with GUI and fixed pelvis harness
#   ./launch_sim.sh -s        # Launch headless server
#   ./launch_sim.sh fixed -s  # Launch headless server with fixed pelvis harness
# ==============================================================================

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PKG_ROOT="$(cd "${SCRIPT_DIR}/../.." && pwd)"
SDF_DIR="${PKG_ROOT}/atlas_description/sdf"

# Set Gazebo resource paths
export SDF_PATH="${SDF_DIR}:${PKG_ROOT}:${SDF_PATH}"
export GZ_SIM_RESOURCE_PATH="${SDF_DIR}:${PKG_ROOT}:${GZ_SIM_RESOURCE_PATH}"

# Check arguments
WORLD_FILE="${SDF_DIR}/worlds/atlas_world.sdf"
EXTRA_ARGS=()

for arg in "$@"; do
    if [ "$arg" == "fixed" ]; then
        WORLD_FILE="${SDF_DIR}/worlds/atlas_world_fixed.sdf"
    elif [ "$arg" == "free" ]; then
        WORLD_FILE="${SDF_DIR}/worlds/atlas_world.sdf"
    else
        EXTRA_ARGS+=("$arg")
    fi
done

echo "=================================================================="
echo " Starting Gazebo Sim (Harmonic) with Atlas v3"
echo " World file: ${WORLD_FILE}"
echo " Resource path: ${GZ_SIM_RESOURCE_PATH}"
echo "=================================================================="

exec gz sim -r "${WORLD_FILE}" "${EXTRA_ARGS[@]}"
