#!/usr/bin/env bash
# Environment for Capstone-Capston_Workspace_One_AMR (single-AMR) on the Jazzy machine.
# Share ROS_DOMAIN_ID=0 with Isaac Sim (which defaults to 0).
# Portable paths: amr_navigation / Isaac scripts resolve files from $CAPSTONE_ROOT
# (this folder) and $CAPSTONE_LIFT_DIR (the lift IPC json dir, shared with the
# in-Isaac lift bridge). Set those here so every terminal is consistent.

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE

# Portable roots (override here if you move/rename the folder).
export CAPSTONE_ROOT="${HOME}/Capstone-Capston_Workspace_One_AMR"
export CAPSTONE_LIFT_DIR="${CAPSTONE_ROOT}/amr_navigation/config"

source /opt/ros/jazzy/setup.bash
# jazzy_ws overlay provides iw_hub_navigation / Nav2.
source "${HOME}/IsaacSim-ros_workspaces/jazzy_ws/install/local_setup.bash"
# colcon_ws overlay (sourced LAST) provides THIS project's amr_navigation,
# overlaying any amr_navigation built in jazzy_ws. Present after the first build.
if [[ -f "${CAPSTONE_ROOT}/colcon_ws/install/local_setup.bash" ]]; then
  source "${CAPSTONE_ROOT}/colcon_ws/install/local_setup.bash"
else
  echo "[use_one_amr_env] NOTE: colcon_ws not built yet — build it first:"
  echo "  (cd \"${CAPSTONE_ROOT}/colcon_ws\" && colcon build --symlink-install)"
fi

echo "Loaded Capston_Workspace_One_AMR (Jazzy) environment:"
echo "  ROS_DOMAIN_ID     = ${ROS_DOMAIN_ID}"
echo "  CAPSTONE_ROOT     = ${CAPSTONE_ROOT}"
echo "  CAPSTONE_LIFT_DIR = ${CAPSTONE_LIFT_DIR}"
echo "  ws overlays       = ~/IsaacSim-ros_workspaces/jazzy_ws + ${CAPSTONE_ROOT}/colcon_ws"
