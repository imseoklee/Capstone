#!/usr/bin/env bash
# Isolated environment for Capstone-Capstone_version4_2 on the Jazzy machine.
# We share ROS_DOMAIN_ID=0 with Isaac Sim (which defaults to 0).
# Portable paths: amr_navigation/Isaac scripts resolve files from $CAPSTONE_ROOT
# (this folder) and $CAPSTONE_LIFT_DIR (the lift IPC json dir, shared with the
# in-Isaac lift bridge). Set those here so every terminal is consistent.
# Only collision risk left is launching a second planner on domain 0 at the
# same time; don't do that.

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE

# Portable roots (override here if you move/rename the folder)
export CAPSTONE_ROOT="${HOME}/Capstone-Capstone_version4_2"
export CAPSTONE_LIFT_DIR="${HOME}/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation/config"

source /opt/ros/jazzy/setup.bash
source "${HOME}/IsaacSim-ros_workspaces/jazzy_ws/install/local_setup.bash"

echo "Loaded Capstone-Capstone_version4_2 (Jazzy) environment:"
echo "  ROS_DOMAIN_ID     = ${ROS_DOMAIN_ID}"
echo "  CAPSTONE_ROOT     = ${CAPSTONE_ROOT}"
echo "  CAPSTONE_LIFT_DIR = ${CAPSTONE_LIFT_DIR}"
echo "  ws overlay        = ~/IsaacSim-ros_workspaces/jazzy_ws"
