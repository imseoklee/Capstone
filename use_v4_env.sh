#!/usr/bin/env bash
# Isolated environment for Capstone-version4_complete.
# We share ROS_DOMAIN_ID=0 with other workspaces (Isaac Sim defaults to 0).
# Isolation that matters is at the file level: this env sources THIS folder's
# colcon overlay, and the patched config in amr_navigation/ points every
# IPC/log file at /home/nsl/Capstone-version4_complete/... — never at the
# Capston_workspace or humble_ws/src/capstone copies.
# Only collision risk left is launching a second planner on domain 0 at the
# same time; don't do that.

export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE

source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
source /home/nsl/Capstone-version4_complete/colcon_ws/install/local_setup.bash

echo "Loaded Capstone-version4_complete environment:"
echo "  ROS_DOMAIN_ID  = ${ROS_DOMAIN_ID}"
echo "  amr_navigation -> /home/nsl/Capstone-version4_complete/amr_navigation"
echo "  overlay        -> /home/nsl/Capstone-version4_complete/colcon_ws"
