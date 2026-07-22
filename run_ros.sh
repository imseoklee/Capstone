#!/usr/bin/env bash
# Step 2 of 2: bring up the ROS side — Nav2 + RViz and the planner.
# (Step 1 is run_isaac.sh: Isaac Sim + RE stage + lift bridge + Play.)
#
# Opens two windows, each with a self-correcting gate:
#   - Nav2 + RViz : waits for Isaac's /clock (i.e. Isaac is Playing)
#   - Planner     : waits for Nav2's bt_navigator nodes
# so you can run this any time after (or even before) step 1 and it sorts itself.
set -e

source "${HOME}/Capstone-Capstone_version4_2/use_v4_env.sh"
ROOT="${HOME}/Capstone-Capstone_version4_2"

# Clean stale ROS side from a previous run (NOT Isaac — that's step 1's job).
# Set RUN_ROS_NO_CLEAN=1 to skip.
if [[ "${RUN_ROS_NO_CLEAN:-0}" != "1" ]]; then
  echo "[run_ros] clearing any leftover Nav2 / RViz / planner ..."
  pkill -9 -f "component_container"   2>/dev/null || true
  pkill -9 -f "rviz2"                 2>/dev/null || true
  pkill -9 -f "amr_navigation"        2>/dev/null || true
  pkill -9 -f "multiple_robot_iw_hub" 2>/dev/null || true
  # Also kill any stale gate loops from a previous run_ros (waiting on /clock or
  # Nav2) so they cannot double-launch when conditions finally become true.
  pkill -9 -f "run_nav2.sh"           2>/dev/null || true
  pkill -9 -f "run_planner.sh"        2>/dev/null || true
  ros2 daemon stop >/dev/null 2>&1 || true
  sleep 2
fi

if ! command -v gnome-terminal >/dev/null 2>&1; then
  echo "[run_ros] gnome-terminal not found. Run these in 2 separate terminals instead:" >&2
  echo "  ${ROOT}/run_nav2.sh" >&2
  echo "  ${ROOT}/run_planner.sh" >&2
  exit 1
fi

echo "[run_ros] opening Nav2+RViz and Planner windows"
gnome-terminal --title="Nav2+RViz" -- bash -lc "'${ROOT}/run_nav2.sh'; exec bash"
gnome-terminal --title="Planner"   -- bash -lc "'${ROOT}/run_planner.sh'; exec bash"
