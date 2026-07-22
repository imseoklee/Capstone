#!/usr/bin/env bash
# Cleanly stop everything from a run: Isaac Sim, Nav2/RViz, the planner.
# Safe to run any time; does nothing if nothing is running.
echo "[stop_all] stopping Isaac Sim / Nav2 / RViz / planner ..."

# Isaac Sim (the Kit binary) — match the full path so we never hit unrelated kit.
pkill -9 -f "isaacsim/kit/kit"            2>/dev/null && echo "  killed Isaac Sim"      || true
# Nav2 brings up its nodes inside component_container processes.
pkill -9 -f "component_container"         2>/dev/null && echo "  killed Nav2 containers" || true
pkill -9 -f "rviz2"                       2>/dev/null && echo "  killed RViz"            || true
# The planner launch / node.
pkill -9 -f "amr_navigation"              2>/dev/null && echo "  killed planner"         || true
pkill -9 -f "multiple_robot_iw_hub"       2>/dev/null || true
# Stale gate loops (run_nav2.sh waiting on /clock, run_planner.sh waiting on
# Nav2) would otherwise fire later and double-launch — kill them too.
pkill -9 -f "run_nav2.sh"                 2>/dev/null || true
pkill -9 -f "run_planner.sh"              2>/dev/null || true

# Bounce the ROS 2 daemon so stale discovery state does not linger.
ros2 daemon stop  >/dev/null 2>&1 || true

echo "[stop_all] done."
