#!/usr/bin/env bash
# Terminal 3: the two-AMR planner (README step 5).
set -e

source "${HOME}/Capstone-Capstone_version4_2/use_v4_env.sh"

# Gate on Nav2 being up: the planner sends Nav2 goals, so wait until both
# robots' bt_navigator nodes exist before launching. Self-correcting ordering
# (no fixed sleep).
echo "[run_planner] waiting for Nav2 (bt_navigator) ..."
until [[ "$(ros2 node list 2>/dev/null | grep -c bt_navigator)" -ge 2 ]]; do
  sleep 2
done
echo "[run_planner] Nav2 is up -> launching planner (grace 3s for lifecycle)"
sleep 3

# 반복 실험: REPEAT_COUNT=N ./run_planner.sh 로 N회 무인 반복(기본 1회).
LAUNCH_ARGS=()
if [[ -n "${REPEAT_COUNT:-}" ]]; then
  LAUNCH_ARGS+=("repeat_count:=${REPEAT_COUNT}")
  echo "[run_planner] repeat experiment: repeat_count=${REPEAT_COUNT}"
fi

exec ros2 launch amr_navigation amr_navigation.launch.py "${LAUNCH_ARGS[@]}"
