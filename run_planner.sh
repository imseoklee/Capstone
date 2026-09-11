#!/usr/bin/env bash
# Terminal 3: the single-AMR planner (README step 4).
set -e

source "${HOME}/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh"

# Gate on Nav2 being up: the planner sends Nav2 goals, so wait until the
# bt_navigator node exists before launching. Self-correcting ordering.
echo "[run_planner] waiting for Nav2 (bt_navigator) ..."
until [[ "$(ros2 node list 2>/dev/null | grep -c bt_navigator)" -ge 1 ]]; do
  sleep 2
done
echo "[run_planner] Nav2 is up -> launching planner (grace 3s for lifecycle)"
sleep 3

# 주문은 amr_navigation/config/PalletBin_Order 파일로 지정.
# 반복 실험: REPEAT_COUNT=N ./run_planner.sh 로 N회 무인 반복(기본 1회).
LAUNCH_ARGS=()
if [[ -n "${REPEAT_COUNT:-}" ]]; then
  LAUNCH_ARGS+=("repeat_count:=${REPEAT_COUNT}")
  echo "[run_planner] repeat experiment: repeat_count=${REPEAT_COUNT}"
fi

# 회차 타임아웃(**벽시계**). 기본 2500 s 는 RTF 27% 에서 주문 3개까지가 한계라,
# 주문이 4개 이상이면 정상 진행 중인 회차가 FAILED 로 기록된다. 주문 수에 맞춰 올린다:
#   TRIAL_TIMEOUT_SEC=10000 REPEAT_COUNT=10 ./run_planner.sh
if [[ -n "${TRIAL_TIMEOUT_SEC:-}" ]]; then
  LAUNCH_ARGS+=("trial_timeout_sec:=${TRIAL_TIMEOUT_SEC}")
  echo "[run_planner] trial timeout: ${TRIAL_TIMEOUT_SEC} s (wall clock)"
fi

exec ros2 launch amr_navigation amr_navigation.launch.py "${LAUNCH_ARGS[@]}"
