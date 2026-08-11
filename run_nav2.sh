#!/usr/bin/env bash
# Terminal 2: Nav2 for the two AMRs (README step 4).
#
# RViz 는 기본으로 **끈다**. 렌더링이 RTF 를 크게 떨어뜨려 반복 실험 시간이 늘고,
# 시뮬 시간 기준 KPI 를 다른 실행과 비교할 때 조건이 달라진다.
# 켜고 싶으면 환경변수로 그 실행에서만 켠다(다른 run_*.sh 와 같은 관례):
#   CAPSTONE_RVIZ=1 ./run_nav2.sh
set -e

source "${HOME}/Capstone-Capstone_version4_2/use_v4_env.sh"

if [[ "${CAPSTONE_RVIZ:-0}" == "1" ]]; then
  USE_RVIZ=True
else
  USE_RVIZ=False
fi

# Gate on Isaac actually PLAYING: /clock only publishes once you press Play
# (after running isaac_lift_bridge.py in the Script Editor). This makes the
# order self-correcting instead of guessing with a fixed sleep — Nav2 waits
# here for as long as the manual Isaac setup takes.
echo "[run_nav2] waiting for Isaac /clock ..."
echo "[run_nav2]   (in Isaac: run isaac_lift_bridge.py, then Play/Stop/Play)"
until timeout 3 ros2 topic echo /clock --once >/dev/null 2>&1; do
  sleep 2
done
echo "[run_nav2] /clock is live -> launching Nav2 (use_rviz=${USE_RVIZ})"

exec ros2 launch iw_hub_navigation multiple_robot_iw_hub_navigation.launch.py \
  map:="${CAPSTONE_ROOT}/occupancy_map/maps/Map01.yaml" \
  use_rviz:="${USE_RVIZ}"
