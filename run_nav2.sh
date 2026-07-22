#!/usr/bin/env bash
# Terminal 2: Nav2 + RViz for the two AMRs (README step 4).
set -e

source "${HOME}/Capstone-Capstone_version4_2/use_v4_env.sh"

# Gate on Isaac actually PLAYING: /clock only publishes once you press Play
# (after running isaac_lift_bridge.py in the Script Editor). This makes the
# order self-correcting instead of guessing with a fixed sleep — Nav2 waits
# here for as long as the manual Isaac setup takes.
echo "[run_nav2] waiting for Isaac /clock ..."
echo "[run_nav2]   (in Isaac: run isaac_lift_bridge.py, then Play/Stop/Play)"
until timeout 3 ros2 topic echo /clock --once >/dev/null 2>&1; do
  sleep 2
done
echo "[run_nav2] /clock is live -> launching Nav2 + RViz"

exec ros2 launch iw_hub_navigation multiple_robot_iw_hub_navigation.launch.py \
  map:="${CAPSTONE_ROOT}/occupancy_map/maps/Map01.yaml" \
  use_rviz:=True
