#!/usr/bin/env bash
# Terminal 2: Nav2 + RViz for the single AMR (README step 3).
set -e

source "${HOME}/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh"

# Gate on Isaac actually PLAYING: /clock only publishes once you press Play
# (after running isaac_lift_bridge.py in the Script Editor). This makes the
# order self-correcting instead of guessing with a fixed sleep.
echo "[run_nav2] waiting for Isaac /clock ..."
echo "[run_nav2]   (in Isaac: run isaac_lift_bridge.py, then Play)"
until timeout 3 ros2 topic echo /clock --once >/dev/null 2>&1; do
  sleep 2
done
echo "[run_nav2] /clock is live -> launching Nav2 + RViz"

# Isaac publishes TF on the namespaced topic (iw_hub_ros/tf), so Nav2 MUST run
# inside the iw_hub_ros namespace — the multi-robot launch auto-remaps /tf->tf
# so a namespaced Nav2 subscribes to iw_hub_ros/tf. Without this, costmaps fail
# with: Invalid frame ID "odom" ... frame does not exist.
#
# Nav2 params: One_AMR keeps its OWN copy (frozen to v4_2's robot1 values:
# min_vel_x 0.25, no RotateToGoal critic, path/goal-align scales 2/1.5/3, etc.).
# Do NOT fall back to iw_hub_navigation's individual-launch default
# (iw_hub_navigation_params.yaml) — it diverges (min_vel_x 0.0, RotateToGoal on)
# and changes the approach speed / in-place rotation / deceleration behavior.
# Unified single-command form (mirrors the planner's `ros2 launch amr_navigation
# amr_navigation.launch.py`). amr_navigation/launch/nav2.launch.py bakes in the
# One_AMR defaults: namespace iw_hub_ros, one_amr_nav2_params.yaml, Map01, single
# robot. Override map/params_file/use_rviz on the command line if needed.
# RViz 는 순수 구독자라 꺼도 라이다·costmap·회피는 그대로 동작한다. 기본 off,
# 진단이 필요할 때만: CAPSTONE_USE_RVIZ=True ./run_nav2.sh
# Robot-count toggle for the two experiments:
#   ONE_AMR_ROBOTS=2 (default) -> MULTI-robot Nav2 (iw_hub_ros + iw_hub_ros_01),
#     via the shared overlay's multiple_robot launch. Its params_1/2.yaml are the
#     same tuning One_AMR froze into one_amr_nav2_params.yaml, so behavior matches.
#   ONE_AMR_ROBOTS=1 -> SINGLE-robot Nav2 (experiment-1 baseline), the original
#     one_amr wrapper. Use with the 1-robot stage backup restored.
ROBOTS="${ONE_AMR_ROBOTS:-2}"
if [[ "${ROBOTS}" == "2" ]]; then
  echo "[run_nav2] MULTI-robot Nav2 (iw_hub_ros + iw_hub_ros_01)"
  exec ros2 launch iw_hub_navigation multiple_robot_iw_hub_navigation.launch.py \
    map:="${CAPSTONE_ROOT}/occupancy_map/maps/Map01.yaml" \
    use_rviz:="${CAPSTONE_USE_RVIZ:-False}"
else
  echo "[run_nav2] SINGLE-robot Nav2 (iw_hub_ros) [experiment-1 baseline]"
  exec ros2 launch amr_navigation nav2.launch.py
fi
