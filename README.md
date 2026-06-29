# Capston Workspace One AMR

This workspace is the single-AMR version of the capstone scenario.

Only `iw_hub_ros` is used here.
`iw_hub_ros_01` / `AMR2` is not part of the active mission flow.

## Goal

A single AMR handles the full blocker extraction and relocation flow.

For a selected target pallet:
- `PalletBin_<L>_01` is treated as the blocker pallet
- `PalletBin_<L>_02` is treated as the target pallet

The AMR:
1. moves to the shared `pre_dock`
2. digs in and lifts the blocker pallet
3. transports it to `blocker_pallet_wait_pose`
4. returns to `pre_dock`
5. relocates the blocker into the former target slot
6. returns home

## Important Path

This folder is the **one-AMR** planner source.

Do not switch `humble_ws/src/capstone/amr_navigation` by hand anymore.
Use the dedicated overlay environment:

- one-AMR overlay: `/home/nsl/IsaacSim-ros_workspaces/amr_one_ws`
- load script: `/home/nsl/IsaacSim-ros_workspaces/use_one_amr_env.sh`

If you want the two-AMR version instead, use:

- two-AMR source: `/home/nsl/Capston_workspace/amr_navigation`
- two-AMR overlay: `/home/nsl/IsaacSim-ros_workspaces/amr_multi_ws`
- load script: `/home/nsl/IsaacSim-ros_workspaces/use_multi_amr_env.sh`

## Folder Layout

- `occupancy_map/`: map files and robot/pallet structure files
- `amr_navigation/`: planner, launch, config, and Isaac lift bridge
- `environment/`: Isaac Sim USD files
- `result/`: result summary files and result log

## Quick Start

Follow this order for the **one-AMR** setup.

### Terminal 1: Isaac Sim

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
~/isaacsim/isaac-sim.sh --enable isaacsim.ros2.bridge
```

After Isaac Sim opens:
- load the stage you want to test
- open Script Editor
- run `/home/nsl/Capston_workspace_one_amr/amr_navigation/isaac_lift_bridge.py`
- press `Play`

### Terminal 2: Nav2 + RViz for One AMR

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash

ros2 launch iw_hub_navigation iw_hub_navigation_individual.launch.py \
namespace:=iw_hub_ros \
use_namespace:=True \
params_file:=/home/nsl/IsaacSim-ros_workspaces/humble_ws/src/navigation/iw_hub_navigation/params/multi_robot_iw_hub_navigation_params_1.yaml \
map:=/home/nsl/Capston_workspace_one_amr/occupancy_map/maps/Map01.yaml \
use_rviz:=True
```

### Terminal 3: One-AMR Planner + Initial Pose

```bash
source /home/nsl/IsaacSim-ros_workspaces/use_one_amr_env.sh
ros2 launch amr_navigation amr_navigation.launch.py
```

### Terminal 4: Optional Log Check

```bash
tail -f /home/nsl/Capston_workspace_one_amr/iw_hub_ros_log
```

## Rebuild Guide

If you edit the one-AMR planner in this folder, rebuild the one-AMR overlay only:

```bash
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
cd /home/nsl/IsaacSim-ros_workspaces/amr_one_ws
colcon build --packages-select amr_navigation
```



If you edit the two-AMR planner, rebuild the two-AMR overlay instead:

```bash
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
cd /home/nsl/IsaacSim-ros_workspaces/amr_multi_ws
colcon build --packages-select amr_navigation
```

## What Should Start

If everything is connected correctly:
- Isaac Sim runs with the ROS 2 bridge
- Nav2 and RViz start in single-AMR mode
- `amr_navigation.launch.py` starts:
  - `initial_pose_publisher`
  - `capstone_task_planner`

## Current Mission Flow

This workspace uses a single AMR and performs digging twice:

1. First digging for the blocker pallet
- `MOVE_TO_PRE_DOCK`
- `DIGGING`
- `LIFTING_UP`
- `TRANSPORTING`
- `ALIGNING_TO_BLOCKER_WAIT`
- `MOVING_TO_BLOCKER_WAIT`
- `WAIT`
- `LOWERING`

2. Empty return and second digging for the target pallet
- `MOVE_TO_PRE_DOCK`
- `DIGGING`
- `LIFTING_UP`
- `TRANSPORTING`
- `ALIGNING_TO_TARGET_WAIT`
- `MOVING_TO_TARGET_WAIT`
- `WAIT`
- `LOWERING`

3. Re-pick the blocker pallet and relocate it into the target slot
- `MOVE_TO_PRE_DOCK`
- `LIFTING_UP`
- `MOVE_TO_RELOCATION`
- `RELOCATING`
- `LOWERING`
- `RETURNING`

4. Re-pick the target pallet and carry it to packing
- `MOVE_TO_TARGET_WAIT_POSE`
- `LIFTING_UP`
- `MOVING_TO_PACKING`
- `COMPLETED`

Terminology used in the one-AMR flow:
- `blocker_pallet_wait_pose`: blocker pallet wait pose
- `target_pallet_wait_pose`: target pallet wait pose
- `pre_dock`: shared docking entry pose used before each digging/relocation step

## Logs and Results

Main runtime files:

- `iw_hub_ros_log`: AMR1 planner/runtime log
- `isaac_lift_bridge_log`: Isaac lift bridge log
- `result/result_log`: result event log
- `result/latest_result.md`: latest human-readable result summary
- `result/latest_result.json`: latest machine-readable result summary

Lift IPC files:

- `amr_navigation/config/lift_cmd.json`
- `amr_navigation/config/lift_state.json`
- `amr_navigation/config/target_visual.json`

## Notes

- This workspace is for **single AMR** experiments only.
- Use `source /home/nsl/IsaacSim-ros_workspaces/use_one_amr_env.sh` before launching the one-AMR planner.
- Use `source /home/nsl/IsaacSim-ros_workspaces/use_multi_amr_env.sh` before launching the two-AMR planner.

## Version History

- version 2
  - 수정사항: 제자리 회전속도 높임 `(최소 0.3 -> 0.4)`
  - lift driver 값 상승 `(100000 -> 200000)`
  - AMR2 출발 지연 변경 `(10초 -> 20초)`

- version 3 (2026-05-22)
  - **제자리 회전 부스팅 제거 메커니즘 (v4)**
    - `rotation_breakaway_boost_done` 플래그 도입 — 첫 stiction-break 이후 1 회 고정.
    - `pre_turn_forward` / `lift_align` 두 phase 에서 stall 재발동 차단 (boost ramp 0.7→2.0 rad/s 가 두 번 다시 안 일어남).
    - `_pre_turn_forward_step` 자체에서 헬퍼 우회 — boost 완료 후엔 `post_breakthrough_ceiling` (unloaded 0.6 / loaded 0.5 rad/s) 고정 cruise + 10° → 8° 선형 brake band.
    - 종료 조건 단순화 — `|yaw_error| ≤ pre_turn_heading_stop_tolerance (8°)` 시 즉시 dock 진입, `start_settle` 우회.
  - **Capstone_workspace 의 pre_turn_forward 동작 100 % 이식 (v5)**
    - "정지마찰을 깨는 동안만 회전힘 증가, 회전 시작 후엔 Capstone_workspace 파라미터 그대로" 라는 원칙으로 통일.
    - `_pre_turn_forward_step` 의 post-boost cruise+brake band 를 제거 — boost 완료 후엔 `post_breakthrough_ceiling` 고정 cruise 만 발행, `|yaw_error| ≤ stop_tolerance (8°)` 도달 시 즉시 정지하고 dock 진입.
    - 사용되지 않게 된 `pre_turn_brake_start_tolerance` YAML 키 제거 (Python 선언만 남겨 backward-compat 유지).
    - 파라미터 sync: `in_place_breakaway_post_breakthrough_ceiling_unloaded` 0.5 → 0.6 (Capstone_workspace 와 동일).
    - 결과: `_apply_in_place_rotation_breakaway_boost` 가 stiction-break 시점에만 회전힘을 0.7 → 2.0 rad/s 로 ramp 하고, 회전 시작 직후 unloaded 0.6 / loaded 0.5 rad/s 단일 속도로 cruise — Capstone_workspace 와 동일 거동.
  - **Capstone_workspace 의 align 방식 이식**
    - `_run_forward_in_place_rotation_step` / `_run_reverse_in_place_rotation_step` / `_apply_in_place_rotation_breakaway_boost` 의 floor 주입 (`in_place_min_angular_speed`) 완전 제거 — brake curve 가 `|yaw_error|` 비례로 cmd 를 0 까지 자연 감속.
    - `in_place_breakaway_moving_floor_scale_window` (0.30) 도입 — moving 단계에서 `moving_floor` 를 `|yaw_error|` 비례로 축소.
    - `lift_align_loaded_max_angular_speed` (0.5) 분리 — unloaded 0.4 / loaded 0.5.
    - `in_place_breakaway_lift_align_static_max_angular_speed` (1.2) — lift_align 전용 boost ceiling.
    - YAML: `pre_turn_min_angular_speed: 0.3 → 0.0`, `lift_align_min_angular_speed: 0.9 → 0.15`, `lift_align_loaded_min_angular_speed: 0.4 → 0.20`, `pre_turn_heading_stop_tolerance: 0.10 → 0.1396 (8°)`.
  - **RELOCATING 패턴 적용 (적재 마찰로 wait_pose drop 시 lift_align 정지 회피)**
    - 신규 phase `wait_pose_align_forward` — reverse 로 wait_pose 도착 후 0.4 m forward dock (선형 0.12 m/s + heading 보정) 으로 yaw 미세 정렬한 뒤 `pre_lift_stop` 진입.
    - 적용 대상 3 곳: `_stay_reverse_step` 의 target/blocker drop 분기, `_target_wait_reverse_step` 의 도착.
    - 신규 파라미터: `wait_pose_align_forward_distance` (0.4), `wait_pose_align_forward_speed` (0.12), `wait_pose_align_heading_gain` (1.4), `wait_pose_align_max_angular_speed` (0.45).
  - **stay_reverse 운동량 흡수 (Option E)**
    - `wait_pose_align_forward` 진입 직후 `wait_pose_align_initial_stop_sec` (1.0 초) 동안 cmd_vel(0,0) 만 발행 — stay_reverse 의 -1.2 m/s 운동량이 +Y drift 로 새는 것을 방지.
    - 정지 동안 `wait_pose_align_start_pose` 매 cycle 갱신 → forward 거리 측정은 "관성 흡수된 시점부터" 시작.
  - **`_move_to_relocation_step` 동적 heading (Option A)**
    - 기존: 시작 시점에 계산된 `target_heading` 을 fix → 측면 drift 시 pre_dock 옆을 스쳐 지나가는 버그.
    - 수정: 매 cycle 마다 `base_heading = atan2(pre_dock - current)` 로 재계산. 거리 ≤ arrival tolerance 안에서는 stored heading 유지 (oscillation 방지).
  - **pre_dock arrival tolerance 완화: 0.1 m → 0.2 m**
    - Option A 적용 후에도 측면 drift 로 최소 도달 거리 0.171 m (= 미달 0.071 m) 발생. `_move_to_relocation_step` 의 회전 cap 한계로 sharp course correction 불가.
    - one_amr return-to-pre_dock 시퀀스는 그 직후 forward dock 으로 다시 미세 정렬되므로 0.2 m 오차는 후속 단계에 영향 없음.
  - **블로커 re-pickup 충돌 수정 + AMR forward-shift 보정 (`_get_blocker_repickup_destination`)**
    - 기존: drop pose + 0.5 m forward 의 hardcoded offset → AMR 이 target_wait_pose 에서 blocker_wait_pose 까지 +Y 직진하면서 충돌 (Isaac Sim physics 폭주).
    - 1차 수정: drop pose 그대로 (offset 0) — 충돌 회피.
    - 2차 수정: 새 파라미터 `blocker_repickup_forward_offset = 0.5 m` 로 복원. AMR base_link 가 lift_joint 보다 앞쪽으로 쏠려있어 drop pose 그대로 가면 lift 가 pallet 뒤쪽에 위치 → 0.5 m 더 이동해서 lift 를 pallet 중앙에 정렬. 충돌 회피와 정확한 pickup 둘 다 달성하려면 Option A (dynamic heading) + arrival tolerance 완화 (0.2 m) + base_link 보정이 함께 적용되어야 함.
  - **Target 두 번째 dig 시 dock_forward 추가 거리 (`target_dig_extra_forward_distance`)**
    - 신규 파라미터: 기본 0.5 m. `_dock_forward_step` 에서 `dock_forward_extra_distance` 가 docking_state 에 세팅돼 있으면 `dock_entry_offset` 에 추가로 더해서 더 멀리 forward 이동.
    - `_move_to_relocation_step` 의 `return_for_target_dig` → `target_second_dig` 분기에서 `_start_docking_from_current_pose` 호출 직후 이 값을 docking_state 에 세팅.
    - blocker re-pickup 의 forward shift 보정과 같은 이유 — AMR base_link 가 lift 보다 앞쪽으로 쏠려있어, target 원래 위치에서 그대로 멈추면 lift 가 pallet 보다 뒤쪽 → 0.5 m 더 가서 정렬.
  - **wait_pose 거리 확장: `amr1_retreat_distance` 2.0 m → 2.5 m**
    - blocker_pallet_wait_pose 와 target_pallet_wait_pose 모두 pre_dock 으로부터 2.5 m 떨어진 곳에 배치 (pre_dock 양쪽 대칭, 두 wait_pose 간 거리 5.0 m).
    - 후속 forward dock alignment + drop 위치 +0.5 m offset 적용 시 pallet 들이 서로 더 멀어져 동선 충돌 위험 감소.
  - **`_move_to_relocation_step` 의 unloaded 회전 cap 정상화**
    - 기존: `max_angular = angular_limit × loaded_rotation_speed_scale (0.3)` 로 carrying_load 와 무관하게 70 % 감소 — MOVE_TO_BLOCKER_WAIT_POSE / MOVE_TO_TARGET_WAIT_POSE (unloaded 전진) 에서 측면 drift 시 보정 능력 부족.
    - 수정: `carrying_load=True` 일 때만 scale 적용. 빈 상태에서는 `angular_limit` 그대로 사용 → 회전 cap 이 unloaded 일 때 0.165 → 0.55 rad/s 로 회복.
  - **빌드 가이드 명확화**: 워크스페이스가 3-layer overlay (`humble_ws` + `amr_one_ws` + `amr_multi_ws`) 로 분리되어 있으므로, one-AMR 코드 수정 시 반드시 `amr_one_ws` 에서 `colcon build --packages-select amr_navigation` 실행 후 `use_one_amr_env.sh` 를 source 해야 새 코드가 반영됨. `humble_ws` 에서 빌드하면 install 위치가 달라서 효과 없음.
