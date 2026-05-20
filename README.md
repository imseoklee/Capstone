# Capston Workspace

This workspace is the top-level folder for the capstone scenario.

## Goal

Two AMRs cooperate to move target pallets.

Before moving a target pallet, the AMRs must first move the blocking pallet in front of it.

## Pallet Naming Rule

- `PalletBin_A_01`
- `PalletBin_A_02`
- `PalletBin_B_01`
- `PalletBin_B_02`

Pallet bins ending with `01` are treated as obstacle pallets.

## Folder Layout

- `occupancy_map/`: static map files and map-related configuration
- `amr_navigation/`: AMR movement logic, launch files, and navigation configuration
- `environment/`: Isaac Sim USD environment files

## ROS 2 Variant Usage

This folder is the **two-AMR** planner source.

Do not switch `humble_ws/src/capstone/amr_navigation` by hand anymore.
Use the dedicated overlay environment:

- two-AMR overlay: `/home/nsl/IsaacSim-ros_workspaces/amr_multi_ws`
- load script: `/home/nsl/IsaacSim-ros_workspaces/use_multi_amr_env.sh`

If you want the one-AMR version instead, use:

- one-AMR source: `/home/nsl/Capston_workspace_one_amr/amr_navigation`
- one-AMR overlay: `/home/nsl/IsaacSim-ros_workspaces/amr_one_ws`
- load script: `/home/nsl/IsaacSim-ros_workspaces/use_one_amr_env.sh`

## Current Files

- Environment USD: `environment/usd/Capston_Map01_RC.usd`
- Occupancy map image: `occupancy_map/maps/Capston_Map01_RC.png`
- Occupancy map yaml: `occupancy_map/maps/Map01.yaml`

## Run Guide

Use this order for the **two-AMR** setup.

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

- load the stage
- open Script Editor
- run `/home/nsl/Capston_workspace/amr_navigation/isaac_lift_bridge.py`
- press `Play`

### Terminal 2: Nav2 + RViz for Two AMRs

```bash
export ROS_DOMAIN_ID=0
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash

ros2 launch iw_hub_navigation multiple_robot_iw_hub_navigation.launch.py \
  map:=/home/nsl/Capston_workspace/occupancy_map/maps/Map01.yaml \
  use_rviz:=True
```

### Terminal 3: Two-AMR Planner

```bash
source /home/nsl/IsaacSim-ros_workspaces/use_multi_amr_env.sh
ros2 launch amr_navigation amr_navigation.launch.py
```

### Terminal 4: Optional Log Check

```bash
tail -f /home/nsl/Capston_workspace/iw_hub_ros_log
```

## Rebuild Guide

If you edit the two-AMR planner in this folder, rebuild the two-AMR overlay only:

```bash
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
cd /home/nsl/IsaacSim-ros_workspaces/amr_multi_ws
colcon build --packages-select amr_navigation
```

If you edit the one-AMR planner, rebuild the one-AMR overlay instead:

```bash
source /opt/ros/humble/setup.bash
source /home/nsl/IsaacSim-ros_workspaces/humble_ws/install/local_setup.bash
cd /home/nsl/IsaacSim-ros_workspaces/amr_one_ws
colcon build --packages-select amr_navigation
```

Mission state 세분화 (총 17곳):

AMR1: MOVE_TO_PRE_DOCK → DIGGING → LIFTING_UP → TRANSPORTING → ALIGNING_TO_STAY → MOVING_TO_STAY → WAIT → MOVE_TO_RELOCATION → RELOCATING → LOWERING → RETURNING → MOVING_HOME → COMPLETED

AMR2: WAIT_DELAYED_START → MOVE_TO_PRE_DOCK → APPROACHING_GATE → WAIT_AT_GATE → MOVE_TO_PRE_DOCK → DIGGING → LIFTING_UP → TRANSPORTING → MOVING_TO_PACKING → COMPLETED


## Version History

- version 3
  - `pre_dock_distance` 변경 `(2.0 -> 2.5)`
  - **제자리 회전 동작 명시** (`pre_turn_forward`, `lift_align`, `stay_align` 공통)
    - 정지마찰 깨기: yaw가 움직이기 전까지 회전 명령 floor를 0.7 → 2.0 rad/s로 1초간 ramp 상승
    - 움직임 인식 (yaw 변화 ≥ 0.01 rad): cmd = `gain × yaw_error`를 `effective_max_speed`로 cap (최소 0.45 rad/s 보장)
    - **stall 재발동**: 움직임 인식 후에도 0.5초 동안 yaw 변화가 임계값 미만이면 ramp을 처음부터 다시 실행
    - 신규 파라미터: `in_place_breakaway_stall_window_sec` (기본 0.5초)
  - **디깅·재배치 시 정렬-이동 방식 조정**
    - `dock_cross_track_heading_gain` `4.0 -> 3.0` (전진 도킹 시 cross-track 보정에 의한 swerve 감소)
    - `dock_start_settle_sec` `0.05 -> 0.5`, 적재 시 `loaded_dock_start_settle_sec: 1.0` 추가 (pre_turn 후 잔여 각운동량 해소)
    - `lift_align_completion_tolerance` `2.5° -> 4°` (lift_align 경계 stuck 방지)
    - `reverse_brake_exponent: 1.7` 추가 (reverse phase 감속 곡선을 부드럽게)
    - LOWERING phase: lift_down 검증 timeout 시 무조건 reverse 진입 (영구 stuck 방지)

- version 2
  - 수정사항: 제자리 회전속도 높임 (최소 0.3 -> 0.4)
  - lift driver 값 상승 (100000 -> 200000)
  - AMR2 출발 지연 변경 (10초 -> 20초)
