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

This folder is the **two-AMR** planner source and ships with its own isolated
colcon overlay so it never mixes with the other workspaces on this machine.

- source     : `/home/nsl/Capstone-version4_complete/amr_navigation`
- overlay    : `/home/nsl/Capstone-version4_complete/colcon_ws`
- load script: `/home/nsl/Capstone-version4_complete/use_v4_env.sh`

Every terminal you use for this project (Isaac Sim / Nav2 / planner / log) MUST
start by sourcing `use_v4_env.sh`. Do NOT mix with the older overlays below
— if you source one of them in the same shell, `amr_navigation` falls back to
the old code and writes results into the wrong folder:

- legacy two-AMR overlay (do not use): `/home/nsl/IsaacSim-ros_workspaces/amr_multi_ws`, `use_multi_amr_env.sh`
- legacy one-AMR overlay (do not use): `/home/nsl/IsaacSim-ros_workspaces/amr_one_ws`, `use_one_amr_env.sh`

## Current Files

- Environment USD: `environment/usd/Capston_Map01_RC.usd`
- Occupancy map image: `occupancy_map/maps/Capston_Map01_RC.png`
- Occupancy map yaml: `occupancy_map/maps/Map01.yaml`

## Run Guide

Use this order for the **two-AMR** setup. Open **fresh terminals** (close any
shell where you previously sourced `use_multi_amr_env.sh` or `use_one_amr_env.sh`
— their environment leaks into the next launch).

Every terminal starts with the same line:

```bash
source /home/nsl/Capstone-version4_complete/use_v4_env.sh
```

To confirm the env is clean, run once:

```bash
ros2 pkg prefix amr_navigation
# must print: /home/nsl/Capstone-version4_complete/colcon_ws/install/amr_navigation
```

If it prints any other path, this shell is contaminated — close it and open a
new one.

### Terminal 1: Isaac Sim

```bash
source /home/nsl/Capstone-version4_complete/use_v4_env.sh
~/isaacsim/isaac-sim.sh --enable isaacsim.ros2.bridge
```

After Isaac Sim opens:

- load the stage
- open Script Editor
- run `/home/nsl/Capstone-version4_complete/amr_navigation/isaac_lift_bridge.py`
- press `Play`

### Terminal 2: Nav2 + RViz for Two AMRs

```bash
source /home/nsl/Capstone-version4_complete/use_v4_env.sh

ros2 launch iw_hub_navigation multiple_robot_iw_hub_navigation.launch.py \
  map:=/home/nsl/Capstone-version4_complete/occupancy_map/maps/Map01.yaml \
  use_rviz:=True
```

### Terminal 3: Two-AMR Planner

```bash
source /home/nsl/Capstone-version4_complete/use_v4_env.sh
ros2 launch amr_navigation amr_navigation.launch.py
```

### Terminal 4: Optional Log Check

```bash
tail -f /home/nsl/Capstone-version4_complete/iw_hub_ros_log
```

## Rebuild Guide

Only the dedicated overlay in this folder needs to be rebuilt. Never rebuild
`amr_multi_ws` or `amr_one_ws` for this project.

```bash
source /home/nsl/Capstone-version4_complete/use_v4_env.sh
cd /home/nsl/Capstone-version4_complete/colcon_ws
colcon build --packages-select amr_navigation --symlink-install
```

YAML changes (e.g. `pallet_rules.yaml`) do NOT require a rebuild — they are
loaded at planner launch time.

Mission state 세분화 (총 17곳):

AMR1: MOVE_TO_PRE_DOCK → DIGGING → LIFTING_UP → TRANSPORTING → ALIGNING_TO_STAY → MOVING_TO_STAY → WAIT → MOVE_TO_RELOCATION → RELOCATING → LOWERING → RETURNING → MOVING_HOME → COMPLETED

AMR2: WAIT_DELAYED_START → MOVE_TO_PRE_DOCK → APPROACHING_GATE → WAIT_AT_GATE → MOVE_TO_PRE_DOCK → DIGGING → LIFTING_UP → TRANSPORTING → MOVING_TO_PACKING → COMPLETED


## Version History

- version 4
  - **다중 주문 큐 처리**
    - `target_pallets` 리스트 파라미터 신설 (기존 `target_pallet` 단일 호환). 리스트가 비어 있으면 기존 단일 동작.
    - 우선순위 정렬 함수화: `sort_orders_by_priority(orders)` (알파벳·숫자 desc, 예: `E_02 > B_02`)
    - 주문 큐를 미리 모두 풀어 `order_plans` 리스트로 저장하고, AMR1/AMR2 각자 인덱스로 진행
  - **AMR1 후반 동작 변경**: RELOCATING 후진 끝나서 pre_dock 도착 시
    - 큐에 다음 주문 있으면 → Nav2로 다음 주문의 `blocker_pre_dock`으로 이동 (DIGGING 재시작)
    - 없으면 → 기존대로 초기 위치로 복귀
  - **AMR2 PackingStation 새 시퀀스**: 도착 시 `MOVING_TO_PACKING → PACKING_FINALIZING → PACKING_LIFTDOWN → PACKING_TURN_180 → (다음 주문 Nav2 또는 COMPLETED)`
    - 도착 즉시 `pallet_delete.json` 발행 → Isaac Sim bridge가 해당 PalletBin을 `MakeInvisible()` (시각적 delete)
    - lift_down (위치 0.0) 명령 후 검증 대기
    - 다음 주문 있으면 제자리 180° 회전 후 Nav2로 다음 주문의 `target_pre_dock` 이동
    - 다음 주문 없으면 lift_down까지만 하고 정지 (180° 생략)
  - **다중 파레트 노란색 하이라이트**: 큐 안의 모든 target 파레트가 동시에 노란색. 배달 완료된 파레트는 `pallet_delete`로 시각적 사라지면서 자동 해제
  - **신규 IPC**: `isaac_lift_bridge.py`가 `pallet_delete.json`을 watch — `target_prim_path` 값으로 prim을 `UsdGeom.Imageable.MakeInvisible()` 처리
  - **Pre-dock 제자리 회전 단순화 (3-step → cruise+stop)**: `_pre_turn_forward_step` 흐름이
    - 정지마찰 첫 깰 때만 boost ramp (0.7 → 2.0 rad/s)
    - 이후 cruise 일정 속도 **0.5 rad/s** (unloaded/loaded 동일, 감속 단계 없음)
    - 목표 ±5° 도달 시 cmd=0 publish + dock 즉시 진입 (`start_settle` 단계 제거)
    - stall 재발동 차단: pre_turn_forward 및 lift_align은 boost 일회성. 단, stay_align 등은 기존 stall 재발동 유지
  - **moving_floor 스케일링 (목표 통과 후 진동 방지)**: yaw_changed=True 분기에서 boost_floor를 `moving_floor × min(1, |yaw_error|/scale_window)` 로 줄임. 목표 yaw에 가까워질수록 brake가 자유롭게 cmd를 0까지 끌어내려 overshoot 후 진동 차단
  - **Lift_align 속도 분리 + 별도 boost cap**: `lift_align_max_angular_speed` 0.4 (unloaded), `lift_align_loaded_max_angular_speed` 0.5 (loaded). `in_place_breakaway_lift_align_static_max_angular_speed` 1.2 (다른 phase의 2.0 대비 약하게)
  - **Isaac Sim 휠 비대칭 stiction 차단**: `isaac_lift_bridge.py`에 휠/캐스터 전용 물리 머티리얼 (`CapstoneWheelFrictionPhysics`, **friction 5.0**) 신설. `left_wheel` / `right_wheel` / `left_caster` / `right_caster` / `left_swivel` / `right_swivel` (양 AMR 총 12개 prim)에 강제 바인딩하여 좌/우 대칭 마찰 보장. lift/pallet contact는 기존 high-friction(10000) 유지
  - **dock 전진 동작 보강**
    - `dock_speed` 1.2 m/s 유지하되 `dock_ramp_duration_sec` 1.0 → **2.5** 로 늘려 초기 휠 비대칭 슬립 차단
    - `dock_on_move_max_angular_speed` 0.55 → **0.349** (20°/s)로 cross-track 보정 amplitude 절반 감소
  - **AMR1 RELOCATING `LOWERING` timeout 방지**: lift_down 검증 timeout 시 강제 reverse 진입 (영구 stuck 차단)
  - **신규 파라미터** (총합):
    - 큐/packing: `target_pallets`, `pallet_delete_cmd_file`, `amr2_packing_post_delete_wait_sec`, `amr2_packing_turn_target_offset_rad`, `amr2_packing_turn_tolerance`, `amr2_packing_turn_gain`, `amr2_packing_turn_max_angular_speed`
    - 회전 ceiling: `in_place_breakaway_post_breakthrough_ceiling_unloaded`, `in_place_breakaway_post_breakthrough_ceiling_loaded`, `in_place_breakaway_lift_align_static_max_angular_speed`, `in_place_breakaway_moving_floor_scale_window`, `lift_align_loaded_max_angular_speed`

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
