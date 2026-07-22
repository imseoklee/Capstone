# Capston Workspace (version4_2 · 협업 2 AMR)

두 대의 AMR이 **협업**해 target 팔레트를 옮기는 시나리오. 어떤 pallet line `<L>`에서
`PalletBin_<L>_01`은 앞을 막는 blocker, `PalletBin_<L>_02`가 target이다. **AMR1이
blocker를 빼서 잡고 있다가 재배치**하고, **AMR2가 target을 회수해 PackingStation에
배달**한다. 세 가지 실행 모드를 지원한다:

- **협업 단일주문** — 2대가 1주문을 협업 처리(실험1 baseline). AMR1=blocker 제거·재배치, AMR2=target 회수·배달.
- **협업 다중주문** — `PalletBin_Order` 파일의 주문 큐를 두 대가 협업으로 순차 처리(실험2). 완료된 target 팔레트만 시각적으로 사라짐.
- **반복 실험** — 같은 주문세트를 N회 자동 반복(매 회차 로봇 초기위치 teleport + 팔레트 복원)해 처리시간의 평균/표준편차 산출.

> `Capstone_One_AMR`(단일/독립 2대) 대비 이 레포는 **협업** 방식이다 — 단일 플래너 1개가
> 두 AMR을 함께 지휘한다. 코드 변경 이력은 아래 [Version History](#version-history) 참고.

## Goal

For a selected target pallet:
- `PalletBin_<L>_01` = blocker pallet
- `PalletBin_<L>_02` = target pallet

협업 흐름: AMR1이 blocker를 dig/lift → stay_zone으로 대기 → AMR2가 target을 dig/lift →
PackingStation 배달 → AMR1이 blocker를 원래 target 슬롯으로 재배치 → 둘 다 home.

## Important Path

Target environment: **ROS 2 Jazzy**. 머신별 경로는 `use_v4_env.sh` 가 세팅하는 두
환경변수로 런타임 해석(경로 하드코딩 없음):

- `CAPSTONE_ROOT` — this repo folder (default `~/Capstone-Capstone_version4_2`)
- `CAPSTONE_LIFT_DIR` — lift/IPC json dir, in-Isaac 브리지와 공유 (default `~/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation/config`)

`amr_navigation` 패키지 소스는 이 폴더 안에 있고, 공유 오버레이 `jazzy_ws` 에
**symlink** 되어 `iw_hub_navigation` 과 함께 거기서 빌드된다:

- amr_navigation source: `~/Capstone-Capstone_version4_2/amr_navigation`
  → symlinked at `~/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation`
- build overlay: `~/IsaacSim-ros_workspaces/jazzy_ws`

모든 터미널은 먼저 `use_v4_env.sh` 를 source 해야 한다(`run_*.sh` 는 내부에서 자동 source).

## Folder Layout

- `occupancy_map/` — map / robot·pallet structure files
- `amr_navigation/` — planner, launch, config, Isaac lift bridge, experiment_runner
- `environment/` — Isaac Sim USD files (`environment/usd/Capston_Map01_RE.usd`)
- `tools/` — Isaac 자동시작 Kit 스크립트(`autostart.py`, `open_stage.py`)
- `result/` — result summary / log (반복 실험은 `trial_<i>.json` + `summary.json`)

## First-time Build

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/IsaacSim-ros_workspaces/jazzy_ws
colcon build --packages-select amr_navigation iw_hub_navigation --symlink-install
source install/local_setup.bash
```

env 확인:
```bash
ros2 pkg prefix amr_navigation   # -> ~/IsaacSim-ros_workspaces/jazzy_ws/install/amr_navigation
echo "$CAPSTONE_ROOT"            # -> ~/Capstone-Capstone_version4_2
```

## Quick Start (한 방)

```bash
~/Capstone-Capstone_version4_2/run_all.sh
```
gnome-terminal 3개(Isaac / Nav2+RViz / Planner)를 자동으로 띄운다. 순서는
self-correcting(고정 sleep 아님): Nav2는 `/clock`을, Planner는 Nav2의 `bt_navigator`를
기다렸다가 실행. 느린 머신이면 각 스크립트를 따로 실행해도 된다.

전체 정지: `~/Capstone-Capstone_version4_2/stop_all.sh`

## Run Guide (수동, 3~4 터미널)

모든 터미널은 먼저 환경을 source 한다(`run_*.sh` 는 내부에서 자동 source):

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
```

### Terminal 1: Isaac Sim (완전 자동)

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_isaac.sh
```

`run_isaac.sh` 는 `tools/autostart.py` 로 **스테이지 로드 + `isaac_lift_bridge.py` 실행 +
Play/Stop/Play 까지 자동** 수행한다(Isaac 안에서 손댈 필요 없음). 타임라인이 흐르고
`/clock` 이 발행되면 성공.

- 수동으로 하고 싶으면: `CAPSTONE_AUTOPLAY=0 ./run_isaac.sh` (스테이지만 열림) → Script
  Editor 에서 `amr_navigation/isaac_lift_bridge.py` 실행 → Play/Stop/Play.

> ⚠️ `isaac_lift_bridge.py` 를 수정했으면 다시 붙여야 반영된다. 자동모드는 `./run_isaac.sh`
> 재실행(Stop→재실행→Play 자동), 수동모드는 Isaac 에서 Stop → 브리지 재실행 → Play.
> **반복 실험의 reset(teleport/팔레트 복원)은 이 브리지에 의존**하므로 최신 브리지가 붙어
> 있어야 한다.

### Terminal 2: Nav2 + RViz (2 AMR)

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_nav2.sh
```

`/clock` 이 뜰 때까지 대기 후 공유 오버레이의 `multiple_robot_iw_hub_navigation.launch.py`
로 두 AMR(`iw_hub_ros` + `iw_hub_ros_01`) Nav2 + RViz 를 띄운다.

### Terminal 3: Planner (실행 모드 선택)

`run_planner.sh` 는 Nav2(`bt_navigator`)를 기다렸다가 플래너를 실행한다.

**(A) 협업 단일/다중 주문 (실험1·실험2):**
```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_planner.sh
# 또는 직접:  ros2 launch amr_navigation amr_navigation.launch.py
```
처리할 주문은 **`amr_navigation/config/PalletBin_Order` 파일**로 정한다(한 줄에 한 주문,
빈 줄·`#` 주석 무시, 콤마 구분 허용). 1개면 단일주문, 여러 개면 두 AMR이 협업 큐로 순차 처리:
```text
# amr_navigation/config/PalletBin_Order
PalletBin_B_02
PalletBin_H_02          # 여러 줄 추가 시 다중주문
```
- 처리 순서는 우선순위 정렬(`sort_orders_by_priority`, 예 E_02 > B_02)로 재정렬된다.
- 배달 완료된 target 팔레트만 `pallet_delete` 로 시각적으로 사라진다. 큐 안 모든 target 은 시작 시 노란색 highlight.
- 파일이 비었거나 없으면 `pallet_rules.yaml` 의 `target_pallet`(단수) 단일 주문으로 fallback.
- 파일 편집은 재빌드 불필요 — 플래너만 재시작.

**(B) 반복 실험 — 같은 주문세트 N회 자동:**
```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
REPEAT_COUNT=3 ./run_planner.sh
# 또는 직접:  ros2 launch amr_navigation amr_navigation.launch.py repeat_count:=3
```
`repeat_count:=N` 회 무인 반복. 매 회차 두 AMR이 협업 미션을 완료
(`result/latest_result.json` status=`completed` = 두 AMR 모두 idle)하면
coordinator(`experiment_runner`)가 브리지에 `reset_cmd` 를 보내 로봇을 초기위치로
teleport + 팔레트 위치·가시성 복원 + lift 0 한 뒤, 초기측위(AMCL) 재발행 →
`/experiment/trial_seq` 로 플래너 재plan. 결과는 `result/trial_<i>.json` +
`result/summary.json`(평균/표준편차). `repeat_count:=1`(기본)=1회.

### Terminal 4: Log (선택)

```bash
tail -f $CAPSTONE_ROOT/iw_hub_ros_log        # AMR1
tail -f $CAPSTONE_ROOT/iw_hub_ros_01_log     # AMR2
```

## Rebuild Guide

플래너/브리지/runner 등 **Python 코드**를 수정하면 `jazzy_ws` 오버레이에서 재빌드:

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/IsaacSim-ros_workspaces/jazzy_ws
colcon build --packages-select amr_navigation iw_hub_navigation --symlink-install
source install/local_setup.bash
```

- `pallet_rules.yaml` **YAML-only** 변경은 재빌드 불필요(launch 시 로드) — 플래너만 재시작.
- `isaac_lift_bridge.py` 변경은 재빌드가 아니라 **Isaac 재실행**(`./run_isaac.sh` 재실행 또는 Script Editor 재실행)으로 반영.

## Logs and Results

- `iw_hub_ros_log` / `iw_hub_ros_01_log` — per-robot planner/runtime log (`$CAPSTONE_ROOT`)
- `isaac_lift_bridge_log` — Isaac lift bridge log
- `result/latest_result.{md,json}` — 최신 협업 미션 결과(status, total_processing_time_sec, amr1/amr2·주문별 KPI)
- `result/trial_<i>.json` — 반복 실험 회차별 결과
- `result/summary.json` — 반복 실험 집계(평균/표준편차)

IPC files (`$CAPSTONE_LIFT_DIR`): `lift_cmd.json`, `lift_state.json`, `target_visual.json`,
`pallet_delete.json`, `reset_cmd.json`/`reset_state.json`(반복 실험).

## Current Mission Flow (협업 2 AMR)

Mission state 세분화:

- **AMR1**: `MOVE_TO_PRE_DOCK` → `DIGGING` → `LIFTING_UP` → `TRANSPORTING` → `ALIGNING_TO_STAY` → `MOVING_TO_STAY` → `WAIT` → `MOVE_TO_RELOCATION` → `RELOCATING` → `LOWERING` → `RETURNING` → `MOVING_HOME` → `COMPLETED`
- **AMR2**: `WAIT_DELAYED_START` → `MOVE_TO_PRE_DOCK` → `APPROACHING_GATE` → `WAIT_AT_GATE` → `MOVE_TO_PRE_DOCK` → `DIGGING` → `LIFTING_UP` → `TRANSPORTING` → `MOVING_TO_PACKING` → `COMPLETED`

다중주문에서 AMR1은 RELOCATING 후 pre_dock 도착 시 큐에 다음 주문이 있으면 Nav2로 다음
blocker pre_dock 이동(DIGGING 재시작), AMR2는 PackingStation 도착 시
`MOVING_TO_PACKING → PACKING_FINALIZING → PACKING_LIFTDOWN → PACKING_TURN_180 → (다음 주문 Nav2 또는 COMPLETED)`.
협업이라 PackingStation 은 하나(`/Root/PackingStation_01`)만 쓴다(AMR2 배달 전용, AMR1 은
relocation 이라 배달지 충돌 없음).

## Notes

- 항상 이 폴더의 `use_v4_env.sh` 를 source 한 뒤 빌드/실행한다. ROS domain 0 에서 다른 레포
  (`Capstone_One_AMR`)와 플래너를 동시에 섞지 말 것.
- 두 번째 Isaac 인스턴스를 살아있는 인스턴스 위에 띄우면 GPU/sim 컨텍스트 충돌로 segfault
  → `run_isaac.sh`/`run_all.sh` 는 시작 시 기존 Isaac 을 정리한다(`CAPSTONE_NO_CLEAN=1` 로 skip).
- 스테이지(`Capston_Map01_RE.usd`)에 `/clock`(ROS2 Publish Clock) Action Graph 노드가 있어야
  Nav2 costmap 이 뜬다.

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

- 반복 실험 이식(One_AMR 방식): 브리지 reset IPC(teleport + 팔레트 위치·가시성 복원 + lift 0),
  플래너 `/experiment/trial_seq` 재plan 트리거, `experiment_runner` coordinator,
  `repeat_count` launch arg / `REPEAT_COUNT` env. 협업이라 `result/latest_result.json` 단일
  파일 status=`completed` 로 완료 감지. PackingStation 은 `/Root/PackingStation_01` 단일.
