# Capston Workspace One AMR

단일 AMR 시나리오 기반 워크스페이스. 세 가지 실행 모드를 지원한다:

- **단일 AMR (1대)** — 한 로봇이 blocker 추출 → 재배치 → target 배달을 순차 수행 (실험1 baseline).
- **2대 독립 병렬** — 두 로봇(`iw_hub_ros`, `iw_hub_ros_01`)이 협업 없이 각자 다른 주문을 동시 처리 (실험2). 각 로봇 전용 PackingStation(`_01`/`_02`)으로 배달지 분리.
- **반복 실험** — 같은 주문세트를 N회 자동 반복(매 회차 로봇 초기위치 teleport + 팔레트 복원)해 처리시간의 평균/표준편차 산출.

> 코드 변경 이력은 [CHANGELOG.md](CHANGELOG.md) 참고.

## Goal

For a selected target pallet:
- `PalletBin_<L>_01` = blocker pallet
- `PalletBin_<L>_02` = target pallet

단일 AMR 흐름: `pre_dock` 이동 → blocker dig/lift → `blocker_pallet_wait_pose` 로 운반 → `pre_dock` 복귀 → target dig → packing 배달 → blocker 재배치 → home.

## Important Path

Target environment: **ROS 2 Jazzy**. 머신별 경로는 `use_one_amr_env.sh` 가 세팅하는 두 환경변수로 런타임 해석:

- `CAPSTONE_ROOT` — this repo folder (default `~/Capstone-Capston_Workspace_One_AMR`)
- `CAPSTONE_LIFT_DIR` — lift/IPC json dir, in-Isaac 브리지와 공유 (default `$CAPSTONE_ROOT/amr_navigation/config`)

패키지는 이 폴더 안의 **self-contained colcon workspace**(`colcon_ws/`, `src/amr_navigation` → `../../amr_navigation` symlink)에서 빌드. Nav2 / `iw_hub_navigation` 은 공유 오버레이 `~/IsaacSim-ros_workspaces/jazzy_ws` 에서 제공(`use_one_amr_env.sh` 가 함께 source).

## Folder Layout

- `occupancy_map/` — map / robot·pallet structure files
- `amr_navigation/` — planner, launch, config, Isaac lift bridge, experiment_runner
- `environment/` — Isaac Sim USD files
- `result/` — result summary / log (반복 실험은 `result/<ns>/` + `summary.json`)

## First-time Build

```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
cd ~/Capstone-Capston_Workspace_One_AMR/colcon_ws
colcon build --symlink-install --packages-select amr_navigation
source install/local_setup.bash
```

## Run Guide

모든 터미널은 먼저 환경을 source 한다(`run_*.sh` 는 내부에서 자동 source):

```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
```

### Terminal 1: Isaac Sim (공통)

```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
cd ~/Capstone-Capston_Workspace_One_AMR
./run_isaac.sh
```

Isaac 열린 후:
- 스테이지 `environment/usd/Capston_Map01_RE.usd` 열기
- Script Editor 에서 `amr_navigation/isaac_lift_bridge.py` 실행

```bash
exec(open("/home/imseok/Capstone-Capston_Workspace_One_AMR/amr_navigation/isaac_lift_bridge.py").read())
```
- **▶ Play** (타임라인이 흐르고 `/clock` 이 발행되는지 확인)

> ⚠️ 브리지(`isaac_lift_bridge.py`) 코드를 수정했으면 **Stop → 브리지 재실행 → Play** 순서로 다시 붙여야 반영된다(lift/reset/target_visual IPC).

### Terminal 2: Nav2 + RViz

**단일 AMR (1대):**
```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
ros2 launch amr_navigation nav2.launch.py
```
namespace `iw_hub_ros` 하나, RViz 1개.

**2대 (독립 병렬 / 반복 실험):**
```bash
cd ~/Capstone-Capston_Workspace_One_AMR
./run_nav2.sh
```
`ONE_AMR_ROBOTS=2`(기본)로 멀티로봇 launch → `iw_hub_ros` + `iw_hub_ros_01`, RViz 2개. `/clock` 대기 후 자동 실행. (`ONE_AMR_ROBOTS=1 ./run_nav2.sh` 로 단일 전환)

### Terminal 3: Planner (실행 모드 선택)

**주문은 파일로 지정한다** — `amr_navigation/config/PalletBin_Order` 를 편집(한 줄에 한
주문, 빈 줄·`#` 주석 무시, 콤마 구분도 허용). 재빌드 불필요, 플래너만 재시작하면 반영.

```text
# amr_navigation/config/PalletBin_Order
PalletBin_B_02          # 주문 1개 → 단일 AMR(1대) 동작
PalletBin_H_02          # 2개 이상 → 두 로봇이 공유 큐로 work-stealing
```
- 주문 수에 따라 자동 결정: **1개면 1대만**(다른 로봇 idle), **2개 이상이면 두 로봇이
  동시·독립 처리**(서로 먼 line 으로 두면 충돌 회피). 주문 수 > 로봇 수(2)면 로봇이 idle
  될 때마다 다음 미예약 주문을 이어받는다.
- 각 로봇이 **파일 순서대로** 미예약 주문을 원자적으로 예약(`order_status.json` + fcntl
  파일락) → blocker+target 처리 → packing 배달 → 다음 주문 → 큐 소진 시 완료.
- 시작하자마자 **파일의 모든 주문 파레트가 노란색** highlight. `order_status.json` 은 실행
  시 자동 초기화. 상태 확인: `cat amr_navigation/config/order_status.json`.
- 유효 주문: `PalletBin_A_02` ~ `PalletBin_L_02` (blocker `_01` 은 자동 계산).

**(A) 단일/다중 주문 (실험1·실험2):**
```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
./run_planner.sh
```
`PalletBin_Order` 에 적힌 주문을 처리한다(1개=1대, 2개 이상=2대). 1대만 쓸 땐 Terminal 2 도
단일(`nav2.launch.py`, `ONE_AMR_ROBOTS=1 ./run_nav2.sh`)로 둘 수 있다.

**(B) 반복 실험 — 같은 주문세트 N회 자동:**
```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
ros2 launch amr_navigation amr_navigation.launch.py repeat_count:=3
# 또는:  REPEAT_COUNT=3 ./run_planner.sh
```
`repeat_count:=N` 회 무인 반복(매 회차 리셋 → 재plan). 결과는 `result/<ns>/trial_<i>.json` +
`result/summary.json`(평균/표준편차). `repeat_count:=1`(기본) 이면 1회.

### Terminal 4: Log (선택)

```bash
tail -f $CAPSTONE_ROOT/iw_hub_ros_log        # AMR1
tail -f $CAPSTONE_ROOT/iw_hub_ros_01_log     # AMR2 (2대 모드)
```

전체 정지: `~/Capstone-Capston_Workspace_One_AMR/stop_all.sh`

## Rebuild Guide

플래너/브리지/runner 등 **Python 코드**를 수정하면 재빌드:

```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
cd ~/Capstone-Capston_Workspace_One_AMR/colcon_ws
colcon build --symlink-install --packages-select amr_navigation
```

- `pallet_rules.yaml` **YAML-only** 변경은 재빌드 불필요(launch 시 로드) — 플래너만 재시작.
- `isaac_lift_bridge.py` 변경은 재빌드가 아니라 **Isaac Script Editor 재실행**으로 반영.

## Logs and Results

- `iw_hub_ros_log` / `iw_hub_ros_01_log` — per-robot planner/runtime log
- `isaac_lift_bridge_log` — Isaac lift bridge log
- `result/<ns>/latest_result.{md,json}` — 로봇별 최신 결과(2대 모드)
- `result/<ns>/trial_<i>.json` — 반복 실험 회차별 결과
- `result/summary.json` — 반복 실험 집계(평균/표준편차)

IPC files (`amr_navigation/config/`): `lift_cmd_<ns>.json`, `lift_state.json`, `pallet_delete.json`, `target_visual_<ns>.json`, `reset_cmd.json`/`reset_state.json`(반복 실험).

## Current Mission Flow (single AMR)

단일 AMR 이 digging 을 두 번 수행:

1. blocker dig → `MOVE_TO_PRE_DOCK` → `DIGGING` → `LIFTING_UP` → `TRANSPORTING` → `ALIGNING_TO_BLOCKER_WAIT` → `MOVING_TO_BLOCKER_WAIT` → `WAIT` → `LOWERING`
2. target dig → `MOVE_TO_PRE_DOCK` → `DIGGING` → `LIFTING_UP` → `TRANSPORTING` → `ALIGNING_TO_TARGET_WAIT` → `MOVING_TO_TARGET_WAIT` → `WAIT` → `LOWERING`
3. blocker 재배치 → `MOVE_TO_PRE_DOCK` → `LIFTING_UP` → `MOVE_TO_RELOCATION` → `RELOCATING` → `LOWERING` → `RETURNING`
4. target 배달 → `MOVE_TO_TARGET_WAIT_POSE` → `LIFTING_UP` → `MOVING_TO_PACKING` → `COMPLETED`

용어: `blocker_pallet_wait_pose`(블로커 임시), `target_pallet_wait_pose`(타겟 임시), `pre_dock`(각 dig/relocation 전 공용 진입 pose).

2대 독립 모드에서는 각 인스턴스가 위 흐름을 자기 로봇/주문에 대해 독립 수행한다.

## Notes

- 항상 이 폴더의 `use_one_amr_env.sh` 를 source 한 뒤 빌드/실행한다.
- 2대 모드는 스테이지에 `iw_hub_ROS_01` prim + 네임스페이스 Action Graph 가 있어야 한다(현재 스테이지에 포함). PackingStation 은 `PackingStation_01`/`_02` 두 prim 필요 — GUI 추가 후 `main.py`(Isaac Script Editor) 로 `prim_structure.txt` 갱신.
- 협업 2대 시나리오는 별도 repo(`Capstone-Capstone_version4_2`, `use_v4_env.sh`) — ROS domain 0 에서 동시에 섞지 말 것.
