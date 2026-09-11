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
- `tools/` — Isaac Kit 스크립트(`open_stage.py`; `autostart.py` 는 자동 Play 문제로 **폐기**, run_isaac.sh 는 이제 이를 쓰지 않음)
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

## Dashboard (브라우저에서 한 번에)

```bash
python3 ~/Capstone-Dashboard/dashboard.py
# -> http://127.0.0.1:8770
```

협업(이 저장소)과 비협업(One_AMR)을 **한 화면에서** 기동하고 KPI 를 보는 웹 대시보드.
주문을 체크박스로 고르면(체크한 순서가 곧 실행 순서) `PalletBin_Order` 를 대신 써 주고,
실행 버튼 4개(협업/비협업 × GUI/headless)가 Isaac Sim → Nav2 → Planner 를 순서대로
자동 기동한다 — **Play 를 누를 필요가 없다.** 회차 진행률·로그·KPI 리포트·협업 vs 비협업
비교를 그 안에서 본다. 파이썬 표준 라이브러리만 쓰므로 별도 설치가 없고, ROS 를 source
하지 않은 터미널에서 띄워도 된다.

자세한 사용법과 주의사항: `~/Capstone-Dashboard/README.md`

아래의 `run_*.sh` 수동 실행은 그대로 유효하다 — 대시보드는 그 스크립트들을 감싼 것뿐이다.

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

### Terminal 1: Isaac Sim (GUI · 수동 Play)

> 더 빠르게 돌리려면 [Headless 실행](#headless-실행-rtf-136배) 을 볼 것 — RTF 0.317 → 0.431.
> **Terminal 2·3 은 GUI 든 headless 든 완전히 동일하다.** Terminal 1 만 바뀐다.

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_isaac.sh
```

`run_isaac.sh` 는 Isaac Sim 을 ROS 2 브리지와 함께 **열기만** 한다(자동 Play 없음).
Isaac 이 뜨면 One_AMR 과 동일하게 손으로:

1. 스테이지 열기: `environment/usd/Capston_Map01_RE.usd`
2. Script Editor 에서 아래 한 줄을 붙여넣고 실행(lift bridge):

   ```python
   exec(open("/home/imseok/Capstone-Capstone_version4_2/amr_navigation/isaac_lift_bridge.py").read())
   ```

3. **Play** 를 누른다. 타임라인이 흐르고 `/clock` 이 발행되면 성공.

> ℹ️ 자동 Play/Stop/Play(`tools/autostart.py`) 설계는 폐기했다. 자동 Play 가 stage/ROS2
> 컨텍스트가 완전히 로드되기 전에 나가면서 **로봇 1의 static TF(`tf_static`, latched)가
> Play 시 한 번만 발행되는 것을 놓쳐** AMCL 이 `map` 프레임을 못 잡는 문제가 있었다. 모든 게
> 로드된 뒤 사람이 Play 를 누르면 static TF 가 깔끔하게 latch 된다.

> ⚠️ `isaac_lift_bridge.py` 를 수정했으면 Isaac 에서 Stop → 위 한 줄 재실행 → Play 로 다시
> 붙여야 반영된다. **반복 실험의 reset(teleport/팔레트 복원)은 이 브리지에 의존**하므로 최신
> 브리지가 붙어 있어야 한다.

### Terminal 2: Nav2 (2 AMR)

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_nav2.sh                          # RViz 없음 (기본)
CAPSTONE_USE_RVIZ=True ./run_nav2.sh   # RViz 켜기 (costmap 눈으로 확인할 때)
```

`/clock` 이 뜰 때까지 대기 후 공유 오버레이의 `multiple_robot_iw_hub_navigation.launch.py`
로 두 AMR(`iw_hub_ros` + `iw_hub_ros_01`) Nav2 를 띄운다.

RViz 는 순수 구독자라 꺼도 라이다·costmap·회피는 전부 그대로 동작한다. 다만 RTF 기여는
작다(실측 0.308 → 0.317). 진단이 필요할 때만 켜면 된다.

**이 터미널은 Isaac 이 GUI 든 headless 든 완전히 동일하다.**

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
- 처리 순서는 이 파일에 적힌 순서 그대로(FIFO). 맨 윗줄이 첫 주문 — 재정렬하지 않는다.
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
**주문이 4개 이상이면 `TRIAL_TIMEOUT_SEC` 도 같이 올려야 한다:**
```bash
TRIAL_TIMEOUT_SEC=10000 REPEAT_COUNT=10 ./run_planner.sh
```
`trial_timeout_sec` 은 **벽시계**다(`experiment_runner` 만 `use_sim_time` 을 켜지 않는다).
기본 2500 초는 RTF 27% 에서 sim 675 초 ≈ 주문 3개가 한계라, 주문이 더 많으면 정상 진행
중인 회차가 타임아웃으로 FAILED 처리된다. 대시보드는 주문 수에서 자동 추정해 넘긴다.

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

## Headless 실행 (RTF ~1.36배)

뷰포트 렌더가 최대 병목이다(실측: `Render Async` 스레드 1개가 99.3% 포화). 창을 없애면
그 스레드가 조립할 드로우콜이 사라져 시뮬이 빨라진다. RTX 라이다는 오프스크린 렌더를
계속 쓰므로 **정상 동작한다** — `headless=True` 는 "창 없음"이지 "렌더 없음"이 아니다.

| 조건 | RTF | 라이다 |
|---|---|---|
| GUI + RViz ON | 0.308 | 3.0 Hz |
| GUI + RViz OFF | 0.317 | 3.0 Hz |
| GUI + render scale 25% | 0.299 | 3.0 Hz |
| **headless** | **0.431** | **4.1 Hz** |

`render scale` 을 낮춰도 효과가 없는 이유: 그건 GPU 픽셀 처리량만 줄이고, 병목인
드로우콜 조립(CPU)은 그대로이기 때문이다.

### Terminal 1 (headless)

```bash
cd ~/Capstone-Capstone_version4_2
./run_isaac_headless.sh                        # 창 없이
CAPSTONE_HEADLESS=0 ./run_isaac_headless.sh    # 같은 자동화 순서를 창 띄우고 (디버그용)
```

GUI 방식에서 사람이 하던 세 가지(스테이지 열기 → Script Editor 에서 브리지 실행 → Play)를
`run_isaac_headless.py` 가 순서대로 수행한다. **브리지 코드는 수정하지 않았다** — 표준
Isaac 런타임 API 만 쓰므로 standalone 에서도 그대로 동작한다.

### Terminal 2 (Nav2) — GUI 방식과 동일

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_nav2.sh                          # RViz 없음 (기본)
CAPSTONE_USE_RVIZ=True ./run_nav2.sh   # RViz 켜기
```

`/clock` 이 뜰 때까지 스스로 기다리므로 Terminal 1 이 headless 여도 그대로 쓴다.

### Terminal 3 (Planner) — GUI 방식과 동일

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
cd ~/Capstone-Capstone_version4_2
./run_planner.sh                # 1회
REPEAT_COUNT=3 ./run_planner.sh # 3회 무인 반복
```

`bt_navigator` 2개가 뜰 때까지 스스로 기다린다.

### Terminal 4 (Log, 선택)

```bash
tail -f $CAPSTONE_ROOT/iw_hub_ros_log        # AMR1
tail -f $CAPSTONE_ROOT/iw_hub_ros_01_log     # AMR2
tail -f $CAPSTONE_ROOT/isaac_lift_bridge_log # 리프트/삭제/리셋 브리지
```

> **Terminal 2·3·4 는 GUI 방식과 완전히 동일하다. Terminal 1 만 바뀐다.**

### 순서가 중요한 두 지점

**① Play 는 맨 마지막에.** 스테이지/ROS2 컨텍스트 로드보다 Play 가 먼저 나가면
static TF(`tf_static`, transient_local/latched)가 Play 시 한 번만 발행되는 것을 놓쳐
**AMCL 이 `map→odom` 을 영영 못 잡는다.** 그래서 확장 → 스테이지 → 브리지를 모두 끝낸 뒤
Play 하고, 120 프레임을 더 돌려 latch 를 확실히 한다.

**② Play *이후* 브리지를 한 번 더 실행한다.** `dynamic_control` 의 articulation 핸들은
PhysX 초기화(=Play) 이후에만 유효하다. Play 전에만 잡으면 이렇게 실패한다:

```
[ERROR] Articulation not found: /iw_hub_ROS   (prim valid=True)
[WARN]  Lift verify timeout ... current=0.0000
```

이 상태로도 **미션은 끝까지 진행된다** — 두 AMR 이 팔레트를 들지 않은 채 상태 전이만
하며 완주한다(실측). 로그만 보면 정상으로 보이므로 특히 위험하다. 브리지에 단일 인스턴스
가드가 있어 재실행은 안전하다.

### 기동 확인 (필수)

```bash
source ~/Capstone-Capstone_version4_2/use_v4_env.sh
ros2 topic hz /clock                              # ~25 Hz
ros2 topic hz /iw_hub_ros/front_2d_lidar/scan     # ~4 Hz — 없으면 렌더 파이프라인 문제
ros2 topic hz /iw_hub_ros_01/amcl_pose            # Nav2 기동 후. 없으면 static TF latch 실패
grep -i articulation $CAPSTONE_ROOT/isaac_lift_bridge_log | tail   # ERROR 없어야 함
```

**라이다나 `amcl_pose` 가 안 나오면 거기서 멈출 것.** 그대로 두면 위 ②처럼 빈 포크로
미션을 완주해 결과가 통째로 무효가 된다.

### 문제 해결

| 증상 | 조치 |
|---|---|
| `amcl_pose` 무발행 | `run_isaac_headless.py` 의 `pump(120, "post-play static TF latch")` → 300 |
| 스테이지 로드 안 끝남 | 같은 파일 `range(6000)` 을 늘린다 |
| `Articulation not found` 가 Play 후에도 남음 | `pump(60, "post-play bridge re-init")` 를 늘린다 |
| `isaacsim` 모듈 없음 | 반드시 `~/isaacsim/python.sh` 로 실행 |
| `Could not import rclpy` 경고 | **무해**. Isaac 번들 Python 이 시스템 rclpy 를 못 읽는 것. ROS2 브리지는 자체 C++ 구현 사용 |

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
    - ~~우선순위 정렬 함수화: `sort_orders_by_priority(orders)` (알파벳·숫자 desc, 예: `E_02 > B_02`)~~ → **철회됨**: 현재는 `PalletBin_Order` 에 적힌 순서 그대로(FIFO) 처리하며, 정렬 함수는 제거되었다.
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
