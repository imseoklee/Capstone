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

## Dashboard (브라우저에서 한 번에)

```bash
python3 ~/Capstone-Dashboard/dashboard.py
# -> http://127.0.0.1:8770
```

비협업(이 저장소)과 협업(v4_2)을 **한 화면에서** 기동하고 KPI 를 보는 웹 대시보드.
주문을 체크박스로 고르면(체크한 순서가 곧 실행 순서) `PalletBin_Order` 를 대신 써 주고,
실행 버튼 4개(비협업/협업 × GUI/headless)가 Isaac Sim → Nav2 → Planner 를 순서대로
자동 기동한다 — **Play 를 누를 필요가 없다.** 회차 진행률·로그·KPI 리포트·협업 vs 비협업
비교를 그 안에서 본다. 파이썬 표준 라이브러리만 쓰므로 별도 설치가 없고, ROS 를 source
하지 않은 터미널에서 띄워도 된다.

자세한 사용법과 주의사항: `~/Capstone-Dashboard/README.md`

아래의 `run_*.sh` 수동 실행은 그대로 유효하다 — 대시보드는 그 스크립트들을 감싼 것뿐이다.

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

## Headless 실행

Isaac Sim 창 없이 무인으로 돌린다. GUI 방식에서 사람이 하던 세 가지(스테이지 열기 →
Script Editor 에서 브리지 실행 → Play)를 `run_isaac_headless.py` 가 순서대로 수행한다.
**브리지 코드는 수정하지 않았다** — 표준 Isaac 런타임 API 만 쓰므로 standalone 에서도
그대로 동작한다.

RTX 라이다는 오프스크린 렌더를 계속 쓰므로 **정상 동작한다** — `headless=True` 는
"창 없음"이지 "렌더 없음"이 아니다.

### Terminal 1 (headless)

```bash
cd ~/Capstone-Capston_Workspace_One_AMR
./run_isaac_headless.sh                        # 창 없이
CAPSTONE_HEADLESS=0 ./run_isaac_headless.sh    # 같은 자동화 순서를 창 띄우고 (디버그용)
```

### Terminal 2 (Nav2) — GUI 방식과 동일

```bash
cd ~/Capstone-Capston_Workspace_One_AMR
./run_nav2.sh                          # RViz 없음 (기본)
CAPSTONE_USE_RVIZ=True ./run_nav2.sh   # RViz 켜기 (costmap 눈으로 확인할 때)
ONE_AMR_ROBOTS=1 ./run_nav2.sh         # 단일 AMR 로 전환
```

`/clock` 이 뜰 때까지 스스로 기다리므로 Terminal 1 이 headless 여도 그대로 쓴다.

### Terminal 3 (Planner) — GUI 방식과 동일

```bash
cd ~/Capstone-Capston_Workspace_One_AMR
./run_planner.sh                # 1회
REPEAT_COUNT=3 ./run_planner.sh # 3회 무인 반복
# 주문 4개 이상이면 회차 타임아웃(벽시계)도 올릴 것 — 기본 2500초는 주문 3개가 한계다
TRIAL_TIMEOUT_SEC=10000 REPEAT_COUNT=10 ./run_planner.sh
```

### Terminal 4 (Log, 선택)

```bash
tail -f $CAPSTONE_ROOT/iw_hub_ros_log        # AMR1
tail -f $CAPSTONE_ROOT/iw_hub_ros_01_log     # AMR2
tail -f $CAPSTONE_ROOT/isaac_lift_bridge_log # 리프트/삭제/리셋 브리지
```

> **Terminal 2·3·4 는 GUI 방식과 완전히 동일하다. Terminal 1 만 바뀐다.**

### 반드시 알아야 할 두 가지

**① `async rendering` 은 RTX 라이다를 죽인다 — 런처가 강제로 끈다.**

뷰포트라는 렌더 소비자가 없는 상태에서 렌더를 시뮬 스레드와 분리하면 렌더 패스가 굶고,
라이다는 그 파이프라인 위에 있어 함께 멈춘다. 그러면 AMCL 이 `map→odom` 을 못 만들고
`global_costmap` 활성화가 실패해 **Nav2 기동이 전체 중단**된다
(`Failed to bring up all requested nodes. Aborting bringup.`).

가장 위험한 건 **"빨라진 것처럼 보인다"**는 점이다. 라이다 렌더 부하가 사라져 RTF 가
0.5 → 1.0 으로 뛰지만 일을 빨리 한 게 아니라 안 한 것이다. 더 나쁜 경우엔 라이다가 기동
직후엔 나오다 나중에 멈춰, 미션이 상태 전이만 하며 완주하고 **AMR 이 팔레트를 들지 않은
채 "성공" 로그를 남긴다** — 로그만 보면 정상이라 회차 전체가 무효인 걸 모른다.
`lowLatency` 만 꺼도 동일하게 죽는다(`asyncRendering` 자체가 원인).

그래서 headless 런처는 셸에 남은 `CAPSTONE_ASYNC_RENDERING` 값을 **무시하고 0 으로
강제**한다. 실험 목적으로 켜려면 `CAPSTONE_FORCE_ASYNC=1` 을 명시해야 한다.

**② Play 는 맨 마지막, 그리고 Play *이후* 브리지를 한 번 더 실행한다.**

- Play 가 스테이지/ROS2 컨텍스트 로드보다 먼저 나가면 static TF(`tf_static`,
  transient_local/latched)가 Play 시 한 번만 발행되는 것을 놓쳐 **AMCL 이 `map→odom` 을
  영영 못 잡는다.** 그래서 확장 → 스테이지 → 브리지를 모두 끝낸 뒤 Play 하고 120 프레임
  더 돌린다.
- `dynamic_control` 의 articulation 핸들은 PhysX 초기화(=Play) 이후에만 유효하다.
  Play 전에만 잡으면 `[ERROR] Articulation not found: /iw_hub_ROS (prim valid=True)` 가
  나고 `lift_state.json` 이 계속 0 이라 **리프트가 전혀 동작하지 않는다.** 이 상태로도
  미션은 끝까지 진행되므로 특히 위험하다. 브리지에 단일 인스턴스 가드가 있어 재실행은
  안전하다.

### 기동 확인 (필수)

```bash
source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
ros2 topic hz /clock                             # 있어야 함
ros2 topic hz /iw_hub_ros/front_2d_lidar/scan    # 3 Hz 이상 — 없으면 렌더 파이프라인 문제
ros2 topic hz /iw_hub_ros/amcl_pose              # Nav2 기동 후. 없으면 static TF latch 실패
grep -i articulation $CAPSTONE_ROOT/isaac_lift_bridge_log | tail        # ERROR 없어야 함
grep "Async rendering" $CAPSTONE_ROOT/isaac_lift_bridge_log | tail -1   # OFF 여야 함
```

**라이다나 `amcl_pose` 가 안 나오면 거기서 멈출 것.** 그대로 두면 빈 포크로 미션을
완주해 결과가 통째로 무효가 된다.

Isaac 번들 Python(3.11)과 ROS Jazzy rclpy(3.12)의 ABI 가 달라 런처 내부 라이다 워치독은
대체로 실패한다(치명적이지 않음). 별도 터미널에서 감시할 것:

```bash
watch -n5 'ros2 topic hz /iw_hub_ros/front_2d_lidar/scan --window 10'
```

### 결과 확인

One_AMR 은 결과가 **네임스페이스별**이다:

```bash
cat $CAPSTONE_ROOT/result/summary.json              # 회차 집계(양쪽 로봇)
cat $CAPSTONE_ROOT/result/iw_hub_ros/trial_1.json
ls  $CAPSTONE_ROOT/result/kpi_report.html           # KPI + 간트차트
```

`summary.json` 에서 볼 것:

| 필드 | 의미 |
|---|---|
| `partial` | `true` 면 아직 진행 중(회차마다 중간 저장된다) |
| `clock` | `sim_time` 이어야 정상. `wall_clock` 이면 플래너 `use_sim_time` 미적용 |
| `trials` | 회차별 시간. **값이 모두 달라야 정상** — 같은 값이 반복되면 stale 집계 |

직전 세션 산출물은 시작할 때 `*.prev` 로 치워지므로 섞이지 않는다.

### 문제 해결

| 증상 | 조치 |
|---|---|
| `amcl_pose` 무발행 | `run_isaac_headless.py` 의 `pump(120, "post-play static TF latch")` → 300 |
| 라이다 무발행 | 브리지 로그의 `Async rendering` 이 OFF 인지 확인. ON 이면 `CAPSTONE_FORCE_ASYNC` 해제 |
| `Articulation not found` 가 Play 후에도 남음 | `pump(60, "post-play bridge re-init")` 를 늘린다 |
| 스테이지 로드 안 끝남 | `range(6000)` 을 늘린다 |
| `isaacsim` 모듈 없음 | 반드시 `~/isaacsim/python.sh` 로 실행 |
| `Could not import rclpy` 경고 | **무해**. Isaac 번들 Python 이 시스템 rclpy 를 못 읽는 것. ROS2 브리지는 자체 C++ 구현 사용 |
| Nav2 `Aborting bringup` | 라이다 무발행이 원인. 위 ① 참조 |

### v4_2 와 동시 실행은 불가

두 프로젝트가 **`ROS_DOMAIN_ID=0` 과 로봇 네임스페이스(`iw_hub_ros`, `iw_hub_ros_01`)를
공유**한다. 같이 띄우면 토픽이 충돌해 실험이 성립하지 않는다. Isaac Sim 두 인스턴스도
GPU/sim 컨텍스트가 충돌해 세그폴트가 나고(`run_isaac.sh` 가 기존 인스턴스를 죽이는 이유),
GPU 메모리도 부족하다. 병목이 GPU 이므로 병렬화 이득도 거의 없다 — **순차로 돌릴 것.**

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
