import json
import math
import omni.physx as _physx
import omni.timeline
import omni.usd
import os
from pxr import Gf, Sdf, UsdGeom, UsdPhysics, UsdShade

try:
    from pxr import PhysxSchema
except ImportError:  # pragma: no cover - only resolved inside Isaac Sim
    PhysxSchema = None

try:
    import carb
except ImportError:  # pragma: no cover - only resolved inside Isaac Sim
    carb = None

# SimulationContext 는 **지연 import**한다(_load_simulation_context 참조).
# omni.isaac.core 를 import 하면 isaacsim.core.utils.torch 를 거쳐 torch 가 로드되는데,
# Script Editor 에서 이 스크립트를 두 번째 실행하면 torch 의 C++ 등록이 중복되어
#   RuntimeError: Only a single TORCH_LIBRARY can be used to register the namespace prims
# 로 브리지가 아예 안 뜬다. 이 클래스를 쓰는 기능(PERF_SET_SIMULATION_DT)은 기본 OFF 라
# 평소에는 torch 를 건드릴 이유가 전혀 없다.
SimulationContext = None


def _load_simulation_context():
    """PERF_SET_SIMULATION_DT 가 켜졌을 때만 호출한다(torch 로드를 유발함)."""
    global SimulationContext
    if SimulationContext is None:
        try:
            from omni.isaac.core.simulation_context import (
                SimulationContext as _SimulationContext,
            )

            SimulationContext = _SimulationContext
        except Exception:  # noqa: BLE001 - only resolvable inside Isaac Sim
            return None
    return SimulationContext

try:
    import omni.graph.core as og
except ImportError:  # pragma: no cover - only resolved inside Isaac Sim
    og = None

# This script runs inside Isaac Sim (no ROS/ament), so paths come from env vars
# with portable defaults. $CAPSTONE_LIFT_DIR must match the planner's
# lift_cmd_file/lift_state_file (see amr_navigation.launch.py).
_LIFT_CONFIG_DIR = os.path.expanduser(
    os.environ.get(
        "CAPSTONE_LIFT_DIR",
        "~/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation/config",
    )
)
_CAPSTONE_ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
)

ROBOT_PRIM_BY_NAMESPACE = {
    "iw_hub_ros": "/iw_hub_ROS",
    "iw_hub_ros_01": "/iw_hub_ROS_01",
}

# 팔레트 물리 마찰. 10000 은 PhysX 통상 범위(0.5~1.5)를 1만 배 벗어난 값이라,
# 포크가 팔레트에 들어간 상태에서 제자리 회전이 물리적으로 막힐 수 있다
# (One_AMR lift_align 데드락 의심 원인).
# **주의**: 이 상수가 USD 스테이지의 값을 런타임에 덮어쓴다. USD 만 고치면
# 무효다 — 실측으로 확인했다(USD 를 50 으로 고쳤는데 로그에 계속 10000 이 찍혔다).
HIGH_FRICTION_VALUE = 50.0
PHYSICS_MATERIAL_PRIM_PATH = "/Root/Looks/CapstoneHighFrictionPhysics"
PALLET_PRIM_PREFIX = "PalletBin_"
# PackingStation prim 트리의 콜라이더를 끈다(AMR 이 배달 진입 시 부딪히지 않게).
# 경로에 이 키워드가 들어간 모든 prim 이 대상(/Root/PackingStation_01 …).
PACKING_STATION_PRIM_KEYWORD = "PackingStation"
# 배달로 숨긴(MakeInvisible) 팔레트는 콜라이더가 남아 AMR 과 충돌한다. 그래서 초기 pose
# 기준 +X 로 크게 옮겨(그레이브야드) 경로에서 치운다(reset 시 초기 슬롯으로 복원).
PALLET_GRAVEYARD_OFFSET_X = 1000.0
# soft reset 은 물리가 도는 중에 팔레트를 텔레포트한다. 수백 초 동안 접촉 상태로 안정돼
# 있던 팔레트를 authored 좌표로 되돌리면 미세 관통이 생기고, PhysX 가 그걸 한 스텝에
# 밀어내면서 팔레트가 튕겨 날아간다. 대책 3종:
#  (1) 실제로 움직인 팔레트만 되돌린다(대부분은 제자리이므로 건드릴 이유가 없다).
PALLET_RESTORE_POSITION_EPSILON = 0.05
#  (2) 되돌린 팔레트는 몇 프레임 동안 매 스텝 위치·속도를 재고정해 충격을 흡수한다.
PALLET_RESETTLE_FRAMES = 40
#  (3) depenetration 속도 캡. ★ 2026-08-03: One_AMR 과 동일하게 0.5 로 맞춘다.
#      과거 기록: 0.1 m/s 를 걸었더니 리셋과 무관하게 **첫 Play 부터** 팔레트가 튀었다
#      (캡을 걸면 authored 상태의 미세 관통이 한 스텝에 안 풀리고, 솔버가 여러 스텝에
#      걸쳐 보정 임펄스를 쌓다가 한꺼번에 튕겨낸다). 그래서 None(비활성)으로 두었었다.
#      그러나 One_AMR 은 **0.5** 로 장기간 안정 동작 중이고 하강 흔들림도 없다 —
#      0.1 이 지나치게 낮았던 것으로 보인다. 0.5 로 맞춰 One_AMR 과 동일화한다.
#      ※ 첫 Play 에서 팔레트가 튀면 이 한 줄만 None 으로 되돌리면 원복된다
#        (아래 _apply_pallet_depenetration_cap 이 None 이면 그대로 건너뛴다).
PALLET_MAX_DEPENETRATION_VELOCITY = 0.5

# === Decorative-collision policy (CPU physics reduction) ===
# Headless was CPU-physics-bound (kit ~511% CPU); some warehouse meshes fail GPU
# collision cooking and fall back to CPU collision. Disabling colliders on static
# decor the AMR never physically touches removes that per-step cost. In THIS
# stage the decor are *dynamic rigid bodies*, so disabling only the collider makes
# them fall through the floor under gravity — we therefore disable BOTH the
# RigidBody (rigidBodyEnabled=False → frozen/static, no gravity) AND the Collider
# (collisionEnabled=False → no collision cost). RTX lidar raycasts render geometry
# (not colliders), so /scan / AMCL are unaffected. Both opinions are authored in
# the session layer, so they revert on stage reload unless saved — run-scoped.
PERF_DISABLE_DECOR_COLLISION = True
# Mode (user choice): disable collision on EVERY collider prim EXCEPT those under
# COLLISION_KEEP_PATH_PREFIXES. Keep = only the AMRs, the pallets, and the floor —
# everything else (shelves, racks, lamps, signs...) loses its collider.
COLLISION_DISABLE_ALL_EXCEPT_KEEP = True
# Used only when COLLISION_DISABLE_ALL_EXCEPT_KEEP is False: explicit disable list.
COLLISION_DISABLE_PATH_PREFIXES = [
    # e.g. "/Root/Shelf_", "/Root/RackSmall_",
]
# Colliders to ALWAYS keep. Missing the floor here would drop the AMRs/pallets
# through the world, so both the visual floor (/Root/SM_floor*) and the physics
# /Root/GroundPlane are kept. (Verified against collider_inventory.log.)
COLLISION_KEEP_PATH_PREFIXES = [
    "/iw_hub_ROS",        # both AMRs (/iw_hub_ROS and /iw_hub_ROS_01) — docking
    "/Root/PalletBin_",   # all pallets — lifted / docked
    "/Root/SM_floor",     # warehouse floor tiles
    "/Root/GroundPlane",  # physics ground plane
]
COLLIDER_INVENTORY_LOG_PATH = os.path.join(_CAPSTONE_ROOT, "collider_inventory.log")

# === 팔레트/셸프 위 카고(SmallKLT 박스) 물리 단순화 — One_AMR 과 동일 ===
# ★ 2026-08-03: v4_2 에서만 팔레트를 내려놓을 때 흔들리는 문제의 직접 원인.
# 스테이지 전체에 SmallKLT_Visual_* 박스가 다수(팔레트당 36개) 있고 전부 동일한
# small_KLT_visual_collision.usd 를 참조한다. 이 애셋은 박스당 충돌 shape 를 1개
# 갖는다. 위 COLLISION_KEEP_PATH_PREFIXES 에 "/Root/PalletBin_" 이 들어 있어서
# 카고 박스 충돌이 **전부 살아남고**, 하강 접촉 구간에서 팔레트 1개당 37개(팔레트
# 1 + 카고 36)의 콜라이더가 동시에 접촉을 만들어 지터가 된다. One_AMR 은 이 참조를
# 시각 전용 애셋으로 바꿔 카고 충돌을 0으로 만들었고 흔들림이 없다.
#
# 리프트 시 박스가 함께 들리는 이유는 '충돌 접촉'이 아니라 '트랜스폼 부모-자식'
# 관계다 — 팔레트당 rigid body 는 /Root/PalletBin_<L> 하나뿐이고 박스는 그 자식
# Xform 이다. 따라서 카고의 개별 충돌 shape 는 리프트에 전혀 불필요한 물리 부하다.
# 세션 스코프라 스테이지를 저장(Ctrl+S)하지 않으면 리로드 시 원복된다.
# Play 전에 적용해야 PhysX 씬이 카고 충돌 없이 빌드된다.
PERF_SIMPLIFY_CARGO_PHYSICS = True
CARGO_PRIM_NAME_PREFIX = "SmallKLT_Visual_"
CARGO_COLLISION_ASSET_SUFFIX = "small_KLT_visual_collision.usd"
CARGO_VISUAL_ONLY_ASSET_SUFFIX = "small_KLT_visual.usd"

LIFT_CONTACT_PRIM_PATHS = [
    "/iw_hub_ROS/lift",
    "/iw_hub_ROS_01/lift",
]
# AMR 휠/캐스터에도 동일한 friction material 강제 적용 → 좌/우 비대칭 stiction
# 으로 인한 yaw drift 차단. Isaac Sim USD 임포트 시 휠마다 다른 기본 마찰
# 머티리얼이 붙어있을 수 있는데, 우리 머티리얼로 덮어써서 대칭성 보장.
WHEEL_CONTACT_PRIM_PATHS = [
    "/iw_hub_ROS/left_wheel",
    "/iw_hub_ROS/right_wheel",
    "/iw_hub_ROS/left_caster",
    "/iw_hub_ROS/right_caster",
    "/iw_hub_ROS/left_swivel",
    "/iw_hub_ROS/right_swivel",
    "/iw_hub_ROS_01/left_wheel",
    "/iw_hub_ROS_01/right_wheel",
    "/iw_hub_ROS_01/left_caster",
    "/iw_hub_ROS_01/right_caster",
    "/iw_hub_ROS_01/left_swivel",
    "/iw_hub_ROS_01/right_swivel",
]
# 휠 friction 값 — lift/pallet은 10000으로 충분히 단단히 잡지만 휠은 너무
# 높으면 회전 시 락업/예측불능 거동 위험. 5 정도면 일반 고무 휠 수준의 그립.
WHEEL_FRICTION_VALUE = 5.0
WHEEL_PHYSICS_MATERIAL_PRIM_PATH = "/Root/Looks/CapstoneWheelFrictionPhysics"

LIFT_CMD_PATH = os.path.join(_LIFT_CONFIG_DIR, "lift_cmd.json")
LIFT_STATE_PATH = os.path.join(_LIFT_CONFIG_DIR, "lift_state.json")
TARGET_VISUAL_CMD_PATH = os.path.join(_LIFT_CONFIG_DIR, "target_visual.json")
PALLET_DELETE_CMD_PATH = os.path.join(_LIFT_CONFIG_DIR, "pallet_delete.json")
# 반복 실험(experiment_runner): coordinator 가 reset_cmd.json(seq + poses)을 쓰면 브리지가
# 로봇을 초기위치로 teleport + 팔레트 위치·가시성 복원 + lift 0 하고 reset_state.json 에
# done_seq 를 남긴다. (One_AMR 반복 실험 인프라와 동일 포맷.)
RESET_CMD_PATH = os.path.join(_LIFT_CONFIG_DIR, "reset_cmd.json")
RESET_STATE_PATH = os.path.join(_LIFT_CONFIG_DIR, "reset_state.json")
ROBOT_SPAWN_Z = 0.08  # Map01_robot_structure.txt 의 로봇 z
# reset 은 timeline Stop→Play 로 스테이지를 authored 초기상태로 네이티브 리셋한다(로봇·
# 팔레트·lift 전부, 텔레포트 아티팩트/튕김 없음). Play 후 물리 씬·dc 핸들이 재빌드되므로,
# 이 프레임 수만큼 기다린 뒤 dc 핸들을 재획득하고 lift0 + reset_state 를 기록한다.
RESET_REINIT_FRAMES = 20
# 물리 콜백 안에서 stop() 직후 같은 프레임에 play() 하면 무시된다. app-update 스트림으로
# 이 프레임 수만큼 지연 후 play() 를 호출해야 확실히 재생된다(자동 Play).
RESET_PLAY_DELAY_FRAMES = 4
BRIDGE_LOG_PATH = os.path.join(_CAPSTONE_ROOT, "isaac_lift_bridge_log")
LIFT_JOINT_NAME = "lift_joint"
POLL_INTERVAL = 1
LIFT_RAMP_DURATION_SEC = 0.5
# ★ 2026-08-02: 하강 2구간 램프(One_AMR 과 동일). 팔레트를 내려놓을 때 접촉 구간을
# 천천히 지나야 포크가 팔레트를 끌지 않는다. 단일 0.5초 램프면 하강이 1초 만에 끝나고
# 로봇이 곧바로 빠져나가며 팔레트가 틀어진다(마찰 50).
LIFT_LOWER_SLOW_ZONE_BOTTOM = 0.005   # 이 높이까지가 '접촉' 구간
LIFT_LOWER_SLOW_DURATION_SEC = 3.5    # 접촉 구간 하강 시간
LIFT_LOWER_FAST_DURATION_SEC = 1.0    # 분리 구간 하강 시간
LIFT_DRIVE_MAX_FORCE = 200000.0
LIFT_DRIVE_STIFFNESS = 440000.0
LIFT_DRIVE_DAMPING = 24000.0

# --- Performance tuning (frame-drop / RTF fix) ---
# Isaac Sim 시각화 시 real-time-factor가 ~17%까지 떨어지는 문제 대응. 각 항목은
# 독립 토글이라 특정 설정이 문제를 일으키면 그것만 끄고 나머지는 유지 가능.
PERF_ENABLE_GPU_DYNAMICS = True            # (4) PhysX를 GPU 전용 실행으로 전환
PERF_DISABLE_PHYSICS_USD_WRITEBACK = True  # (2)(3) 매 스텝 USD 쓰기-백 차단
# (1) SimulationContext 기반 렌더 분리는 수동 타임라인 Play 모드에서는 효과가
# 없고(이 설정은 world.step() 루프에서만 동작), 두 번째 브리지 실행 시 기존
# 싱글톤과 충돌해 경고만 냄. 렌더 분리는 async rendering(아래)이 대신하므로 OFF.
PERF_SET_SIMULATION_DT = False
PERF_PHYSICS_DT = 1.0 / 60.0
PERF_RENDERING_DT = 1.0 / 30.0
# async rendering ON: 렌더를 시뮬(물리) 스레드에서 분리 → 물리가 렌더를 안
# 기다리고 진행하므로 RTF가 오름. 도킹 물리에는 영향 없음(렌더만 분리). 대신
# viewport가 약간 끊기거나 tearing이 생길 수 있음. CPU/렌더 병목 완화용.
# headless 에서는 이 값이 라이다를 죽이는 주범으로 의심된다. 뷰포트라는 렌더 소비자가
# 없는 상태에서 렌더를 시뮬 스레드와 분리하면 렌더 패스 자체가 스킵될 수 있고, 그러면
# 그 파이프라인에 얹힌 RTX 라이다도 함께 멈춘다(실측: headless 기동 직후 4 Hz 로 나오다가
# 이후 완전 무발행 → AMCL 이 map->odom 을 못 잡아 "Invalid frame ID map" 무한 반복).
# GUI 는 뷰포트가 렌더를 계속 소비하므로 True 로 두는 편이 RTF 에 이득이다.
# run_isaac_headless.py 가 CAPSTONE_ASYNC_RENDERING=0 을 넣어 headless 에서만 끈다.
PERF_ASYNC_RENDERING = os.environ.get("CAPSTONE_ASYNC_RENDERING", "1") not in (
    "0",
    "false",
    "False",
)
# low-latency 서브플래그. 이것만 끄고 asyncRendering 은 켜 두는 조합을 시험하기 위해
# 분리했다 — low-latency 모드가 프레임을 건너뛰면서 라이다 렌더까지 스킵시키는
# 주범일 수 있다는 가설. 기본값은 asyncRendering 을 그대로 따라가므로, 이 변수를
# 지정하지 않으면 기존 동작과 완전히 같다.
PERF_ASYNC_RENDERING_LOW_LATENCY = os.environ.get(
    "CAPSTONE_ASYNC_RENDERING_LOWLATENCY", "1"
) not in ("0", "false", "False")
# 스테레오 RGB 카메라 끄기. 이 시나리오는 카메라를 쓰지 않으므로 RTX 렌더 비용만 든다.
#
# False 였던 이유: 예전 _apply_camera_render_policy() 가 render product 를 광범위하게
# 매칭해 RTX lidar 의 synthetic-data 파이프라인까지 끊었고, AMCL 용 lidar scan 이 막혀
# Nav2 위치추정이 실패했다. **그 버그는 이미 제거됐다** — 현재 함수는 camera helper
# 노드/카메라 prim(stereo/hawk/camera)만 비활성화하고 'lidar'/'laser' 가 들어간 노드는
# 건드리지 않는다. One_AMR 의 같은 함수와 문자 단위로 동일함을 확인했다.
#
# True 로 되돌리는 근거(실측):
#   - One_AMR 은 True 로 두고도 라이다가 4~5 Hz 로 정상 동작한다(현재 실행 중 확인).
#   - 두 프로젝트의 유일한 실질 차이가 이 값이었고, RTF 가 0.338(v4_2) vs 0.490(One_AMR)
#     로 갈렸다. 콜라이더 수(4394 vs 4401)와 로봇 에셋은 동일하다.
# 카메라가 다시 필요하거나 라이다가 멈추면 False 로 되돌릴 것.
PERF_DISABLE_CAMERA_RENDER = True
# 물리 시뮬레이션 레이트(PhysicsScene timeStepsPerSecond). 기본 60. CPU 메인
# 스레드 병목으로 RTF가 10%에 묶여 있어, 30으로 낮추면 물리 스텝이 절반이 되어
# CPU 부담↓ + dt 효과로 RTF가 2~3배 오를 것으로 기대. 단 도킹/리프트 파라미터가
# 60Hz 기준 튜닝이라 거동이 바뀔 수 있음 → 도킹 검증 필요. 문제 시 60으로 되돌리면
# 즉시 원복(브리지 재실행). 60이면 아무 변경도 하지 않음.
PERF_PHYSICS_RATE_HZ = 60
# 뷰포트 RTX 렌더 품질 낮춰 FPS↑ (Stop에서도 12 FPS = 렌더가 병목). 그림자/
# 반사/AO 등 무거운 효과를 끄고 DLSS Performance로 저해상도 렌더 후 업스케일.
# 도킹 물리에는 무관(렌더만). 화면이 투박해지는 대신 FPS/RTF가 오름.
PERF_LOWER_RTX_QUALITY = True


def _emit_bridge_log(message: str) -> None:
    print(message)
    try:
        log_dir = os.path.dirname(BRIDGE_LOG_PATH)
        if log_dir:
            os.makedirs(log_dir, exist_ok=True)
        with open(BRIDGE_LOG_PATH, "a", encoding="utf-8") as handle:
            handle.write(f"{message}\n")
    except Exception:
        pass


class LiftBridgeRuntime:
    def __init__(self) -> None:
        self._dc = None
        self._articulations = {}
        self._joints = {}
        self._joint_indices = {}
        self._targets = {namespace: 0.0 for namespace in ROBOT_PRIM_BY_NAMESPACE}
        self._applied_targets = {namespace: 0.0 for namespace in ROBOT_PRIM_BY_NAMESPACE}
        self._ramp_start_positions = {namespace: 0.0 for namespace in ROBOT_PRIM_BY_NAMESPACE}
        self._ramp_start_times = {namespace: 0.0 for namespace in ROBOT_PRIM_BY_NAMESPACE}
        self._last_logged_targets = {namespace: None for namespace in ROBOT_PRIM_BY_NAMESPACE}
        self._highlighted_target_prims = set()
        self._highlight_records = {}
        # Legacy fields kept for any code that still inspects them externally.
        self._highlighted_target_prim = None
        self._highlight_original_colors = {}
        self._highlight_original_material_targets = {}
        self._highlight_root_original_material_targets = None
        self._last_target_visual_cmd = None
        # 기존 파일을 무시하지 않고 첫 물리 스텝에서 한 번 적용한다. 브리지를 미션 도중
        # 재실행하면 target_visual.json 이 이미 쓰인 뒤라 mtime 이 바뀌지 않아 하이라이트가
        # 영영 적용되지 않았다(주문 2에서 색이 안 바뀌던 원인).
        self._last_target_visual_mtime = None
        self._last_pallet_delete_cmd = None
        self._last_pallet_delete_mtime = self._get_pallet_delete_mtime()
        self._deleted_pallet_prim_paths = set()
        # 반복 실험 reset IPC 상태.
        self._last_reset_seq = None
        self._last_reset_mtime = self._get_reset_mtime()
        # 리셋 후처리: 물리가 몇 프레임 안정된 뒤 lift0·reset_state 를 기록한다.
        self._pending_reset_seq = None
        self._reset_reinit_countdown = 0
        # Stop→Play 후 dynamic_control 핸들을 다시 잡기까지 남은 프레임.
        # 0 이면 예약 없음. Play 이벤트에서 세팅하고 물리 스텝에서 소비한다.
        self._play_reinit_countdown = 0
        # soft reset(타임라인 미조작)이면 dc 핸들이 살아 있으므로 재획득을 건너뛴다.
        self._reset_is_soft = False
        # 리셋에서 되돌린 팔레트 — 안정될 때까지 매 스텝 재고정할 대상.
        self._resettle_pallet_paths = []
        # stop 후 지연 play 대기(app-update 스트림에서 처리 — 물리 콜백 재진입 회피).
        self._pending_play_seq = None
        self._reset_play_countdown = 0
        self._app_update_subscription = None
        # 반복 실험 reset 시 팔레트를 authored 초기 pose 로 되돌리기 위한 캐시.
        # 회전은 USD 스테이지에서 읽었을 때만 채워진다(txt fallback 에는 위치만 있음).
        self._pallet_initial_rotations: dict = {}
        self._pallet_initial_poses = self._load_pallet_initial_poses()
        self._timeline_subscription = None
        self._step_count = 0
        self._sim_time = 0.0
        self._write_cmd({namespace: 0.0 for namespace in ROBOT_PRIM_BY_NAMESPACE})
        # Performance settings must land BEFORE the user presses Play — GPU
        # dynamics in particular only takes effect on the next sim start.
        self._apply_performance_settings()
        # 팔레트 depenetration 캡도 Play 전에 authored 되어야 물리 씬 빌드 때 반영된다.
        self._apply_pallet_depenetration_cap()
        self._init_dynamic_control()
        self._write_state({namespace: 0.0 for namespace in ROBOT_PRIM_BY_NAMESPACE})
        self._subscribe_timeline_events()
        self._log_startup_status()
        self._apply_high_friction_material()
        self._disable_packing_station_collision()
        self._clear_stale_target_highlights()
        # MakeInvisible() persists in the USD stage — without this restore, a
        # pallet delivered in a previous run stays hidden across new runs.
        self._restore_all_pallet_visibility()
        self._reset_pallet_delete_command_file()
        self._log_target_visual_watch_status()
        self._physx_subscription = _physx.get_physx_interface().subscribe_physics_step_events(
            self._on_physics_step
        )
        # reset 시 stop 후 play 를 물리 콜백 밖(app-update)에서 지연 호출하기 위한 구독.
        try:
            import omni.kit.app
            self._app_update_subscription = (
                omni.kit.app.get_app()
                .get_update_event_stream()
                .create_subscription_to_pop(
                    self._on_app_update, name="lift_bridge_reset_play"
                )
            )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(
                f"[WARN] app-update 구독 실패 → reset 자동 Play 비활성: {exc}"
            )
        _emit_bridge_log("[INFO] Isaac Sim file lift bridge started.")

    def shutdown(self) -> None:
        self._restore_previous_target_highlight()
        self._timeline_subscription = None
        self._physx_subscription = None
        self._app_update_subscription = None
        self._dc = None

    def _apply_performance_settings(self) -> None:
        """Apply Isaac Sim frame-drop / real-time-factor fixes at runtime.

        Four levers, each independently toggled and each in its own try/except so
        a single failure never blocks the others (or the rest of bridge startup):
          (3) physics->USD writeback OFF  — biggest per-step CPU win
          (2) keep async rendering OFF    — explicit, avoids flicker artifacts
          (4) GPU-only PhysX dynamics     — moves rigid-body solve onto the GPU
          (1) decouple render dt (30Hz) from physics dt (60Hz)
        """
        # (2)(3) carb settings: stop writing physics results back to USD every
        # step. The Isaac ROS2 bridge reads pose from Fabric, so /tf and odom are
        # unaffected; the bridge's own lift control reads DOFs via dynamic_control,
        # not USD. If /tf ever freezes, set PERF_DISABLE_PHYSICS_USD_WRITEBACK=False.
        if PERF_DISABLE_PHYSICS_USD_WRITEBACK:
            try:
                if carb is None:
                    raise RuntimeError("carb module unavailable")
                settings = carb.settings.get_settings()
                settings.set_bool("/persistent/physics/updateToUsd", False)
                settings.set_bool("/persistent/physics/updateVelocitiesToUsd", False)
                settings.set_bool("/persistent/physics/updateForceSensorsToUsd", False)
                _emit_bridge_log(
                    "[PERF] Physics->USD writeback OFF "
                    "(updateToUsd / updateVelocitiesToUsd / updateForceSensorsToUsd = False)."
                )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] Failed to disable USD writeback: {exc}")

        # (4) GPU-only dynamics on the stage's PhysicsScene. Takes effect on the
        # next sim start (Stop->Play); the bridge runs before Play, so it applies
        # on the first Play of the session.
        if PERF_ENABLE_GPU_DYNAMICS:
            try:
                if PhysxSchema is None:
                    raise RuntimeError("PhysxSchema unavailable")
                stage = omni.usd.get_context().get_stage()
                if stage is None:
                    raise RuntimeError("stage unavailable")
                scene_prim = None
                for prim in stage.Traverse():
                    if prim.IsA(UsdPhysics.Scene):
                        scene_prim = prim
                        break
                if scene_prim is None:
                    _emit_bridge_log(
                        "[PERF][WARN] No UsdPhysics.Scene found — GPU dynamics not applied."
                    )
                else:
                    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene_prim)
                    physx_scene.CreateEnableGPUDynamicsAttr().Set(True)
                    physx_scene.CreateBroadphaseTypeAttr().Set("GPU")
                    physx_scene.CreateSolverTypeAttr().Set("TGS")
                    _emit_bridge_log(
                        "[PERF] GPU dynamics enabled on "
                        f"{scene_prim.GetPath()} (broadphase=GPU, solver=TGS). "
                        "Effective on next Play (Stop->Play if already running)."
                    )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] Failed to enable GPU dynamics: {exc}")

        # 물리 레이트(PhysicsScene timeStepsPerSecond) 명시 설정. 60이어도 반드시
        # 써넣어야 이전에 30으로 박힌 값이 확실히 60으로 원복된다. 다음 Play부터 적용.
        if PERF_PHYSICS_RATE_HZ:
            try:
                if PhysxSchema is None:
                    raise RuntimeError("PhysxSchema unavailable")
                stage = omni.usd.get_context().get_stage()
                if stage is None:
                    raise RuntimeError("stage unavailable")
                scene_prim = None
                for prim in stage.Traverse():
                    if prim.IsA(UsdPhysics.Scene):
                        scene_prim = prim
                        break
                if scene_prim is None:
                    _emit_bridge_log(
                        "[PERF][WARN] No UsdPhysics.Scene found — physics rate not changed."
                    )
                else:
                    physx_scene = PhysxSchema.PhysxSceneAPI.Apply(scene_prim)
                    physx_scene.CreateTimeStepsPerSecondAttr().Set(int(PERF_PHYSICS_RATE_HZ))
                    _emit_bridge_log(
                        f"[PERF] 물리 레이트 {int(PERF_PHYSICS_RATE_HZ)}Hz 설정 on "
                        f"{scene_prim.GetPath()} (다음 Play부터 적용)."
                    )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] Failed to set physics rate: {exc}")

        # (1) Decouple rendering (30Hz) from physics (60Hz) via SimulationContext.
        if PERF_SET_SIMULATION_DT:
            try:
                # 여기서만 지연 import — torch 로드는 이 기능을 켤 때만 감수한다.
                simulation_context_cls = _load_simulation_context()
                if simulation_context_cls is None:
                    raise RuntimeError("SimulationContext unavailable")
                sim_context = simulation_context_cls.instance()
                if sim_context is None:
                    sim_context = simulation_context_cls(
                        physics_dt=PERF_PHYSICS_DT, rendering_dt=PERF_RENDERING_DT
                    )
                    _emit_bridge_log(
                        "[PERF] Created SimulationContext "
                        f"(physics_dt={PERF_PHYSICS_DT:.5f}, rendering_dt={PERF_RENDERING_DT:.5f})."
                    )
                else:
                    sim_context.set_simulation_dt(
                        physics_dt=PERF_PHYSICS_DT, rendering_dt=PERF_RENDERING_DT
                    )
                    _emit_bridge_log(
                        "[PERF] SimulationContext dt set "
                        f"(physics_dt={PERF_PHYSICS_DT:.5f}, rendering_dt={PERF_RENDERING_DT:.5f})."
                    )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(
                    f"[PERF][WARN] Failed to set simulation dt (render decouple): {exc}"
                )

        # async rendering ON: 렌더를 물리 스레드에서 분리해 RTF를 끌어올림. 도킹
        # 물리에는 영향 없음. CPU/렌더 병목(GPU는 놀고 있는 상태)에 직접 작용.
        if PERF_ASYNC_RENDERING:
            try:
                if carb is None:
                    raise RuntimeError("carb module unavailable")
                settings = carb.settings.get_settings()
                settings.set_bool("/app/asyncRendering", True)
                settings.set_bool(
                    "/app/asyncRenderingLowLatency", PERF_ASYNC_RENDERING_LOW_LATENCY
                )
                _emit_bridge_log(
                    "[PERF] Async rendering ON (render decoupled from sim thread), "
                    f"lowLatency={PERF_ASYNC_RENDERING_LOW_LATENCY}."
                )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] Failed to enable async rendering: {exc}")
        else:
            # 명시적으로 OFF 로 되돌린다. 브리지가 두 번 실행되는 경우(headless 런처는
            # Play 전후로 실행한다) 1차 실행이 켜 둔 값이 남아 있을 수 있기 때문이다.
            try:
                if carb is not None:
                    settings = carb.settings.get_settings()
                    settings.set_bool("/app/asyncRendering", False)
                    settings.set_bool("/app/asyncRenderingLowLatency", False)
                _emit_bridge_log(
                    "[PERF] Async rendering OFF (CAPSTONE_ASYNC_RENDERING=0). "
                    "렌더가 시뮬 스레드와 동기 → RTX 라이다 스캔 유지 목적."
                )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] Failed to disable async rendering: {exc}")

        if PERF_LOWER_RTX_QUALITY:
            try:
                if carb is None:
                    raise RuntimeError("carb module unavailable")
                settings = carb.settings.get_settings()
                # 무거운 RTX 효과 OFF — 도킹 물리 무관, 시각만 투박해짐.
                for key in (
                    "/rtx/reflections/enabled",
                    "/rtx/translucency/enabled",
                    "/rtx/ambientOcclusion/enabled",
                    "/rtx/indirectDiffuse/enabled",
                    "/rtx/ecoMode/enabled",
                ):
                    settings.set_bool(key, key.endswith("ecoMode/enabled"))
                # sampled lighting은 다수 광원에서 더 빠름.
                settings.set_bool("/rtx/directLighting/sampledLighting/enabled", True)
                # DLSS Performance(0): 저해상도로 렌더 후 업스케일 → 큰 FPS 향상.
                settings.set_int("/rtx/post/dlss/execMode", 0)
                _emit_bridge_log(
                    "[PERF] RTX 품질 낮춤 (reflections/translucency/AO/indirectDiffuse OFF, "
                    "ecoMode ON, sampledLighting ON, DLSS=Performance)."
                )
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] RTX 품질 설정 실패: {exc}")

        # 토글이 꺼져 있어도, 이전 실행에서 잘못 꺼진 lidar/synthetic 노드를
        # 복구하기 위해 항상 호출한다.
        self._apply_camera_render_policy()

        # 충돌 정책: 인벤토리는 항상 덤프(타겟 선정용), 비활성은 목록이 있을 때만.
        self._dump_collider_inventory()
        self._apply_collision_policy()
        # 카고(KLT 박스) 충돌 제거 — 리프트는 부모-자식 트랜스폼으로 유지되므로
        # 개별 박스 충돌은 불필요한 물리 부하일 뿐. 참조를 시각 전용 애셋으로 교체.
        self._simplify_cargo_physics()

    def _simplify_cargo_physics(self) -> None:
        """팔레트/셸프 위 KLT 카고 박스의 참조를 시각 전용 애셋으로 바꿔 충돌 제거.

        박스는 팔레트 rigid body(/Root/PalletBin_<L>, 팔레트당 RB 1개)의 자식
        Xform이라, 리프트 시 함께 들리는 것은 '충돌 접촉'이 아니라 '부모-자식
        트랜스폼' 때문이다. 따라서 카고 충돌 shape 는 리프트에 불필요한 순수 물리
        부하이면서, 하강 접촉 구간에서 팔레트당 36개가 동시에 접촉을 만들어 지터의
        원인이 된다. small_KLT_visual_collision.usd(충돌 1개 포함) 참조를 충돌 없는
        small_KLT_visual.usd 로 교체하면 카고 충돌이 전부 사라진다. 시각(mesh)과
        위치(박스 prim 의 xformOp)는 그대로 보존된다. Play 전에 적용해 PhysX 씬이
        카고 충돌 없이 빌드되게 한다. 세션 스코프(저장 안 하면 리로드 시 원복).
        """
        if not PERF_SIMPLIFY_CARGO_PHYSICS:
            return
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        swapped, skipped = 0, 0
        try:
            for prim in stage.Traverse():
                if not prim.GetName().startswith(CARGO_PRIM_NAME_PREFIX):
                    continue
                try:
                    list_op = prim.GetMetadata("references")
                    if not list_op:
                        continue
                    items = (
                        list(list_op.prependedItems)
                        + list(list_op.appendedItems)
                        + list(list_op.explicitItems)
                    )
                    if not any(
                        r.assetPath.endswith(CARGO_COLLISION_ASSET_SUFFIX) for r in items
                    ):
                        continue
                    # 기존 참조를 지우고, 충돌 애셋만 시각 전용으로 치환해 재작성.
                    # primPath / layerOffset 는 원본 그대로 보존한다.
                    references = prim.GetReferences()
                    references.ClearReferences()
                    for r in items:
                        asset_path = r.assetPath
                        if asset_path.endswith(CARGO_COLLISION_ASSET_SUFFIX):
                            asset_path = (
                                asset_path[: -len(CARGO_COLLISION_ASSET_SUFFIX)]
                                + CARGO_VISUAL_ONLY_ASSET_SUFFIX
                            )
                        references.AddReference(asset_path, r.primPath, r.layerOffset)
                    swapped += 1
                except Exception as exc:  # pragma: no cover - Isaac Sim only
                    skipped += 1
                    _emit_bridge_log(
                        f"[PERF][WARN] 카고 참조 교체 실패 {prim.GetPath()}: {exc}"
                    )
        except Exception as exc:  # pragma: no cover - Isaac Sim only
            _emit_bridge_log(f"[PERF][WARN] 카고 물리 단순화 순회 실패: {exc}")
            return
        if swapped or skipped:
            _emit_bridge_log(
                f"[PERF] 카고 물리 단순화: {swapped}개 KLT 박스를 시각 전용 애셋"
                f"({CARGO_VISUAL_ONLY_ASSET_SUFFIX}, 충돌 제거)으로 교체, {skipped} 실패. "
                "리프트는 부모-자식 트랜스폼으로 유지."
            )
        else:
            _emit_bridge_log(
                "[PERF] 카고 물리 단순화: 교체 대상 KLT 박스를 찾지 못함 "
                "(이미 시각 전용이거나 prim 이름 규칙이 다름)."
            )

    def _dump_collider_inventory(self) -> None:
        """List every prim that has a UsdPhysics CollisionAPI to a log file.

        Lets collision-disable targets be picked from text (grouped by
        /Root/<asset> prefix) instead of clicking each prim in the GUI.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        paths = []
        try:
            for prim in stage.Traverse():
                try:
                    if prim.HasAPI(UsdPhysics.CollisionAPI):
                        paths.append(str(prim.GetPath()))
                except Exception:
                    continue
        except Exception as exc:  # pragma: no cover - Isaac Sim only
            _emit_bridge_log(f"[PERF][WARN] collider inventory traverse failed: {exc}")
            return
        groups = {}
        for p in paths:
            parts = p.split("/")
            top = "/".join(parts[:3]) if len(parts) >= 3 else p  # /Root/<Asset>
            groups[top] = groups.get(top, 0) + 1
        try:
            with open(COLLIDER_INVENTORY_LOG_PATH, "w", encoding="utf-8") as handle:
                handle.write(f"# {len(paths)} prims with CollisionAPI\n")
                handle.write("# --- counts by /Root/<asset> prefix "
                             "(pick prefixes to disable) ---\n")
                for top, n in sorted(groups.items(), key=lambda kv: -kv[1]):
                    handle.write(f"{n:6d}  {top}\n")
                handle.write("# --- full prim paths ---\n")
                for p in sorted(paths):
                    handle.write(p + "\n")
            _emit_bridge_log(
                f"[PERF] Collider inventory: {len(paths)} colliders in "
                f"{len(groups)} asset group(s) -> {COLLIDER_INVENTORY_LOG_PATH}"
            )
        except Exception as exc:  # pragma: no cover - Isaac Sim only
            _emit_bridge_log(f"[PERF][WARN] failed to write collider inventory: {exc}")

    def _apply_collision_policy(self) -> None:
        """Disable colliders on decorative warehouse assets to cut CPU physics.

        Applied at startup BEFORE Play so the PhysX scene is built without these
        colliders. AMRs / pallets / keep-prefixes are hard-guarded. No-op when the
        disable list is empty.
        """
        if not PERF_DISABLE_DECOR_COLLISION:
            return
        if not COLLISION_DISABLE_ALL_EXCEPT_KEEP and not COLLISION_DISABLE_PATH_PREFIXES:
            return
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        disabled_col, disabled_rb, kept = 0, 0, 0
        try:
            for prim in stage.Traverse():
                try:
                    has_col = prim.HasAPI(UsdPhysics.CollisionAPI)
                    has_rb = prim.HasAPI(UsdPhysics.RigidBodyAPI)
                except Exception:
                    continue
                if not (has_col or has_rb):
                    continue
                path = str(prim.GetPath())
                # Always keep AMR / pallets / floor.
                if any(path.startswith(keep) for keep in COLLISION_KEEP_PATH_PREFIXES):
                    kept += 1
                    continue
                # In explicit-list mode, only touch listed prefixes.
                if not COLLISION_DISABLE_ALL_EXCEPT_KEEP and not any(
                    path.startswith(pre) for pre in COLLISION_DISABLE_PATH_PREFIXES
                ):
                    continue
                # Disable RigidBody first so the frozen decor does not fall through
                # the floor once its collider is removed.
                if has_rb:
                    try:
                        rb = UsdPhysics.RigidBodyAPI(prim)
                        attr = rb.GetRigidBodyEnabledAttr()
                        if not attr:
                            attr = rb.CreateRigidBodyEnabledAttr(False)
                        attr.Set(False)
                        disabled_rb += 1
                    except Exception as exc:
                        _emit_bridge_log(f"[PERF][WARN] rigidbody disable failed {path}: {exc}")
                if has_col:
                    try:
                        col = UsdPhysics.CollisionAPI(prim)
                        attr = col.GetCollisionEnabledAttr()
                        if not attr:
                            attr = col.CreateCollisionEnabledAttr(False)
                        attr.Set(False)
                        disabled_col += 1
                    except Exception as exc:
                        _emit_bridge_log(f"[PERF][WARN] collision disable failed {path}: {exc}")
        except Exception as exc:  # pragma: no cover - Isaac Sim only
            _emit_bridge_log(f"[PERF][WARN] collision policy traverse failed: {exc}")
            return
        mode = "all-except-keep" if COLLISION_DISABLE_ALL_EXCEPT_KEEP else "explicit-list"
        _emit_bridge_log(
            f"[PERF] decor physics disabled [{mode}]: rigidbody off on {disabled_rb}, "
            f"collider off on {disabled_col} prim(s); {kept} kept (AMR/pallet/floor)."
        )

    def _disable_packing_station_collision(self) -> None:
        """PackingStation prim 트리의 콜라이더를 명시적으로 비활성한다.

        일반 decor 정책(disable-all-except-keep)이 이미 끄지만, PackingStation 을 확실히
        보장하기 위한 타깃 처리. Stop 이 세션 레이어 opinion 을 되돌리므로 Play 마다도
        재적용한다.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        disabled = 0
        try:
            for prim in stage.Traverse():
                if PACKING_STATION_PRIM_KEYWORD not in str(prim.GetPath()):
                    continue
                if not prim.HasAPI(UsdPhysics.CollisionAPI):
                    continue
                try:
                    col = UsdPhysics.CollisionAPI(prim)
                    attr = col.GetCollisionEnabledAttr()
                    if not attr:
                        attr = col.CreateCollisionEnabledAttr(False)
                    attr.Set(False)
                    disabled += 1
                except Exception as exc:  # noqa: BLE001
                    _emit_bridge_log(
                        f"[WARN] PackingStation collision disable failed {prim.GetPath()}: {exc}"
                    )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] PackingStation collision traverse failed: {exc}")
            return
        _emit_bridge_log(
            f"[INFO] Disabled collision on {disabled} PackingStation prim(s)."
        )

    def _apply_camera_render_policy(self) -> None:
        """카메라 RGB 렌더 on/off 정책 적용 + 이전 부작용 복구.

        과거 버전이 'renderproduct' 타입을 광범위 매칭해 RTX lidar의 synthetic-
        data 파이프라인(Replicator/SDGPipeline)까지 꺼버려 AMCL용 lidar scan이
        끊겼다(Nav2 위치추정 실패). 카메라 끄기는 RTF 효과도 미미(8.7->10.7%)
        했으므로 기본은 OFF(PERF_DISABLE_CAMERA_RENDER=False).

        - 카메라 식별: 노드/타입에 camera/stereo/hawk, 또는 ROS2 Camera(Info)Helper.
          ('renderproduct' 타입 매칭은 lidar synthetic 오인 차단 위해 사용 안 함.)
        - lidar/laser 노드는 절대 비활성화하지 않는다.
        - 토글 OFF일 때: 카메라 노드/prim과, 이전에 잘못 꺼진 render/synthetic/
          replicator 노드를 set_disabled(False)/SetActive(True)로 복구한다.
        """
        want_off = bool(PERF_DISABLE_CAMERA_RENDER)
        disabled, restored = [], []
        if og is not None:
            try:
                for graph in og.get_all_graphs():
                    for node in graph.get_nodes():
                        try:
                            type_name = node.get_type_name() or ""
                            node_path = str(node.get_prim_path())
                        except Exception:
                            continue
                        tl, pl = type_name.lower(), node_path.lower()
                        if "lidar" in pl or "lidar" in tl or "laser" in pl:
                            continue  # Nav2 입력 — 절대 안 건드림
                        is_camera = (
                            "camerahelper" in tl
                            or "camerainfohelper" in tl
                            or "camera" in pl
                            or "stereo" in pl
                            or "hawk" in pl
                        )
                        try:
                            if is_camera and want_off:
                                node.set_disabled(True)
                                disabled.append(node_path)
                            elif is_camera and not want_off:
                                node.set_disabled(False)
                                restored.append(node_path)
                            elif (not want_off) and (
                                "renderproduct" in tl
                                or "synthetic" in tl
                                or "replicator" in tl
                                or "replicator" in pl
                                or "sdgpipeline" in pl
                                or "postprocess" in pl
                            ):
                                # 이전 카메라-끄기 부작용으로 꺼졌을 lidar/synthetic 복구
                                node.set_disabled(False)
                                restored.append(node_path)
                        except Exception:
                            pass
            except Exception as exc:  # pragma: no cover - Isaac Sim only
                _emit_bridge_log(f"[PERF][WARN] OmniGraph 순회 실패: {exc}")
        else:
            _emit_bridge_log("[PERF][WARN] omni.graph.core 미가용 — 카메라/노드 정책 건너뜀.")

        cam_off, cam_on = [], []
        try:
            stage = omni.usd.get_context().get_stage()
            if stage is not None:
                for prim in stage.Traverse():
                    if prim.GetTypeName() != "Camera":
                        continue
                    pl = str(prim.GetPath()).lower()
                    if "persp" in pl or "viewport" in pl or "omniversekit" in pl:
                        continue
                    if "stereo" in pl or "hawk" in pl or "camera" in pl:
                        try:
                            if want_off:
                                prim.SetActive(False)
                                cam_off.append(str(prim.GetPath()))
                            else:
                                prim.SetActive(True)
                                cam_on.append(str(prim.GetPath()))
                        except Exception as exc:
                            _emit_bridge_log(
                                f"[PERF][WARN] camera prim 처리 실패 {prim.GetPath()}: {exc}"
                            )
        except Exception as exc:  # pragma: no cover - Isaac Sim only
            _emit_bridge_log(f"[PERF][WARN] stage camera 순회 실패: {exc}")

        if want_off:
            _emit_bridge_log(
                f"[PERF] 카메라 비활성화: OmniGraph {len(disabled)}개, prim {len(cam_off)}개."
            )
        else:
            _emit_bridge_log(
                f"[PERF] 카메라 끄기 OFF — 노드 {len(restored)}개 복구"
                f"(lidar/synthetic 포함), 카메라 prim {len(cam_on)}개 복구. lidar scan 정상화."
            )

    def _init_dynamic_control(self) -> None:
        try:
            from omni.isaac.dynamic_control import _dynamic_control

            self._dc = _dynamic_control.acquire_dynamic_control_interface()
        except ImportError:
            try:
                import omni.isaac.dynamic_control._dynamic_control as _dc

                self._dc = _dc.acquire_dynamic_control_interface()
            except Exception as exc:  # noqa: BLE001
                _emit_bridge_log(f"[ERROR] Dynamic Control import failed: {exc}")
                return

        for namespace, prim_path in ROBOT_PRIM_BY_NAMESPACE.items():
            art = self._dc.get_articulation(prim_path)
            if art == 0:
                _emit_bridge_log(f"[ERROR] Articulation not found: {prim_path}")
                stage = omni.usd.get_context().get_stage()
                prim = stage.GetPrimAtPath(prim_path)
                _emit_bridge_log(f"  prim valid={prim.IsValid() if prim else False}")
                continue

            self._articulations[namespace] = art
            self._dc.wake_up_articulation(art)
            dof_count = self._dc.get_articulation_dof_count(art)
            joint = self._dc.find_articulation_dof(art, LIFT_JOINT_NAME)

            if joint == 0:
                found = False
                for i in range(dof_count):
                    dof = self._dc.get_articulation_dof(art, i)
                    dof_name = self._dc.get_dof_name(dof)
                    if "lift" in dof_name.lower():
                        self._joints[namespace] = dof
                        self._joint_indices[namespace] = i
                        _emit_bridge_log(
                            f"[INFO] lift DOF found for {namespace}: {dof_name} (index {i})"
                        )
                        found = True
                        break
                if not found:
                    _emit_bridge_log(f"[ERROR] Could not find lift DOF on {prim_path}")
            else:
                self._joints[namespace] = joint
                for i in range(dof_count):
                    dof = self._dc.get_articulation_dof(art, i)
                    if dof == joint:
                        self._joint_indices[namespace] = i
                        break
                _emit_bridge_log(f"[INFO] Bound {namespace} lift joint on {prim_path}")

            self._configure_lift_drive(namespace)

    def _subscribe_timeline_events(self) -> None:
        try:
            timeline = omni.timeline.get_timeline_interface()
            event_stream = timeline.get_timeline_event_stream()
            self._timeline_subscription = event_stream.create_subscription_to_pop(
                self._on_timeline_event
            )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] Failed to subscribe to Isaac Sim timeline events: {exc}")

    def _on_timeline_event(self, event) -> None:
        try:
            event_type = int(event.type)
        except Exception:
            return

        if event_type == int(omni.timeline.TimelineEventType.STOP):
            _emit_bridge_log("[INFO] Isaac Sim timeline stopped. Restoring target pallet highlight and visibility.")
            self._restore_previous_target_highlight()
            self._clear_stale_target_highlights()
            # Bring back any pallet that was visually deleted on delivery. This
            # makes the disappearance run-scoped: pressing Stop resets the stage
            # so the next Play starts with every pallet present, without having to
            # re-run this bridge script.
            self._restore_all_pallet_visibility()
        elif event_type == int(omni.timeline.TimelineEventType.PLAY):
            _emit_bridge_log("[INFO] Isaac Sim timeline started. Waiting for a fresh target pallet command.")
            # ★ 2026-08-02: Stop 은 물리 씬을 재빌드해 dynamic_control 핸들을 전부
            # 무효화한다. 마찰·콜라이더·하이라이트는 아래에서 Play 마다 재적용하면서
            # **관절 핸들만 빠져 있었다.** 그러면 리프트 명령이 조용히 무시된다 —
            # set_dof_position 은 try/except 로 삼켜지고 get_dof_position 은 0.0 을
            # 돌려주어, 플래너는 'current=0.0000 target=0.0400' 만 반복하다 타임아웃
            # 하고 **팔레트를 안 든 채 미션을 계속한다**(로그만 보면 정상으로 보인다).
            # 실측(08-02): 재실행 후 'Bound ... lift joint' 0건, ERROR/WARN 도 0건 —
            # 재획득을 시도조차 안 해 실패 기록이 남을 자리가 없었다.
            #
            # 즉시 호출하지 않는 이유: Play 직후엔 물리 씬이 아직 준비되지 않아
            # 획득이 실패할 수 있고, 그러면 멀쩡한 핸들을 무효한 것으로 덮어쓴다.
            # 리셋 경로가 이미 쓰는 것과 같은 지연(RESET_REINIT_FRAMES)을 재사용한다.
            self._play_reinit_countdown = RESET_REINIT_FRAMES
            # Stop 이 stage 를 authored 상태로 리셋하면 런타임에 적용했던 휠/lift 마찰
            # 바인딩이 날아가 pre_dock 제자리 회전이 안 됨. 매 Play 마다 재적용해서
            # Stop→Play(반복 실험 reset) 이후에도 마찰이 유지되게 한다.
            self._apply_high_friction_material()
            # Stop 이 세션 레이어 콜라이더 opinion 을 되돌리므로 Play 마다 재적용.
            self._disable_packing_station_collision()
            self._clear_stale_target_highlights()
            # Guarantee a clean slate at the start of every run even if a previous
            # delete lingered (e.g. Stop was skipped or the stage was reloaded with
            # a saved invisible opinion). The planner only deletes after a delivery,
            # so restoring here is always safe.
            self._restore_all_pallet_visibility()
            # Stop 이 하이라이트를 지웠으므로 Play 후 반드시 재적용해야 한다. mtime 을 None
            # 으로 두어 다음 physics-step 이 강제 재읽기·재적용하게 한다(현재 mtime 으로
            # 세팅하면 early-return 에 걸려 하이라이트가 영영 안 뜨는 버그).
            self._last_target_visual_mtime = None
            self._last_target_visual_cmd = None
            # pallet_delete 도 같은 이유로 리셋. Stop/Play(회차 전환) 후 다음 회차가 같은
            # 팔레트를 삭제할 때 dedup(_last_pallet_delete_cmd)이 직전 값을 물고 있으면
            # 스킵돼 팔레트가 안 사라진다. delete 파일 clear + dedup(mtime/cmd) 리셋.
            self._reset_pallet_delete_command_file()

    def _log_startup_status(self) -> None:
        _emit_bridge_log("[INFO] Lift bridge connection status:")
        for namespace, prim_path in ROBOT_PRIM_BY_NAMESPACE.items():
            art = self._articulations.get(namespace)
            joint = self._joints.get(namespace)
            if art and joint:
                _emit_bridge_log(
                    f"[INFO]   {namespace}: connected to {prim_path} and lift_joint is ready."
                )
            elif art:
                _emit_bridge_log(
                    f"[WARN]   {namespace}: articulation found on {prim_path}, but lift_joint is not ready."
                )
            else:
                _emit_bridge_log(
                    f"[WARN]   {namespace}: articulation connection failed for {prim_path}."
                )
        _emit_bridge_log(
            f"[INFO] Lift motion config: ramp_duration={LIFT_RAMP_DURATION_SEC:.2f}s, poll_interval={POLL_INTERVAL} step(s)"
        )
        _emit_bridge_log(
            "[INFO] Lift drive config: max_force=%.1f stiffness=%.1f damping=%.1f"
            % (
                LIFT_DRIVE_MAX_FORCE,
                LIFT_DRIVE_STIFFNESS,
                LIFT_DRIVE_DAMPING,
            )
        )
        _emit_bridge_log(
            f"[INFO] Requested high-friction physics material: static/dynamic friction={HIGH_FRICTION_VALUE:.1f}"
        )
        _emit_bridge_log(f"[INFO] Target visual bridge is watching {TARGET_VISUAL_CMD_PATH}")

    def _configure_lift_drive(self, namespace: str) -> None:
        art = self._articulations.get(namespace)
        dof_index = self._joint_indices.get(namespace)
        if self._dc is None or art is None or dof_index is None:
            return

        get_props = getattr(self._dc, "get_articulation_dof_properties", None)
        set_props = getattr(self._dc, "set_articulation_dof_properties", None)
        if get_props is None or set_props is None:
            _emit_bridge_log(
                f"[WARN] Dynamic Control DOF property API is unavailable. Lift drive tuning was skipped for {namespace}."
            )
            return

        try:
            props = get_props(art)
            if props is None:
                _emit_bridge_log(f"[WARN] Lift DOF properties unavailable for {namespace}.")
                return

            field_names = getattr(getattr(props, "dtype", None), "names", None) or ()
            if "stiffness" in field_names:
                props["stiffness"][dof_index] = float(LIFT_DRIVE_STIFFNESS)
            if "damping" in field_names:
                props["damping"][dof_index] = float(LIFT_DRIVE_DAMPING)
            if "maxEffort" in field_names:
                props["maxEffort"][dof_index] = float(LIFT_DRIVE_MAX_FORCE)
            if "maxForce" in field_names:
                props["maxForce"][dof_index] = float(LIFT_DRIVE_MAX_FORCE)

            set_props(art, props)
            _emit_bridge_log(
                "[INFO] Tuned %s lift drive: dof_index=%d max_force=%.1f stiffness=%.1f damping=%.1f"
                % (
                    namespace,
                    dof_index,
                    LIFT_DRIVE_MAX_FORCE,
                    LIFT_DRIVE_STIFFNESS,
                    LIFT_DRIVE_DAMPING,
                )
            )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] Failed to tune lift drive for {namespace}: {exc}")

    def _ensure_high_friction_physics_material(self):
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return None

        material_prim = stage.DefinePrim(PHYSICS_MATERIAL_PRIM_PATH, "Material")
        physics_api = UsdPhysics.MaterialAPI.Apply(material_prim)
        physics_api.CreateStaticFrictionAttr().Set(float(HIGH_FRICTION_VALUE))
        physics_api.CreateDynamicFrictionAttr().Set(float(HIGH_FRICTION_VALUE))
        physics_api.CreateRestitutionAttr().Set(0.0)

        if PhysxSchema is not None:
            try:
                physx_api = PhysxSchema.PhysxMaterialAPI.Apply(material_prim)
                physx_api.CreateImprovePatchFrictionAttr().Set(True)
            except Exception as exc:  # noqa: BLE001
                print(f"[WARN] Failed to apply PhysX material API: {exc}")

        return UsdShade.Material.Get(stage, PHYSICS_MATERIAL_PRIM_PATH)

    def _ensure_wheel_friction_physics_material(self):
        """휠/캐스터 전용 물리 머티리얼 (마찰 5.0). lift/pallet의 10000과 분리."""
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return None

        material_prim = stage.DefinePrim(WHEEL_PHYSICS_MATERIAL_PRIM_PATH, "Material")
        physics_api = UsdPhysics.MaterialAPI.Apply(material_prim)
        physics_api.CreateStaticFrictionAttr().Set(float(WHEEL_FRICTION_VALUE))
        physics_api.CreateDynamicFrictionAttr().Set(float(WHEEL_FRICTION_VALUE))
        physics_api.CreateRestitutionAttr().Set(0.0)

        if PhysxSchema is not None:
            try:
                physx_api = PhysxSchema.PhysxMaterialAPI.Apply(material_prim)
                physx_api.CreateImprovePatchFrictionAttr().Set(True)
            except Exception as exc:  # noqa: BLE001
                print(f"[WARN] Failed to apply PhysX wheel material API: {exc}")

        return UsdShade.Material.Get(stage, WHEEL_PHYSICS_MATERIAL_PRIM_PATH)

    def _iter_collision_prims(self, root_prim):
        stack = [root_prim]
        while stack:
            prim = stack.pop()
            if not prim or not prim.IsValid():
                continue
            if prim.HasAPI(UsdPhysics.CollisionAPI):
                yield prim
            stack.extend(reversed(list(prim.GetChildren())))

    def _bind_physics_material(self, prim, material) -> bool:
        try:
            binding_api = UsdShade.MaterialBindingAPI.Apply(prim)
            binding_api.Bind(
                material,
                bindingStrength=UsdShade.Tokens.strongerThanDescendants,
                materialPurpose="physics",
            )
            return True
        except Exception as exc:  # noqa: BLE001
            print(f"[WARN] Failed to bind physics material on {prim.GetPath()}: {exc}")
            return False

    def _apply_high_friction_material(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            print("[WARN] USD stage unavailable. High-friction physics material was not applied.")
            return

        # lift/pallet 용 high-friction(10000) 머티리얼 + 휠 전용(5.0) 머티리얼 분리.
        material = self._ensure_high_friction_physics_material()
        if material is None or not material:
            print("[WARN] High-friction physics material could not be created.")
            return
        wheel_material = self._ensure_wheel_friction_physics_material()
        if wheel_material is None or not wheel_material:
            print(
                "[WARN] Wheel friction material could not be created; "
                "falling back to high-friction for wheels."
            )
            wheel_material = material

        # high-friction (lift contact + pallet bins) 대상.
        high_friction_roots = []
        for prim_path in LIFT_CONTACT_PRIM_PATHS:
            prim = stage.GetPrimAtPath(prim_path)
            if prim and prim.IsValid():
                high_friction_roots.append(prim)
            else:
                print(f"[WARN] Lift contact prim not found for high-friction binding: {prim_path}")
        for prim in stage.Traverse():
            prim_name = prim.GetName()
            if prim_name.startswith(PALLET_PRIM_PREFIX):
                high_friction_roots.append(prim)

        # 휠 전용 (낮은 friction 5.0) 대상.
        wheel_roots = []
        wheel_root_count = 0
        for prim_path in WHEEL_CONTACT_PRIM_PATHS:
            prim = stage.GetPrimAtPath(prim_path)
            if prim and prim.IsValid():
                wheel_roots.append(prim)
                wheel_root_count += 1
            else:
                print(f"[WARN] Wheel contact prim not found for friction binding: {prim_path}")

        applied_paths = set()

        high_friction_applied = 0
        for root in high_friction_roots:
            for prim in self._iter_collision_prims(root):
                prim_path = prim.GetPath().pathString
                if prim_path in applied_paths:
                    continue
                if self._bind_physics_material(prim, material):
                    applied_paths.add(prim_path)
                    high_friction_applied += 1

        wheel_applied = 0
        for root in wheel_roots:
            for prim in self._iter_collision_prims(root):
                prim_path = prim.GetPath().pathString
                if prim_path in applied_paths:
                    continue
                if self._bind_physics_material(prim, wheel_material):
                    applied_paths.add(prim_path)
                    wheel_applied += 1

        print(
            "[INFO] Friction material binding: high(%.0f)=%d prim(s) on lift+pallet, "
            "wheel(%.1f)=%d prim(s) on %d wheel/caster root(s)."
            % (
                HIGH_FRICTION_VALUE,
                high_friction_applied,
                WHEEL_FRICTION_VALUE,
                wheel_applied,
                wheel_root_count,
            )
        )

    def _get_target_visual_mtime(self):
        try:
            return os.path.getmtime(TARGET_VISUAL_CMD_PATH)
        except OSError:
            return None

    def _get_pallet_delete_mtime(self):
        try:
            return os.path.getmtime(PALLET_DELETE_CMD_PATH)
        except OSError:
            return None

    def _read_pallet_delete_cmd(self, force_log: bool = False) -> None:
        current_mtime = self._get_pallet_delete_mtime()
        if not force_log and current_mtime == self._last_pallet_delete_mtime:
            return
        self._last_pallet_delete_mtime = current_mtime
        if current_mtime is None:
            return
        try:
            with open(PALLET_DELETE_CMD_PATH, "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except Exception as exc:
            _emit_bridge_log(
                f"[WARN] Failed to read pallet delete command file {PALLET_DELETE_CMD_PATH}: {exc}"
            )
            return
        prim_path = str(data.get("target_prim_path", "")).strip()
        if not prim_path or prim_path == self._last_pallet_delete_cmd:
            return
        self._last_pallet_delete_cmd = prim_path
        self._hide_pallet_prim(prim_path)

    def _get_reset_mtime(self):
        try:
            return os.path.getmtime(RESET_CMD_PATH)
        except OSError:
            return None

    def _read_reset_cmd(self) -> None:
        """반복 실험: reset_cmd.json(seq+poses)을 감지해 로봇 teleport + 팔레트 복원 +
        lift 0 을 수행하고 reset_state.json 에 done_seq 를 기록한다."""
        current_mtime = self._get_reset_mtime()
        if current_mtime == self._last_reset_mtime:
            return
        self._last_reset_mtime = current_mtime
        if current_mtime is None:
            return
        try:
            with open(RESET_CMD_PATH, "r", encoding="utf-8") as handle:
                data = json.load(handle)
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return
        seq = data.get("seq")
        if seq is None:
            return
        if seq == self._last_reset_seq:
            # 파일 mtime 이 바뀌었는데(위 가드 통과) seq 가 같다 = coordinator 가 재시작해
            # seq 를 1부터 다시 세기 시작한 경우다. 예전에는 여기서 조용히 return 해서
            # 회차 리셋이 통째로 누락됐고, 로그조차 안 남아 원인 추적이 불가능했다.
            # mtime 가드가 같은 쓰기의 중복 처리를 이미 막으므로, 여기서는 수행한다.
            _emit_bridge_log(
                f"[WARN] Reset seq={seq} repeats the last processed seq "
                f"(coordinator likely restarted). Executing the reset anyway."
            )
        self._last_reset_seq = seq
        self._soft_reset(seq, data.get("poses"))

    def _soft_reset(self, seq, poses) -> None:
        """타임라인을 건드리지 않는 회차 리셋.

        예전에는 timeline Stop→Play 로 스테이지를 authored 상태로 네이티브 리셋했다.
        그런데 Stop→Play 는 Isaac 의 **sim time 을 0 으로 되돌린다**. use_sim_time 으로
        도는 Nav2/AMCL/RViz/peer 노드의 tf2 버퍼에는 직전 회차(수백 초) 데이터가 최신으로
        남아 있어, 0 부터 다시 오는 새 TF 가 전부 TF_OLD_DATA 로 거부된다 → AMCL 이 갱신을
        멈추고 다음 회차에서 AMR 이 기동하지 않는다.

        그래서 타임라인은 재생 상태로 두고(=sim time 단조 증가), Stop 이 되돌려주던 것들을
        직접 수행한다: 팔레트 가시성·좌표 복원, 로봇 초기위치 teleport, lift 0,
        하이라이트/삭제 dedup 초기화. 회차 종료 시 두 AMR 은 이미 초기위치에 서 있으므로
        teleport 는 사실상 미세 보정이라 튕김이 생기지 않는다.
        """
        self._restore_all_pallet_visibility()
        # 실제로 옮겨진 팔레트만 되돌리고, 그 목록은 아래 재고정 창에서 계속 붙잡는다.
        self._resettle_pallet_paths = self._restore_pallet_positions()
        moved = 0
        for namespace, pose in (poses or {}).items():
            try:
                x, y, yaw = float(pose[0]), float(pose[1]), float(pose[2])
            except (TypeError, ValueError, IndexError):
                continue
            if self._teleport_robot(namespace, x, y, yaw):
                moved += 1
        # Play 핸들러가 해주던 세션 상태 초기화를 직접 수행(하이라이트 재적용 + 같은
        # 팔레트를 다음 회차에 다시 삭제할 수 있도록 dedup 해제).
        self._clear_stale_target_highlights()
        self._last_target_visual_mtime = None
        self._last_target_visual_cmd = None
        self._reset_pallet_delete_command_file()
        _emit_bridge_log(
            f"[INFO] Reset seq={seq}: soft reset (timeline untouched, sim time preserved) — "
            f"pallets restored, {moved} robot(s) teleported."
        )
        # 물리가 몇 프레임 안정된 뒤 lift0 + reset_state(done_seq) 를 기록한다.
        self._reset_is_soft = True
        self._pending_reset_seq = seq
        self._reset_reinit_countdown = max(RESET_REINIT_FRAMES, PALLET_RESETTLE_FRAMES)

    def _on_app_update(self, _event) -> None:
        """stop 후 몇 app-update 프레임 뒤 play() 를 호출한다(물리 콜백 밖이라 안정적으로 재생).

        회차 리셋은 이제 _soft_reset(타임라인 미조작)을 쓰므로 _pending_play_seq 가 설정되지
        않는다 → 평소엔 즉시 return. Stop→Play 방식으로 되돌릴 때를 위해 남겨 둔다.
        """
        if self._pending_play_seq is None:
            return
        self._reset_play_countdown -= 1
        if self._reset_play_countdown > 0:
            return
        seq = self._pending_play_seq
        self._pending_play_seq = None
        try:
            omni.timeline.get_timeline_interface().play()
            _emit_bridge_log(
                f"[INFO] Reset seq={seq}: timeline Play (deferred after Stop)."
            )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] Reset seq={seq} deferred play failed: {exc}")
        self._pending_reset_seq = seq
        self._reset_reinit_countdown = RESET_REINIT_FRAMES

    def _teleport_robot(self, namespace: str, x, y, yaw) -> bool:
        art = self._articulations.get(namespace)
        if art is None or self._dc is None:
            return False
        try:
            from omni.isaac.dynamic_control import _dynamic_control
        except ImportError:
            try:
                import omni.isaac.dynamic_control._dynamic_control as _dynamic_control
            except Exception:
                return False
        try:
            root = self._dc.get_articulation_root_body(art)
            tf = _dynamic_control.Transform()
            tf.p = (float(x), float(y), ROBOT_SPAWN_Z)
            # z 축 회전(yaw)만 → quaternion (0,0,sin(yaw/2),cos(yaw/2)).
            half = float(yaw) * 0.5
            tf.r = (0.0, 0.0, math.sin(half), math.cos(half))
            self._dc.set_rigid_body_pose(root, tf)
            self._dc.set_rigid_body_linear_velocity(root, (0.0, 0.0, 0.0))
            self._dc.set_rigid_body_angular_velocity(root, (0.0, 0.0, 0.0))
            self._dc.wake_up_articulation(art)
            return True
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] Teleport failed for {namespace}: {exc}")
            return False

    def _load_pallet_initial_poses(self):
        """PalletBin_* 의 authored 초기 좌표. **USD 스테이지가 1순위**, txt 는 fallback.

        예전에는 Map01_prim_structure.txt 만 읽었는데, USD 를 편집한 뒤 이 파일을
        재생성하지 않으면 좌표가 어긋난다. 그러면 회차 리셋마다 팔레트를 **엉뚱한 위치로**
        텔레포트해 선반·이웃 팔레트에 박히고, PhysX 가 그 관통을 밀어내면서 팔레트가
        날아간다(1회차는 멀쩡한데 리셋 순간에만 튀는 증상).

        이 프로젝트는 PERF_DISABLE_PHYSICS_USD_WRITEBACK=True 라 물리 결과가 USD 로
        되쓰이지 않는다 → USD transform 은 시뮬레이션 상태와 무관하게 항상 authored 원본을
        유지하므로 리셋 목표로 가장 정확하다.
        """
        poses = self._load_pallet_initial_poses_from_stage()
        if poses:
            return poses
        _emit_bridge_log(
            "[WARN] Could not read pallet poses from the USD stage; "
            "falling back to Map01_prim_structure.txt (may be stale)."
        )
        return self._load_pallet_initial_poses_from_file()

    @staticmethod
    def _safe_quaternion(matrix):
        """월드 행렬에서 (x, y, z, w) 쿼터니언을 뽑되, 유효할 때만 돌려준다.

        스케일·시어가 섞인 행렬에서 뽑은 쿼터니언은 정규화가 어긋나고, PhysX 는 그런
        pose 를 거부한다. 단위(identity)와 사실상 같으면 None 을 돌려 호출부가 기본값을
        쓰게 한다 — 굳이 저장할 이유가 없다.
        """
        try:
            quat = matrix.RemoveScaleShear().ExtractRotationQuat()
        except Exception:  # noqa: BLE001
            try:
                quat = matrix.ExtractRotationQuat()
            except Exception:  # noqa: BLE001
                return None
        try:
            imaginary = quat.GetImaginary()
            x, y, z = float(imaginary[0]), float(imaginary[1]), float(imaginary[2])
            w = float(quat.GetReal())
        except Exception:  # noqa: BLE001
            return None
        norm = math.sqrt(x * x + y * y + z * z + w * w)
        if not math.isfinite(norm) or norm < 1e-9:
            return None
        x, y, z, w = x / norm, y / norm, z / norm, w / norm
        if abs(abs(w) - 1.0) < 1e-6:
            return None  # 사실상 단위 회전 → 기본값 사용
        return (x, y, z, w)

    def _load_pallet_initial_poses_from_stage(self):
        """스테이지를 순회하며 PalletBin_* rigid body 의 authored 월드 좌표를 읽는다."""
        poses = {}
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return poses
        try:
            from pxr import Usd

            time_code = Usd.TimeCode.Default()
        except Exception:  # noqa: BLE001
            return poses
        for prim in stage.Traverse():
            if not prim.GetName().startswith(PALLET_PRIM_PREFIX):
                continue
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            try:
                matrix = UsdGeom.Xformable(prim).ComputeLocalToWorldTransform(time_code)
                translation = matrix.ExtractTranslation()
                prim_path = str(prim.GetPath())
                poses[prim_path] = (
                    float(translation[0]),
                    float(translation[1]),
                    float(translation[2]),
                )
                # 회전도 같이 잡아둔다. 단위 쿼터니언으로 강제하면 회전이 authored 된
                # 팔레트가 되돌릴 때마다 자세가 틀어진다.
                # 단, 추출값을 **검증 없이 쓰면 안 된다**: 정규화가 어긋난 쿼터니언을 넘기면
                # PhysX 가 setGlobalPose 를 통째로 거부하고("pose is not valid"), 그러면
                # 팔레트가 아예 복원되지 않는다(배달된 팔레트가 graveyard 에 남는다).
                rotation = self._safe_quaternion(matrix)
                if rotation is not None:
                    self._pallet_initial_rotations[prim_path] = rotation
            except Exception:  # noqa: BLE001
                continue
        if poses:
            _emit_bridge_log(
                "[INFO] Loaded authored poses for %d pallet(s) from the USD stage."
                % len(poses)
            )
        return poses

    def _load_pallet_initial_poses_from_file(self):
        poses = {}
        path = os.path.join(
            _CAPSTONE_ROOT, "occupancy_map", "maps", "Map01_prim_structure.txt"
        )
        try:
            with open(path, "r", encoding="utf-8") as handle:
                for line in handle:
                    if "PalletBin" not in line or "|" not in line:
                        continue
                    left, _, right = line.partition("|")
                    prim_path = left.strip()
                    if "position=" not in right:
                        continue
                    nums = right.split("position=")[1].strip().strip("()").split(",")
                    if len(nums) >= 3:
                        poses[prim_path] = (
                            float(nums[0]),
                            float(nums[1]),
                            float(nums[2]),
                        )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] Failed to load pallet initial poses: {exc}")
        return poses

    def _get_rigid_body_position(self, prim_path: str):
        """팔레트 rigid body 의 현재 월드 좌표 (x, y, z). 실패하면 None."""
        if self._dc is None:
            return None
        try:
            rb = self._dc.get_rigid_body(prim_path)
            if rb == 0:
                return None
            point = self._dc.get_rigid_body_pose(rb).p
        except Exception:  # noqa: BLE001
            return None
        try:
            return (float(point.x), float(point.y), float(point.z))
        except AttributeError:
            try:
                return (float(point[0]), float(point[1]), float(point[2]))
            except Exception:  # noqa: BLE001
                return None

    def _restore_pallet_positions(self, log: bool = True, only_paths=None) -> list:
        """팔레트 rigid body 를 초기 좌표로 teleport(속도 0)하고 되돌린 목록을 반환한다.

        only_paths 가 None 이면 **실제로 초기 위치에서 벗어난 팔레트만** 되돌린다. 물리가
        도는 중(soft reset)에 제자리 팔레트까지 전부 스냅하면 미세 관통 → depenetration
        임펄스로 팔레트가 날아가기 때문이다. only_paths 가 주어지면(재고정 단계) 그 목록을
        조건 없이 다시 고정한다.
        """
        if not self._pallet_initial_poses or self._dc is None:
            return []
        try:
            from omni.isaac.dynamic_control import _dynamic_control
        except ImportError:
            try:
                import omni.isaac.dynamic_control._dynamic_control as _dynamic_control
            except Exception:
                return []
        forced = None if only_paths is None else set(only_paths)
        restored = []
        drifts = {}
        skipped = 0
        for prim_path, (x, y, z) in self._pallet_initial_poses.items():
            if forced is not None and prim_path not in forced:
                continue
            if forced is None:
                current = self._get_rigid_body_position(prim_path)
                if current is not None:
                    drift = math.sqrt(
                        (current[0] - x) ** 2
                        + (current[1] - y) ** 2
                        + (current[2] - z) ** 2
                    )
                    if drift <= PALLET_RESTORE_POSITION_EPSILON:
                        skipped += 1
                        continue
                    # 실제 이탈량을 남긴다 — 기준 좌표가 틀렸는지(전부 비슷한 값으로
                    # 어긋남) 진짜 움직였는지(값이 제각각) 로그만 보고 구분할 수 있다.
                    drifts[prim_path] = drift
            try:
                rb = self._dc.get_rigid_body(prim_path)
                if rb == 0:
                    continue
                if not all(math.isfinite(v) for v in (x, y, z)):
                    _emit_bridge_log(
                        "[WARN] Skipping %s restore: non-finite target position %s"
                        % (prim_path, (x, y, z))
                    )
                    continue
                tf = _dynamic_control.Transform()
                tf.p = (float(x), float(y), float(z))
                # authored 회전(없으면 단위). 단위로 강제하면 자세가 틀어진 채 복원된다.
                tf.r = self._pallet_initial_rotations.get(prim_path, (0.0, 0.0, 0.0, 1.0))
                self._dc.set_rigid_body_pose(rb, tf)
                self._dc.set_rigid_body_linear_velocity(rb, (0.0, 0.0, 0.0))
                self._dc.set_rigid_body_angular_velocity(rb, (0.0, 0.0, 0.0))
                restored.append(prim_path)
            except Exception:  # noqa: BLE001
                continue
        if log:
            detail = ", ".join(
                "%s(drift=%.3fm)" % (p.rsplit("/", 1)[-1], drifts[p])
                if p in drifts
                else p.rsplit("/", 1)[-1]
                for p in restored
            )
            _emit_bridge_log(
                "[INFO] Restored %d pallet position(s) to initial (%d already in place, untouched): %s"
                % (len(restored), skipped, detail if restored else "-")
            )
        return restored

    def _apply_pallet_depenetration_cap(self) -> None:
        """팔레트 rigid body 의 depenetration 속도를 캡한다.

        soft reset teleport 로 남는 미세 관통을 PhysX 가 한 스텝에 무제한 속도로 밀어내면
        팔레트가 날아간다. 캡을 걸면 같은 관통이 천천히 풀린다.
        """
        if PALLET_MAX_DEPENETRATION_VELOCITY is None:
            _emit_bridge_log(
                "[INFO] Pallet depenetration cap disabled — leaving PhysX defaults untouched."
            )
            return
        if PhysxSchema is None:
            return
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        applied = 0
        for prim in stage.Traverse():
            if not prim.GetName().startswith(PALLET_PRIM_PREFIX):
                continue
            if not prim.HasAPI(UsdPhysics.RigidBodyAPI):
                continue
            try:
                api = PhysxSchema.PhysxRigidBodyAPI.Apply(prim)
                api.CreateMaxDepenetrationVelocityAttr().Set(
                    PALLET_MAX_DEPENETRATION_VELOCITY
                )
                applied += 1
            except Exception:  # noqa: BLE001
                continue
        _emit_bridge_log(
            "[INFO] Capped maxDepenetrationVelocity=%.2f m/s on %d pallet rigid body(s)."
            % (PALLET_MAX_DEPENETRATION_VELOCITY, applied)
        )

    def _write_reset_state(self, seq) -> None:
        try:
            state_dir = os.path.dirname(RESET_STATE_PATH)
            if state_dir:
                os.makedirs(state_dir, exist_ok=True)
            with open(RESET_STATE_PATH, "w", encoding="utf-8") as handle:
                json.dump({"done_seq": seq}, handle)
        except Exception:  # noqa: BLE001
            pass

    def _restore_all_pallet_visibility(self) -> None:
        """Bring every PalletBin_* prim back to visible at bridge startup.

        Reason: _hide_pallet_prim() uses UsdGeom.Imageable.MakeInvisible(),
        which authors a visibility opinion that persists in the USD stage
        until something explicitly clears it. Without this restore step, a
        pallet that was delivered (deleted) in a previous run stays hidden
        when the user re-Plays the simulation.
        """
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return
        restored = 0
        for prim in stage.Traverse():
            if not prim.GetName().startswith(PALLET_PRIM_PREFIX):
                continue
            try:
                imageable = UsdGeom.Imageable(prim)
                attr = imageable.GetVisibilityAttr()
                if attr and attr.HasAuthoredValueOpinion():
                    imageable.MakeVisible()
                    restored += 1
            except Exception as exc:  # noqa: BLE001
                _emit_bridge_log(
                    f"[WARN] Failed to restore visibility on {prim.GetPath()}: {exc}"
                )
        self._deleted_pallet_prim_paths.clear()
        if restored:
            _emit_bridge_log(
                f"[INFO] Restored visibility on {restored} pallet prim(s) "
                "hidden by a previous run."
            )

    def _reset_pallet_delete_command_file(self) -> None:
        """Clear any stale pallet_delete.json so the bridge doesn't re-hide a
        pallet at the start of the next run before the planner asks."""
        try:
            cmd_dir = os.path.dirname(PALLET_DELETE_CMD_PATH)
            if cmd_dir:
                os.makedirs(cmd_dir, exist_ok=True)
            with open(PALLET_DELETE_CMD_PATH, "w", encoding="utf-8") as handle:
                json.dump({"target_prim_path": ""}, handle)
            # Re-baseline the mtime so the cleared file isn't treated as a
            # fresh delete command on the next physics step.
            self._last_pallet_delete_mtime = self._get_pallet_delete_mtime()
            self._last_pallet_delete_cmd = None
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(
                f"[WARN] Failed to reset pallet delete command file: {exc}"
            )

    def _teleport_pallet_away(self, prim_path: str) -> None:
        """배달로 숨긴 팔레트를 멀리(그레이브야드) 텔레포트해 AMR 이 안 보이는 콜라이더와
        충돌하지 않게 한다. 초기 pose 기준 +X 로 크게 이동(팔레트마다 x 가 달라 겹치지
        않음). reset 의 _restore_pallet_positions 가 초기 슬롯으로 되돌린다."""
        if self._dc is None:
            return
        init = self._pallet_initial_poses.get(prim_path)
        if init is None:
            return
        try:
            from omni.isaac.dynamic_control import _dynamic_control
        except ImportError:
            try:
                import omni.isaac.dynamic_control._dynamic_control as _dynamic_control
            except Exception:
                return
        try:
            rb = self._dc.get_rigid_body(prim_path)
            if rb == 0:
                return
            tf = _dynamic_control.Transform()
            tf.p = (
                float(init[0]) + PALLET_GRAVEYARD_OFFSET_X,
                float(init[1]),
                float(init[2]),
            )
            tf.r = (0.0, 0.0, 0.0, 1.0)
            self._dc.set_rigid_body_pose(rb, tf)
            self._dc.set_rigid_body_linear_velocity(rb, (0.0, 0.0, 0.0))
            self._dc.set_rigid_body_angular_velocity(rb, (0.0, 0.0, 0.0))
        except Exception:  # noqa: BLE001
            return

    def _hide_pallet_prim(self, prim_path: str) -> None:
        if prim_path in self._deleted_pallet_prim_paths:
            return
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            _emit_bridge_log(
                f"[WARN] USD stage not available; cannot hide pallet {prim_path}."
            )
            return
        prim = stage.GetPrimAtPath(prim_path)
        if not prim or not prim.IsValid():
            _emit_bridge_log(
                f"[WARN] Pallet prim {prim_path} was not found; cannot hide."
            )
            return
        try:
            imageable = UsdGeom.Imageable(prim)
            imageable.MakeInvisible()
            self._deleted_pallet_prim_paths.add(prim_path)
            # 시각만 숨기면 콜라이더/rigid body 가 남아 AMR 이 안 보이는 팔레트와 충돌한다.
            # → 배달된 팔레트를 멀리 치워 경로에서 제거(reset 시 초기 슬롯으로 복원).
            self._teleport_pallet_away(prim_path)
            _emit_bridge_log(
                f"[INFO] Pallet bin {prim_path} has been made invisible (visual delete) and moved away."
            )
        except Exception as exc:
            _emit_bridge_log(
                f"[WARN] Failed to hide pallet prim {prim_path}: {exc}"
            )

    def _log_target_visual_watch_status(self) -> None:
        if self._last_target_visual_mtime is None:
            print(
                f"[INFO] Target visual bridge connected. Waiting for planner to create {TARGET_VISUAL_CMD_PATH}."
            )
        else:
            print(
                "[INFO] Target visual bridge connected. Existing target command is ignored until planner writes a fresh update."
            )

    def _read_cmd(self) -> None:
        try:
            with open(LIFT_CMD_PATH, "r", encoding="utf-8") as handle:
                cmds = json.load(handle)
            for namespace in self._targets:
                if namespace in cmds:
                    target = float(cmds[namespace])
                    if abs(self._targets[namespace] - target) > 1e-6:
                        self._ramp_start_positions[namespace] = self._get_current_position(namespace)
                        self._ramp_start_times[namespace] = self._sim_time
                    self._targets[namespace] = target
                    if self._last_logged_targets.get(namespace) != target:
                        self._last_logged_targets[namespace] = target
                        print(f"[INFO] lift_cmd received: {namespace} -> {target:.4f}")
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            pass

    def _get_current_position(self, namespace: str) -> float:
        dof_handle = self._joints.get(namespace)
        if dof_handle is None or self._dc is None:
            return self._applied_targets.get(namespace, 0.0)
        try:
            return float(self._dc.get_dof_position(dof_handle))
        except Exception:
            return self._applied_targets.get(namespace, 0.0)

    def _get_ramped_target(self, namespace: str) -> float:
        """지령 목표를 시간에 따라 서서히 이동시킨다(실제 조인트는 텔레포트로 추종).

        ★ 2026-08-02: 하강을 **2구간**으로 나눈다. 예전에는 올릴 때·내릴 때 모두 단일
        선형 램프 0.5초였고, LIFT_LOWER_SLOW_* 상수는 정의만 되어 있고 아무 데서도
        읽지 않는 죽은 값이었다(주석엔 "접촉 구간을 8초에 걸쳐 조심히"라고 적혀 있었다).
        그래서 실측 하강이 1.0초에 끝나고 로봇이 1.55초에 0.15→0.67 m/s 로 빠져나가,
        마찰 50 으로 물린 팔레트가 끌리며 틀어졌다.

          접촉 구간  start → SLOW_ZONE_BOTTOM : LIFT_LOWER_SLOW_DURATION_SEC
                     (팔레트가 바닥에 닿아 하중이 옮겨가는 구간 — 여기가 느려야 한다)
          분리 구간  SLOW_ZONE_BOTTOM → target : LIFT_LOWER_FAST_DURATION_SEC
                     (포크만 빠지는 구간 — 거리가 짧아 빨라도 된다)

        부수 효과로 플래너의 "하강 후 정지 확인" 게이트도 실질적으로 동작한다. 예전에는
        지령값이 1초 만에 0 에 도달해 그 뒤로 변하지 않아 게이트가 자동 통과됐다.
        """
        commanded_target = self._targets.get(namespace, 0.0)
        start_position = self._ramp_start_positions.get(namespace, 0.0)
        start_time = self._ramp_start_times.get(namespace, 0.0)
        elapsed = max(0.0, self._sim_time - start_time)

        def _lerp(a, b, dur, t):
            if dur <= 0.0 or t >= dur:
                return b
            return a + (b - a) * (t / dur)

        if commanded_target >= start_position:   # 상승(또는 변화 없음)
            return _lerp(start_position, commanded_target, LIFT_RAMP_DURATION_SEC, elapsed)

        # 하강: 접촉 구간과 분리 구간의 경계. 목표가 경계보다 높으면 접촉 구간만 있다.
        zone = max(commanded_target, LIFT_LOWER_SLOW_ZONE_BOTTOM)
        if start_position <= zone:
            # 이미 경계 아래에서 시작 → 분리 구간만.
            return _lerp(start_position, commanded_target,
                         LIFT_LOWER_FAST_DURATION_SEC, elapsed)
        if elapsed < LIFT_LOWER_SLOW_DURATION_SEC:
            return _lerp(start_position, zone, LIFT_LOWER_SLOW_DURATION_SEC, elapsed)
        return _lerp(zone, commanded_target, LIFT_LOWER_FAST_DURATION_SEC,
                     elapsed - LIFT_LOWER_SLOW_DURATION_SEC)

    def _write_state(self, states: dict) -> None:
        try:
            state_dir = os.path.dirname(LIFT_STATE_PATH)
            if state_dir:
                os.makedirs(state_dir, exist_ok=True)
            with open(LIFT_STATE_PATH, "w", encoding="utf-8") as handle:
                json.dump(states, handle)
        except Exception:
            pass

    def _write_cmd(self, cmds: dict) -> None:
        try:
            cmd_dir = os.path.dirname(LIFT_CMD_PATH)
            if cmd_dir:
                os.makedirs(cmd_dir, exist_ok=True)
            with open(LIFT_CMD_PATH, "w", encoding="utf-8") as handle:
                json.dump(cmds, handle)
        except Exception:
            pass

    def _iter_highlight_prims(self, root_prim):
        stack = [root_prim]
        while stack:
            prim = stack.pop()
            if not prim or not prim.IsValid():
                continue
            if prim.IsA(UsdGeom.Gprim):
                yield prim
            stack.extend(reversed(list(prim.GetChildren())))

    def _ensure_target_highlight_material(self, color_rgb):
        stage = omni.usd.get_context().get_stage()
        looks_scope = stage.DefinePrim("/Root/Looks", "Scope")
        if not looks_scope or not looks_scope.IsValid():
            return None

        material = UsdShade.Material.Define(stage, "/Root/Looks/TargetPalletHighlight")
        shader = UsdShade.Shader.Define(
            stage, "/Root/Looks/TargetPalletHighlight/PreviewSurface"
        )
        shader.CreateIdAttr("UsdPreviewSurface")
        shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(
            Gf.Vec3f(float(color_rgb[0]), float(color_rgb[1]), float(color_rgb[2]))
        )
        shader.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(0.35)
        shader.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
        material.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
        return material

    def _is_yellow_display_color(self, authored_value) -> bool:
        try:
            if authored_value is None or len(authored_value) != 1:
                return False
            color = authored_value[0]
            return (
                abs(float(color[0]) - 1.0) < 1e-4
                and abs(float(color[1]) - 1.0) < 1e-4
                and abs(float(color[2]) - 0.0) < 1e-4
            )
        except Exception:
            return False

    def _clear_stale_target_highlights(self) -> None:
        stage = omni.usd.get_context().get_stage()
        if stage is None:
            return

        highlight_material_path = "/Root/Looks/TargetPalletHighlight"
        cleared_material_bindings = 0
        cleared_display_colors = 0

        root = stage.GetPrimAtPath("/Root")
        if not root or not root.IsValid():
            return

        for pallet_root in root.GetChildren():
            if not pallet_root or not pallet_root.IsValid():
                continue
            if not pallet_root.GetName().startswith("PalletBin_"):
                continue

            root_binding_api = UsdShade.MaterialBindingAPI(pallet_root)
            root_targets = list(root_binding_api.GetDirectBindingRel().GetTargets())
            if any(target.pathString == highlight_material_path for target in root_targets):
                root_binding_api.GetDirectBindingRel().ClearTargets(True)
                cleared_material_bindings += 1

            for prim in self._iter_highlight_prims(pallet_root):
                binding_api = UsdShade.MaterialBindingAPI(prim)
                targets = list(binding_api.GetDirectBindingRel().GetTargets())
                if any(target.pathString == highlight_material_path for target in targets):
                    binding_api.GetDirectBindingRel().ClearTargets(True)
                    cleared_material_bindings += 1

                gprim = UsdGeom.Gprim(prim)
                attr = gprim.GetDisplayColorAttr()
                if attr and attr.HasAuthoredValueOpinion():
                    authored_value = attr.Get()
                    if self._is_yellow_display_color(authored_value):
                        attr.Clear()
                        cleared_display_colors += 1

        if cleared_material_bindings or cleared_display_colors:
            print(
                "[INFO] Cleared stale target highlight artifacts: "
                f"materials={cleared_material_bindings}, display_colors={cleared_display_colors}"
            )

    def _restore_highlight_for_prim(self, prim_path: str) -> None:
        record = self._highlight_records.pop(prim_path, None)
        self._highlighted_target_prims.discard(prim_path)
        if record is None:
            return
        stage = omni.usd.get_context().get_stage()
        target_prim = stage.GetPrimAtPath(prim_path)
        if target_prim and target_prim.IsValid():
            binding_api = UsdShade.MaterialBindingAPI(target_prim)
            direct_binding_rel = binding_api.GetDirectBindingRel()
            root_original = record.get("root_original")
            if root_original:
                direct_binding_rel.SetTargets(root_original)
            else:
                direct_binding_rel.ClearTargets(True)
        mesh_colors = record.get("mesh_colors", {})
        mesh_materials = record.get("mesh_materials", {})
        for mesh_path, original_value in mesh_colors.items():
            prim = stage.GetPrimAtPath(mesh_path)
            if not prim or not prim.IsValid():
                continue
            gprim = UsdGeom.Gprim(prim)
            attr = gprim.GetDisplayColorAttr()
            if original_value is None:
                if attr:
                    attr.Clear()
            else:
                attr.Set(original_value)
            binding_api = UsdShade.MaterialBindingAPI(prim)
            direct_binding_rel = binding_api.GetDirectBindingRel()
            original_targets = mesh_materials.get(mesh_path)
            if original_targets:
                direct_binding_rel.SetTargets(original_targets)
            else:
                direct_binding_rel.ClearTargets(True)

    def _restore_previous_target_highlight(self) -> None:
        for prim_path in list(self._highlighted_target_prims):
            self._restore_highlight_for_prim(prim_path)
        self._highlighted_target_prims.clear()
        self._highlight_records.clear()
        # Reset legacy single-prim fields for completeness.
        self._highlight_original_colors = {}
        self._highlight_original_material_targets = {}
        self._highlighted_target_prim = None
        self._highlight_root_original_material_targets = None

    def _highlight_single_prim(self, prim_path: str, color_rgb) -> bool:
        if prim_path in self._highlighted_target_prims:
            return False
        stage = omni.usd.get_context().get_stage()
        target_prim = stage.GetPrimAtPath(prim_path)
        if not target_prim or not target_prim.IsValid():
            _emit_bridge_log(f"[WARN] Target highlight prim not found: {prim_path}")
            return False
        highlight_material = self._ensure_target_highlight_material(color_rgb)
        highlight_color = [Gf.Vec3f(float(color_rgb[0]), float(color_rgb[1]), float(color_rgb[2]))]
        record = {"root_original": None, "mesh_colors": {}, "mesh_materials": {}}
        if highlight_material is not None:
            try:
                root_binding_api = UsdShade.MaterialBindingAPI(target_prim)
                record["root_original"] = list(
                    root_binding_api.GetDirectBindingRel().GetTargets()
                )
                root_binding_api.Bind(
                    highlight_material,
                    bindingStrength=UsdShade.Tokens.strongerThanDescendants,
                )
            except Exception as exc:  # noqa: BLE001
                _emit_bridge_log(f"[WARN] Failed to bind highlight material on root {prim_path}: {exc}")
        mesh_count = 0
        for prim in self._iter_highlight_prims(target_prim):
            gprim = UsdGeom.Gprim(prim)
            attr = gprim.GetDisplayColorAttr()
            original_value = attr.Get() if attr and attr.HasAuthoredValueOpinion() else None
            mesh_path = prim.GetPath().pathString
            record["mesh_colors"][mesh_path] = original_value
            if not attr:
                attr = gprim.CreateDisplayColorAttr()
            attr.Set(highlight_color)
            binding_api = UsdShade.MaterialBindingAPI(prim)
            direct_binding_rel = binding_api.GetDirectBindingRel()
            record["mesh_materials"][mesh_path] = list(direct_binding_rel.GetTargets())
            if highlight_material is not None:
                binding_api.Bind(highlight_material)
            mesh_count += 1
        self._highlight_records[prim_path] = record
        self._highlighted_target_prims.add(prim_path)
        _emit_bridge_log(
            f"[INFO] Highlighted pallet {prim_path} in yellow across {mesh_count} prim(s)."
        )
        return True

    def _apply_target_highlight(self, target_prim_paths, color_rgb, force_log: bool = False) -> None:
        if isinstance(target_prim_paths, str):
            target_prim_paths = [target_prim_paths] if target_prim_paths else []
        new_set = {str(p) for p in target_prim_paths if str(p).strip()}
        if new_set == self._highlighted_target_prims:
            if force_log and new_set:
                print(
                    f"[INFO] Target visual bridge already highlighting {len(new_set)} prim(s): {sorted(new_set)}"
                )
            return
        # Drop highlights that are no longer requested.
        for prim_path in list(self._highlighted_target_prims - new_set):
            self._restore_highlight_for_prim(prim_path)
        if not new_set:
            if force_log:
                print(
                    "[INFO] Target visual bridge connected, but no target pallet has been requested yet."
                )
            return
        self._clear_stale_target_highlights()
        for prim_path in sorted(new_set - self._highlighted_target_prims):
            self._highlight_single_prim(prim_path, color_rgb)

    def _read_target_visual_cmd(self, force_log: bool = False) -> None:
        current_mtime = self._get_target_visual_mtime()
        if not force_log and current_mtime == self._last_target_visual_mtime:
            return

        try:
            with open(TARGET_VISUAL_CMD_PATH, "r", encoding="utf-8") as handle:
                payload = json.load(handle)
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            if force_log:
                _emit_bridge_log(
                    f"[INFO] Target visual bridge connected, but {TARGET_VISUAL_CMD_PATH} is not ready yet."
                )
            return

        self._last_target_visual_mtime = current_mtime

        # Accept both the new list field "target_prim_paths" and the legacy
        # single-path field "target_prim_path".
        target_paths = payload.get("target_prim_paths")
        if isinstance(target_paths, list):
            cleaned = sorted({str(p).strip() for p in target_paths if str(p).strip()})
        else:
            legacy = str(payload.get("target_prim_path", "")).strip()
            cleaned = [legacy] if legacy else []
        color_rgb = payload.get("display_color_rgb", [1.0, 1.0, 0.0])
        if not isinstance(color_rgb, list) or len(color_rgb) != 3:
            color_rgb = [1.0, 1.0, 0.0]

        cmd_signature = (tuple(cleaned), tuple(float(v) for v in color_rgb))
        if force_log or cmd_signature != self._last_target_visual_cmd:
            self._last_target_visual_cmd = cmd_signature
            if cleaned:
                _emit_bridge_log(
                    f"[INFO] Target visual command received: prims={cleaned}, color={color_rgb}"
                )
            else:
                _emit_bridge_log("[INFO] Target visual command received: no active target prims.")

        self._apply_target_highlight(cleaned, color_rgb, force_log=force_log)

    def _on_physics_step(self, _dt: float) -> None:
        if self._dc is None:
            return

        self._sim_time += float(_dt)
        self._step_count += 1
        # Stop/Play 리셋 후처리: play 로 물리 씬이 재빌드된 뒤 몇 프레임 기다렸다가 dc 핸들
        # 재획득(리프트 복구) + lift0 + reset_state 기록. 재획득 전엔 stale 핸들을 쓰지
        # 않도록 아래 정상 처리를 스킵한다.
        # Play 후 예약된 dc 핸들 재획득. 리셋 분기는 early return 하므로 그보다 앞에서
        # 처리해야 Stop→Play 직후 리셋이 겹쳐도 누락되지 않는다.
        if self._play_reinit_countdown > 0:
            self._play_reinit_countdown -= 1
            if self._play_reinit_countdown == 0:
                _emit_bridge_log(
                    "[INFO] Re-acquiring dynamic_control handles after timeline play."
                )
                self._init_dynamic_control()
                if not self._joints:
                    _emit_bridge_log(
                        "[ERROR] No lift joints bound after play re-acquire — "
                        "lift commands will be silently ignored."
                    )
        if self._pending_reset_seq is not None:
            self._reset_reinit_countdown -= 1
            # 되돌린 팔레트는 안정 창 동안 매 스텝 다시 고정한다. teleport 로 생긴 미세
            # 관통을 PhysX 가 밀어내려 해도 그 임펄스가 누적되지 못하고 즉시 상쇄된다.
            if self._resettle_pallet_paths:
                self._restore_pallet_positions(
                    log=False, only_paths=self._resettle_pallet_paths
                )
            if self._reset_reinit_countdown <= 0:
                seq = self._pending_reset_seq
                self._pending_reset_seq = None
                self._resettle_pallet_paths = []
                # soft reset 은 물리 씬을 재빌드하지 않으므로 dc 핸들이 그대로 유효하다.
                # Stop→Play 를 거친 경우에만 재획득한다.
                if not self._reset_is_soft:
                    self._init_dynamic_control()
                self._reset_is_soft = False
                for namespace in self._targets:
                    self._targets[namespace] = 0.0
                    self._ramp_start_positions[namespace] = 0.0
                    self._ramp_start_times[namespace] = self._sim_time
                # ★ 2026-08-02: 명령 파일도 함께 0 으로 덮어쓴다.
                # 내부 _targets 만 0 으로 만들면, 같은 스텝의 _read_cmd() 가 곧바로
                # stale 한 lift_cmd(0.04)를 다시 읽어 되돌려버린다. 실측: 회차가
                # 포크를 올린 채 끝나면 다음 회차도 lift=0.0400 으로 시작했다.
                self._write_cmd({ns: 0.0 for ns in self._targets})
                self._write_state({ns: 0.0 for ns in self._targets})
                self._write_reset_state(seq)
                _emit_bridge_log(
                    f"[INFO] Reset seq={seq} finalize: lift=0, reset_state written."
                )
            return
        if self._step_count % POLL_INTERVAL == 0:
            self._read_cmd()
            self._read_target_visual_cmd()
            self._read_pallet_delete_cmd()
            self._read_reset_cmd()
        # reset 으로 stop 요청됨 → 곧 물리가 멈추므로 이 프레임 이후 lift 처리 스킵.
        if self._pending_play_seq is not None:
            return

        states = {}
        for namespace, dof_handle in self._joints.items():
            target = self._get_ramped_target(namespace)
            self._applied_targets[namespace] = target
            art = self._articulations.get(namespace)
            if art:
                self._dc.wake_up_articulation(art)
            self._dc.set_dof_position_target(dof_handle, target)
            try:
                current = float(self._dc.get_dof_position(dof_handle))
            except Exception:
                current = 0.0

            if abs(current - target) > 1e-4:
                try:
                    self._dc.set_dof_position(dof_handle, target)
                    current = float(self._dc.get_dof_position(dof_handle))
                except Exception:
                    pass

            try:
                states[namespace] = round(float(current), 6)
            except Exception:
                states[namespace] = 0.0

        if self._step_count % POLL_INTERVAL == 0 and states:
            self._write_state(states)


# 재실행(exec) 사이에도 살아남는 단일 인스턴스 키. builtins 에 참조를 보관해 exec/
# 네임스페이스와 무관하게 이전 인스턴스를 찾아 확실히 종료 → 브리지 2개 뜨는 문제 방지.
_LIFT_BRIDGE_BUILTINS_KEY = "_capstone_lift_bridge_instance"


def start_lift_bridge():
    """단일 인스턴스 보장: 재실행 시 이전 브리지를 shutdown(구독 전부 해제)한 뒤 새로 만든다."""
    import builtins

    prev = getattr(builtins, _LIFT_BRIDGE_BUILTINS_KEY, None)
    if prev is not None:
        try:
            prev.shutdown()
            _emit_bridge_log(
                "[INFO] Previous lift bridge instance shut down (single-instance guard)."
            )
        except Exception as exc:  # noqa: BLE001
            _emit_bridge_log(f"[WARN] Previous bridge shutdown failed: {exc}")
        setattr(builtins, _LIFT_BRIDGE_BUILTINS_KEY, None)
    bridge = LiftBridgeRuntime()
    setattr(builtins, _LIFT_BRIDGE_BUILTINS_KEY, bridge)
    return bridge


start_lift_bridge()
