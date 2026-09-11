#!/usr/bin/env python3
"""Terminal 1 대체: Isaac Sim 을 headless 로 띄우고 lift 브리지까지 자동 기동한다.

기존 GUI 흐름(run_isaac.sh)은 사람이 세 가지를 손으로 했다:
  스테이지 열기 → Script Editor 에서 isaac_lift_bridge.py 실행 → Play 누르기
headless 에는 Script Editor 도 Play 버튼도 없으므로 그 셋을 여기서 순서대로 수행한다.

**브리지 코드는 수정하지 않는다.** isaac_lift_bridge.py 는 omni.physx /
omni.kit.app / omni.timeline / omni.usd 같은 표준 런타임 API 만 쓰므로 standalone
에서도 그대로 동작한다. 이 파일은 순수한 런처다.

실행:
    source ~/Capstone-Capston_Workspace_One_AMR/use_one_amr_env.sh
    ~/isaacsim/python.sh ~/Capstone-Capston_Workspace_One_AMR/run_isaac_headless.py

환경변수:
    CAPSTONE_ROOT        (기본 ~/Capstone-Capston_Workspace_One_AMR)
    CAPSTONE_STAGE       (기본 $CAPSTONE_ROOT/environment/usd/Capston_Map01_RE.usd)
    CAPSTONE_LIFT_BRIDGE (기본 $CAPSTONE_ROOT/amr_navigation/isaac_lift_bridge.py)
    CAPSTONE_HEADLESS    (기본 1. 0 이면 창을 띄운다 — 같은 순서로 GUI 재현용)
"""

import os
import sys

ROOT = os.path.expanduser(
    os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
)
STAGE = os.environ.get(
    "CAPSTONE_STAGE", os.path.join(ROOT, "environment", "usd", "Capston_Map01_RE.usd")
)
BRIDGE = os.environ.get(
    "CAPSTONE_LIFT_BRIDGE", os.path.join(ROOT, "amr_navigation", "isaac_lift_bridge.py")
)
HEADLESS = os.environ.get("CAPSTONE_HEADLESS", "1") not in ("0", "false", "False")

# async rendering 은 **RTX 라이다를 죽인다**(실측 확정). headless 만의 문제가 아니다.
#   async ON  → 렌더 스레드가 sim 스레드에서 분리되어 렌더 패스가 굶음
#             → RTX 라이다(=렌더 그 자체)가 멈춤 → AMCL 이 map->odom 미발행
#             → global_costmap 활성화 실패 → **Nav2 기동 전체 중단**
#   lowLatency 만 꺼도 동일하게 죽는다(asyncRendering 자체가 원인).
#
# 가장 위험한 건 "빨라진 것처럼 보인다"는 점이다. 라이다 렌더 부하가 사라져 RTF 가
# 0.5 → 1.0 으로 뛰지만 일을 빨리 한 게 아니라 안 한 것이다. 더 나쁜 경우엔 라이다가
# 기동 직후엔 나오다 나중에 멈춰, 미션이 상태 전이만 하며 완주하고 **두 AMR 이 팔레트를
# 들지 않은 채 "성공" 로그를 남긴다** — 로그만 보면 정상이라 회차 전체가 무효인 걸 모른다.
#
# setdefault 는 셸에 CAPSTONE_ASYNC_RENDERING=1 이 남아 있으면 그대로 통과시켜, 이
# 실수가 세 번 반복됐다. 그래서 **강제로 0 으로 덮어쓴다**.
# 굳이 실험하려면 CAPSTONE_FORCE_ASYNC=1 을 명시할 것(그러면 라이다가 죽는다).
#
# ★ 2026-09-07: 예전엔 이 보호가 `if HEADLESS:` 로 묶여 있어 **GUI 모드
#   (CAPSTONE_HEADLESS=0)에서는 적용되지 않았다.** 뷰포트가 있으면 렌더 스레드가 돌 거라
#   봤지만 실측은 반대였다 — GUI 로 띄우니 scan 토픽에 퍼블리셔만 있고 메시지가 하나도
#   나오지 않았고, AMCL 이 map->odom 을 못 내 global_costmap 이
#   "Invalid frame ID map ... frame does not exist" 로 무한 대기하며 Nav2 기동이 통째로
#   멈췄다. 그래서 headless 여부와 무관하게 끈다.
if os.environ.get("CAPSTONE_FORCE_ASYNC", "0") not in ("0", "false", "False"):
    print(
        "[headless] !! CAPSTONE_FORCE_ASYNC 지정됨 — async rendering 을 켠 채로 진행한다.\n"
        "[headless] !! RTX 라이다가 멈추고 Nav2 가 기동에 실패한다. 실험 목적이 아니면 해제할 것.",
        flush=True,
    )
else:
    # 셸에 남은 값을 무시하고 강제로 끈다.
    for _k in ("CAPSTONE_ASYNC_RENDERING", "CAPSTONE_ASYNC_RENDERING_LOWLATENCY"):
        if os.environ.get(_k) not in (None, "0"):
            print(
                "[headless] %s=%s 를 무시하고 0 으로 강제한다 (라이다 보호)."
                % (_k, os.environ.get(_k)),
                flush=True,
            )
        os.environ[_k] = "0"

for label, path in (("stage", STAGE), ("lift bridge", BRIDGE)):
    if not os.path.isfile(path):
        sys.exit("[headless] ERROR: %s not found: %s" % (label, path))

# ─────────────────────────────────────────────────────────────────────────────
# 1) SimulationApp 을 **가장 먼저** 만든다. omni.* 를 먼저 import 하면 커널이
#    초기화되지 않은 상태라 실패한다. 그래서 아래 import 들은 전부 이 뒤에 온다.
#    headless=True 는 "창을 띄우지 않는다"이지 "렌더를 끈다"가 아니다 —
#    RTX 라이다는 오프스크린 렌더 파이프라인을 그대로 쓴다.
# ─────────────────────────────────────────────────────────────────────────────
from isaacsim import SimulationApp  # noqa: E402

print("[headless] starting SimulationApp (headless=%s) ..." % HEADLESS, flush=True)
simulation_app = SimulationApp({"headless": HEADLESS})

import omni.kit.app  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402

# 스테이지 열기/로딩 판정은 isaacsim.core.utils.stage 를 쓴다.
# UsdContext.is_new_stage_loading() 은 이 버전에 없다(AttributeError).
from isaacsim.core.utils.stage import is_stage_loading, open_stage  # noqa: E402


def pump(n, why=""):
    """앱 업데이트를 n 프레임 돌린다. 확장/스테이지/그래프 초기화가 여기서 진행된다."""
    if why:
        print("[headless] pumping %d frames (%s)" % (n, why), flush=True)
    for _ in range(n):
        simulation_app.update()


# ─────────────────────────────────────────────────────────────────────────────
# 2) ROS 2 브리지 확장. GUI 에서는 --enable isaacsim.ros2.bridge 로 켰다.
# ─────────────────────────────────────────────────────────────────────────────
enable_extension("isaacsim.ros2.bridge")
pump(30, "ros2 bridge extension init")

# ─────────────────────────────────────────────────────────────────────────────
# 3) 스테이지 열기. 로드가 끝날 때까지 기다린다.
# ─────────────────────────────────────────────────────────────────────────────
print("[headless] opening stage: %s" % STAGE, flush=True)
if not open_stage(STAGE):
    simulation_app.close()
    sys.exit("[headless] ERROR: open_stage failed: %s" % STAGE)

ctx = omni.usd.get_context()
for i in range(6000):
    simulation_app.update()
    if ctx.get_stage() is not None and not is_stage_loading():
        print("[headless] stage settled after %d frames" % i, flush=True)
        break
else:
    print("[headless] WARN: stage load did not settle in 6000 frames; continuing", flush=True)
pump(60, "post-stage settle")
print("[headless] stage loaded", flush=True)

# ─────────────────────────────────────────────────────────────────────────────
# 4) lift 브리지 실행. 파일 끝에서 start_lift_bridge() 가 스스로 호출되며
#    physics/app-update/timeline 콜백을 등록한다. exec 로 돌려야 Script Editor
#    에서 실행하던 것과 동일한 전역 네임스페이스 동작을 얻는다.
# ─────────────────────────────────────────────────────────────────────────────
print("[headless] executing lift bridge: %s" % BRIDGE, flush=True)
with open(BRIDGE, "r", encoding="utf-8") as handle:
    bridge_src = handle.read()
bridge_code = compile(bridge_src, BRIDGE, "exec")


def run_bridge():
    """브리지를 실행한다. 파일 끝의 start_lift_bridge() 가 스스로 호출된다.

    재실행해도 안전하다 — 브리지에 단일 인스턴스 가드(_LIFT_BRIDGE_BUILTINS_KEY)가
    있어서 이전 인스턴스를 shutdown 한 뒤 새로 만든다.
    """
    exec(bridge_code, {"__name__": "__lift_bridge__", "__file__": BRIDGE})


run_bridge()
pump(30, "bridge callback registration")

# ─────────────────────────────────────────────────────────────────────────────
# 5) **모든 게 로드된 뒤에** Play. 이 순서가 핵심이다.
#    run_isaac.sh 주석에 기록된 실패: 자동 Play 가 스테이지/ROS2 컨텍스트 로드보다
#    먼저 나가면, 로봇의 static TF(tf_static, transient_local/latched)가 Play 시
#    한 번만 발행되는 것을 놓쳐 AMCL 이 map->odom 을 영영 못 잡는다.
#    그래서 위에서 확장·스테이지·브리지를 모두 끝낸 뒤 여기서 재생한다.
# ─────────────────────────────────────────────────────────────────────────────
timeline = omni.timeline.get_timeline_interface()
print("[headless] play", flush=True)
timeline.play()
pump(120, "post-play static TF latch")

# ─────────────────────────────────────────────────────────────────────────────
# 5-b) **Play 이후 브리지 재실행.** dynamic_control 의 articulation 핸들은 PhysX 가
#      초기화된 뒤(=Play 이후)에만 유효하다. Play 전에 잡으면 이렇게 실패한다:
#          [ERROR] Articulation not found: /iw_hub_ROS   (prim valid=True)
#      그러면 lift_state.json 이 계속 0 이라 리프트 검증이 매번 실패하고,
#      두 AMR 이 **팔레트를 들지 않은 채** 상태 전이만 하며 미션을 완주한다(실측).
#      GUI 에서 사람이 Play/Stop/Play 를 누르며 자연스럽게 재연결되던 것을
#      여기서 명시적으로 한다. 단일 인스턴스 가드가 이전 브리지를 정리해 준다.
# ─────────────────────────────────────────────────────────────────────────────
print("[headless] re-running lift bridge after play (articulation re-acquire)", flush=True)
run_bridge()
pump(60, "post-play bridge re-init")
print("[headless] running. /clock should be live now. Ctrl-C to stop.", flush=True)
print(
    "[headless] async rendering = %s"
    % os.environ.get("CAPSTONE_ASYNC_RENDERING", "1"),
    flush=True,
)

# ─────────────────────────────────────────────────────────────────────────────
# 6) 메인 루프. update() 가 물리·렌더·Action Graph·브리지 콜백을 모두 돌린다.
#
#    라이다 워치독: RTX 라이다가 조용히 멈추면 AMCL 이 map->odom 을 못 잡아
#    Nav2 가 "Invalid frame ID map" 만 반복하다 미션이 통째로 실패한다. 그런데
#    /clock·TF 는 계속 정상이라 겉보기에는 멀쩡해 보인다. 그래서 스캔 발행 여부를
#    직접 세어 주기적으로 알린다 — 화면이 없는 headless 에서는 이게 유일한 신호다.
# ─────────────────────────────────────────────────────────────────────────────
LIDAR_TOPIC = "/iw_hub_ros/front_2d_lidar/scan"   # One_AMR 단일 로봇
_lidar_count = [0]
_watchdog = None
try:
    import rclpy
    from sensor_msgs.msg import LaserScan

    if not rclpy.ok():
        rclpy.init()
    _watchdog = rclpy.create_node("headless_lidar_watchdog")
    _watchdog.create_subscription(
        LaserScan, LIDAR_TOPIC, lambda _m: _lidar_count.__setitem__(0, _lidar_count[0] + 1), 10
    )
    print("[headless] lidar watchdog on %s" % LIDAR_TOPIC, flush=True)
except Exception as exc:  # noqa: BLE001
    # Isaac 번들 Python(3.11)과 ROS Jazzy rclpy(3.12) 의 ABI 가 달라 in-process
    # 구독은 대체로 실패한다. 치명적이지 않다 — 별도 터미널에서 외부로 감시하면 된다.
    print("[headless] lidar watchdog unavailable (%s)" % str(exc).splitlines()[0], flush=True)
    print(
        "[headless] 대신 별도 터미널에서 감시할 것:\n"
        "           watch -n5 'ros2 topic hz /iw_hub_ros/front_2d_lidar/scan --window 10'",
        flush=True,
    )
    _watchdog = None

frame = 0
last_seen = 0
try:
    while simulation_app.is_running():
        simulation_app.update()
        frame += 1
        if _watchdog is not None:
            rclpy.spin_once(_watchdog, timeout_sec=0.0)
            if frame % 600 == 0:  # 대략 10~20초마다
                got = _lidar_count[0] - last_seen
                last_seen = _lidar_count[0]
                if got == 0:
                    print(
                        "[headless] !! LIDAR STALLED — %s 에서 최근 600 프레임 동안 "
                        "스캔 0개. AMCL 이 곧 map->odom 을 놓친다. "
                        "CAPSTONE_ASYNC_RENDERING 확인 필요." % LIDAR_TOPIC,
                        flush=True,
                    )
                else:
                    print("[headless] lidar ok (%d scans / 600 frames)" % got, flush=True)
except KeyboardInterrupt:
    print("[headless] interrupted", flush=True)
finally:
    if _watchdog is not None:
        try:
            _watchdog.destroy_node()
        except Exception:
            pass
    try:
        timeline.stop()
    except Exception:
        pass
    simulation_app.close()
    print("[headless] closed", flush=True)
