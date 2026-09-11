from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
import fcntl
import json
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
import math
import os
import rclpy
import traceback
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Int32

from amr_navigation.capstone_logic import (
    NAV2_NAMESPACE_BY_ROBOT,
    PRIM_STRUCTURE_FILE,
    ROBOT_STRUCTURE_FILE,
    PalletSpec,
    Pose3D,
    PreDockProcessResult,
    blocker_name_from_target,
    load_named_prim_pose,
    load_named_prims_by_prefix,
    load_order_list,
    load_robot_specs,
    load_top_level_pallets,
    pre_dock_process_from_pair,
    rect_clearance,
    select_closest_robot,
)


def _env_path(env_var: str, default: str) -> str:
    """Expand a path from an env var, falling back to a portable default."""
    value = os.environ.get(env_var)
    return os.path.expanduser(value if value else default)


# Repo root and lift IPC json dir. The lift json files are shared with
# isaac_lift_bridge.py, which runs inside Isaac Sim (no ROS/ament); both sides
# resolve them from $CAPSTONE_LIFT_DIR (default: the package config dir under
# $CAPSTONE_ROOT). These are fallbacks; amr_navigation.launch.py overrides them.
_CAPSTONE_ROOT = _env_path("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
_LIFT_CONFIG_DIR = _env_path(
    "CAPSTONE_LIFT_DIR",
    os.path.join(_CAPSTONE_ROOT, "amr_navigation", "config"),
)


class CapstoneTaskPlanner(Node):
    def __init__(self) -> None:
        super().__init__("capstone_task_planner")

        self.declare_parameter("target_pallet", "PalletBin_B_02")
        # Independent-parallel mode (default). One order = one robot: AMR1 alone
        # runs the full one_amr_sequence for its order and the v4_2-style AMR2
        # collaboration (blocker/target split, gate-wait, stay_zone, replace
        # safety-stop) stays disabled. Set False only to restore the collaborative
        # 2-robot behavior. Multi-order (order->robot fan-out) is layered on top
        # of this in the planner, not by flipping this flag.
        self.declare_parameter("independent_mode", True)
        # 옵션 B(2인스턴스 독립): 지정되면 이 플래너는 해당 네임스페이스 로봇 1대만
        # 담당한다. 빈 문자열이면 기존 동작(로드된 모든 로봇).
        self.declare_parameter("robot_namespace", "")
        # 멀티오더 공유 큐: PalletBin_Order 파일의 주문들을 두 플래너가 order_status_file
        # (공유, fcntl 파일락)로 예약하며 work-stealing 한다. 파일이 비었거나 없으면
        # 멀티오더 비활성(기존 단일 target_pallet 동작). 경로는 launch 가 주입한다.
        self.declare_parameter("order_file", "")
        self.declare_parameter(
            "order_status_file", os.path.join(_LIFT_CONFIG_DIR, "order_status.json")
        )
        # 회차(trial) 전역 마크: 두 플래너가 별도 프로세스라 "첫 AMR 이 움직인 시각"과
        # "마지막 팔레트가 PackingStation 에서 사라진 시각"을 인스턴스 로컬 metrics 로는
        # 알 수 없다. order_status_file 과 같은 fcntl 파일락 JSON 으로 공유한다.
        self.declare_parameter(
            "experiment_marks_file",
            os.path.join(_LIFT_CONFIG_DIR, "experiment_marks.json"),
        )
        self.declare_parameter("prim_structure_file", PRIM_STRUCTURE_FILE)
        self.declare_parameter("robot_structure_file", ROBOT_STRUCTURE_FILE)
        self.declare_parameter("goal_frame_id", "map")
        self.declare_parameter("pre_dock_distance", 2.0)
        self.declare_parameter("pre_dock_position_handoff_tolerance", 0.1)
        self.declare_parameter("amr2_pre_dock_position_handoff_tolerance", 0.4)
        # Nav2 는 xy_goal_tolerance(0.25 m) 안에만 들어오면 goal 성공으로 처리한다. 그래서
        # pre_dock 에서 최대 0.25 m 어긋난 채로 수동 도킹이 시작되고, 그 오차가 dock 구간의
        # cross-track 오차로 그대로 이어져 lift/하역 정밀도를 떨어뜨린다. Nav2 도착 후
        # 플래너가 정확한 pre_dock 좌표까지 직접 기어가는 미세접근 단계.
        self.declare_parameter("pre_dock_fine_approach_enabled", True)
        self.declare_parameter("pre_dock_fine_approach_tolerance", 0.03)
        self.declare_parameter("pre_dock_fine_approach_speed", 0.12)
        self.declare_parameter("pre_dock_fine_approach_align_tolerance", 0.12)
        self.declare_parameter("pre_dock_fine_approach_heading_gain", 1.2)
        self.declare_parameter("pre_dock_fine_approach_max_angular_speed", 0.5)
        self.declare_parameter("pre_dock_fine_approach_timeout_sec", 12.0)
        self.declare_parameter("axis_tolerance", 0.1)
        self.declare_parameter("amcl_ready_min_messages", 5)
        self.declare_parameter("amcl_ready_settle_sec", 3.0)
        # ★ 2026-07-31: 출발 게이트에 **수렴 조건**을 추가한다.
        # 기존 게이트는 "메시지 1개 + 3초 경과"뿐이라 AMCL 이 아직 퍼져 있어도
        # 출발했다. 실측(리셋 후 회차): 주행 시작 시점 cov=0.255 / spread=0.51 m /
        # particles=1873 로, 정상 주행값(cov≤0.035, spread≤0.12, 501)의 7배·4배였다.
        # 그 상태의 평균 pose 를 믿고 Nav2 가 경로를 짜니 벽 쪽으로 붙어 이상하게
        # 달리다가 **16.9초 뒤 수렴하고서야** 제 경로로 돌아왔다. 그 사이 팔레트를
        # 들이받아 다음 리셋에서 되돌릴 팔레트가 4개 → 7~11개로 늘고, 그 텔레포트가
        # 팔레트를 튀게 만드는 2차 피해까지 있었다.
        # 0 이하이면 비활성(기존 동작).
        self.declare_parameter("amcl_ready_max_covariance", 0.05)
        # ★ 위 게이트는 **반드시 타임아웃이 있어야 한다**. AMCL 공분산은 로봇이
        # 움직여야 줄어드는데(스캔 정합), 게이트가 열려야 움직인다 → 교착.
        # 실측 사고(07-31): 정지 상태 cov 가 0.236~0.262 에서 내려오지 않아 두 로봇이
        # 아예 출발하지 못했다. 이 시간이 지나면 경고를 남기고 그냥 출발시킨다.
        self.declare_parameter("amcl_ready_covariance_timeout_sec", 25.0)
        # === AMCL 발산 방어 ===
        # 30회 실험 실측: 28회차에 AMCL 이 수치적으로 폭발해 pose 가
        # (118378, -1221452) 로 나왔다(맵 범위는 x -9~7, y -11~10). 플래너는 그 값을
        # 그대로 믿고 목표까지 100만 m 인 move_to_relocation 을 계속 수행하다 멈췄고,
        # 그 로봇은 29·30회차를 시작조차 못 했다 — **한 번의 발산이 남은 실험 전체를
        # 죽였다**(실패 6건 중 3건이 이 여파). 발산 자체를 없애는 건 AMCL 튜닝의 몫이고,
        # 여기서는 **피해를 그 회차 안에 가둔다**.
        self.declare_parameter("amcl_pose_guard_enabled", True)
        # 이 절대좌표를 넘으면 명백한 쓰레기 값. 맵 최대 |좌표|가 11 m 이므로 100 m 는
        # 정상 pose 를 절대 거르지 않으면서 발산은 확실히 잡는다.
        self.declare_parameter("amcl_pose_max_abs_coordinate", 100.0)
        # 공분산 상한. 정상 주행 최대 0.035, 리셋 텔레포트 순간 ~150, 발산 589~7.5e11.
        # 5.0 이면 정상·리셋 직후 수렴값(0.01)은 통과시키고 발산만 거른다.
        self.declare_parameter("amcl_pose_max_covariance", 5.0)
        # 유효 pose 가 이 시간 동안 하나도 안 오면 미션을 중단하고 정지시킨다.
        self.declare_parameter("amcl_pose_guard_timeout_sec", 30.0)
        # ★ 2026-08-04: 회차 종료를 '전량 배달' 이 아니라 '전량 배달 + 전원 귀가' 로
        # 바꾸면서 생긴 파라미터들. 귀가가 끝나지 않으면 회차가 매달리므로 상한을 둔다.
        # 기준 시각은 marks["last_delivery_sec"] (= 두 인스턴스가 동일하게 읽는 값)이다.
        # 로컬 now() 기준으로 하면 두 프로세스가 서로 다른 순간에 포기해 한쪽만 회차를
        # 끝내고 다른 쪽은 계속 기다린다.
        self.declare_parameter("home_return_timeout_sec", 150.0)
        # Nav2 goal succeeded 를 못 받아도 실제로 슬롯에 서 있으면 도착으로 친다.
        # xy_goal_tolerance(0.25) + 여유.
        self.declare_parameter("home_arrival_tolerance_m", 0.40)
        self.declare_parameter("home_arrival_settle_sec", 1.0)
        # 귀가 goal 이 거부/ABORT 되면 이 횟수만큼 다시 쏜다. 0 이면 재시도 없음.
        self.declare_parameter("home_goal_max_retries", 2)
        # ★ 2026-08-10: 귀가 이외의 모든 Nav2 goal 에도 같은 재시도를 준다.
        # 예전에는 amr1_return_home 만 재시도했고 나머지 스테이지
        # (amr1_pre_dock / amr2_pre_dock / *_packing_station / amr1_replace_pre_dock)
        # 는 ABORT 되면 경고만 찍고 방치했다. 그러면 로봇이 그 자리에 선 채로 남고,
        # AMCL 은 update_min_d 미만이라 pose 발행을 멈추며, amcl_pose_guard 가 그
        # 침묵을 발산으로 오해해 **정상 회차가 diverged 로 기록**된다.
        # 실측(2026-08-08, 주문 5개 10회): Nav2 "Failed to make progress" 121회 /
        # "Aborting" 146회가 났는데 플래너가 인지한 건 7건뿐이었고, 실패 8건 중 6건이
        # 이 경로였다.
        self.declare_parameter("nav_goal_max_retries", 3)
        # 재전송 전 지연. 즉시 다시 쏘면 costmap 이 그대로라 같은 이유로 또 ABORT 된다.
        self.declare_parameter("nav_goal_retry_delay_sec", 2.0)
        # 재전송 전 그 로봇의 local/global costmap 을 비운다. ABORT 의 실제 원인이
        # 상대 로봇 잔상이나 옮겨진 팔레트 마크인 경우가 많아, 이게 없으면 재시도가
        # 같은 막힌 맵 위에서 반복될 뿐이다.
        self.declare_parameter("nav_goal_retry_clear_costmap", True)
        # lift_state 가 NaN 인 채 이 시간을 넘기면 그 회차를 stuck 으로 접는다.
        # Isaac 브리지가 articulation 을 잃은 상태라 회차를 끝까지 갈 수 없다.
        self.declare_parameter("lift_stall_timeout_sec", 60.0)
        # ★ 2026-08-13: 상호 근접 가드 (v4_2 에서 이식).
        # 수동 도킹 구간은 cmd_vel 을 플래너가 직접 내보내 Nav2·costmap 을 우회하므로
        # costmap 이 상대를 보고 있어도 소용이 없다. footprint 직사각형 간 최단거리로
        # 판정하고, **가까워지는 방향의 명령만** 막는다(멀어지는 명령까지 막으면 양쪽이
        # 동시에 멈춰 데드락). 실측(One_AMR 7주문): 두 로봇이 몸통 간격 0.23 m 로
        # 마주 선 채 300 초간 굳었고, 그 구간엔 아무 감시도 없었다.
        self.declare_parameter("peer_guard_enabled", True)
        self.declare_parameter("peer_guard_stop_clearance", 0.35)
        self.declare_parameter("peer_guard_resume_clearance", 0.50)
        self.declare_parameter("peer_guard_predict_horizon_sec", 0.3)
        self.declare_parameter("peer_guard_max_angular_speed", 0.4)
        self.declare_parameter("peer_guard_pose_timeout_sec", 2.0)
        # 속도 연동 정지거리. 상수 0.35 m 는 저속 도킹용이라 빠른 후진 구간의 제동거리를
        # 못 덮어, 가드가 걸린 뒤에도 관성으로 밀려 관통 → 양쪽 명령 영구 차단이 된다.
        self.declare_parameter("peer_guard_brake_time_sec", 0.80)
        self.declare_parameter("peer_guard_brake_margin", 0.15)
        # base_link 기준 로봇 footprint. AMR 은 후미가 긴 비대칭 형상이라 중심간
        # 거리로는 실제 간격을 알 수 없다(중심 1.88 m = 몸통 0.23 m).
        self.declare_parameter("robot_footprint_x_min", -1.25)
        self.declare_parameter("robot_footprint_x_max", 0.40)
        self.declare_parameter("robot_footprint_y_min", -0.40)
        self.declare_parameter("robot_footprint_y_max", 0.40)
        self.declare_parameter("dock_distance", 1.0)
        self.declare_parameter("dock_speed", 0.12)
        self.declare_parameter("dock_ramp_duration_sec", 1.0)
        self.declare_parameter("dock_heading_gain", 1.5)
        self.declare_parameter("dock_heading_stop_tolerance", 0.2)
        self.declare_parameter("dock_initial_heading_skip_tolerance", math.radians(10.0))
        self.declare_parameter("stay_align_stop_tolerance", math.radians(6.0))
        self.declare_parameter("stay_align_heading_gain", 2.8)
        self.declare_parameter("stay_align_max_angular_speed", 3.0)
        # 블로커 재픽업(옵션 A) 전용 저속 override: pre_dock 180° 회전 및 팔레트 밑으로의
        # 후진 삽입은 정밀해야 하므로 stay_align/stay_reverse 기본값보다 느리게 쓴다.
        self.declare_parameter("repickup_align_max_angular_speed", 1.0)
        self.declare_parameter("repickup_reverse_speed", 0.5)
        # 재픽업 중간 정렬점: 팔레트 이 거리(m) 전에 잠시 멈춰 flip-aware yaw 재정렬.
        self.declare_parameter("repickup_mid_align_distance", 0.5)
        self.declare_parameter("repickup_mid_align_yaw_tolerance", 0.02)
        self.declare_parameter("repickup_mid_align_settle_sec", 0.3)
        # 타겟 재픽업 직진 접근 속도 상한(m/s).
        self.declare_parameter("target_repickup_approach_speed", 0.5)
        # 타겟 재픽업 정렬(target_wait_pickup_align) 완료 후, 직진 접근을 시작하기 전에
        # yaw 가 '변화 없이'(< start_settle_yaw_stable_threshold) 유지돼야 하는 정지 대기(초).
        # 회전 직후 잔여 각속도/흔들림이 남은 채 출발하면 팔레트 슬롯에 비스듬히 진입해
        # 팔레트 다리(바퀴)에 부딪히므로, 완전히 멈춘 뒤 출발시킨다.
        self.declare_parameter("target_wait_pickup_settle_sec", 1.0)
        self.declare_parameter("stay_align_brake_tolerance", 0.08)
        # heading 정렬 완료 후 후진 시작 전, 제자리에서 완전 정지 상태를 유지해야 하는 시간(초).
        # 회전 잔여 각속도를 이 동안 0 명령으로 소거한 뒤에만 stay_reverse 로 넘어간다.
        self.declare_parameter("stay_align_settle_sec", 0.5)
        # 재픽업(allow_lift_flip) pre_dock 정렬 시, 후진 진입 전 flip-aware 축(0/180) 기준으로
        # 이 오차 이내(기본 1°)까지 수렴해야 완전 정지→후진한다. 넘어가면 재정렬(후진 금지).
        self.declare_parameter("stay_align_final_yaw_tolerance", math.radians(1.0))
        self.declare_parameter("stay_align_min_angular_speed", 0.6)
        self.declare_parameter("loaded_stay_align_rotation_speed_scale", 0.35)
        self.declare_parameter("loaded_stay_align_min_angular_speed", 0.1)
        self.declare_parameter("target_wait_align_heading_gain", 2.8)
        self.declare_parameter("target_wait_align_max_angular_speed", 3.0)
        self.declare_parameter("target_wait_align_brake_tolerance", 0.08)
        self.declare_parameter("target_wait_align_min_angular_speed", 0.6)
        self.declare_parameter("loaded_target_wait_align_rotation_speed_scale", 0.5)
        self.declare_parameter("loaded_target_wait_align_min_angular_speed", 1.5)
        self.declare_parameter("align_bootstrap_duration_sec", 0.2)
        self.declare_parameter("dock_unloaded_align_heading_gain", 3.0)
        self.declare_parameter("dock_unloaded_align_max_angular_speed", 3.0)
        self.declare_parameter("dock_align_timeout_sec", 2.0)
        self.declare_parameter("dock_start_settle_sec", 0.4)
        self.declare_parameter("loaded_dock_start_settle_sec", 1.0)
        self.declare_parameter("start_settle_pose_stable_duration_sec", 1.0)
        self.declare_parameter("start_settle_xy_stable_threshold", 0.005)
        self.declare_parameter("start_settle_yaw_stable_threshold", 0.005)
        self.declare_parameter("pre_turn_forward_distance", 0.2)
        self.declare_parameter("pre_turn_forward_speed", 0.12)
        self.declare_parameter("pre_turn_heading_stop_tolerance", math.radians(4.0))
        self.declare_parameter("pre_turn_heading_gain", 2.6)
        self.declare_parameter("pre_turn_max_angular_speed", 0.9)
        self.declare_parameter("pre_turn_brake_tolerance", 0.06)
        # Pre-dock cruise → stop 직전 brake 시작 yaw_error (rad). 기본 10°.
        # cruise speed 에서 0 으로 선형 감속하여 stop_tolerance 에 도달 → 정지.
        self.declare_parameter("pre_turn_brake_start_tolerance", math.radians(10.0))
        self.declare_parameter("pre_turn_min_angular_speed", 0.3)
        self.declare_parameter("loaded_pre_turn_rotation_speed_scale", 1.0)
        self.declare_parameter("loaded_pre_turn_min_angular_speed", 0.45)
        self.declare_parameter("angular_brake_start_tolerance", math.radians(20.0))
        self.declare_parameter("angular_brake_exponent", 1.7)
        self.declare_parameter("angular_brake_min_speed", 0.08)
        self.declare_parameter("angular_brake_final_tolerance", math.radians(10.0))
        self.declare_parameter("angular_brake_final_exponent", 4.2)
        self.declare_parameter("angular_brake_final_min_speed", 0.02)
        # 제자리 회전 정지마찰 깨기 (pre_turn_forward / lift_align / stay_align 공통).
        # ramp_sec 동안 start_angular_speed → static_max_angular_speed 로 floor 상승.
        # yaw_delta_threshold 이상 yaw가 변하면 movement 인식. movement 후
        # stall_window_sec 동안 yaw 변화 없으면 ramp 재실행.
        self.declare_parameter("in_place_breakaway_start_angular_speed", 0.7)
        self.declare_parameter("in_place_breakaway_static_max_angular_speed", 2.0)
        self.declare_parameter("in_place_breakaway_moving_floor", 0.45)
        self.declare_parameter("in_place_breakaway_ramp_sec", 1.0)
        self.declare_parameter("in_place_breakaway_lift_align_ramp_sec", 3.0)
        self.declare_parameter("in_place_breakaway_yaw_delta_threshold", 0.01)
        self.declare_parameter("in_place_breakaway_stall_window_sec", 0.5)
        # v4: 첫 boost 종료 후 pre_turn_forward 는 헬퍼를 우회하고 이 cruise 속도로 고정.
        self.declare_parameter("in_place_breakaway_post_breakthrough_ceiling_unloaded", 0.6)
        self.declare_parameter("in_place_breakaway_post_breakthrough_ceiling_loaded", 0.5)
        # Capstone_workspace 스타일 align: moving 단계에서 |yaw_error| 가 작아질수록
        # moving_floor 를 비례 감소시켜 brake 가 자연 감속할 수 있게 한다.
        self.declare_parameter("in_place_breakaway_moving_floor_scale_window", 0.30)
        # lift_align 전용 breakaway boost ceiling (다른 phase 는 static_max=2.0 유지).
        self.declare_parameter("in_place_breakaway_lift_align_static_max_angular_speed", 1.2)
        # loaded vs unloaded lift_align 최대 각속도 분리.
        self.declare_parameter("lift_align_loaded_max_angular_speed", 0.5)
        # one_amr drop 시나리오: Capstone_workspace RELOCATING 패턴 적용.
        # reverse 로 wait_pose 도착 후 forward dock 모션(선형 + heading 보정)으로
        # yaw 를 미세조정한 뒤 lift_align 진입 — 적재 마찰로 in-place 회전 못 하는
        # 문제를 회피. 전진 거리만큼 drop 위치가 앞쪽으로 이동하지만 post-lift
        # manual move 가 어디서든 다음 위치로 이동 가능.
        self.declare_parameter("wait_pose_align_forward_distance", 0.4)
        self.declare_parameter("wait_pose_align_forward_speed", 0.12)
        self.declare_parameter("wait_pose_align_heading_gain", 1.4)
        self.declare_parameter("wait_pose_align_max_angular_speed", 0.45)
        # stay_reverse 의 -1.2 m/s 운동량이 wait_pose_align_forward 시작 시점까지 남아
        # AMR 이 reverse 방향으로 추가 drift 하는 문제 회피용. 이 시간 동안은 cmd_vel(0,0)
        # 만 발행해서 관성을 완전히 흡수한 뒤 전진을 시작한다.
        self.declare_parameter("wait_pose_align_initial_stop_sec", 1.0)
        # blocker re-pickup destination offset (drop pose 기준 +target_heading 방향).
        # AMR base_link 의 forward shift 보정용. 기본 0.5 m.
        self.declare_parameter("blocker_repickup_forward_offset", 0.5)
        # target re-pickup destination offset (blocker_repickup_forward_offset 대칭).
        self.declare_parameter("target_repickup_forward_offset", 0.2)
        # ★ 2026-08-04: 임시배치 팔레트 재픽업 x축 편심 보정 (라인별).
        # 임시배치는 pre_dock 에서 90° 돌아 놓기 때문에, 도킹 때의 y 편심이 월드 x 축으로
        # 회전해 바닥에 찍힌다. 재픽업 목표는 '드롭 당시 base_link pose' 라 그 편심이
        # 전파되지 않아 포크가 팔레트 다리를 친다. 재픽업 목표만 x 로 되밀어 준다.
        # 부호가 blocker/target 반대인 이유: 두 wait pose 가 pre_dock 기준 서로 반대편이라
        # 90° 회전 방향도 반대다. D/E/F 와 J/K/L 이 서로 반대인 이유: 두 그룹이 통로를
        # 사이에 둔 반대편 열이라 pre_dock 접근 방향 자체가 뒤집힌다.
        # 세 리스트는 **인덱스로 대응**한다(lines[i] ↔ blocker_x[i] ↔ target_x[i]).
        # 길이가 어긋나면 보정 전체를 끄고 에러를 남긴다 — 잘못된 라인에 엉뚱한 값이
        # 걸려 팔레트를 치는 것보다 보정 없이 도는 편이 안전하다.
        self.declare_parameter(
            "repickup_lateral_offset_lines", ["D", "E", "F", "J", "K", "L"]
        )
        self.declare_parameter(
            "repickup_lateral_offset_blocker_x", [-0.10, -0.10, -0.10, 0.05, 0.05, 0.05]
        )
        self.declare_parameter(
            "repickup_lateral_offset_target_x", [0.10, 0.10, 0.10, -0.05, -0.05, -0.05]
        )
        # ★ 2026-08-07: 팔레트 기준 좌표의 라인별 보정. prim_structure 의 값에 더해져
        # pre_dock / 도킹 / 재배치 등 팔레트 좌표를 쓰는 **모든** 경로에 반영된다.
        # 예전에는 이 보정을 Map01_prim_structure.txt 에 직접 손으로 써 넣었는데,
        # 그 파일은 main.py 가 Isaac 스테이지에서 통째로 재생성(open "w")하므로
        # main.py 를 한 번 돌리는 순간 보정이 통째로 날아갔다(실측 2026-08-07:
        # D/E/F 의 y −0.10 이 15:21 재생성으로 소실, 10:25 실행은 8.168 / 이후 8.268).
        # 참값은 prim_structure(스테이지에서 자동 생성), 보정은 여기(YAML) 로 분리한다.
        # 세 리스트는 repickup_lateral_offset_* 와 같은 방식으로 **인덱스 대응**이며,
        # 길이가 어긋나면 보정 전체를 끈다. 값은 반드시 소수점 표기(0 이 아니라 0.0).
        self.declare_parameter("pallet_pose_correction_lines", ["D", "E", "F"])
        self.declare_parameter("pallet_pose_correction_x", [0.0, 0.0, 0.0])
        self.declare_parameter("pallet_pose_correction_y", [-0.10, -0.10, -0.10])
        # target pallet 두 번째 dig 시 dock_forward 끝점에서 추가로 이동할 거리.
        # AMR base_link 의 forward shift 보정용. 기본 0.5 m.
        self.declare_parameter("target_dig_extra_forward_distance", 0.5)
        self.declare_parameter("dock_cross_track_heading_limit", math.radians(8.0))
        self.declare_parameter("dock_on_move_heading_gain", 0.9)
        self.declare_parameter("dock_on_move_max_angular_speed", 0.55)
        self.declare_parameter("dock_start_alignment_heading_limit", math.radians(15.0))
        self.declare_parameter("dock_start_alignment_speed_ratio", 0.7)
        self.declare_parameter("target_wait_reverse_heading_gain", 1.6)
        self.declare_parameter("target_wait_reverse_max_angular_speed", 0.9)
        self.declare_parameter("target_wait_reverse_cross_slowdown_start", 0.05)
        self.declare_parameter("target_wait_reverse_cross_slowdown_full", 0.25)
        self.declare_parameter("target_wait_reverse_cross_min_speed", 0.12)
        self.declare_parameter("dock_axis_follow_heading_limit", math.radians(4.0))
        self.declare_parameter("dock_axis_follow_heading_gain", 0.45)
        self.declare_parameter("dock_axis_follow_max_angular_speed", 0.22)
        self.declare_parameter("dock_near_heading_gain", 0.55)
        self.declare_parameter("dock_near_max_angular_speed", 0.22)
        self.declare_parameter("second_dig_dock_max_angular_speed", 0.22)
        self.declare_parameter("dock_near_cross_track_heading_limit", 0.08)
        self.declare_parameter("dock_min_linear_ratio", 0.7)
        self.declare_parameter("dock_creep_distance", 0.18)
        self.declare_parameter("dock_creep_speed", 0.08)
        self.declare_parameter("dock_heading_drive_tolerance", 0.35)
        self.declare_parameter("dock_heading_correction_tolerance", 0.12)
        self.declare_parameter("dock_cross_track_gain", 1.0)
        self.declare_parameter("dock_cross_track_heading_gain", 4.0)
        # dock 횡보정 예측(lead) 시간[s]. 현재 속도·정렬오차로 lookahead 후 cross 를 추정해
        # 진동 없이 수렴시킨다. 0 이면 기존 순수 P 와 동일(롤백).
        self.declare_parameter("dock_cross_track_lookahead_sec", 0.0)
        self.declare_parameter("dock_cross_track_tolerance", 0.05)
        self.declare_parameter("dock_cross_track_stop_tolerance", 0.02)
        self.declare_parameter("dock_line_acquire_distance", 0.3)
        self.declare_parameter("dock_axis_lock_distance", 0.3)
        self.declare_parameter("dock_max_overshoot", 0.4)
        self.declare_parameter("dock_max_angular_speed", 0.5)
        self.declare_parameter("dock_entry_offset", 0.2)
        self.declare_parameter("blocker_reach_tolerance", 0.18)
        self.declare_parameter("pre_lift_stop_duration_sec", 0.8)
        self.declare_parameter("lift_align_tolerance", 0.05)
        self.declare_parameter("lift_align_completion_tolerance", 0.005)
        self.declare_parameter("lift_align_deadband", 0.008)
        self.declare_parameter("lift_align_heading_gain", 2.4)
        self.declare_parameter("lift_align_heading_gain_max", 4.2)
        self.declare_parameter("lift_align_heading_gain_ramp_error", 0.18)
        self.declare_parameter("lift_align_max_angular_speed", 0.5)
        self.declare_parameter("lift_align_min_angular_speed", 0.9)
        self.declare_parameter("lift_align_loaded_min_angular_speed", 0.4)
        # lift_align 제자리 정렬을 이 일정 각속도로 구동 (돌파 부스트/브레이크/floor 우회).
        # 20°/6초 ≈ 0.0582 rad/s (YAML 이 실제 값을 덮어씀).
        self.declare_parameter("lift_align_rotation_speed", 0.0582)
        # lift_align 정지마찰 정체 탈출(_apply_lift_align_stall_boost).
        # detect_sec 동안 yaw 변화가 epsilon 미만이면 각속도를 scale 배씩 올리고,
        # 다시 돌기 시작하면 즉시 기본 속도로 되돌린다. 상한은 lift_align 전용
        # breakaway ceiling(in_place_breakaway_lift_align_static_max_angular_speed).
        # detect_sec 을 0 이하로 두면 기능 자체가 꺼진다(기존 상수속도 그대로).
        self.declare_parameter("lift_align_stall_detect_sec", 1.0)
        self.declare_parameter("lift_align_stall_yaw_epsilon", 0.0035)
        self.declare_parameter("lift_align_stall_boost_scale", 1.5)
        self.declare_parameter("lift_settle_sec", 1.0)
        self.declare_parameter("lift_precheck_position_tolerance", 0.01)
        self.declare_parameter("lift_precheck_yaw_tolerance", 0.02)
        # 리프트 직전 "yaw 2초 안정" 게이트. 연속 confirm_sec 동안 매 틱 yaw 변화가
        # yaw_rate_tolerance 이내여야(=yaw 안 변함) 리프트. AMCL 지연을 창 길이로 흡수.
        self.declare_parameter("lift_stillness_confirm_sec", 2.0)
        # per-tick yaw 변화 임계(rad). 0.005 는 검증된 start_settle 값(AMCL 노이즈 위).
        # 더 조이면 노이즈로 영원히 confirm 안 될 수 있음.
        self.declare_parameter("lift_stillness_yaw_rate_tolerance", 0.005)
        # settle 단계에서 target_heading 대비 '절대' yaw 오차를 재검증하는 허용치.
        # lift_align 을 통과한 뒤에도 이 값을 lift_settle_sec 내내 유지해야 리프트한다.
        # 단발 AMCL 노이즈가 lift_align_completion_tolerance(0.005) 를 우연히 통과해도
        # settle 에서 걸러 lift_align 으로 되돌려 재정렬시킨다.
        self.declare_parameter("lift_align_settle_yaw_tolerance", 0.01)
        # 파레트는 포크가 앞/뒤 양방향으로 삽입되므로, 재픽업 시 드롭 당시와 180°
        # 반대로 진입해도 유효하다. True 면 lift_align/settle 이 target_heading 을
        # 현재 yaw 에 가까운 축(±π)으로 스냅해서, 180° 제자리 회전(→ 파레트 바퀴 충돌)
        # 없이 그대로 리프트한다. 방향이 중요한 초기 디깅에는 per-docking-state
        # 플래그(allow_lift_flip)로만 켜지므로 영향 없다.
        self.declare_parameter("lift_align_allow_flip", True)
        self.declare_parameter("reverse_arrive_tolerance", 0.08)
        self.declare_parameter("reverse_speed", 0.12)
        self.declare_parameter("reverse_ramp_duration_sec", 1.0)
        self.declare_parameter("reverse_ramp_start_speed", 0.12)
        self.declare_parameter("reverse_brake_distance", 0.6)
        self.declare_parameter("reverse_brake_exponent", 1.7)
        self.declare_parameter("reverse_creep_speed", 0.12)
        # 직선 이동 stall 복구 부스트 (회전용 breakaway 의 직선 버전):
        # 이동 명령 중인데 window 동안 progress_threshold 미만으로만 움직이면 속도
        # 상한을 풀어 boost_scale 배로 밀어 드래그/정지마찰을 돌파, 재개 시 정상 복귀.
        self.declare_parameter("linear_stall_window_sec", 2.0)
        self.declare_parameter("linear_stall_progress_threshold", 0.05)
        self.declare_parameter("linear_stall_boost_scale", 2.0)
        self.declare_parameter("manual_terminal_brake_distance", 0.6)
        self.declare_parameter("manual_terminal_creep_speed", 0.18)
        self.declare_parameter("manual_terminal_final_brake_distance", 0.18)
        self.declare_parameter("manual_terminal_final_speed", 0.04)
        self.declare_parameter("amr2_packing_backoff_distance", 1.0)
        self.declare_parameter("pre_dock_wait_radius", 0.7)
        self.declare_parameter("amr1_retreat_distance", 2.0)
        self.declare_parameter("amr1_clear_distance_for_amr2", 1.0)
        self.declare_parameter("amr2_clear_distance_for_amr1_replace", 1.0)
        self.declare_parameter("amr2_packing_nav_min_travel_for_amr1_replace", 0.5)
        self.declare_parameter("amr1_replace_safety_stop_distance", 1.3)
        self.declare_parameter("amr1_replace_safety_resume_distance", 1.7)
        self.declare_parameter("amr2_start_delay_sec", 5.0)
        self.declare_parameter("amr2_wait_distance_before_pre_dock", 2.0)
        self.declare_parameter("amr2_wait_trigger_distance", 3.0)
        self.declare_parameter("amr2_wait_precancel_margin", 0.5)
        self.declare_parameter("amr2_wait_manual_approach_speed", 0.08)
        self.declare_parameter("amr2_wait_manual_approach_heading_gain", 1.2)
        self.declare_parameter("amr2_wait_manual_approach_max_angular_speed", 0.35)
        self.declare_parameter("amr2_wait_manual_approach_heading_tolerance", 0.18)
        self.declare_parameter("stay_zone_arrive_tolerance", 0.1)
        self.declare_parameter("stay_reverse_brake_distance", 0.6)
        self.declare_parameter("stay_reverse_creep_speed", 0.12)
        # 임시배치(2.2m) 후진 이동 2단계 감속 상한: >stage1_distance 전속,
        # ≤stage1_distance 에서 stage1_speed, ≤stage2_distance 에서 stage2_speed 로 캡.
        # flat-cap(0.6m→0.12) 의 급격한 컷 대신 멀리서부터 단계적으로 감속해 오버슈트/재이동 방지.
        self.declare_parameter("stay_reverse_brake_stage1_distance", 1.0)
        self.declare_parameter("stay_reverse_brake_stage1_speed", 0.3)
        self.declare_parameter("stay_reverse_brake_stage2_distance", 0.5)
        self.declare_parameter("stay_reverse_brake_stage2_speed", 0.2)
        self.declare_parameter("packing_station_prim", "/Root/PackingStation")
        self.declare_parameter("packing_station_x", -9.056734933448762)
        self.declare_parameter("packing_station_y", -11.017332251450735)
        self.declare_parameter("packing_station_yaw", 0.0)
        # 배달지 선착순 선점(_claim_packing_station). prefix 로 시작하는 prim 을 전부
        # 후보로 모아 y 오름차순(안쪽 먼저)으로 배정한다. 귀가 슬롯과 같은 규칙이다.
        self.declare_parameter("packing_station_prim_prefix", "/Root/PackingStation")
        self.declare_parameter("packing_release_distance_m", 2.0)
        # packing 도착 후처리: lift_down → 180° 제자리 회전 → 다음 주문(멀티오더) 또는 완료.
        self.declare_parameter("packing_turn_target_offset_rad", math.pi)
        self.declare_parameter("packing_post_delete_wait_sec", 1.0)
        self.declare_parameter("packing_turn_tolerance", math.radians(3.0))
        self.declare_parameter("packing_turn_gain", 2.0)
        self.declare_parameter("packing_turn_max_angular_speed", 1.1)
        self.declare_parameter("packing_align_tolerance", 0.12)
        self.declare_parameter("packing_align_heading_gain", 1.6)
        self.declare_parameter("packing_align_max_angular_speed", 0.35)
        self.declare_parameter("loaded_motion_scale", 0.7)
        self.declare_parameter("loaded_rotation_speed_scale", 0.6)
        self.declare_parameter("lift_joint_name", "lift_joint")
        self.declare_parameter("lift_target_position", 0.04)
        self.declare_parameter(
            "lift_cmd_file",
            os.path.join(_LIFT_CONFIG_DIR, "lift_cmd.json"),
        )
        self.declare_parameter(
            "lift_state_file",
            os.path.join(_LIFT_CONFIG_DIR, "lift_state.json"),
        )
        # 운반 완료된 팔레트 삭제(시각적 MakeInvisible) IPC. lift_bridge 가 이 파일을
        # 읽어 처리하고, Stop→Play 후 브리지 재실행 시 복원한다. (v4_2 와 동일.)
        self.declare_parameter(
            "pallet_delete_cmd_file",
            os.path.join(_LIFT_CONFIG_DIR, "pallet_delete.json"),
        )
        self.declare_parameter("lift_state_tolerance", 0.02)
        self.declare_parameter("lift_completion_tolerance", 0.001)
        self.declare_parameter("lift_lower_completion_tolerance", 0.01)
        self.declare_parameter("lift_verify_timeout_sec", 8.0)
        # 하강(내려놓기) 완료 게이트: 완전히 내려온 뒤 lift 가 이 시간(초)만큼 '움직임
        # 없이'(연속 샘플 변화 < epsilon) 유지돼야 다음 동작으로 넘어간다. 포크가 아직
        # 내려오는 중에 로봇이 움직여 팔레트를 끄는 것을 방지.
        self.declare_parameter("lift_lower_settle_still_sec", 1.0)
        self.declare_parameter("lift_lower_settle_still_epsilon", 0.001)
        self.declare_parameter("lift_timeout_reverse_min_position", 0.01)
        self.declare_parameter("lift_publish_count", 10)
        self.declare_parameter("lift_publish_period_sec", 0.1)
        self.declare_parameter("lift_trigger_topic_suffix", "lift_cmd")
        self.declare_parameter(
            "target_visual_cmd_file",
            os.path.join(_LIFT_CONFIG_DIR, "target_visual.json"),
        )
        self.declare_parameter(
            "robot_log_dir",
            _CAPSTONE_ROOT,
        )
        self.declare_parameter(
            "result_dir",
            os.path.join(_CAPSTONE_ROOT, "result"),
        )

        self.target_pallet = str(self.get_parameter("target_pallet").value)
        self.independent_mode = bool(self.get_parameter("independent_mode").value)
        self.robot_namespace = str(self.get_parameter("robot_namespace").value)
        self.order_status_file = str(self.get_parameter("order_status_file").value)
        self.experiment_marks_file = str(
            self.get_parameter("experiment_marks_file").value
        )
        self.order_file = str(self.get_parameter("order_file").value)
        self._order_list = load_order_list(self.order_file)
        # 파일이 비면 단일 target_pallet 을 1건짜리 주문 큐로 취급한다. 이렇게 하면 두
        # 인스턴스가 모두 예약 경로를 거쳐 하나만 이 주문을 잡고 나머지는 idle 이 되어,
        # 둘 다 target_pallet 기본값(같은 박스)으로 가는 충돌을 방지한다.
        if not self._order_list and self.target_pallet:
            self._order_list = [self.target_pallet]
        self.prim_structure_file = str(self.get_parameter("prim_structure_file").value)
        self.robot_structure_file = str(self.get_parameter("robot_structure_file").value)
        self.goal_frame_id = str(self.get_parameter("goal_frame_id").value)
        self.pre_dock_distance = float(self.get_parameter("pre_dock_distance").value)
        self.pre_dock_position_handoff_tolerance = float(
            self.get_parameter("pre_dock_position_handoff_tolerance").value
        )
        self.amr2_pre_dock_position_handoff_tolerance = float(
            self.get_parameter("amr2_pre_dock_position_handoff_tolerance").value
        )
        self.pre_dock_fine_approach_enabled = bool(
            self.get_parameter("pre_dock_fine_approach_enabled").value
        )
        self.pre_dock_fine_approach_tolerance = float(
            self.get_parameter("pre_dock_fine_approach_tolerance").value
        )
        self.pre_dock_fine_approach_speed = float(
            self.get_parameter("pre_dock_fine_approach_speed").value
        )
        self.pre_dock_fine_approach_align_tolerance = float(
            self.get_parameter("pre_dock_fine_approach_align_tolerance").value
        )
        self.pre_dock_fine_approach_heading_gain = float(
            self.get_parameter("pre_dock_fine_approach_heading_gain").value
        )
        self.pre_dock_fine_approach_max_angular_speed = float(
            self.get_parameter("pre_dock_fine_approach_max_angular_speed").value
        )
        self.pre_dock_fine_approach_timeout_sec = float(
            self.get_parameter("pre_dock_fine_approach_timeout_sec").value
        )
        self.home_return_timeout_sec = float(
            self.get_parameter("home_return_timeout_sec").value
        )
        self.home_arrival_tolerance_m = float(
            self.get_parameter("home_arrival_tolerance_m").value
        )
        self.home_arrival_settle_sec = float(
            self.get_parameter("home_arrival_settle_sec").value
        )
        self.home_goal_max_retries = int(
            self.get_parameter("home_goal_max_retries").value
        )
        self.nav_goal_max_retries = int(
            self.get_parameter("nav_goal_max_retries").value
        )
        self.nav_goal_retry_delay_sec = float(
            self.get_parameter("nav_goal_retry_delay_sec").value
        )
        self.nav_goal_retry_clear_costmap = bool(
            self.get_parameter("nav_goal_retry_clear_costmap").value
        )
        self.lift_stall_timeout_sec = float(
            self.get_parameter("lift_stall_timeout_sec").value
        )
        self.peer_guard_enabled = bool(self.get_parameter("peer_guard_enabled").value)
        self.peer_guard_stop_clearance = float(
            self.get_parameter("peer_guard_stop_clearance").value
        )
        self.peer_guard_resume_clearance = float(
            self.get_parameter("peer_guard_resume_clearance").value
        )
        self.peer_guard_predict_horizon_sec = float(
            self.get_parameter("peer_guard_predict_horizon_sec").value
        )
        self.peer_guard_max_angular_speed = float(
            self.get_parameter("peer_guard_max_angular_speed").value
        )
        self.peer_guard_pose_timeout_sec = float(
            self.get_parameter("peer_guard_pose_timeout_sec").value
        )
        self.peer_guard_brake_time_sec = float(
            self.get_parameter("peer_guard_brake_time_sec").value
        )
        self.peer_guard_brake_margin = float(
            self.get_parameter("peer_guard_brake_margin").value
        )
        self.robot_footprint = (
            float(self.get_parameter("robot_footprint_x_min").value),
            float(self.get_parameter("robot_footprint_x_max").value),
            float(self.get_parameter("robot_footprint_y_min").value),
            float(self.get_parameter("robot_footprint_y_max").value),
        )
        self.axis_tolerance = float(self.get_parameter("axis_tolerance").value)
        self.amcl_ready_min_messages = int(
            self.get_parameter("amcl_ready_min_messages").value
        )
        self.amcl_ready_settle_sec = float(
            self.get_parameter("amcl_ready_settle_sec").value
        )
        self.amcl_ready_max_covariance = float(
            self.get_parameter("amcl_ready_max_covariance").value
        )
        self.amcl_ready_covariance_timeout_sec = float(
            self.get_parameter("amcl_ready_covariance_timeout_sec").value
        )
        self.amcl_pose_guard_enabled = bool(
            self.get_parameter("amcl_pose_guard_enabled").value
        )
        self.amcl_pose_max_abs_coordinate = float(
            self.get_parameter("amcl_pose_max_abs_coordinate").value
        )
        self.amcl_pose_max_covariance = float(
            self.get_parameter("amcl_pose_max_covariance").value
        )
        self.amcl_pose_guard_timeout_sec = float(
            self.get_parameter("amcl_pose_guard_timeout_sec").value
        )
        self.dock_distance = float(self.get_parameter("dock_distance").value)
        self.dock_speed = float(self.get_parameter("dock_speed").value)
        self.dock_ramp_duration_sec = float(
            self.get_parameter("dock_ramp_duration_sec").value
        )
        self.dock_heading_gain = float(
            self.get_parameter("dock_heading_gain").value
        )
        self.dock_heading_stop_tolerance = float(
            self.get_parameter("dock_heading_stop_tolerance").value
        )
        self.dock_initial_heading_skip_tolerance = float(
            self.get_parameter("dock_initial_heading_skip_tolerance").value
        )
        self.stay_align_stop_tolerance = float(
            self.get_parameter("stay_align_stop_tolerance").value
        )
        self.stay_align_heading_gain = float(
            self.get_parameter("stay_align_heading_gain").value
        )
        self.stay_align_max_angular_speed = float(
            self.get_parameter("stay_align_max_angular_speed").value
        )
        self.repickup_align_max_angular_speed = float(
            self.get_parameter("repickup_align_max_angular_speed").value
        )
        self.repickup_reverse_speed = float(
            self.get_parameter("repickup_reverse_speed").value
        )
        self.repickup_mid_align_distance = float(
            self.get_parameter("repickup_mid_align_distance").value
        )
        self.repickup_mid_align_yaw_tolerance = float(
            self.get_parameter("repickup_mid_align_yaw_tolerance").value
        )
        self.repickup_mid_align_settle_sec = float(
            self.get_parameter("repickup_mid_align_settle_sec").value
        )
        self.target_repickup_approach_speed = float(
            self.get_parameter("target_repickup_approach_speed").value
        )
        self.target_wait_pickup_settle_sec = float(
            self.get_parameter("target_wait_pickup_settle_sec").value
        )
        self.stay_align_brake_tolerance = float(
            self.get_parameter("stay_align_brake_tolerance").value
        )
        self.stay_align_settle_sec = float(
            self.get_parameter("stay_align_settle_sec").value
        )
        self.stay_align_final_yaw_tolerance = float(
            self.get_parameter("stay_align_final_yaw_tolerance").value
        )
        self.stay_align_min_angular_speed = float(
            self.get_parameter("stay_align_min_angular_speed").value
        )
        self.loaded_stay_align_rotation_speed_scale = float(
            self.get_parameter("loaded_stay_align_rotation_speed_scale").value
        )
        self.loaded_stay_align_min_angular_speed = float(
            self.get_parameter("loaded_stay_align_min_angular_speed").value
        )
        self.target_wait_align_heading_gain = float(
            self.get_parameter("target_wait_align_heading_gain").value
        )
        self.target_wait_align_max_angular_speed = float(
            self.get_parameter("target_wait_align_max_angular_speed").value
        )
        self.target_wait_align_brake_tolerance = float(
            self.get_parameter("target_wait_align_brake_tolerance").value
        )
        self.target_wait_align_min_angular_speed = float(
            self.get_parameter("target_wait_align_min_angular_speed").value
        )
        self.loaded_target_wait_align_rotation_speed_scale = float(
            self.get_parameter("loaded_target_wait_align_rotation_speed_scale").value
        )
        self.loaded_target_wait_align_min_angular_speed = float(
            self.get_parameter("loaded_target_wait_align_min_angular_speed").value
        )
        self.align_bootstrap_duration_sec = float(
            self.get_parameter("align_bootstrap_duration_sec").value
        )
        self.dock_unloaded_align_heading_gain = float(
            self.get_parameter("dock_unloaded_align_heading_gain").value
        )
        self.dock_unloaded_align_max_angular_speed = float(
            self.get_parameter("dock_unloaded_align_max_angular_speed").value
        )
        self.dock_align_timeout_sec = float(
            self.get_parameter("dock_align_timeout_sec").value
        )
        self.dock_start_settle_sec = float(
            self.get_parameter("dock_start_settle_sec").value
        )
        self.loaded_dock_start_settle_sec = float(
            self.get_parameter("loaded_dock_start_settle_sec").value
        )
        self.start_settle_pose_stable_duration_sec = float(
            self.get_parameter("start_settle_pose_stable_duration_sec").value
        )
        self.start_settle_xy_stable_threshold = float(
            self.get_parameter("start_settle_xy_stable_threshold").value
        )
        self.start_settle_yaw_stable_threshold = float(
            self.get_parameter("start_settle_yaw_stable_threshold").value
        )
        self.pre_turn_forward_distance = float(
            self.get_parameter("pre_turn_forward_distance").value
        )
        self.pre_turn_forward_speed = float(
            self.get_parameter("pre_turn_forward_speed").value
        )
        self.pre_turn_heading_stop_tolerance = float(
            self.get_parameter("pre_turn_heading_stop_tolerance").value
        )
        self.pre_turn_heading_gain = float(
            self.get_parameter("pre_turn_heading_gain").value
        )
        self.pre_turn_max_angular_speed = float(
            self.get_parameter("pre_turn_max_angular_speed").value
        )
        self.pre_turn_brake_tolerance = float(
            self.get_parameter("pre_turn_brake_tolerance").value
        )
        self.pre_turn_brake_start_tolerance = float(
            self.get_parameter("pre_turn_brake_start_tolerance").value
        )
        self.pre_turn_min_angular_speed = float(
            self.get_parameter("pre_turn_min_angular_speed").value
        )
        self.loaded_pre_turn_rotation_speed_scale = float(
            self.get_parameter("loaded_pre_turn_rotation_speed_scale").value
        )
        self.loaded_pre_turn_min_angular_speed = float(
            self.get_parameter("loaded_pre_turn_min_angular_speed").value
        )
        self.angular_brake_start_tolerance = float(
            self.get_parameter("angular_brake_start_tolerance").value
        )
        self.angular_brake_exponent = float(
            self.get_parameter("angular_brake_exponent").value
        )
        self.angular_brake_min_speed = float(
            self.get_parameter("angular_brake_min_speed").value
        )
        self.angular_brake_final_tolerance = float(
            self.get_parameter("angular_brake_final_tolerance").value
        )
        self.angular_brake_final_exponent = float(
            self.get_parameter("angular_brake_final_exponent").value
        )
        self.angular_brake_final_min_speed = float(
            self.get_parameter("angular_brake_final_min_speed").value
        )
        self.in_place_breakaway_start_angular_speed = float(
            self.get_parameter("in_place_breakaway_start_angular_speed").value
        )
        self.in_place_breakaway_static_max_angular_speed = float(
            self.get_parameter("in_place_breakaway_static_max_angular_speed").value
        )
        self.in_place_breakaway_moving_floor = float(
            self.get_parameter("in_place_breakaway_moving_floor").value
        )
        self.in_place_breakaway_ramp_sec = float(
            self.get_parameter("in_place_breakaway_ramp_sec").value
        )
        self.in_place_breakaway_lift_align_ramp_sec = float(
            self.get_parameter("in_place_breakaway_lift_align_ramp_sec").value
        )
        self.in_place_breakaway_yaw_delta_threshold = float(
            self.get_parameter("in_place_breakaway_yaw_delta_threshold").value
        )
        self.in_place_breakaway_stall_window_sec = float(
            self.get_parameter("in_place_breakaway_stall_window_sec").value
        )
        self.in_place_breakaway_post_breakthrough_ceiling_unloaded = float(
            self.get_parameter("in_place_breakaway_post_breakthrough_ceiling_unloaded").value
        )
        self.in_place_breakaway_post_breakthrough_ceiling_loaded = float(
            self.get_parameter("in_place_breakaway_post_breakthrough_ceiling_loaded").value
        )
        self.in_place_breakaway_moving_floor_scale_window = float(
            self.get_parameter("in_place_breakaway_moving_floor_scale_window").value
        )
        self.in_place_breakaway_lift_align_static_max_angular_speed = float(
            self.get_parameter(
                "in_place_breakaway_lift_align_static_max_angular_speed"
            ).value
        )
        self.lift_align_loaded_max_angular_speed = float(
            self.get_parameter("lift_align_loaded_max_angular_speed").value
        )
        self.wait_pose_align_forward_distance = float(
            self.get_parameter("wait_pose_align_forward_distance").value
        )
        self.wait_pose_align_forward_speed = float(
            self.get_parameter("wait_pose_align_forward_speed").value
        )
        self.wait_pose_align_heading_gain = float(
            self.get_parameter("wait_pose_align_heading_gain").value
        )
        self.wait_pose_align_max_angular_speed = float(
            self.get_parameter("wait_pose_align_max_angular_speed").value
        )
        self.wait_pose_align_initial_stop_sec = float(
            self.get_parameter("wait_pose_align_initial_stop_sec").value
        )
        self.blocker_repickup_forward_offset = float(
            self.get_parameter("blocker_repickup_forward_offset").value
        )
        self.target_repickup_forward_offset = float(
            self.get_parameter("target_repickup_forward_offset").value
        )
        self.repickup_lateral_offsets = self._load_repickup_lateral_offsets()
        self.target_dig_extra_forward_distance = float(
            self.get_parameter("target_dig_extra_forward_distance").value
        )
        self.dock_cross_track_heading_limit = float(
            self.get_parameter("dock_cross_track_heading_limit").value
        )
        self.dock_on_move_heading_gain = float(
            self.get_parameter("dock_on_move_heading_gain").value
        )
        self.dock_on_move_max_angular_speed = float(
            self.get_parameter("dock_on_move_max_angular_speed").value
        )
        self.dock_start_alignment_heading_limit = float(
            self.get_parameter("dock_start_alignment_heading_limit").value
        )
        self.dock_start_alignment_speed_ratio = float(
            self.get_parameter("dock_start_alignment_speed_ratio").value
        )
        self.target_wait_reverse_heading_gain = float(
            self.get_parameter("target_wait_reverse_heading_gain").value
        )
        self.target_wait_reverse_max_angular_speed = float(
            self.get_parameter("target_wait_reverse_max_angular_speed").value
        )
        self.target_wait_reverse_cross_slowdown_start = float(
            self.get_parameter("target_wait_reverse_cross_slowdown_start").value
        )
        self.target_wait_reverse_cross_slowdown_full = float(
            self.get_parameter("target_wait_reverse_cross_slowdown_full").value
        )
        self.target_wait_reverse_cross_min_speed = float(
            self.get_parameter("target_wait_reverse_cross_min_speed").value
        )
        self.dock_axis_follow_heading_limit = float(
            self.get_parameter("dock_axis_follow_heading_limit").value
        )
        self.dock_axis_follow_heading_gain = float(
            self.get_parameter("dock_axis_follow_heading_gain").value
        )
        self.dock_axis_follow_max_angular_speed = float(
            self.get_parameter("dock_axis_follow_max_angular_speed").value
        )
        self.dock_near_heading_gain = float(
            self.get_parameter("dock_near_heading_gain").value
        )
        self.dock_near_max_angular_speed = float(
            self.get_parameter("dock_near_max_angular_speed").value
        )
        self.second_dig_dock_max_angular_speed = float(
            self.get_parameter("second_dig_dock_max_angular_speed").value
        )
        self.dock_near_cross_track_heading_limit = float(
            self.get_parameter("dock_near_cross_track_heading_limit").value
        )
        self.dock_min_linear_ratio = float(
            self.get_parameter("dock_min_linear_ratio").value
        )
        self.dock_creep_distance = float(
            self.get_parameter("dock_creep_distance").value
        )
        self.dock_creep_speed = float(
            self.get_parameter("dock_creep_speed").value
        )
        self.dock_heading_drive_tolerance = float(
            self.get_parameter("dock_heading_drive_tolerance").value
        )
        self.dock_heading_correction_tolerance = float(
            self.get_parameter("dock_heading_correction_tolerance").value
        )
        self.dock_cross_track_gain = float(
            self.get_parameter("dock_cross_track_gain").value
        )
        self.dock_cross_track_heading_gain = float(
            self.get_parameter("dock_cross_track_heading_gain").value
        )
        self.dock_cross_track_lookahead_sec = float(
            self.get_parameter("dock_cross_track_lookahead_sec").value
        )
        self.dock_cross_track_tolerance = float(
            self.get_parameter("dock_cross_track_tolerance").value
        )
        self.dock_cross_track_stop_tolerance = float(
            self.get_parameter("dock_cross_track_stop_tolerance").value
        )
        self.dock_line_acquire_distance = float(
            self.get_parameter("dock_line_acquire_distance").value
        )
        self.dock_axis_lock_distance = float(
            self.get_parameter("dock_axis_lock_distance").value
        )
        self.dock_max_overshoot = float(
            self.get_parameter("dock_max_overshoot").value
        )
        self.dock_max_angular_speed = float(
            self.get_parameter("dock_max_angular_speed").value
        )
        self.dock_entry_offset = float(
            self.get_parameter("dock_entry_offset").value
        )
        self.blocker_reach_tolerance = float(
            self.get_parameter("blocker_reach_tolerance").value
        )
        self.pre_lift_stop_duration_sec = float(
            self.get_parameter("pre_lift_stop_duration_sec").value
        )
        self.lift_align_tolerance = float(
            self.get_parameter("lift_align_tolerance").value
        )
        self.lift_align_completion_tolerance = float(
            self.get_parameter("lift_align_completion_tolerance").value
        )
        self.lift_align_deadband = float(
            self.get_parameter("lift_align_deadband").value
        )
        self.lift_align_heading_gain = float(
            self.get_parameter("lift_align_heading_gain").value
        )
        self.lift_align_heading_gain_max = float(
            self.get_parameter("lift_align_heading_gain_max").value
        )
        self.lift_align_heading_gain_ramp_error = float(
            self.get_parameter("lift_align_heading_gain_ramp_error").value
        )
        self.lift_align_max_angular_speed = float(
            self.get_parameter("lift_align_max_angular_speed").value
        )
        self.lift_align_min_angular_speed = float(
            self.get_parameter("lift_align_min_angular_speed").value
        )
        self.lift_align_loaded_min_angular_speed = float(
            self.get_parameter("lift_align_loaded_min_angular_speed").value
        )
        self.lift_align_rotation_speed = float(
            self.get_parameter("lift_align_rotation_speed").value
        )
        self.lift_align_stall_detect_sec = float(
            self.get_parameter("lift_align_stall_detect_sec").value
        )
        self.lift_align_stall_yaw_epsilon = float(
            self.get_parameter("lift_align_stall_yaw_epsilon").value
        )
        self.lift_align_stall_boost_scale = float(
            self.get_parameter("lift_align_stall_boost_scale").value
        )
        self.lift_settle_sec = float(self.get_parameter("lift_settle_sec").value)
        self.lift_precheck_position_tolerance = float(
            self.get_parameter("lift_precheck_position_tolerance").value
        )
        self.lift_precheck_yaw_tolerance = float(
            self.get_parameter("lift_precheck_yaw_tolerance").value
        )
        self.lift_stillness_confirm_sec = float(
            self.get_parameter("lift_stillness_confirm_sec").value
        )
        self.lift_stillness_yaw_rate_tolerance = float(
            self.get_parameter("lift_stillness_yaw_rate_tolerance").value
        )
        self.lift_align_settle_yaw_tolerance = float(
            self.get_parameter("lift_align_settle_yaw_tolerance").value
        )
        self.lift_align_allow_flip = bool(
            self.get_parameter("lift_align_allow_flip").value
        )
        self.reverse_arrive_tolerance = float(
            self.get_parameter("reverse_arrive_tolerance").value
        )
        self.reverse_speed = float(self.get_parameter("reverse_speed").value)
        self.reverse_ramp_duration_sec = float(
            self.get_parameter("reverse_ramp_duration_sec").value
        )
        self.reverse_ramp_start_speed = float(
            self.get_parameter("reverse_ramp_start_speed").value
        )
        self.reverse_brake_distance = float(
            self.get_parameter("reverse_brake_distance").value
        )
        self.reverse_brake_exponent = max(
            1.0, float(self.get_parameter("reverse_brake_exponent").value)
        )
        self.reverse_creep_speed = float(
            self.get_parameter("reverse_creep_speed").value
        )
        self.linear_stall_window_sec = float(
            self.get_parameter("linear_stall_window_sec").value
        )
        self.linear_stall_progress_threshold = float(
            self.get_parameter("linear_stall_progress_threshold").value
        )
        self.linear_stall_boost_scale = max(
            1.0, float(self.get_parameter("linear_stall_boost_scale").value)
        )
        self.manual_terminal_brake_distance = float(
            self.get_parameter("manual_terminal_brake_distance").value
        )
        self.manual_terminal_creep_speed = float(
            self.get_parameter("manual_terminal_creep_speed").value
        )
        self.manual_terminal_final_brake_distance = float(
            self.get_parameter("manual_terminal_final_brake_distance").value
        )
        self.manual_terminal_final_speed = float(
            self.get_parameter("manual_terminal_final_speed").value
        )
        self.amr2_packing_backoff_distance = float(
            self.get_parameter("amr2_packing_backoff_distance").value
        )
        self.pre_dock_wait_radius = float(
            self.get_parameter("pre_dock_wait_radius").value
        )
        self.amr1_retreat_distance = float(
            self.get_parameter("amr1_retreat_distance").value
        )
        self.amr1_clear_distance_for_amr2 = float(
            self.get_parameter("amr1_clear_distance_for_amr2").value
        )
        self.amr2_clear_distance_for_amr1_replace = float(
            self.get_parameter("amr2_clear_distance_for_amr1_replace").value
        )
        self.amr2_packing_nav_min_travel_for_amr1_replace = float(
            self.get_parameter("amr2_packing_nav_min_travel_for_amr1_replace").value
        )
        self.amr1_replace_safety_stop_distance = float(
            self.get_parameter("amr1_replace_safety_stop_distance").value
        )
        self.amr1_replace_safety_resume_distance = float(
            self.get_parameter("amr1_replace_safety_resume_distance").value
        )
        self.amr2_start_delay_sec = float(
            self.get_parameter("amr2_start_delay_sec").value
        )
        self.amr2_wait_distance_before_pre_dock = float(
            self.get_parameter("amr2_wait_distance_before_pre_dock").value
        )
        self.amr2_wait_trigger_distance = float(
            self.get_parameter("amr2_wait_trigger_distance").value
        )
        self.amr2_wait_precancel_margin = float(
            self.get_parameter("amr2_wait_precancel_margin").value
        )
        self.amr2_wait_manual_approach_speed = float(
            self.get_parameter("amr2_wait_manual_approach_speed").value
        )
        self.amr2_wait_manual_approach_heading_gain = float(
            self.get_parameter("amr2_wait_manual_approach_heading_gain").value
        )
        self.amr2_wait_manual_approach_max_angular_speed = float(
            self.get_parameter("amr2_wait_manual_approach_max_angular_speed").value
        )
        self.amr2_wait_manual_approach_heading_tolerance = float(
            self.get_parameter("amr2_wait_manual_approach_heading_tolerance").value
        )
        self.stay_zone_arrive_tolerance = float(
            self.get_parameter("stay_zone_arrive_tolerance").value
        )
        self.stay_reverse_brake_distance = float(
            self.get_parameter("stay_reverse_brake_distance").value
        )
        self.stay_reverse_creep_speed = float(
            self.get_parameter("stay_reverse_creep_speed").value
        )
        self.stay_reverse_brake_stage1_distance = float(
            self.get_parameter("stay_reverse_brake_stage1_distance").value
        )
        self.stay_reverse_brake_stage1_speed = float(
            self.get_parameter("stay_reverse_brake_stage1_speed").value
        )
        self.stay_reverse_brake_stage2_distance = float(
            self.get_parameter("stay_reverse_brake_stage2_distance").value
        )
        self.stay_reverse_brake_stage2_speed = float(
            self.get_parameter("stay_reverse_brake_stage2_speed").value
        )
        self.packing_station_prim = str(
            self.get_parameter("packing_station_prim").value
        )
        self.packing_station_x = float(
            self.get_parameter("packing_station_x").value
        )
        self.packing_station_y = float(
            self.get_parameter("packing_station_y").value
        )
        self.packing_station_yaw = float(
            self.get_parameter("packing_station_yaw").value
        )
        self.packing_station_prim_prefix = str(
            self.get_parameter("packing_station_prim_prefix").value
        )
        self.packing_release_distance_m = float(
            self.get_parameter("packing_release_distance_m").value
        )
        self.packing_turn_target_offset_rad = float(
            self.get_parameter("packing_turn_target_offset_rad").value
        )
        self.packing_post_delete_wait_sec = float(
            self.get_parameter("packing_post_delete_wait_sec").value
        )
        self.packing_turn_tolerance = float(
            self.get_parameter("packing_turn_tolerance").value
        )
        self.packing_turn_gain = float(self.get_parameter("packing_turn_gain").value)
        self.packing_turn_max_angular_speed = float(
            self.get_parameter("packing_turn_max_angular_speed").value
        )
        self.packing_align_tolerance = float(
            self.get_parameter("packing_align_tolerance").value
        )
        self.packing_align_heading_gain = float(
            self.get_parameter("packing_align_heading_gain").value
        )
        self.packing_align_max_angular_speed = float(
            self.get_parameter("packing_align_max_angular_speed").value
        )
        self.loaded_motion_scale = float(
            self.get_parameter("loaded_motion_scale").value
        )
        self.loaded_rotation_speed_scale = float(
            self.get_parameter("loaded_rotation_speed_scale").value
        )
        self.lift_joint_name = str(self.get_parameter("lift_joint_name").value)
        self.lift_target_position = float(
            self.get_parameter("lift_target_position").value
        )
        self.lift_cmd_file = str(self.get_parameter("lift_cmd_file").value)
        self.lift_state_file = str(self.get_parameter("lift_state_file").value)
        self.pallet_delete_cmd_file = str(
            self.get_parameter("pallet_delete_cmd_file").value
        )
        self.lift_state_tolerance = float(
            self.get_parameter("lift_state_tolerance").value
        )
        self.lift_completion_tolerance = float(
            self.get_parameter("lift_completion_tolerance").value
        )
        self.lift_lower_completion_tolerance = float(
            self.get_parameter("lift_lower_completion_tolerance").value
        )
        self.lift_verify_timeout_sec = float(
            self.get_parameter("lift_verify_timeout_sec").value
        )
        self.lift_lower_settle_still_sec = float(
            self.get_parameter("lift_lower_settle_still_sec").value
        )
        self.lift_lower_settle_still_epsilon = float(
            self.get_parameter("lift_lower_settle_still_epsilon").value
        )
        self.lift_timeout_reverse_min_position = float(
            self.get_parameter("lift_timeout_reverse_min_position").value
        )
        self.lift_publish_count = int(self.get_parameter("lift_publish_count").value)
        self.lift_publish_period_sec = float(
            self.get_parameter("lift_publish_period_sec").value
        )
        self.lift_trigger_topic_suffix = str(
            self.get_parameter("lift_trigger_topic_suffix").value
        )
        self.target_visual_cmd_file = str(
            self.get_parameter("target_visual_cmd_file").value
        )
        self.robot_log_dir = str(self.get_parameter("robot_log_dir").value)
        self.result_dir = str(self.get_parameter("result_dir").value)
        self.pallets = self._apply_pallet_pose_corrections(
            load_top_level_pallets(self.prim_structure_file)
        )
        self.robots = load_robot_specs(self.robot_structure_file)
        # 거리기반 배정(주문 1개) 판단용: robot_namespace 필터 전 전체 로봇(초기좌표)을
        # 보관한다. 두 인스턴스가 같은 전체 좌표를 보므로 '가장 가까운 로봇' 판정이 결정적.
        self._all_robots = dict(self.robots)
        # 옵션 B: robot_namespace 가 지정되면 이 인스턴스는 자기 로봇 1대만 다룬다.
        # select_closest_robot 이 자동으로 그 1대를 AMR1 로 반환하고 remaining_robots 는
        # 비어 AMR2 는 idle. 미지정(빈 문자열)이면 기존 동작(모든 로봇).
        if self.robot_namespace:
            self.robots = {
                name: robot
                for name, robot in self.robots.items()
                if NAV2_NAMESPACE_BY_ROBOT.get(name) == self.robot_namespace
            }
        # 이 인스턴스가 담당하는 네임스페이스 목록(구독/발행/리셋 스코프).
        self._active_namespaces = [
            NAV2_NAMESPACE_BY_ROBOT[name]
            for name in self.robots
            if name in NAV2_NAMESPACE_BY_ROBOT
        ]
        self._nav_clients: dict[str, ActionClient] = {}
        self._active_nav_context_by_namespace: dict[str, dict] = {}
        self._manual_control_namespaces: set[str] = set()
        # ★ 2026-08-04 회차 경계 방어: 러너가 리셋(텔레포트)을 걸었는데 플래너가 옛
        # 명령을 계속 내보내면, 홈으로 순간이동한 로봇이 직전 회차의 phase 그대로
        # 주행한다. 기존 _experiment_finish_step 의 0 속도 유지는 **전량 배달로 정상
        # 종료**한 경우에만 발동하므로(all_delivered 필요), 타임아웃·발산으로 끝나는
        # 비정상 종료에는 방어가 없었다. 이 플래그가 서면 모든 주행이 원천 차단되고
        # _on_trial_seq 만 해제한다.
        self._motion_inhibited = False
        self._cmd_vel_publishers: dict[str, object] = {}
        self._lift_trigger_publishers: dict[str, object] = {}
        self._pending_dispatch = None
        self._planning_started = False
        self._amcl_message_counts: dict[str, int] = {}
        self._amcl_first_msg_times: dict[str, object] = {}
        self._amcl_covariance_by_namespace: dict[str, float] = {}
        # 발산 방어: 마지막으로 **유효한** pose 를 받은 시각 / 거부 누적 수.
        self._amcl_last_valid_time: dict[str, object] = {}
        self._amcl_reject_count: dict[str, int] = {}
        self._amcl_guard_tripped: dict[str, bool] = {}
        # 트립 사유: "diverged"(실제 발산, rejected>0) 또는 "stuck"(정지로 인한 침묵).
        self._guard_trip_reason: dict[str, str] = {}
        # 리프트 브리지 정지 감시: NaN 이 처음 관측된 시각 / 트립 여부.
        self._lift_nan_since: dict[str, object] = {}
        self._lift_stall_tripped: dict[str, bool] = {}
        # Nav2 재시도 예산 소진으로 회차를 접었는지.
        self._nav_stuck_tripped: dict[str, bool] = {}
        # ★ 2026-08-13 근접 가드용 상대 로봇 pose.
        # 이 인스턴스는 robot_namespace 필터 때문에 자기 로봇만 구독한다(_active_namespaces).
        # 상대 위치를 알 방법이 없어 수동 도킹 구간에서 서로 밀고 들어가 굳었다.
        # 기존 _latest_amcl_pose_by_namespace 에 섞으면 출발 게이트·발산 가드·메시지
        # 카운트가 전부 상대 로봇까지 세어버리므로 **별도 딕셔너리**로 분리해 둔다.
        self._peer_pose_by_namespace: dict[str, tuple[float, float, float]] = {}
        self._peer_pose_time_by_namespace: dict[str, object] = {}
        self._peer_guard_active: dict[str, bool] = {}
        self._peer_guard_last_log_time: dict[str, object] = {}
        self._latest_amcl_pose_by_namespace: dict[str, tuple[float, float, float]] = {}
        self._amcl_subscriptions = []
        self._docking_state = None
        self._mission_state = None
        self._robot_log_paths = {
            namespace: os.path.join(self.robot_log_dir, f"{namespace}_log")
            for namespace in self._active_namespaces
        }
        self._result_log_path = os.path.join(self.result_dir, "result_log")
        self._docking_timer = self.create_timer(0.05, self._docking_step)
        self._coordination_timer = self.create_timer(0.2, self._coordination_step)

        self._reset_robot_log_files()
        self._reset_result_log_files()
        self._reset_lift_command_files()
        self._reset_target_visual_command_file()

        for namespace in self._active_namespaces:
            subscription = self.create_subscription(
                PoseWithCovarianceStamped,
                f"/{namespace}/amcl_pose",
                lambda msg, ns=namespace: self._handle_amcl_pose(msg, ns),
                10,
            )
            self._amcl_subscriptions.append(subscription)
        # ★ 2026-08-13: 상대 로봇 pose 를 **읽기 전용**으로 추가 구독한다.
        # 근접 가드가 유일한 용도이고, 제어·게이트·발산 판정에는 절대 쓰지 않는다.
        for namespace in NAV2_NAMESPACE_BY_ROBOT.values():
            if namespace in self._active_namespaces:
                continue
            self._amcl_subscriptions.append(
                self.create_subscription(
                    PoseWithCovarianceStamped,
                    f"/{namespace}/amcl_pose",
                    lambda msg, ns=namespace: self._handle_peer_pose(msg, ns),
                    10,
                )
            )
            # Nav2 cmd_vel 중재(planner-as-mux): collision_monitor 를 cmd_vel_nav_out 로
            # remap 해두고, planner 가 그걸 구독해 "수동 도킹 중이 아닐 때만" /{ns}/cmd_vel
            # 로 forward 한다. 수동 도킹 중엔 planner 의 _publish_cmd_vel 만 cmd_vel 을
            # 발행 → Nav2 velocity_smoother 의 idle 0-속도가 planner 명령을 상쇄하던
            # 문제(cmd_vel 이중발행 40Hz)가 사라진다.
            nav_forward_sub = self.create_subscription(
                Twist,
                f"/{namespace}/cmd_vel_nav_out",
                lambda msg, ns=namespace: self._forward_nav_cmd_vel(msg, ns),
                10,
            )
            self._amcl_subscriptions.append(nav_forward_sub)

        self.get_logger().info("Capstone task planner node started.")
        self._log_robot_inventory()
        self.get_logger().info(
            "Waiting for AMCL localization before starting the blocker planner."
        )
        self._amcl_wait_timer = self.create_timer(1.0, self._try_start_planning)
        self._dispatch_timer = self.create_timer(2.0, self._dispatch_pending_goal)
        # Phase 4 반복 실험: coordinator 가 /experiment/trial_seq 를 올리면 미션 상태를
        # 리셋하고 재plan 한다(브리지 teleport + 초기측위 재발행 이후).
        self._current_trial_seq = 0
        self._trial_seq_sub = self.create_subscription(
            Int32, "/experiment/trial_seq", self._on_trial_seq, 10
        )
        # 러너는 teleport 를 걸기 **직전**에 /experiment/abort 를 올린다. trial_seq 는
        # 재측위 정착 이후에나 오므로(그 사이 공백에 옛 명령이 살아남는다) 이 신호가 메운다.
        self._abort_sub = self.create_subscription(
            Bool, "/experiment/abort", self._on_experiment_abort, 10
        )
        # 회차 종료(마지막 팔레트 소멸)를 이 인스턴스가 이미 처리한 trial seq. 두 번
        # 종료 처리하지 않도록 가드로 쓴다.
        self._experiment_finished_seq = None
        # 귀가 완료 추적. _home_local_done_sec 는 '이 인스턴스가 귀가를 끝냈다'는 로컬
        # 사실이고, marks["home_done"] 은 그 사실의 공유본이다. 둘을 나눠 두는 이유:
        # marks 쓰기가 실패해도(파일 삭제 창) 로컬 사실은 남아 _reassert_home_done 이
        # 매 틱 다시 시도할 수 있다.
        self._home_local_done_sec = None
        self._home_marked_seq = None
        self._home_goal_retries = 0
        self._home_close_since = None
        # stage 별 Nav2 재시도 카운터. 한 회차 안에서 같은 스테이지가 몇 번 ABORT 됐는지
        # 센다. one-shot 타이머는 참조를 잡고 있지 않으면 GC 되므로 함께 보관한다.
        self._nav_goal_retries = {}
        self._nav_retry_timers = {}
        self._clear_costmap_clients = {}
        self._experiment_finish_timer = self.create_timer(
            0.2, self._experiment_finish_step
        )
        self._bootstrap_order_assignment("startup")

    def _bootstrap_order_assignment(self, reason: str) -> None:
        """Phase 2 멀티오더: 공유 큐를 초기화하고 이 로봇 몫의 주문을 예약해
        self.target_pallet 로 설정한다(없으면 기존 단일 target_pallet 유지).

        기동 시(__init__)와 회차 전환 시(_on_trial_seq) 양쪽에서 호출한다. 회차마다
        다시 예약하지 않으면 order_status.json 이 전부 done 인 채로 남아 2회차부터
        주문 큐 전체가 아니라 직전 target_pallet 1건만 반복된다.
        """
        if not self._order_list:
            return
        self._init_order_status()
        self._init_experiment_marks()
        # 회차 종료 게이트가 볼 명부. 주문 배정 여부와 무관하게 무조건 올린다.
        self._register_home_roster()
        # 시작하자마자 모든 주문 파레트를 highlight(예약 여부 무관). 각 인스턴스가
        # order_list 전체를 자기 target_visual 파일에 써도 브리지가 union 하므로 안전.
        order_prims = [
            self.pallets[t].prim_path
            for t in self._order_list
            if t in self.pallets
        ]
        if order_prims:
            self._write_target_visual_command(order_prims)
        # 거리기반 배정: order_list 순서로 각 주문을 남은 로봇 중 가장 가까운 로봇에
        # 결정적으로 배정하고, 이 인스턴스 로봇에 배정된 주문을 원자적으로 예약한다.
        # (첫 주문=가까운 로봇, 다음=다른 로봇). 배정 없으면(로봇>주문) idle.
        first_order = self._reserve_assigned_order()
        if first_order:
            self.target_pallet = first_order
            self._mark_order_status(first_order, "in_progress")
            self.get_logger().info(
                "Distance-based assignment (%s): reserved %s (queue=%s)."
                % (reason, first_order, self._order_list)
            )
        else:
            # 예약할 주문이 없다(주문 수 < 로봇 수) → 이 로봇은 idle 로 남긴다.
            # target_pallet 을 비워 _try_start_planning 이 미션을 시작하지 않게 해서
            # 기본값 fallback 으로 다른 로봇과 같은 박스에 가는 충돌을 방지한다.
            # ★ 2026-08-04: 조건을 `elif self.target_pallet:` 에서 `else:` 로 바꿨다.
            # 1 회차에서 target_pallet 이 "" 로 비워지므로, 2 회차부터는 elif 가 False 라
            # 이 분기가 아예 실행되지 않았다(로그도 안 찍힘). 아래 슬롯 선점은 매 회차
            # 필요하므로 조건을 없앤다.
            self.target_pallet = ""
            self.get_logger().info(
                "Multi-order mode (%s): no idle order to reserve -> this robot stays idle."
                % reason
            )
            # 유휴 로봇은 **이동하지 않는다**. 대신 자기가 서 있는 자리를 미리 선점해
            # 일하는 로봇이 남은 빈 슬롯으로 오게 하고(안 그러면 일하는 로봇이 여기로
            # 배정돼 그대로 들이받는다), 곧바로 귀가 완료로 표시해 회차 게이트를 연다.
            own_robot = next(iter(self.robots.values()), None)
            if own_robot is not None and self.robot_namespace:
                own_home = Pose3D(
                    own_robot.pose.x, own_robot.pose.y, own_robot.pose.z
                )
                claimed = self._claim_home_pose(
                    self.robot_namespace, own_home, prefer=own_home
                )
                self._log_robot_info(
                    self.robot_namespace,
                    "Idle this trial (no order assigned). Holding position and "
                    "reserving return slot (%.3f, %.3f)." % (claimed.x, claimed.y),
                )
                self._mark_home_done("idle: no order assigned for this trial")

    def _log_robot_inventory(self) -> None:
        for robot in self.robots.values():
            self.get_logger().info(
                "Found AMR %s at (%.3f, %.3f, %.3f)"
                % (
                    robot.prim_path,
                    robot.pose.x,
                    robot.pose.y,
                    robot.pose.z,
                )
            )

    def _handle_amcl_pose(
        self, msg: PoseWithCovarianceStamped, namespace: str
    ) -> None:
        yaw = self._yaw_from_quaternion(
            msg.pose.pose.orientation.z,
            msg.pose.pose.orientation.w,
        )
        # ★ 발산 방어: 쓰레기 pose 는 **저장 자체를 하지 않는다**. 저장해버리면
        # 도킹·주행 계산이 그 값을 쓰고, 목표까지 100만 m 같은 상태에 갇힌다.
        px, py = msg.pose.pose.position.x, msg.pose.pose.position.y
        pcov = msg.pose.covariance
        reject = None
        if self.amcl_pose_guard_enabled:
            if not all(math.isfinite(v) for v in (px, py, yaw)):
                reject = "non-finite"
            elif max(abs(px), abs(py)) > self.amcl_pose_max_abs_coordinate:
                reject = "out of bounds (|%.1f|, |%.1f| > %.0f m)" % (
                    px, py, self.amcl_pose_max_abs_coordinate)
            elif max(pcov[0], pcov[7]) > self.amcl_pose_max_covariance:
                reject = "covariance %.3f > %.3f" % (
                    max(pcov[0], pcov[7]), self.amcl_pose_max_covariance)
        if reject is not None:
            n = self._amcl_reject_count.get(namespace, 0) + 1
            self._amcl_reject_count[namespace] = n
            if n == 1 or n % 50 == 0:
                self.get_logger().warning(
                    "AMCL pose rejected for %s (%s). Ignoring this pose; "
                    "rejected %d in a row." % (namespace, reject, n)
                )
            return
        if self._amcl_reject_count.get(namespace):
            self.get_logger().info(
                "AMCL pose for %s is valid again after %d rejected pose(s)."
                % (namespace, self._amcl_reject_count[namespace])
            )
            self._amcl_reject_count[namespace] = 0
        self._amcl_last_valid_time[namespace] = self.get_clock().now()
        self._latest_amcl_pose_by_namespace[namespace] = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw,
        )
        # 출발 게이트용 공분산(위치 대각). AMCL 이 수렴할수록 작아진다.
        cov = msg.pose.covariance
        self._amcl_covariance_by_namespace[namespace] = max(cov[0], cov[7])
        count = self._amcl_message_counts.get(namespace, 0) + 1
        self._amcl_message_counts[namespace] = count
        if namespace not in self._amcl_first_msg_times:
            self._amcl_first_msg_times[namespace] = self.get_clock().now()
            self.get_logger().info(
                "Received first /%s/amcl_pose at (%.3f, %.3f)"
                % (
                    namespace,
                    msg.pose.pose.position.x,
                    msg.pose.pose.position.y,
                )
            )
        elif count == self.amcl_ready_min_messages:
            self.get_logger().info(
                "/%s/amcl_pose reached %d messages."
                % (namespace, self.amcl_ready_min_messages)
            )

    def _get_robot_mission_state(self, namespace: str | None) -> str | None:
        if namespace is None or self._mission_state is None:
            return None
        robot_states = self._mission_state.get("robot_states")
        if not isinstance(robot_states, dict):
            return None
        return robot_states.get(namespace)

    def _set_robot_mission_state(
        self,
        namespace: str | None,
        state: str,
        reason: str,
    ) -> None:
        if namespace is None or self._mission_state is None:
            return
        robot_states = self._mission_state.setdefault("robot_states", {})
        previous_state = robot_states.get(namespace)
        if previous_state == state:
            return
        robot_states[namespace] = state
        # 상태 진입 시각을 자동 기록한다(간트/KPI 용). 전이 지점마다 개별 호출을 넣으면
        # 빠뜨리기 쉬워서, 모든 전이가 반드시 지나가는 이 한 곳에서 찍는다(v4_2 와 동일 방식).
        # _record_result_event 는 이미 값이 있으면 무시하므로 **첫 진입 시각**만 남는다.
        self._record_result_event(
            "state_%s" % state,
            "Mission state entered: %s (%s)" % (state, reason),
        )
        self._log_robot_info(
            namespace,
            "Mission state changed: %s -> %s (%s)"
            % (
                "UNSET" if previous_state is None else previous_state,
                state,
                reason,
            ),
        )

    def _current_ros_time_sec(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _build_result_metrics(self) -> dict:
        return {
            "amr1_move_start_time": None,
            "amr1_first_pre_dock_arrival_time": None,
            "amr1_digging_start_time": None,
            "amr1_target_returned_pre_dock_with_load_time": None,
            "amr1_blocker_wait_arrival_time": None,
            "amr1_move_to_relocation_start_time": None,
            "amr1_relocation_placed_time": None,
            "amr1_home_arrival_time": None,
            # 주문 큐의 마지막 팔레트가 PackingStation 에서 사라진 시각(전역 마크에서 복사).
            "final_delivery_time": None,
            "amr1_nav2_total_sec": 0.0,
            "amr1_nav2_segment_start": None,
            "move_duration_logged": False,
            "digging_duration_logged": False,
            "relocate_duration_logged": False,
            "total_duration_logged": False,
            "report_completed": False,
        }

    def _start_nav2_segment(self, namespace: str | None) -> None:
        if self._mission_state is None or namespace is None:
            return
        metrics = self._mission_state.setdefault(
            "result_metrics", self._build_result_metrics()
        )
        amr1_namespace = self._mission_state.get("amr1_namespace")
        key = None
        if namespace == amr1_namespace:
            key = "amr1_nav2_segment_start"
        if key is None:
            return
        if metrics.get(key) is None:
            metrics[key] = self._current_ros_time_sec()

    def _end_nav2_segment(self, namespace: str | None) -> None:
        if self._mission_state is None or namespace is None:
            return
        metrics = self._mission_state.setdefault(
            "result_metrics", self._build_result_metrics()
        )
        amr1_namespace = self._mission_state.get("amr1_namespace")
        if namespace == amr1_namespace:
            seg_key = "amr1_nav2_segment_start"
            total_key = "amr1_nav2_total_sec"
        else:
            return
        seg_start = metrics.get(seg_key)
        if seg_start is None:
            return
        elapsed = max(0.0, self._current_ros_time_sec() - float(seg_start))
        metrics[total_key] = float(metrics.get(total_key, 0.0)) + elapsed
        metrics[seg_key] = None

    def _record_result_event(self, key: str, description: str) -> None:
        if self._mission_state is None:
            return
        metrics = self._mission_state.setdefault(
            "result_metrics",
            self._build_result_metrics(),
        )
        if metrics.get(key) is not None:
            return
        event_time = self._current_ros_time_sec()
        metrics[key] = event_time
        self.get_logger().info(
            "Result metric recorded: %s at %.3f (%s)"
            % (key, event_time, description)
        )
        self._append_result_log(
            "INFO",
            "Result metric recorded: %s at %.3f (%s)"
            % (key, event_time, description),
        )
        self._write_result_report()

    def _format_result_duration(self, start: float | None, end: float | None) -> str:
        if start is None or end is None:
            return "계산 대기 중"
        return f"{max(0.0, end - start):.3f} s"

    def _append_result_duration_logs_if_ready(
        self,
        metrics: dict,
        global_move_start: float | None = None,
        mission_finish: float | None = None,
    ) -> None:
        digging_start = metrics.get("amr1_digging_start_time")
        target_returned_pre_dock_with_load = metrics.get("amr1_target_returned_pre_dock_with_load_time")
        move_to_relocation_start = metrics.get("amr1_move_to_relocation_start_time")
        relocation_placed = metrics.get("amr1_relocation_placed_time")
        if global_move_start is None:
            global_move_start = metrics.get("amr1_move_start_time")
        if mission_finish is None:
            mission_finish = metrics.get("final_delivery_time")
        if mission_finish is None:
            mission_finish = metrics.get("amr1_home_arrival_time")

        if (
            not metrics.get("digging_duration_logged", False)
            and digging_start is not None
            and target_returned_pre_dock_with_load is not None
        ):
            self._append_result_log(
                "INFO",
                "DIGGING 시간 확정: %.3f s (AMR1 DIGGING 시작 -> AMR1이 target pallet을 lift한 뒤 shared pre_dock으로 복귀 완료)"
                % max(0.0, target_returned_pre_dock_with_load - digging_start),
            )
            metrics["digging_duration_logged"] = True

        if (
            not metrics.get("relocate_duration_logged", False)
            and move_to_relocation_start is not None
            and relocation_placed is not None
        ):
            self._append_result_log(
                "INFO",
                "RELOCATE 시간 확정: %.3f s (AMR1 MOVE_TO_RELOCATION 시작 -> AMR1 LOWERING 완료)"
                % max(0.0, relocation_placed - move_to_relocation_start),
            )
            metrics["relocate_duration_logged"] = True

        if (
            not metrics.get("total_duration_logged", False)
            and global_move_start is not None
            and mission_finish is not None
        ):
            self._append_result_log(
                "INFO",
                "전체 시간 확정: %.3f s (첫 AMR 이동 시작 -> 마지막 팔레트 PackingStation 소멸)"
                % max(0.0, mission_finish - global_move_start),
            )
            metrics["total_duration_logged"] = True

    def _write_result_report(self) -> None:
        if self._mission_state is None:
            return

        metrics = self._mission_state.setdefault(
            "result_metrics",
            self._build_result_metrics(),
        )
        move_start = metrics.get("amr1_move_start_time")
        first_pre_dock = metrics.get("amr1_first_pre_dock_arrival_time")
        digging_start = metrics.get("amr1_digging_start_time")
        target_returned_pre_dock_with_load = metrics.get("amr1_target_returned_pre_dock_with_load_time")
        move_to_relocation_start = metrics.get("amr1_move_to_relocation_start_time")
        relocation_placed = metrics.get("amr1_relocation_placed_time")
        home_arrival = metrics.get("amr1_home_arrival_time")
        amr1_nav2_total = float(metrics.get("amr1_nav2_total_sec", 0.0) or 0.0)

        # 전체 시간의 기준(v4_2 와 통일): 첫 번째 AMR 이 움직이기 시작한 시각 →
        # 마지막 팔레트가 PackingStation 에서 사라진 시각. 두 값 모두 두 인스턴스에
        # 걸친 전역 값이라 로컬 metrics 로는 알 수 없어 experiment_marks.json 을 읽는다.
        marks = self._read_experiment_marks()
        global_move_start = marks.get("first_move_start_sec")
        if global_move_start is None:
            global_move_start = move_start
        mission_finish = (
            marks.get("last_delivery_sec") if marks.get("all_delivered") else None
        )
        if mission_finish is None:
            # 멀티오더/마크 파일 없이 단독 실행하는 경우의 폴백(기존 동작).
            mission_finish = metrics.get("final_delivery_time")
        if mission_finish is None:
            mission_finish = home_arrival

        # ★ 2026-08-05: 회차 종점을 **전원 귀가 완료**로 잡는다(v4_2 의 mission_end_time
        # 과 같은 정의). home_done 은 모든 인스턴스의 귀가 시각을 담으므로 max 를 쓰면
        # 회차 전체가 끝난 순간이 된다.
        # 로컬 home_arrival 을 쓰면 안 된다: 먼저 일을 끝낸 로봇은 자기 귀가가 전역
        # 마지막 배달보다 **이르러** return_time_sec 이 음수가 된다
        # (실측 2026-08-04, 4주문: iw_hub_ros 가 −86.783).
        home_done = marks.get("home_done")
        mission_end = None
        if isinstance(home_done, dict):
            secs = [
                v.get("sec")
                for v in home_done.values()
                if isinstance(v, dict) and isinstance(v.get("sec"), (int, float))
            ]
            if secs:
                mission_end = max(secs)
        if mission_end is None:
            mission_end = home_arrival   # 단독 실행 폴백

        digging_duration = self._format_result_duration(
            digging_start,
            target_returned_pre_dock_with_load,
        )
        relocate_duration = self._format_result_duration(
            move_to_relocation_start, relocation_placed
        )
        total_duration = self._format_result_duration(
            global_move_start, mission_end
        )

        # ★ 2026-08-04: 회차 종료가 '전량 배달 + 전원 귀가' 로 바뀌면서 이 게이트가
        # **필수**가 됐다. 러너는 이 status 만 보고 회차 완료를 판정하므로
        # (experiment_runner._all_completed), 게이트가 없으면 all_delivered 가 서는
        # 순간 status 가 completed 로 바뀌고 러너가 곧바로 _send_reset → abort 를 걸어
        # **귀가 중인 로봇을 세우고 텔레포트**한다. 즉 이 한 줄이 빠지면 귀가 변경이
        # 통째로 무효가 된다. roster 가 비면(단독 실행) 게이트를 쓰지 않는다.
        home_gate = (
            self._experiment_finished_seq == self._current_trial_seq
            or self._home_gate_open(marks)
        )
        status = (
            "completed" if (mission_finish is not None and home_gate) else "running"
        )
        if global_move_start is None:
            status = "initialized"
        # ★ 발산 방어: 유효 pose 가 끊긴 회차는 결과에 그렇게 남긴다. 러너가 이 상태를
        # 보고 그 회차를 실패로 처리하면, 타임아웃을 기다리지 않고 곧바로 다음 회차로
        # 넘어간다(실측: 실패 회차 하나가 15분씩 잡아먹었다).
        # ★ 2026-08-04: 단, **전량 배달이 끝난 뒤**에는 강등하지 않는다. 위 게이트 때문에
        # status 가 귀가 완료까지 "running" 으로 머무는 구간이 새로 생겼는데, 그 구간의
        # 발산으로 이미 성공한 회차를 실패로 뒤집으면 안 된다. 귀가가 끝나지 않는
        # 경우는 home_return_timeout_sec 이 정상 종료로 회수한다.
        if (
            self._amcl_guard_tripped.get(self.robot_namespace)
            and status != "completed"
            and not marks.get("all_delivered")
        ):
            # ★ 2026-08-10: 트립 사유를 그대로 쓴다. rejected=0 이면 "stuck"(로봇이
            # 멈춰서 AMCL 이 침묵), rejected>0 이면 "diverged"(실제 발산).
            # 러너는 둘 다 즉시 실패로 처리하되 집계에서는 구분한다.
            status = self._guard_trip_reason.get(self.robot_namespace, "diverged")
        # 리프트 브리지가 멈췄거나 Nav2 재시도를 다 쓴 회차도 즉시 접는다. AMCL 가드는
        # 이 경우들을 제때 못 잡는다 — 로봇이 선 채라 pose 가 안 나오지만 그 침묵은
        # 정상이고, 가드가 트립하려면 300초를 더 기다려야 한다.
        if (
            (
                self._lift_stall_tripped.get(self.robot_namespace)
                or self._nav_stuck_tripped.get(self.robot_namespace)
            )
            and status != "completed"
            and not marks.get("all_delivered")
        ):
            status = "stuck"

        event_labels = {
            "amr1_move_start_time": "AMR1 MOVE 시작 (주문 시작)",
            "amr1_first_pre_dock_arrival_time": "AMR1 첫 shared pre_dock 도착",
            "amr1_digging_start_time": "AMR1 DIGGING 시작",
            "amr1_target_returned_pre_dock_with_load_time": "AMR1 target pallet lift 후 shared pre_dock 복귀 완료",
            "amr1_blocker_wait_arrival_time": "AMR1 blocker_pallet_wait_pose 도착",
            "amr1_move_to_relocation_start_time": "AMR1 MOVE_TO_RELOCATION 시작",
            "amr1_relocation_placed_time": "AMR1 blocker pallet 재배치 완료 (LOWERING 완료)",
            "amr1_home_arrival_time": "AMR1 초기 위치 도착",
            "final_delivery_time": "마지막 팔레트 PackingStation 소멸 (회차 종료)",
        }

        markdown_lines = [
            "# Result",
            "",
            f"- 상태: `{status}`",
            f"- 마지막 갱신 ROS time: `{self._current_ros_time_sec():.3f}`",
            "",
            "## 결과",
            f"- DIGGING 시간: `{digging_duration}`",
            "  AMR1이 DIGGING을 시작한 순간부터 AMR1이 target pallet을 lift한 뒤 shared pre_dock으로 복귀 완료하기 전까지",
            f"- RELOCATE 시간: `{relocate_duration}`",
            "  AMR1이 MOVE_TO_RELOCATION을 시작한 순간부터 LOWERING을 완료할 때까지",
            f"- 전체 시간(복귀 포함): `{total_duration}`",
            "  첫 번째 AMR이 움직이기 시작한 순간부터 모든 AMR이 초기 위치로 복귀 완료할 때까지",
            f"- 작업 시간(복귀 제외): `{self._format_result_duration(global_move_start, mission_finish)}`",
            "  첫 번째 AMR이 움직이기 시작한 순간부터 마지막 팔레트가 PackingStation에서 사라질 때까지",
            f"- 복귀 시간: `{self._format_result_duration(mission_finish, mission_end)}`",
            "  마지막 팔레트가 사라진 순간부터 모든 AMR이 초기 위치로 복귀 완료할 때까지",
            f"- AMR1 Nav2 이동 시간: `{amr1_nav2_total:.3f} s`",
            "  AMR1이 Nav2로 이동한 총 시간 (모든 leg 합계)",
            "",
            "## 이벤트 시각",
        ]
        for key, label in event_labels.items():
            value = metrics.get(key)
            markdown_lines.append(
                f"- {label}: `{value:.3f}`" if value is not None else f"- {label}: `대기 중`"
            )

        payload = {
            "status": status,
            "updated_ros_time_sec": round(self._current_ros_time_sec(), 3),
            # ★ 2026-08-02: 이 회차에 이 로봇이 **어느 주문을 맡았는지** 기록한다.
            # 배정은 고정이 아니다 — order_status.json 파일락으로 먼저 잡는 쪽이
            # 첫 주문을 가져가므로 회차마다 바뀔 수 있다. 이 값이 없으면 30회를 돌린 뒤
            # "AMR1 평균 198초"가 B 라인인지 H 라인인지 섞인 건지 알 수 없다. 두 라인은
            # pre_dock 거리부터 다르다(B 9.4 m / H 14.6 m). order_status.json 은 마지막
            # 상태만 남아 사후 복원도 불가능하다.
            "robot_namespace": self.robot_namespace,
            "target_pallet": self.target_pallet,
            "blocker_pallet": blocker_name_from_target(self.target_pallet),
            "durations": {
                "digging_time_sec": None if digging_start is None or target_returned_pre_dock_with_load is None else round(target_returned_pre_dock_with_load - digging_start, 3),
                "relocate_time_sec": None if move_to_relocation_start is None or relocation_placed is None else round(relocation_placed - move_to_relocation_start, 3),
                # ★ 2026-08-05 사용자 결정: **주 지표를 복귀 포함으로 통일**하고,
                # v4_2 와 필드 이름을 맞춘다(v4_2 는 코드 수정 없이 그대로 비교 가능).
                #   total_time_sec            = 미션 시작 → 전원 귀가 완료   (복귀 포함)
                #   total_processing_time_sec = 미션 시작 → 마지막 배달       (복귀 제외)
                #   return_time_sec           = 마지막 배달 → 전원 귀가 완료  (복귀만)
                # 대응: v4_2 의 total_with_return_sec / total_processing_time_sec /
                #       return_time_sec 과 정의가 1:1 로 같다.
                # 셋 다 **전역 기준**(marks)이라 두 인스턴스가 같은 값을 쓰고 음수가 없다.
                "total_time_sec": None if global_move_start is None or mission_end is None else round(mission_end - global_move_start, 3),
                "total_processing_time_sec": None if global_move_start is None or mission_finish is None else round(mission_finish - global_move_start, 3),
                "return_time_sec": None if mission_end is None or mission_finish is None else round(mission_end - mission_finish, 3),
                "amr1_nav2_total_sec": round(amr1_nav2_total, 3),
            },
            # event_labels 로 명시한 키 + `state_<STATE>`(상태 진입 시각) 전부.
            # state_* 는 _set_robot_mission_state 훅이 동적으로 추가하므로 고정 목록에
            # 없다. 예전에는 event_labels 로만 필터링해서, 훅이 기록한 값이 metrics 에는
            # 들어가도 JSON 에는 하나도 안 실렸다(실측: state_* 기록 0개). render_kpi 의
            # SEGMENTS 가 이 키들을 읽으므로 간트가 통째로 비었다.
            "events": {
                **{
                    key: (None if metrics.get(key) is None else round(metrics.get(key), 3))
                    for key in event_labels
                },
                **{
                    key: round(value, 3)
                    for key, value in sorted(metrics.items())
                    if key.startswith("state_") and isinstance(value, (int, float))
                },
            },
        }

        try:
            self._append_result_duration_logs_if_ready(
                metrics, global_move_start, mission_finish
            )
            os.makedirs(self.result_dir, exist_ok=True)
            markdown_path = os.path.join(self.result_dir, "latest_result.md")
            json_path = os.path.join(self.result_dir, "latest_result.json")
            with open(markdown_path, "w", encoding="utf-8") as handle:
                handle.write("\n".join(markdown_lines) + "\n")
            with open(json_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, indent=2, ensure_ascii=False)
            if status == "completed" and not metrics.get("report_completed", False):
                self._append_result_log(
                    "INFO",
                    "Mission result completed: digging_time=%s relocate_time=%s total_time=%s amr1_nav2=%.3fs"
                    % (
                        digging_duration,
                        relocate_duration,
                        total_duration,
                        amr1_nav2_total,
                    ),
                )
                metrics["report_completed"] = True
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to write result report in %s: %s"
                % (self.result_dir, exc)
            )

    def _is_initial_amr1_blocker_docking(
        self,
        namespace: str,
        blocker,
        post_reverse_stage: str | None,
    ) -> bool:
        if self._mission_state is None:
            return False
        if namespace != self._mission_state.get("amr1_namespace"):
            return False
        if post_reverse_stage is not None:
            return False
        mission_blocker = self._mission_state.get("blocker")
        return mission_blocker is not None and blocker.name == mission_blocker.name

    def _on_experiment_abort(self, msg) -> None:
        """러너가 회차를 끊는다고 알려왔다 — 다음 trial_seq 까지 완전히 손을 뗀다.

        타임아웃·발산으로 끝나는 비정상 종료 경로를 담당한다. 전량 배달로 정상 종료한
        경우는 _experiment_finish_step 이 이미 0 속도를 물리고 있다.
        """
        if not bool(msg.data) or self._motion_inhibited:
            return
        self.get_logger().warning(
            "Experiment abort received — halting all motion until the next trial_seq."
        )
        self._motion_inhibited = True
        self._halt_all_motion("experiment abort")

    def _halt_all_motion(self, reason: str) -> None:
        """Nav2 goal 과 수동 도킹 상태머신을 **양쪽 다** 끊고 0 속도를 낸다.

        한쪽만 끊으면 소용이 없다 — Nav2 만 취소하면 _docking_step 이 계속 cmd_vel 을
        내보내고, 도킹만 지우면 Nav2 가 계속 주행한다. 상태머신을 폐기까지 하는 이유는
        텔레포트 후 옛 phase 가 되살아나 홈에서 주행하는 것을 막기 위해서다.

        이 인스턴스가 담당하는 네임스페이스에만 적용한다(One_AMR 은 로봇당 플래너 1개).
        """
        for namespace, context in list(self._active_nav_context_by_namespace.items()):
            goal_handle = (context or {}).get("goal_handle")
            if goal_handle is None:
                continue
            try:
                goal_handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "Failed to cancel the Nav2 goal for %s while halting: %s"
                    % (namespace, exc)
                )
        self._active_nav_context_by_namespace = {}
        self._docking_state = None
        self._manual_control_namespaces = set()
        self._pending_dispatch = None
        for namespace in self._active_namespaces:
            self._publish_stop(namespace)
        self.get_logger().warning(
            "All motion halted (%s): Nav2 goals cancelled and the manual docking state "
            "machine discarded." % reason
        )

    def _on_trial_seq(self, msg) -> None:
        """Phase 4: coordinator 가 다음 회차 seq 를 발행하면 미션을 초기화하고 재plan.
        teleport·초기측위는 coordinator/브리지가 먼저 끝낸 상태여야 한다."""
        seq = int(msg.data)
        if seq == self._current_trial_seq:
            return
        self._current_trial_seq = seq
        self.get_logger().info(
            "Experiment trial %d: resetting mission state and re-planning." % seq
        )
        # abort 를 놓쳤거나 취소가 늦은 경우에 대비해 여기서도 한 번 더 끊는다 —
        # 텔레포트는 이미 끝난 시점이라 옛 명령이 살아 있으면 홈에서 주행한다.
        self._halt_all_motion("trial %d start" % seq)
        self._planning_started = False
        self._mission_state = None
        self._docking_state = None
        self._manual_control_namespaces = set()
        # 주행 차단 해제 — 여기가 유일한 해제 지점이다(abort 로 걸린 것을 푼다).
        self._motion_inhibited = False
        # AMCL 재측위를 다시 기다리도록 카운트 초기화(teleport 후 새 위치 수렴 대기).
        self._amcl_message_counts = {}
        self._amcl_first_msg_times = {}
        self._amcl_covariance_by_namespace = {}
        # 발산 가드 해제 — 새 회차는 깨끗하게 시작한다.
        self._amcl_last_valid_time = {}
        self._amcl_reject_count = {}
        self._amcl_guard_tripped = {}
        self._guard_trip_reason = {}
        self._lift_nan_since = {}
        self._lift_stall_tripped = {}
        self._nav_stuck_tripped = {}
        self._experiment_finished_seq = None
        # 귀가 추적도 회차마다 초기화한다. 안 하면 1회차의 완료 사실이 남아 2회차가
        # 귀가도 하기 전에 종료 게이트를 통과한다.
        self._home_local_done_sec = None
        self._home_marked_seq = None
        self._home_goal_retries = 0
        self._home_close_since = None
        # 재시도 카운터도 회차마다 비운다. 안 하면 1회차에서 소진된 스테이지가
        # 2회차에서는 한 번도 재시도 못 하고 곧바로 포기한다.
        self._nav_goal_retries = {}
        for timer in self._nav_retry_timers.values():
            timer.cancel()
        self._nav_retry_timers = {}
        # 회차마다 주문 큐를 다시 예약한다. runner 가 리셋 시 order_status.json /
        # experiment_marks.json 을 지우므로 여기서 all-idle 로 재생성되고, 1회차와 같은
        # 거리기반 배정을 다시 받는다.
        self._bootstrap_order_assignment("trial %d" % seq)
        # 최초 plan 후 취소됐던 AMCL 대기 타이머를 재생성 → 재측위 후 _try_start_planning.
        if self._amcl_wait_timer is None:
            self._amcl_wait_timer = self.create_timer(1.0, self._try_start_planning)

    # === 회차 종료: 마지막 팔레트가 PackingStation 에서 사라진 시점 ===
    def _experiment_finish_step(self) -> None:
        """다른 인스턴스가 마지막 주문을 배달했는지 폴링한다.

        _coordination_step 은 _mission_state 가 None 이면 즉시 return 하므로 idle 이거나
        이미 귀가 중인 인스턴스를 커버하지 못한다. 그래서 별도 타이머로 공유 마크를 본다.
        """
        try:
            if not self._order_list:
                return
            if self._experiment_finished_seq == self._current_trial_seq:
                # 회차가 끝난 뒤 다음 trial_seq 가 올 때까지 0 속도를 계속 물린다.
                # Nav2 forward 를 막아 둔 상태라 아무도 cmd_vel 을 쓰지 않으면 컨트롤러가
                # 직전 명령을 유지할 수 있다(teleport 후 폭주의 원인).
                for namespace in self._active_namespaces:
                    self._publish_stop(namespace)
                return
            # 아직 이번 회차를 시작도 안 했으면(AMCL 대기 중) 판단하지 않는다. 주문이
            # 배정되지 않은 idle 인스턴스도 _try_start_planning 에서 이 플래그를 세우므로
            # 여기서 막히지 않는다.
            if not self._planning_started:
                return
            # ★ 2026-08-14: 낡은 trial_seq 로 만들어진 marks 를 매 틱 자가 복구한다.
            # 이 타이머(0.2 s)는 idle 인스턴스까지 포함해 항상 돌므로, 어느 쪽이 옛 seq
            # 로 파일을 만들었든 곧바로 이번 회차 구조로 되돌아온다. 복구 직후에는 이번
            # 틱의 marks 가 비어 있으니(all_delivered False) 다음 틱부터 정상 판정된다.
            self._sync_marks_trial_seq()
            marks = self._read_experiment_marks()
            if not marks.get("all_delivered"):
                return
            # 이전 세션/회차가 남긴 마크로 회차가 즉시 끝나는 것을 막는다.
            if marks.get("trial_seq") != self._current_trial_seq:
                return
            # ★ 2026-08-04: 전량 배달만으로는 끝내지 않는다 — 명부의 모든 인스턴스가
            # 귀가를 마쳐야 한다. 게이트가 닫혀 있는 동안에는 **_publish_stop 을 걸지
            # 않고** 그냥 return 해야 한다(귀가 주행을 방해하면 안 된다).
            if not self._home_gate_open(marks):
                # 로컬은 귀가했는데 marks 쓰기가 실패했을 수 있다 → 매 틱 재시도.
                self._reassert_home_done(marks)
                if not self._home_gate_timed_out(marks):
                    return
                missing = [
                    ns
                    for ns in marks.get("home_roster", [])
                    if ns not in (marks.get("home_done") or {})
                ]
                self.get_logger().warning(
                    "Home return timed out after %.0fs (still waiting on %s). "
                    "Finishing the trial anyway — all pallets were delivered."
                    % (self.home_return_timeout_sec, ", ".join(missing) or "?")
                )
                self._finish_experiment_trial(
                    "home return timed out; all pallets were already delivered"
                )
                return
            self._finish_experiment_trial(
                "all pallets delivered and every robot returned home"
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Experiment finish step failed: %s" % exc)

    def _finish_experiment_trial(self, reason: str) -> None:
        """이 인스턴스의 회차를 끝낸다.

        ★ 2026-08-04: 호출 조건이 바뀌었다. 예전에는 '마지막 팔레트가 사라진 즉시'
        였지만 지금은 **전량 배달 + 명부의 모든 로봇이 귀가 완료**(또는
        home_return_timeout_sec 초과) 이후에만 불린다. 그래도 goal 취소·정지는 그대로
        필요하다 — 타임아웃으로 들어온 경우 아직 주행 중인 로봇이 있고, 그대로 두면
        러너의 teleport 후에도 옛 goal 로 계속 달린다.
        """
        if self._experiment_finished_seq == self._current_trial_seq:
            return
        self._experiment_finished_seq = self._current_trial_seq

        # 수동 도킹 루프(_docking_timer, 0.05s)가 다시 cmd_vel 을 쏘지 않게 비운다.
        self._docking_state = None
        self._pending_dispatch = None

        for namespace in self._active_namespaces:
            active_context = self._active_nav_context_by_namespace.get(namespace)
            if active_context is not None:
                goal_handle = active_context.get("goal_handle")
                if goal_handle is not None:
                    goal_handle.cancel_goal_async()
                    # 취소 결과가 나중에 도착해도 _handle_nav_result 가 무시하게 한다.
                    active_context["planner_manual_handoff"] = True
            # cancel 은 비동기라 그 사이 Nav2 가 보낸 속도가 흘러들 수 있다. forward 를
            # 막고(수동 제어로 표시) 0 속도를 직접 물려 확실히 세운다.
            self._manual_control_namespaces.add(namespace)
            self._publish_stop(namespace)

        # 주문 수 < 로봇 수라 idle 이었던 인스턴스는 _mission_state 가 None 이라
        # _write_result_report 가 곧바로 return 한다 → 러너가 이 로봇을 영원히 기다린다.
        # 최소 스텁을 만들어 결과 리포트를 쓸 수 있게 한다.
        if self._mission_state is None:
            self._mission_state = {
                "robot_states": {},
                "result_metrics": self._build_result_metrics(),
            }

        # 두 인스턴스가 같은 값을 쓰도록 전역 마크의 시각을 그대로 쓴다(_record_result_event
        # 는 항상 '지금'을 찍으므로 로봇마다 몇십 ms 씩 어긋난다).
        metrics = self._mission_state.setdefault(
            "result_metrics",
            self._build_result_metrics(),
        )
        if metrics.get("final_delivery_time") is None:
            delivery_sec = self._read_experiment_marks().get("last_delivery_sec")
            metrics["final_delivery_time"] = (
                self._current_ros_time_sec() if delivery_sec is None else delivery_sec
            )
            self._append_result_log(
                "INFO",
                "Result metric recorded: final_delivery_time at %.3f (%s)"
                % (metrics["final_delivery_time"], reason),
            )
        for namespace in self._active_namespaces:
            self._log_robot_info(namespace, "Experiment trial finished: %s" % reason)
            self._set_robot_mission_state(namespace, "COMPLETED", reason)
        # 자기 몫 주문을 먼저 끝내고 이미 귀가해 COMPLETED 이던 로봇은 위 호출이
        # (previous_state == state) 로 조기 return 해 리포트를 다시 쓰지 않는다. 그러면
        # total_time_sec 이 그 로봇의 홈 도착 기준으로 남아 회차 정의와 어긋나므로
        # 여기서 한 번 더 강제로 기록한다.
        self._write_result_report()

    # === Phase 2: 멀티오더 공유 큐 (order_status.json, fcntl 파일락) ===
    def _init_order_status(self) -> None:
        """order_status.json 이 없으면 order_list 로 초기화(all idle). O_EXCL 로 원자적
        생성 → 두 인스턴스가 동시에 떠도 하나만 초기화한다(다른 하나는 유지)."""
        if not self._order_list:
            return
        directory = os.path.dirname(self.order_status_file)
        if directory:
            os.makedirs(directory, exist_ok=True)
        try:
            fd = os.open(self.order_status_file, os.O_CREAT | os.O_EXCL | os.O_WRONLY)
        except FileExistsError:
            return  # 다른 인스턴스가 이미 초기화함
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                init = {t: {"status": "idle", "owner": None} for t in self._order_list}
                json.dump(init, handle)
            self.get_logger().info(
                "Initialized order_status.json with %d order(s)." % len(self._order_list)
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to init order_status: %s" % exc)

    def _reserve_next_order(self):
        """idle 주문 1개를 원자적으로 예약(fcntl 파일락). 성공 시 target prim, 없으면 None."""
        if not self._order_list:
            return None
        try:
            with open(self.order_status_file, "r+", encoding="utf-8") as handle:
                fcntl.flock(handle, fcntl.LOCK_EX)
                try:
                    status = json.load(handle)
                except (json.JSONDecodeError, ValueError):
                    status = {}
                # order_list 순서대로 첫 idle 주문 예약. 파일락으로 두 AMR 이 순차
                # 예약 → 먼저 잡은 AMR 이 order_list[0], 다음 AMR 이 order_list[1] →
                # 주문 순서대로 좌/우 공간 분리(예 B 좌 / H 우)로 시작 충돌을 줄인다.
                chosen = None
                for target in self._order_list:
                    entry = status.get(target)
                    if entry is None or entry.get("status") == "idle":
                        chosen = target
                        break
                if chosen is not None:
                    status[chosen] = {
                        "status": "reserved",
                        "owner": self.robot_namespace,
                    }
                    handle.seek(0)
                    handle.truncate()
                    json.dump(status, handle)
                    # 락 해제 전 flush 필수 — 사유는 _update_experiment_marks 주석 참고.
                    # 여기서 유실되면 두 로봇이 같은 주문을 예약한다.
                    handle.flush()
                    os.fsync(handle.fileno())
                fcntl.flock(handle, fcntl.LOCK_UN)
                return chosen
        except FileNotFoundError:
            return None
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to reserve next order: %s" % exc)
            return None

    def _compute_my_assigned_order(self):
        """거리-그리디 배정으로 이 인스턴스 로봇(robot_namespace)에 배정된 주문을 반환.

        order_list 순서로 각 주문을 '남은 로봇 중 blocker 에 가장 가까운 로봇'에 배정하며
        그 로봇을 소진한다. 모든 인스턴스가 동일한 전체 로봇 초기좌표(_all_robots)로 같은
        계산을 하므로 결정적 → 락 레이스 없이 정확히 한 대만 각 주문을 가져간다. 이 로봇에
        배정된 주문이 없으면(로봇 수 > 주문 수) None.
        """
        if not self._order_list:
            return None
        if not self.robot_namespace or len(self._all_robots) <= 1:
            return self._order_list[0]
        remaining = {
            name: robot
            for name, robot in self._all_robots.items()
            if NAV2_NAMESPACE_BY_ROBOT.get(name)
        }
        for target in self._order_list:
            if not remaining:
                break
            blocker_name = blocker_name_from_target(target)
            blocker = self.pallets.get(blocker_name) if blocker_name else None
            if blocker is None:
                continue
            closest_robot, _ = select_closest_robot(remaining, blocker.pose)
            closest_ns = NAV2_NAMESPACE_BY_ROBOT.get(closest_robot.name)
            if closest_ns == self.robot_namespace:
                return target
            remaining.pop(closest_robot.name, None)
        return None

    def _reserve_assigned_order(self):
        """거리-그리디 배정으로 이 로봇에 배정된 주문을 원자적으로 예약. 배정 없음/이미
        예약됨이면 None. 단일 인스턴스(robot_namespace 없음)면 first-come 폴백."""
        if not self.robot_namespace or len(self._all_robots) <= 1:
            return self._reserve_next_order()
        my_target = self._compute_my_assigned_order()
        if my_target is None:
            return None
        return self._reserve_specific_order(my_target)

    def _reserve_specific_order(self, target):
        """지정 주문을 원자적으로 예약(idle 일 때만, fcntl 파일락). 성공 시 target, 아니면 None."""
        if not self._order_list:
            return None
        try:
            with open(self.order_status_file, "r+", encoding="utf-8") as handle:
                fcntl.flock(handle, fcntl.LOCK_EX)
                try:
                    status = json.load(handle)
                except (json.JSONDecodeError, ValueError):
                    status = {}
                entry = status.get(target)
                reserved = None
                if entry is None or entry.get("status") == "idle":
                    status[target] = {
                        "status": "reserved",
                        "owner": self.robot_namespace,
                    }
                    handle.seek(0)
                    handle.truncate()
                    json.dump(status, handle)
                    # 락 해제 전 flush 필수 — 사유는 _update_experiment_marks 주석 참고.
                    handle.flush()
                    os.fsync(handle.fileno())
                    reserved = target
                fcntl.flock(handle, fcntl.LOCK_UN)
                return reserved
        except FileNotFoundError:
            return None
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to reserve assigned order: %s" % exc)
            return None

    def _is_closest_robot_for(self, target_name) -> bool:
        """이 인스턴스의 로봇이 주문(blocker)에 가장 가까운 로봇인지. 독립 2대 모드가
        아니거나(단일 인스턴스) 정보 부족이면 True(예약 시도)."""
        if not self.robot_namespace or len(self._all_robots) <= 1:
            return True
        blocker_name = blocker_name_from_target(target_name)
        blocker = self.pallets.get(blocker_name) if blocker_name else None
        if blocker is None:
            return True
        closest_robot, _ = select_closest_robot(self._all_robots, blocker.pose)
        return NAV2_NAMESPACE_BY_ROBOT.get(closest_robot.name) == self.robot_namespace

    def _mark_order_status(self, target, new_status) -> None:
        """주문 상태를 원자적으로 갱신(파일락). in_progress/done 등."""
        if not self._order_list or not target:
            return
        try:
            with open(self.order_status_file, "r+", encoding="utf-8") as handle:
                fcntl.flock(handle, fcntl.LOCK_EX)
                try:
                    status = json.load(handle)
                except (json.JSONDecodeError, ValueError):
                    status = {}
                entry = status.get(target, {"status": "idle", "owner": None})
                entry["status"] = new_status
                if new_status == "idle":
                    entry["owner"] = None
                status[target] = entry
                handle.seek(0)
                handle.truncate()
                json.dump(status, handle)
                # 락 해제 전 flush 필수 — 사유는 _update_experiment_marks 주석 참고.
                handle.flush()
                os.fsync(handle.fileno())
                fcntl.flock(handle, fcntl.LOCK_UN)
        except FileNotFoundError:
            pass
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to mark order status: %s" % exc)

    # === 회차 전역 마크 (experiment_marks.json, fcntl 파일락) ===
    # 두 플래너 인스턴스는 별도 프로세스라 "첫 AMR 이 움직인 시각"과 "마지막 팔레트가
    # PackingStation 에서 사라진 시각"을 서로 알 수 없다. order_status.json 과 동일한
    # 파일락 IPC 로 이 두 시각 + 배달 카운트를 공유한다.
    def _init_experiment_marks(self) -> None:
        """없으면 O_EXCL 로 원자 생성(두 인스턴스가 동시에 떠도 하나만 생성)."""
        if not self._order_list:
            return
        directory = os.path.dirname(self.experiment_marks_file)
        if directory:
            os.makedirs(directory, exist_ok=True)
        try:
            fd = os.open(
                self.experiment_marks_file, os.O_CREAT | os.O_EXCL | os.O_WRONLY
            )
        except FileExistsError:
            return  # 다른 인스턴스가 이미 초기화함
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as handle:
                json.dump(
                    {
                        "trial_seq": self._current_trial_seq,
                        "first_move_start_sec": None,
                        "last_delivery_sec": None,
                        "delivered_count": 0,
                        "order_total": len(self._order_list),
                        "all_delivered": False,
                    },
                    handle,
                )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to init experiment marks: %s" % exc)

    def _read_experiment_marks(self) -> dict:
        try:
            with open(self.experiment_marks_file, "r", encoding="utf-8") as handle:
                data = json.load(handle)
            return data if isinstance(data, dict) else {}
        except FileNotFoundError:
            return {}
        except Exception:  # noqa: BLE001
            return {}

    def _update_experiment_marks(self, mutate) -> dict:
        """파일락을 잡고 mutate(marks) 로 갱신 후 저장. 갱신된 dict 를 반환."""
        try:
            with open(self.experiment_marks_file, "r+", encoding="utf-8") as handle:
                fcntl.flock(handle, fcntl.LOCK_EX)
                try:
                    try:
                        marks = json.load(handle)
                    except (json.JSONDecodeError, ValueError):
                        marks = {}
                    if not isinstance(marks, dict):
                        marks = {}
                    mutate(marks)
                    handle.seek(0)
                    handle.truncate()
                    json.dump(marks, handle)
                    # ★ 락을 풀기 전에 반드시 flush 한다. json.dump 는 파이썬 버퍼에만
                    # 쓰고, with 블록이 파일을 닫을 때(=락 해제 이후) 비로소 디스크로
                    # 내려간다. flush 없이 풀면 다른 인스턴스가 락을 잡고 **옛 내용**을
                    # 읽어 갱신이 통째로 유실된다(read-modify-write 손실).
                    # 실측: 동시 선점 200회 중 1회, 두 로봇이 같은 복귀 슬롯을 잡았다.
                    # delivered_count 도 같은 경로라 배달 카운트가 새면 회차가 안 끝난다.
                    handle.flush()
                    os.fsync(handle.fileno())
                finally:
                    fcntl.flock(handle, fcntl.LOCK_UN)
                return marks
        except FileNotFoundError:
            return {}
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to update experiment marks: %s" % exc)
            return {}

    def _sync_marks_trial_seq(self) -> bool:
        """marks 의 trial_seq 가 낡았으면 이번 회차 구조로 재초기화한다. 고쳤으면 True.

        ★ 2026-08-14: 두 플래너 인스턴스는 별개 프로세스라 /experiment/trial_seq 를
        각자 구독하고 **수신 시점이 다르다**. marks 파일은 O_CREAT|O_EXCL 로 먼저 만든
        쪽이 자기 _current_trial_seq 를 박아 넣는데, 주문이 배정되지 않은 idle
        인스턴스는 할 일이 없어 리셋 직후 곧바로 여기 도달한다. 그때 새 seq 를 아직
        못 받았으면 **옛 seq 로 파일이 생성**되고, 이후 새 seq 를 받은 인스턴스는
        trial_seq 를 비교하는 모든 게이트(_experiment_finish_step / PackingStation
        선점 / 복귀 슬롯 선점 / home_done)에서 영구히 거부당한다.

        실측(E_02 단일주문 10회): AMR1 이 배달·귀가를 모두 마쳤는데도 회차가 끝나지
        않아 2500 초 타임아웃까지 갔다. 로그에 'Could not claim a PackingStation from
        experiment marks' 와 'Could not claim a return slot' 이 남고 회차가 죽는다.
        10 회 중 3 회가 이 경로였다 — 로봇은 멀쩡했고 집계만 실패했다.

        seq 는 단조 증가하므로 **큰 쪽이 최신**이다. 낡은 marks 를 본 인스턴스가
        현재 회차 구조로 되돌리면 양쪽이 같은 seq 에서 만난다. 락 안에서 처리하므로
        두 인스턴스가 동시에 들어와도 한 번만 재초기화된다.
        """
        if self._current_trial_seq is None or not self._order_list:
            return False
        fixed = {"done": False}

        def mutate(marks):
            seq = marks.get("trial_seq")
            if seq is not None and seq >= self._current_trial_seq:
                return
            marks.clear()
            marks.update(
                {
                    "trial_seq": self._current_trial_seq,
                    "first_move_start_sec": None,
                    "last_delivery_sec": None,
                    "delivered_count": 0,
                    "order_total": len(self._order_list),
                    "all_delivered": False,
                }
            )
            fixed["done"] = True

        self._update_experiment_marks(mutate)
        if fixed["done"]:
            self.get_logger().warning(
                "experiment_marks had a stale trial_seq (the other planner instance "
                "created it before receiving trial %d). Re-initialized for this trial."
                % self._current_trial_seq
            )
        return fixed["done"]

    def _home_slot_priority(self):
        """복귀 주차 슬롯을 '안쪽 먼저' 순서로 반환한다. [(x, y, z), ...]

        안쪽 = y 가 작은 쪽(지도 아래쪽). Map01 의 두 초기위치는 (7,-8)/(7,-10) 이고,
        (7,-10) 이 지도 아래 경계에 2.15 m 로 더 가깝다(= 나중에 들어가기 불리한 자리).
        먼저 복귀 가능해진 AMR 이 이 안쪽 자리를 가져가고, 나중 AMR 이 바깥쪽을 쓴다.

        두 플래너 인스턴스는 별도 프로세스지만 같은 robot_structure 파일을 읽으므로
        이 목록은 양쪽에서 동일하게 계산된다(선점 결과만 marks 로 공유하면 된다).

        ★ 2026-08-04: `self.robots` 가 아니라 `self._all_robots` 를 쓴다. `self.robots`
        는 robot_namespace 가 지정된 2인스턴스 모드에서 **자기 로봇 1대로 축소**되므로
        (__init__ 의 필터), 여기서 쓰면 slots 길이가 1 이 되어 _claim_home_pose 의
        `len(slots) < 2` 가드에 항상 걸린다. 그 결과 선착순 배정이 통째로 죽고 모두
        자기 초기위치로만 귀가했다(실측: trial_*.json 24 회차 전부 home_claims 없음).
        _compute_my_assigned_order 가 거리배정에 _all_robots 를 쓰는 것과 같은 이유다.
        """
        slots = [
            (robot.pose.x, robot.pose.y, robot.pose.z)
            for _, robot in sorted(self._all_robots.items())
        ]
        slots.sort(key=lambda p: p[1])   # y 오름차순 = 안쪽 먼저
        return slots

    def _claim_home_pose(self, namespace: str, fallback, prefer=None):
        """복귀 슬롯을 선착순으로 선점한다. 이미 선점했으면 그 자리를 그대로 돌려준다.

        두 인스턴스가 동시에 귀가를 시작해도 fcntl 락 안에서 배정되므로 같은 자리를
        두 대가 잡는 일은 없다. 슬롯을 못 잡으면(로봇이 1대뿐이거나 marks 파일이
        없는 단독 실행) 자기 초기위치(fallback)로 돌아간다.
        회차 리셋 때 runner 가 experiment_marks.json 을 지우므로 배정도 함께 초기화된다.

        prefer 를 주면 그 자리를 **우선** 시도한다(없으면 선착순 순서 그대로).
        주문을 못 받아 idle 인 인스턴스가 자기가 서 있는 자리를 그대로 잡는 데 쓴다 —
        기본 순서(y 오름차순)를 그대로 쓰면 idle 로봇이 (7,−10) 을 선점해 버려서,
        일하던 로봇이 **idle 로봇이 서 있는 자리**로 배정되어 그대로 들이받는다.
        """
        slots = self._home_slot_priority()
        if len(slots) < 2:
            return fallback

        def same_slot(a, b) -> bool:
            # robot_structure 파싱값과 JSON round-trip 값을 비교하므로 허용오차를 둔다.
            return abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) < 1e-6

        order = slots
        if prefer is not None:
            preferred = (prefer.x, prefer.y, prefer.z)
            order = [s for s in slots if same_slot(s, preferred)] + [
                s for s in slots if not same_slot(s, preferred)
            ]

        seq = self._current_trial_seq

        def mutate(marks):
            # 러너가 marks 를 지운 직후 다른 인스턴스가 **새 회차용으로** 재생성한
            # 파일일 수 있다. 그런 파일에 옛 회차의 선점을 섞지 않는다.
            if marks.get("trial_seq") != seq:
                return
            claims = marks.get("home_claims")
            if not isinstance(claims, dict):
                claims = {}
            if namespace not in claims:
                taken = [
                    tuple(v)
                    for v in claims.values()
                    if isinstance(v, (list, tuple)) and len(v) == 3
                ]
                for slot in order:
                    if not any(same_slot(slot, t) for t in taken):
                        claims[namespace] = list(slot)
                        break
            marks["home_claims"] = claims

        marks = self._update_experiment_marks(mutate)
        claimed = None
        if isinstance(marks, dict):
            claims = marks.get("home_claims")
            if isinstance(claims, dict):
                claimed = claims.get(namespace)
        if not (isinstance(claimed, (list, tuple)) and len(claimed) == 3):
            self._log_robot_warning(
                namespace,
                "Could not claim a return slot from experiment marks; falling back to "
                "this robot's own initial position (%.3f, %.3f)."
                % (fallback.x, fallback.y),
            )
            return fallback
        return Pose3D(float(claimed[0]), float(claimed[1]), float(claimed[2]))

    # === 배달지(PackingStation) 선착순 선점 ===
    #
    # 귀가 슬롯과 같은 규칙을 배달지에 그대로 적용한다. 예전에는 launch 의
    # packing_by_namespace 로 로봇마다 배달지를 **정적 고정**했는데, 그러면 도착
    # 순서를 무시하게 되어 교착이 난다: 두 스테이션은 x 가 같고(−9.057) y 만 4.11 m
    # 차이인데, 모든 팔레트 라인이 y ≥ −2.35 로 두 스테이션보다 북쪽이라 로봇은 항상
    # 북쪽에서 서쪽 벽을 따라 내려온다. 즉 **남쪽 _01 로 가려면 북쪽 _02 앞을 반드시
    # 지나야 한다**. _02 에 상대가 이미 서 있으면 _01 행 로봇이 막힌다.
    # 선착순 + 안쪽 우선이면 먼저 가는 로봇이 안쪽까지 들어가고 나중 로봇이 바깥에
    # 멈추므로, 뒤 로봇이 앞 로봇을 지나칠 일이 없다.
    #
    # 귀가와 다른 점은 **해제가 있다**는 것이다. 멀티오더에서 한 로봇이 여러 번
    # 배달하러 가므로, 배달을 마치고 스테이션을 물리적으로 벗어나면 선점을 풀어
    # 다음 배달 때 새로 잡게 한다(_check_packing_release).

    def _packing_slot_priority(self):
        """배달지 후보를 '안쪽 먼저' 순서로 반환한다. [(x, y, z), ...]

        안쪽 = y 가 작은 쪽. Map01 은 PackingStation_01 (−9.057, −11.017) 이 지도
        아래 경계에 1.16 m 로 더 가까운 안쪽이고, _02 (−9.057, −6.909) 가 바깥이다.
        _home_slot_priority 와 동일한 정렬 규칙이다.

        후보가 2개 미만이면 빈 리스트를 준다 → 호출부가 기존 단일 스테이션 경로
        (_compute_packing_station_pose)로 그대로 떨어진다.
        """
        prims = load_named_prims_by_prefix(
            self.prim_structure_file, self.packing_station_prim_prefix
        )
        if len(prims) < 2:
            return []
        slots = [(pose.x, pose.y, pose.z) for _, pose in sorted(prims.items())]
        slots.sort(key=lambda p: p[1])   # y 오름차순 = 안쪽 먼저
        return slots

    def _packing_station_label(self, pose) -> str:
        """좌표에 해당하는 배달지 prim 이름. 로그로 배정을 확인하려고 쓴다."""
        prims = load_named_prims_by_prefix(
            self.prim_structure_file, self.packing_station_prim_prefix
        )
        for prim_path, prim_pose in sorted(prims.items()):
            if (
                abs(prim_pose.x - pose.x) < 1e-6
                and abs(prim_pose.y - pose.y) < 1e-6
            ):
                return prim_path
        return "configured coordinates"

    def _claim_packing_station(self, namespace: str, fallback):
        """배달지를 선착순으로 선점한다. 이미 선점 중이면 그 자리를 그대로 돌려준다.

        _claim_home_pose 와 같은 구조 — fcntl 락 안에서 marks["packing_claims"] 를
        갱신하므로 두 인스턴스가 같은 자리를 잡는 일은 없다. 후보가 1개뿐이거나
        선점에 실패하면 fallback(= _compute_packing_station_pose 결과)을 쓴다.
        """
        slots = self._packing_slot_priority()
        if len(slots) < 2:
            return fallback

        def same_slot(a, b) -> bool:
            # prim_structure 파싱값과 JSON round-trip 값을 비교하므로 허용오차를 둔다.
            return abs(a[0] - b[0]) < 1e-6 and abs(a[1] - b[1]) < 1e-6

        seq = self._current_trial_seq

        def mutate(marks):
            # 러너가 marks 를 지운 직후 다른 인스턴스가 새 회차용으로 재생성한 파일일
            # 수 있다. 그런 파일에 옛 회차의 선점을 섞지 않는다.
            if marks.get("trial_seq") != seq:
                return
            claims = marks.get("packing_claims")
            if not isinstance(claims, dict):
                claims = {}
            if namespace not in claims:
                taken = [
                    tuple(v)
                    for key, v in claims.items()
                    if key != namespace
                    and isinstance(v, (list, tuple))
                    and len(v) == 3
                ]
                for slot in slots:
                    if not any(same_slot(slot, t) for t in taken):
                        claims[namespace] = list(slot)
                        break
            marks["packing_claims"] = claims

        marks = self._update_experiment_marks(mutate)
        claimed = None
        if isinstance(marks, dict):
            claims = marks.get("packing_claims")
            if isinstance(claims, dict):
                claimed = claims.get(namespace)
        if not (isinstance(claimed, (list, tuple)) and len(claimed) == 3):
            self._log_robot_warning(
                namespace,
                "Could not claim a PackingStation from experiment marks; falling back "
                "to the configured station (%.3f, %.3f)." % (fallback.x, fallback.y),
            )
            return fallback
        return Pose3D(float(claimed[0]), float(claimed[1]), float(claimed[2]))

    def _release_packing_station(self, namespace: str) -> None:
        """배달지 선점을 푼다. 멱등(이미 없으면 아무것도 안 함)."""

        def mutate(marks):
            claims = marks.get("packing_claims")
            if isinstance(claims, dict) and namespace in claims:
                claims.pop(namespace, None)
                marks["packing_claims"] = claims

        self._update_experiment_marks(mutate)

    def _check_packing_release(self) -> None:
        """배달지에서 충분히 벗어났으면 선점을 푼다. _coordination_step 이 매 틱 호출.

        180° 회전이 끝난 **직후**에 풀면 안 된다 — 그 시점 로봇은 아직 스테이션 위에
        서 있어서, 상대가 곧바로 진입하면 그대로 들이받는다. 그래서 귀가 도착 판정
        (_check_home_arrival_fallback)과 같은 방식으로 AMCL 거리를 보고, 실제로
        packing_release_distance_m 이상 떨어진 뒤에 푼다.
        """
        namespace = self.robot_namespace
        if not namespace:
            return
        claims = self._read_experiment_marks().get("packing_claims")
        if not isinstance(claims, dict):
            return
        claimed = claims.get(namespace)
        if not (isinstance(claimed, (list, tuple)) and len(claimed) == 3):
            return
        pose = self._latest_amcl_pose_by_namespace.get(namespace)
        if pose is None:
            return
        # 아직 배달하러 가는 중이면 당연히 멀리 있다. MOVING_TO_PACKING 과 packing
        # 후처리 상태에서는 절대 풀지 않는다.
        state = self._get_robot_mission_state(namespace)
        if state in (
            "MOVING_TO_PACKING",
            "PACKING_FINALIZING",
            "PACKING_LIFTDOWN",
            "PACKING_TURN_180",
        ):
            return
        distance = math.hypot(pose[0] - float(claimed[0]), pose[1] - float(claimed[1]))
        if distance < self.packing_release_distance_m:
            return
        self._release_packing_station(namespace)
        self._log_robot_info(
            namespace,
            "Released the claimed PackingStation (%.3f, %.3f) after moving %.2f m away "
            "(>= %.2f m). It is free for the other AMR now."
            % (
                float(claimed[0]),
                float(claimed[1]),
                distance,
                self.packing_release_distance_m,
            ),
        )

    # === 귀가 완료 공유 (experiment_marks: home_roster / home_done) ===
    #
    # 회차 종료가 '전량 배달' 에서 '전량 배달 + 전원 귀가' 로 바뀌면서, 한 인스턴스가
    # 상대의 귀가 여부를 알아야 한다. 플래너는 상대의 토픽을 구독하지 않으므로
    # (자기 namespace 만 구독) 기존 marks 파일락 IPC 를 그대로 쓴다.
    #   home_roster: ["iw_hub_ros", ...]  이번 회차에 실제로 뜬 인스턴스 명부
    #   home_done:   {ns: {"sec": float, "reason": str}}  귀가(또는 idle 확정) 기록
    # roster 를 쓰는 이유: len(_all_robots) 로 판정하면 인스턴스가 1개만 뜬 단독 실행에서
    # 게이트가 영원히 안 열린다. roster 는 '실제로 존재하는 인스턴스' 만 담는다.

    def _register_home_roster(self) -> None:
        """이번 회차 명부에 자기 namespace 를 올린다. 회차마다 bootstrap 에서 호출."""
        namespace = self.robot_namespace
        if not namespace:
            return   # 단독(비네임스페이스) 실행 — 게이트를 쓰지 않는다.
        seq = self._current_trial_seq

        def mutate(marks):
            if marks.get("trial_seq") != seq:
                return
            roster = marks.get("home_roster")
            if not isinstance(roster, list):
                roster = []
            if namespace not in roster:
                roster.append(namespace)
            marks["home_roster"] = roster

        self._update_experiment_marks(mutate)

    def _mark_home_done(self, reason: str) -> None:
        """이 인스턴스의 귀가 완료를 공유 마크에 남긴다(멱등).

        먼저 로컬 사실을 세워 두고 marks 쓰기를 시도한다. 쓰기가 실패해도(러너가
        파일을 지운 창) _reassert_home_done 이 매 틱 다시 시도한다.
        """
        namespace = self.robot_namespace
        if not namespace:
            return
        if self._home_local_done_sec is None:
            self._home_local_done_sec = self._current_ros_time_sec()
            self._log_robot_info(
                namespace, "Home return recorded (%s)." % reason
            )
        seq = self._current_trial_seq
        done_sec = self._home_local_done_sec

        def mutate(marks):
            if marks.get("trial_seq") != seq:
                return
            done = marks.get("home_done")
            if not isinstance(done, dict):
                done = {}
            if namespace not in done:   # 멱등 — 먼저 쓴 값을 덮지 않는다.
                done[namespace] = {"sec": round(done_sec, 3), "reason": reason}
            marks["home_done"] = done

        marks = self._update_experiment_marks(mutate)
        if isinstance(marks, dict):
            done = marks.get("home_done")
            if isinstance(done, dict) and namespace in done:
                self._home_marked_seq = seq

    def _reassert_home_done(self, marks: dict) -> None:
        """로컬은 귀가 완료인데 marks 에 안 실렸으면 다시 쓴다.

        러너가 marks 를 지운 직후 창에서 _update_experiment_marks 가 FileNotFoundError
        로 조용히 실패하는 경로를 덮는다. 멱등이라 매 틱 불려도 안전하다.
        """
        if self._home_local_done_sec is None:
            return
        if self._home_marked_seq == self._current_trial_seq:
            return
        done = marks.get("home_done")
        if isinstance(done, dict) and self.robot_namespace in done:
            self._home_marked_seq = self._current_trial_seq
            return
        self._mark_home_done("re-assert after a failed marks write")

    def _home_gate_open(self, marks: dict) -> bool:
        """회차를 끝내도 되는가 = 명부의 모든 인스턴스가 귀가를 마쳤는가.

        roster 가 비어 있으면(단독 실행/네임스페이스 없음) 게이트를 쓰지 않는다 —
        기존 동작(전량 배달 즉시 종료)으로 되돌아간다.
        """
        roster = marks.get("home_roster")
        if not isinstance(roster, list) or not roster:
            return True
        done = marks.get("home_done")
        if not isinstance(done, dict):
            done = {}
        return all(ns in done for ns in roster)

    def _home_gate_timed_out(self, marks: dict) -> bool:
        """귀가 대기 상한을 넘었는가. 기준은 marks 의 마지막 배달 시각.

        두 인스턴스가 **같은 기준값**을 읽으므로 동시에 같은 판정을 한다. 로컬 now()
        기준으로 만들면 한쪽만 포기해 다른 쪽이 영원히 기다린다.
        """
        if self.home_return_timeout_sec <= 0.0:
            return False
        last_delivery = marks.get("last_delivery_sec")
        if not isinstance(last_delivery, (int, float)):
            return False
        return (
            self._current_ros_time_sec() - float(last_delivery)
        ) > self.home_return_timeout_sec

    def _check_home_arrival_fallback(self) -> None:
        """Nav2 결과를 못 받아도 실제로 슬롯에 서 있으면 도착으로 인정한다.

        귀가 도착 판정이 Nav2 액션 결과에만 걸려 있으면, goal 이 ABORT 되거나 결과가
        유실됐을 때 회차가 타임아웃까지 매달린다. MOVING_HOME 인 동안 선점한 슬롯
        근처에 home_arrival_settle_sec 동안 머물면 도착으로 처리한다.
        """
        namespace = self.robot_namespace
        if not namespace or self._home_local_done_sec is not None:
            return
        if self._get_robot_mission_state(namespace) != "MOVING_HOME":
            self._home_close_since = None
            return
        claims = self._read_experiment_marks().get("home_claims")
        if not isinstance(claims, dict):
            return
        claimed = claims.get(namespace)
        if not (isinstance(claimed, (list, tuple)) and len(claimed) == 3):
            return
        pose = self._latest_amcl_pose_by_namespace.get(namespace)
        if pose is None:
            self._home_close_since = None
            return
        distance = math.hypot(pose[0] - float(claimed[0]), pose[1] - float(claimed[1]))
        now = self.get_clock().now()
        if distance > self.home_arrival_tolerance_m:
            self._home_close_since = None
            return
        if self._home_close_since is None:
            self._home_close_since = now
            return
        if (now - self._home_close_since).nanoseconds / 1e9 < self.home_arrival_settle_sec:
            return
        # 도착 확정 — 살아 있는 Nav2 goal 을 정리하고 COMPLETED 로 넘긴다.
        active_context = self._active_nav_context_by_namespace.get(namespace)
        if active_context is not None:
            goal_handle = active_context.get("goal_handle")
            if goal_handle is not None:
                goal_handle.cancel_goal_async()
            # 뒤늦게 오는 CANCELED 결과를 _handle_nav_result 가 무시하게 한다.
            active_context["planner_manual_handoff"] = True
        self._publish_stop(namespace)
        self._log_robot_info(
            namespace,
            "Home arrival detected by distance: %.3f m from the claimed slot "
            "(%.3f, %.3f) held for %.1fs. Treating it as arrived."
            % (distance, float(claimed[0]), float(claimed[1]), self.home_arrival_settle_sec),
        )
        self._record_result_event(
            "amr1_home_arrival_time", "AMR1 returned to its initial position."
        )
        self._set_robot_mission_state(
            namespace, "COMPLETED", "AMR reached its claimed return slot."
        )
        self._mark_home_done("arrived_by_distance")

    def _mark_first_move_start(self, stamp_sec: float) -> None:
        """전체 시간의 시작점(첫 번째 AMR 이 움직이기 시작한 시각)을 min 갱신."""

        def mutate(marks):
            current = marks.get("first_move_start_sec")
            if current is None or stamp_sec < current:
                marks["first_move_start_sec"] = round(stamp_sec, 3)

        self._update_experiment_marks(mutate)

    def _mark_delivery(self, stamp_sec: float) -> dict:
        """팔레트 하나가 PackingStation 에서 사라진 시점을 기록. 주문 전체가 배달되면
        all_delivered 를 세워 두 인스턴스 모두 회차를 종료하게 한다."""
        total = len(self._order_list)

        def mutate(marks):
            marks["delivered_count"] = int(marks.get("delivered_count", 0) or 0) + 1
            current = marks.get("last_delivery_sec")
            if current is None or stamp_sec > current:
                marks["last_delivery_sec"] = round(stamp_sec, 3)
            order_total = int(marks.get("order_total", total) or total)
            if order_total <= 0:
                order_total = total
            marks["order_total"] = order_total
            if marks["delivered_count"] >= order_total:
                marks["all_delivered"] = True

        return self._update_experiment_marks(mutate)

    def _independent_required_namespaces(self):
        """Namespaces that must be AMCL-ready before an independent mission starts.

        Single order -> just AMR1 (the robot closest to the blocker). Returns an
        empty set if the target/blocker/robots can't be resolved yet, in which case
        the caller falls back to requiring all loaded robots.
        """
        blocker_name = blocker_name_from_target(self.target_pallet)
        blocker = self.pallets.get(blocker_name) if blocker_name else None
        if blocker is None or not self.robots:
            return set()
        amr1_robot, _ = select_closest_robot(self.robots, blocker.pose)
        namespace = NAV2_NAMESPACE_BY_ROBOT.get(amr1_robot.name)
        return {namespace} if namespace else set()

    def _try_start_planning(self) -> None:
        if self._planning_started:
            return

        required_namespaces = {
            namespace
            for robot_name, namespace in NAV2_NAMESPACE_BY_ROBOT.items()
            if robot_name in self.robots
        }

        if self.independent_mode:
            # Independent-parallel: only the robots actually assigned to orders need
            # to be localized. A single order needs just AMR1 (closest to the blocker);
            # an idle second robot that isn't localized must not block mission start.
            active = self._independent_required_namespaces()
            if active:
                required_namespaces = active

        if not required_namespaces:
            self.get_logger().warning(
                "No AMR robots were loaded, so planner startup is skipped."
            )
            self._planning_started = True
            return

        ready_namespaces, waiting_details = self._get_ready_and_waiting_namespaces(
            required_namespaces
        )

        if len(ready_namespaces) != len(required_namespaces):
            self.get_logger().info(
                "Still waiting for AMCL readiness: %s"
                % ", ".join(waiting_details)
            )
            return

        self._planning_started = True
        if self._amcl_wait_timer is not None:
            self._amcl_wait_timer.cancel()
            self._amcl_wait_timer = None
        # 멀티오더에서 이 인스턴스가 예약한 주문이 없으면(주문 수 < 로봇 수) idle 로 남는다.
        # 예약 실패 시 target_pallet 이 비워지므로 여기서 걸러 다른 로봇과 같은 박스로
        # 가는 충돌을 방지한다.
        if self._order_list and not self.target_pallet:
            self.get_logger().info(
                "Multi-order mode: no order reserved for this instance -> staying idle."
            )
            # 안전망: bootstrap 시점에 marks 파일이 아직 없었으면 귀가 완료 표시가
            # 유실됐을 수 있다. 멱등이라 이미 표시됐으면 아무 일도 하지 않는다.
            self._mark_home_done("idle: no order reserved for this instance")
            return
        self.get_logger().info(
            "AMCL localization is ready for all active robots. Starting planner."
        )
        self._plan_blocker_assignment()

    def _get_ready_and_waiting_namespaces(self, required_namespaces):
        ready_namespaces = []
        waiting_details = []
        now = self.get_clock().now()
        for namespace in sorted(required_namespaces):
            msg_count = self._amcl_message_counts.get(namespace, 0)
            if msg_count < self.amcl_ready_min_messages:
                waiting_details.append(
                    "%s(msgs=%d/%d)"
                    % (namespace, msg_count, self.amcl_ready_min_messages)
                )
                continue

            first_msg_time = self._amcl_first_msg_times.get(namespace)
            if first_msg_time is None:
                waiting_details.append("%s(first_msg=missing)" % namespace)
                continue

            settled_sec = (now - first_msg_time).nanoseconds / 1e9
            if settled_sec < self.amcl_ready_settle_sec:
                waiting_details.append(
                    "%s(settle=%.1f/%.1fs)"
                    % (namespace, settled_sec, self.amcl_ready_settle_sec)
                )
                continue

            # 수렴 조건: 시간만으로는 부족하다(위 주석 참조). 공분산이 임계 아래로
            # 내려와야 "자기 위치를 안다"고 볼 수 있다. 값이 아직 없으면 대기.
            if (self.amcl_ready_max_covariance > 0.0
                    and settled_sec < self.amcl_ready_covariance_timeout_sec):
                cov = self._amcl_covariance_by_namespace.get(namespace)
                if cov is None or cov > self.amcl_ready_max_covariance:
                    waiting_details.append(
                        "%s(cov=%s/%.3f)"
                        % (namespace,
                           "none" if cov is None else "%.4f" % cov,
                           self.amcl_ready_max_covariance)
                    )
                    continue

            ready_namespaces.append(namespace)

        return ready_namespaces, waiting_details

    def _plan_blocker_assignment(self) -> None:
        if self.target_pallet not in self.pallets:
            self.get_logger().warning(
                "Target pallet %s was not found in %s"
                % (self.target_pallet, self.prim_structure_file)
            )
            return

        blocker_name = blocker_name_from_target(self.target_pallet)
        if blocker_name is None:
            self.get_logger().warning(
                "Target pallet %s does not follow the *_02 naming rule"
                % self.target_pallet
            )
            return

        blocker = self.pallets.get(blocker_name)
        if blocker is None:
            self.get_logger().warning(
                "Blocker pallet %s was not found in %s"
                % (blocker_name, self.prim_structure_file)
            )
            return

        target = self.pallets[self.target_pallet]
        pre_dock_process = pre_dock_process_from_pair(
            blocker=blocker,
            target=target,
            pre_dock_distance=self.pre_dock_distance,
            axis_tolerance=self.axis_tolerance,
        )
        if pre_dock_process is None:
            self.get_logger().warning(
                "Failed to compute pre-dock process for blocker %s and target %s"
                % (blocker.name, target.name)
            )
            return

        if not self.robots:
            self.get_logger().warning(
                "No AMR prims were found in %s" % self.robot_structure_file
            )
            return

        amr1_robot, distance = select_closest_robot(self.robots, blocker.pose)
        amr1_namespace = NAV2_NAMESPACE_BY_ROBOT.get(amr1_robot.name)
        if not amr1_namespace:
            self.get_logger().warning(
                "No Nav2 namespace mapping was found for robot %s" % amr1_robot.name
            )
            return

        remaining_robots = {
            name: robot
            for name, robot in self.robots.items()
            if name != amr1_robot.name
        }
        if not remaining_robots:
            self.get_logger().warning(
                "Only one AMR is available. AMR2 coordination is skipped."
            )

        target_pre_dock_process = PreDockProcessResult(
            blocker_name=target.name,
            target_name=target.name,
            approach_axis=pre_dock_process.approach_axis,
            approach_sign=pre_dock_process.approach_sign,
            # AMR2 uses the same blocker-based pre_dock as AMR1.
            # Both robots first gather 2 m in front of the blocker pallet.
            pre_dock_pose=pre_dock_process.pre_dock_pose,
            pre_dock_yaw=pre_dock_process.pre_dock_yaw,
        )
        amr2_robot = None
        amr2_namespace = None
        if self.independent_mode:
            # Independent-parallel mode: one order = one robot. AMR1 alone runs
            # the full one_amr_sequence for this order; the second robot stays idle
            # (it only activates when a SECOND order is assigned to it). All v4_2
            # collaboration (gate-wait, stay_zone, replace safety-stop) is bypassed.
            self.get_logger().info(
                "Independent mode: AMR2 collaboration disabled. AMR1 handles the order alone."
            )
        elif remaining_robots:
            amr2_robot, _ = select_closest_robot(
                remaining_robots, pre_dock_process.pre_dock_pose
            )
            amr2_namespace = NAV2_NAMESPACE_BY_ROBOT.get(amr2_robot.name)
            if not amr2_namespace:
                self.get_logger().warning(
                    "No Nav2 namespace mapping was found for AMR2 robot %s" % amr2_robot.name
                )
                amr2_robot = None
        self._mission_state = {
            "blocker": blocker,
            "target": target,
            "amr1_robot": amr1_robot,
            "amr1_namespace": amr1_namespace,
            "amr2_robot": amr2_robot,
            "amr2_namespace": amr2_namespace,
            "blocker_pre_dock_process": pre_dock_process,
            "target_pre_dock_process": target_pre_dock_process,
            "amr2_started": False,
            "amr2_waiting": False,
            "amr2_wait_canceled": False,
            "amr2_wait_gate_triggered": False,
            "amr2_wait_precanceled": False,
            "amr2_at_pre_dock": False,
            "amr2_packing_sent": False,
            "amr1_retreat_complete": False,
            "amr1_departed_pre_dock_with_load": False,
            "amr2_docking_started": False,
            "amr1_retreat_sent": False,
            "amr2_goal_context": None,
            "amr1_goal_context": None,
            "amr1_goal_sent_time": None,
            "amr1_replace_started": False,
            "amr1_replace_waiting_for_clearance": False,
            "amr1_replace_completed": False,
            "relocate": False,
            "one_amr_sequence": "blocker_initial_dig",
            "blocker_wait_drop_pose": None,
            "target_wait_drop_pose": None,
            # 드롭 당시 실제 heading(AMCL yaw). 재픽업 시 동일 자세로 정렬 후 리프트.
            "blocker_wait_drop_heading": None,
            "target_wait_drop_heading": None,
            "amr1_home_sent": False,
            "robot_states": {},
            "result_metrics": self._build_result_metrics(),
        }

        self.get_logger().info("Target pallet: %s" % self.target_pallet)
        # 멀티오더면 order_list 전체를 highlight(재plan 시에도 유지). 단일이면 이번 target.
        if self._order_list:
            self._write_target_visual_command(
                [
                    self.pallets[t].prim_path
                    for t in self._order_list
                    if t in self.pallets
                ]
            )
        else:
            self._write_target_visual_command(target.prim_path)
        self.get_logger().info(
            "Target pallet highlight requested for %s" % target.prim_path
        )
        self.get_logger().info("Blocker pallet: %s" % blocker.name)
        self.get_logger().info("Blocker prim path: %s" % blocker.prim_path)
        self.get_logger().info(
            "Blocker position: (%.3f, %.3f, %.3f)"
            % (blocker.pose.x, blocker.pose.y, blocker.pose.z)
        )
        self.get_logger().info(
            "Assigned robot: %s (distance %.3f m)"
            % (amr1_robot.prim_path, distance)
        )
        if amr2_robot is not None:
            self.get_logger().info(
                "Assigned AMR2: %s -> blocker pre-dock (%.3f, %.3f), hold when first entering %.1f m radius"
                % (
                    amr2_robot.prim_path,
                    target_pre_dock_process.pre_dock_pose.x,
                    target_pre_dock_process.pre_dock_pose.y,
                    self.amr2_wait_trigger_distance,
                )
            )
        self.get_logger().info(
            "Pre-dock process: axis=%s sign=%+d pre_dock=(%.3f, %.3f, %.3f) yaw=%.3f"
            % (
                pre_dock_process.approach_axis,
                pre_dock_process.approach_sign,
                pre_dock_process.pre_dock_pose.x,
                pre_dock_process.pre_dock_pose.y,
                pre_dock_process.pre_dock_pose.z,
                pre_dock_process.pre_dock_yaw,
            )
        )
        self.get_logger().info(
            "Next step: send a Nav2 goal to namespace %s for %s"
            % (amr1_namespace, amr1_robot.prim_path)
        )
        self._set_robot_mission_state(
            amr1_namespace,
            "MOVE_TO_PRE_DOCK",
            "AMR1 is assigned to the shared blocker pre_dock and will move there.",
        )
        if amr2_namespace is not None:
            self._set_robot_mission_state(
                amr2_namespace,
                "WAIT_DELAYED_START",
                "AMR2 is waiting for its delayed start toward the shared blocker pre_dock.",
            )
        self._pending_dispatch = {
            "robot": amr1_robot,
            "namespace": amr1_namespace,
            "blocker": blocker,
            "target": target,
            "pre_dock_process": pre_dock_process,
            "stage": "amr1_pre_dock",
        }
        self._write_result_report()

    def _reset_target_visual_command_file(self) -> None:
        self._write_target_visual_command("")

    def _write_target_visual_command(self, prim_paths) -> None:
        # 단일 prim 또는 리스트 모두 지원. 멀티오더에서는 order_list 전체를 넘겨
        # 모든 주문 파레트를 동시에 노란색 highlight 한다(브리지가 union 처리).
        if isinstance(prim_paths, str):
            prim_paths = [prim_paths] if prim_paths else []
        payload = {
            "target_prim_paths": list(prim_paths),
            "display_color_rgb": [1.0, 1.0, 0.0],
        }
        try:
            target_dir = os.path.dirname(self.target_visual_cmd_file)
            if target_dir:
                os.makedirs(target_dir, exist_ok=True)
            with open(self.target_visual_cmd_file, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to write target visual command file %s: %s"
                % (self.target_visual_cmd_file, exc)
            )

    def _dispatch_pending_goal(self) -> None:
        if self._pending_dispatch is None:
            return

        namespace = self._pending_dispatch["namespace"]
        robot = self._pending_dispatch["robot"]
        pre_dock_process = self._pending_dispatch["pre_dock_process"]

        action_name = f"/{namespace}/navigate_to_pose"
        client = self._nav_clients.get(namespace)
        if client is None:
            client = ActionClient(self, NavigateToPose, action_name)
            self._nav_clients[namespace] = client

        if not client.wait_for_server(timeout_sec=0.1):
            self.get_logger().info(
                "Waiting for Nav2 action server: %s" % action_name
            )
            return

        self._send_nav_goal(self._pending_dispatch)
        self._pending_dispatch = None

    def _clear_costmaps(self, namespace: str) -> None:
        """그 로봇의 global/local costmap 을 비운다 (실패해도 조용히 넘어간다).

        전역 costmap 은 rolling_window 가 아니라, 옮겨진 팔레트 자리나 상대 로봇이
        지나간 자국이 맵에 남는다. raytrace_max_range 밖은 레이트레이스로도 안 지워져
        재시도가 같은 막힌 맵 위에서 반복된다.
        """
        for scope in ("global", "local"):
            srv = f"/{namespace}/{scope}_costmap/clear_entirely_{scope}_costmap"
            client = self._clear_costmap_clients.get(srv)
            if client is None:
                client = self.create_client(ClearEntireCostmap, srv)
                self._clear_costmap_clients[srv] = client
            if not client.service_is_ready():
                continue
            client.call_async(ClearEntireCostmap.Request())

    def _maybe_retry_nav_goal(self, context, status) -> bool:
        """ABORT 된 Nav2 goal 을 costmap 을 비우고 다시 쏜다. 재전송했으면 True.

        ★ 2026-08-10: 예전에는 귀가 goal 만 재시도하고 나머지는 경고만 찍고 방치했다.
        방치된 로봇은 그 자리에 서 있고, AMCL 은 update_min_d(0.02 m) 미만이면 pose 를
        발행하지 않으므로 amcl_pose_guard 가 그 침묵을 발산으로 오해한다. 그래서
        **Nav2 가 길을 못 찾은 회차가 "AMCL diverged" 로 기록**됐다(실측: 트립 5건 중
        4건이 rejected=0, 즉 이상한 pose 는 하나도 없었다).
        """
        # CANCELED 는 플래너가 일부러 끊은 것이다(수동 도킹 전환, 게이트 대기, 안전
        # 정지). 위쪽에서 대부분 걸러지지만 여기서 한 번 더 막아 의도된 취소를 되살리는
        # 일이 없게 한다. 재시도 대상은 Nav2 가 스스로 포기한 ABORT 뿐이다.
        if status != GoalStatus.STATUS_ABORTED:
            return False
        if self._motion_inhibited or self.nav_goal_max_retries <= 0:
            return False
        namespace = context["namespace"]
        stage = context.get("stage", "pre_dock")
        # 귀가는 자체 예산(home_goal_max_retries)과 자체 재전송 경로를 쓴다. 여기서도
        # 재시도하면 예산이 두 겹으로 쌓이고 amr1_home_sent 플래그 관리가 어긋난다.
        if stage == "amr1_return_home":
            return False
        key = (namespace, stage)
        used = self._nav_goal_retries.get(key, 0)
        if used >= self.nav_goal_max_retries:
            self._log_robot_warning(
                namespace,
                "Nav2 goal for %s ABORTed %d time(s) — retry budget exhausted. This robot "
                "is STUCK (not an AMCL divergence)." % (stage, used),
            )
            # ★ 2026-08-10: 예산을 다 쓴 시점에 그 회차는 이미 가망이 없다. 여기서
            # 접지 않으면 러너의 trial_timeout_sec(2500초 = 42분)을 통째로 기다린다.
            # 실측(2026-08-10, 주문 7개 3회): 2회차가 packing goal 3회 소진 뒤 42분을
            # 그냥 흘려보냈다. 20회 실험이면 이것만으로 최악 14시간이다.
            self._trip_nav_stuck(namespace, stage, used)
            return False
        self._nav_goal_retries[key] = used + 1
        if self.nav_goal_retry_clear_costmap:
            self._clear_costmaps(namespace)
        self._log_robot_warning(
            namespace,
            "Nav2 goal for %s ABORTed. Clearing costmaps and resending in %.1fs (%d/%d)."
            % (
                stage,
                self.nav_goal_retry_delay_sec,
                used + 1,
                self.nav_goal_max_retries,
            ),
        )
        self._schedule_nav_goal_retry(key, context)
        return True

    def _trip_nav_stuck(self, namespace: str, stage: str, used: int) -> None:
        """재시도를 다 쓴 회차를 그 자리에서 stuck 으로 접는다 (타임아웃 대기 생략)."""
        if self._nav_stuck_tripped.get(namespace):
            return
        self._nav_stuck_tripped[namespace] = True
        self._publish_stop(namespace)
        self.get_logger().error(
            "Nav2 is STUCK for %s at stage %s (%d retries exhausted). Ending this trial "
            "now instead of waiting for the trial timeout."
            % (namespace, stage, used)
        )
        self._log_robot_warning(
            namespace,
            "Trial ended early: Nav2 could not reach the %s goal after %d retries. "
            "Recorded as stuck." % (stage, used),
        )
        self._write_result_report()

    def _schedule_nav_goal_retry(self, key, context) -> None:
        """지연 후 1회 재전송. 즉시 쏘면 costmap clear 가 반영되기 전이라 또 ABORT 된다."""
        old = self._nav_retry_timers.pop(key, None)
        if old is not None:
            old.cancel()

        # rclpy 에는 one-shot 타이머가 없다. 첫 발화에서 자기 자신을 취소해야 하는데,
        # 딕셔너리에서 pop 한 결과에 의존하면(회차 리셋이 먼저 비운 경우) None 이 나와
        # 취소에 실패하고 2초마다 goal 을 계속 쏘게 된다. 핸들을 클로저에 직접 잡는다.
        holder = {}

        def _fire() -> None:
            timer = holder.get("timer")
            if timer is not None:
                timer.cancel()
            self._nav_retry_timers.pop(key, None)
            # 대기하는 사이 회차가 끊겼을 수 있다(abort 신호/리셋).
            if self._motion_inhibited:
                return
            self._send_nav_goal(context)

        timer = self.create_timer(self.nav_goal_retry_delay_sec, _fire)
        holder["timer"] = timer
        self._nav_retry_timers[key] = timer

    def _send_nav_goal(self, context) -> None:
        # 모든 Nav2 goal 이 지나는 유일한 지점 — 회차가 끊긴 동안은 새 goal 을 막는다.
        if self._motion_inhibited:
            return
        namespace = context["namespace"]
        robot = context["robot"]
        pre_dock_process = context["pre_dock_process"]
        stage = context.get("stage", "pre_dock")
        action_name = f"/{namespace}/navigate_to_pose"
        client = self._nav_clients.get(namespace)
        if client is None:
            client = ActionClient(self, NavigateToPose, action_name)
            self._nav_clients[namespace] = client

        if not client.wait_for_server(timeout_sec=0.5):
            self.get_logger().warning(
                "Nav2 action server is not available for %s" % action_name
            )
            return

        nav_goal_yaw = pre_dock_process.pre_dock_yaw
        if stage.endswith("pre_dock"):
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is not None:
                nav_goal_yaw = current_pose[2]
        self.get_logger().info(
            "Sending %s Nav2 goal to %s for robot %s -> (%.3f, %.3f), yaw=%.3f%s"
            % (
                stage,
                action_name,
                robot.prim_path,
                pre_dock_process.pre_dock_pose.x,
                pre_dock_process.pre_dock_pose.y,
                nav_goal_yaw,
                " (pre_dock yaw alignment disabled)" if stage.endswith("pre_dock") else "",
            )
        )
        stage_to_state = {
            "amr1_pre_dock": "MOVE_TO_PRE_DOCK",
            "amr2_pre_dock": "MOVE_TO_PRE_DOCK",
            "amr2_packing_station": "MOVING_TO_PACKING",
            "one_amr_target_packing_station": "MOVING_TO_PACKING",
            "amr1_return_home": "MOVING_HOME",
            "amr1_replace_pre_dock": "MOVE_TO_RELOCATION",
        }
        if stage in stage_to_state:
            self._set_robot_mission_state(
                namespace,
                stage_to_state[stage],
                "Nav2 is actively moving this AMR during %s." % stage,
            )
        if (
            self._mission_state is not None
            and stage == "amr1_pre_dock"
            and self._mission_state.get("amr1_goal_sent_time") is None
        ):
            self._mission_state["amr1_goal_sent_time"] = self.get_clock().now()
        if stage == "amr1_pre_dock":
            self._record_result_event(
                "amr1_move_start_time",
                "AMR1 Nav2 goal toward the shared pre_dock was sent.",
            )
            # 전체 시간의 시작점은 "첫 번째 AMR"이 움직인 시각이라 두 인스턴스에 걸쳐
            # min 을 잡아야 한다. 공유 마크에 기록한다(이미 더 이른 값이 있으면 유지).
            self._mark_first_move_start(self._current_ros_time_sec())
        if stage in {"amr2_packing_station", "one_amr_target_packing_station"}:
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is not None:
                context["nav_start_pose"] = current_pose
        if self._mission_state is not None and stage == "amr1_pre_dock":
            self._mission_state["amr1_goal_context"] = context
        send_future = client.send_goal_async(
            self._create_nav_goal(
                pre_dock_process.pre_dock_pose.x,
                pre_dock_process.pre_dock_pose.y,
                nav_goal_yaw,
            )
        )
        send_future.add_done_callback(
            lambda future, ctx=context: self._handle_goal_response(
                future, ctx
            )
        )

    def _handle_goal_response(self, future, context) -> None:
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().warning("Pre-dock Nav2 goal was rejected.")
            # 거부도 ABORT 와 같은 결과(로봇이 그 자리에 남음)이므로 같은 재시도를 태운다.
            self._maybe_retry_nav_goal(context, GoalStatus.STATUS_ABORTED)
            return

        self.get_logger().info(
            "%s Nav2 goal accepted."
            % context.get("stage", "pre_dock")
        )
        stage = context.get("stage", "pre_dock")
        context["goal_handle"] = goal_handle
        self._active_nav_context_by_namespace[context["namespace"]] = context
        self._start_nav2_segment(context.get("namespace"))
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(
            lambda result_future, ctx=context: self._handle_nav_result(
                result_future, ctx
            )
        )

    def _handle_nav_result(self, future, context) -> None:
        result = future.result()
        stage = context.get("stage", "pre_dock")
        namespace = context["namespace"]
        active_context = self._active_nav_context_by_namespace.get(namespace)
        if active_context is context:
            self._active_nav_context_by_namespace.pop(namespace, None)
        self._end_nav2_segment(namespace)
        if context.get("planner_manual_handoff") and result.status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info(
                "%s Nav2 goal result arrived after planner switched %s to manual docking. Ignoring canceled result."
                % (stage, namespace)
            )
            return
        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            and stage == "amr2_pre_dock"
            and self._mission_state is not None
            and self._mission_state.get("amr2_wait_canceled")
        ):
            self._mission_state["amr2_wait_canceled"] = False
            self.get_logger().info(
                "AMR2 pre-dock goal was intentionally canceled while AMR2 was holding at its distance gate before pre-dock."
            )
            return

        if (
            result.status != GoalStatus.STATUS_SUCCEEDED
            and stage == "amr1_replace_pre_dock"
            and context.get("planner_safety_stop")
        ):
            self.get_logger().info(
                "AMR1 replace pre-dock goal was intentionally canceled for safety clearance."
            )
            return

        if result.status != GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().warning(
                "%s Nav2 goal failed with status %d"
                % (stage, result.status)
            )
            # ★ 2026-08-04: 귀가 goal 은 실패해도 재시도한다. 예전에는 귀가 실패가
            # 곧 회차 종료라 방치해도 됐지만, 이제는 회차가 전원 귀가를 기다리므로
            # 여기서 포기하면 home_return_timeout_sec 을 통째로 낭비한다.
            # (progress checker 의 movement_time_allowance 25s 로 ABORT 되는 경우가
            # 대표적이다 — 상대 로봇에 잠시 막히기만 해도 걸린다.)
            if (
                stage == "amr1_return_home"
                and self._mission_state is not None
                and self._home_local_done_sec is None
                and self._home_goal_retries < self.home_goal_max_retries
            ):
                current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
                if current_pose is not None:
                    self._home_goal_retries += 1
                    self._mission_state["amr1_home_sent"] = False
                    self._log_robot_info(
                        namespace,
                        "Return-home goal failed (status %d). Retrying (%d/%d)."
                        % (result.status, self._home_goal_retries, self.home_goal_max_retries),
                    )
                    self._send_amr1_home_goal(current_pose)
                    return
            # 귀가 외의 모든 스테이지는 여기서 일반 재시도를 받는다.
            if self._maybe_retry_nav_goal(context, result.status):
                return
            return

        # goal 이 성공했으면 그 스테이지의 재시도 예산을 되돌려 준다. 한 회차에
        # 같은 스테이지를 여러 번(주문마다) 지나므로, 리셋하지 않으면 뒤쪽 주문이
        # 앞쪽 주문에서 쓴 예산 때문에 재시도를 못 받는다.
        self._nav_goal_retries.pop((namespace, stage), None)

        robot = context["robot"]
        blocker = context["blocker"]
        pre_dock_process = context["pre_dock_process"]
        if stage == "amr1_pre_dock":
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                self.get_logger().warning(
                    "No AMCL pose is available for %s, docking phase is skipped."
                    % namespace
                )
                return
            self._maybe_start_amr2()
            self._start_docking_from_current_pose(
                namespace=namespace,
                robot=robot,
                blocker=blocker,
                pre_dock_process=pre_dock_process,
                current_pose=current_pose,
                reason="AMR1 pre-dock goal succeeded",
            )
            return

        if stage == "amr2_pre_dock":
            if self._mission_state is not None:
                self._mission_state["amr2_at_pre_dock"] = True
                self._mission_state["amr2_waiting"] = False
            if self._docking_state is None:
                current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
                if current_pose is None:
                    self.get_logger().warning(
                        "No AMCL pose is available for %s, AMR2 docking is skipped."
                        % namespace
                    )
                    return
                self.get_logger().info(
                    "AMR2 pre-dock reached. Starting target docking."
                )
                self._start_amr2_target_docking(current_pose)
            else:
                self._set_robot_mission_state(
                    namespace,
                    "WAIT_FOR_SLOT",
                    "AMR2 reached the shared pre_dock and is waiting there for the manual docking slot to become free.",
                )
                self.get_logger().info(
                    "AMR2 reached target pre-dock and is waiting there for the manual docking slot to become free."
                )
            return

        if stage == "amr1_stay_zone":
            self.get_logger().info(
                "AMR1 stay_zone Nav2 goal succeeded. AMR2 may resume target docking flow."
            )
            if self._mission_state is not None:
                self._mission_state["amr1_retreat_complete"] = True
            self._maybe_resume_amr2()
            return

        if stage == "amr2_packing_station":
            self.get_logger().info(
                "AMR2 reached PackingStation. Mission completed."
            )
            self._set_robot_mission_state(
                namespace,
                "COMPLETED",
                "AMR2 reached PackingStation and finished its mission.",
            )
            return

        if stage == "one_amr_target_packing_station":
            self.get_logger().info(
                "AMR reached PackingStation. Starting post-sequence: "
                "delete → lift_down → 180 turn → next order/finish."
            )
            if self._mission_state is not None:
                self._mission_state["amr1_replace_completed"] = True
            # packing 도착 후처리 시작(파레트 삭제 + lift_down + 180° 회전). 회전 완료 시
            # 멀티오더면 다음 주문으로 재plan, 없으면 COMPLETED — _packing_turn_step 에서 분기.
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                current_pose = (0.0, 0.0, 0.0)
            self._start_one_amr_packing_post_sequence(namespace, current_pose)
            return

        if stage == "amr1_replace_pre_dock":
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            blocker_pre_dock_process = None if self._mission_state is None else self._mission_state.get("blocker_pre_dock_process")
            target = None if self._mission_state is None else self._mission_state.get("target")
            if current_pose is None or blocker_pre_dock_process is None or target is None:
                self.get_logger().warning(
                    "No AMCL pose or target process is available for %s, AMR1 replacement docking is skipped."
                    % namespace
                )
                return
            self._start_docking_from_current_pose(
                namespace=namespace,
                robot=robot,
                blocker=target,
                pre_dock_process=blocker_pre_dock_process,
                current_pose=current_pose,
                reason="AMR1 reached the shared blocker pre_dock for blocker re-placement",
                lift_target_position=0.0,
                initial_carrying_load=True,
                post_reverse_stage="amr1_return_home",
            )
            return

        if stage == "amr1_return_home":
            self.get_logger().info(
                "AMR1 returned to its initial position. Re-placement flow completed."
            )
            if self._mission_state is not None:
                self._mission_state["amr1_replace_completed"] = True
            self._record_result_event(
                "amr1_home_arrival_time",
                "AMR1 returned to its initial position.",
            )
            self._set_robot_mission_state(
                namespace,
                "COMPLETED",
                "AMR1 returned to its initial position and finished the re-placement mission.",
            )
            # 회차 종료 게이트에 이 로봇의 귀가를 공유한다. _record_result_event 보다
            # 뒤에 둬야 리포트가 다시 쓰일 때 marks 가 이미 갱신돼 있다.
            self._mark_home_done("arrived")
            return

        if stage == "amr1_retreat":
            self.get_logger().info(
                "AMR1 retreat goal succeeded. AMR1 has cleared the pre-dock area."
            )
            if self._mission_state is not None:
                self._mission_state["amr1_retreat_complete"] = True
            self._maybe_resume_amr2()
            return

        if stage == "blocker_entry":
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                self.get_logger().warning(
                    "No AMCL pose is available for %s, reverse phase is skipped."
                    % namespace
                )
                return
            self.get_logger().info(
                "Blocker-entry goal succeeded for %s. Starting lift phase."
                % robot.prim_path
            )
            self._publish_stop(namespace)
            self._docking_state = {
                "phase": "lift",
                "namespace": namespace,
                "robot": robot,
                "blocker": blocker,
                "approach_axis": pre_dock_process.approach_axis,
                "approach_sign": pre_dock_process.approach_sign,
                "start_pose": current_pose,
                "reverse_heading": pre_dock_process.pre_dock_yaw,
                "lift_publish_remaining": self.lift_publish_count,
                "last_lift_publish_time": None,
            }
            return

    def _check_amcl_pose_guard(self) -> None:
        """유효한 AMCL pose 가 일정 시간 끊기면 로봇을 세우고 회차를 발산으로 표시한다.

        콜백의 pose 거부만으로는 부족하다 — 거부하면 플래너가 **옛 pose 를 계속 들고**
        주행을 이어가기 때문이다. 발산이 지속되면 그 위치 정보는 이미 낡았으므로
        멈추는 게 맞다. 멈춘 뒤에는 다음 trial_seq 가 상태를 리셋하고 정상 복구된다.
        """
        if not self.amcl_pose_guard_enabled or self._mission_state is None:
            return
        ns = self.robot_namespace
        if self._amcl_guard_tripped.get(ns):
            self._publish_stop(ns)   # 발동 후에는 계속 정지 유지
            return
        last = self._amcl_last_valid_time.get(ns)
        if last is None:
            return   # 아직 한 번도 못 받음 = 기동 전. 출발 게이트가 담당한다.
        # ★ 2026-08-04: 임무를 마친 로봇은 검사 대상에서 뺀다.
        # AMCL 은 update_min_d(0.02 m) 미만으로 움직이면 필터를 갱신하지 않아
        # /amcl_pose 를 아예 발행하지 않는다. 즉 "정지 = 침묵"이 정상 동작이다.
        # COMPLETED 는 홈에 도착해 회차가 끝난 상태라 정지가 당연한데, 가드는 그
        # 침묵을 발산으로 읽어 **성공한 회차를 실패로 기록**한다.
        # v4_2 실측(2026-08-03 야간, 주문 4개): 두 로봇 모두 COMPLETED 로 홈에 정지한
        # 뒤 트립했고 "AMCL pose rejected" 는 0건 — 이상한 pose 는 하나도 없었다.
        # 타임아웃 상향은 해법이 아니다. 주문 수가 늘면 회차가 길어져 다시 터진다.
        if self._get_robot_mission_state(ns) == "COMPLETED":
            return
        stale = (self.get_clock().now() - last).nanoseconds / 1e9
        if stale < self.amcl_pose_guard_timeout_sec:
            return
        rejected = self._amcl_reject_count.get(ns, 0)
        self._amcl_guard_tripped[ns] = True
        # ★ 2026-08-10: 원인을 구분해 기록한다.
        # rejected == 0 이면 **이상한 pose 가 하나도 없었다**는 뜻이다. pose 가 튄 게
        # 아니라 아예 발행되지 않은 것이고, AMCL 은 update_min_d(0.02 m) 미만으로
        # 움직이면 필터를 갱신하지 않으므로 그 침묵의 원인은 "로봇이 멈춰 있다"이다.
        # 즉 발산이 아니라 stuck 이다(실측 2026-08-08: 트립 5건 중 4건이 rejected=0,
        # 트립 직전 300초간 좌표가 소수점 3자리까지 고정, Nav2 는 Aborting 146회).
        # 둘 다 회차 실패인 건 같지만, 라벨이 틀리면 원인 분석이 통째로 어긋난다.
        self._guard_trip_reason[ns] = "diverged" if rejected > 0 else "stuck"
        self._publish_stop(ns)
        if rejected > 0:
            self.get_logger().error(
                "AMCL pose guard TRIPPED for %s: no valid pose for %.1fs "
                "(%d rejected in a row). AMCL really diverged. Stopping the robot and "
                "marking this trial as diverged." % (ns, stale, rejected)
            )
            self._log_robot_info(
                ns,
                "AMCL pose guard tripped (real divergence, %d rejected) — robot stopped. "
                "This trial is recorded as diverged; the next trial_seq will reset and "
                "recover." % rejected,
            )
        else:
            self.get_logger().error(
                "AMCL pose guard TRIPPED for %s: no valid pose for %.1fs but 0 poses were "
                "rejected — AMCL did NOT diverge. The robot has been standing still (AMCL "
                "publishes nothing below update_min_d). Root cause is upstream: Nav2 gave "
                "up or the lift bridge stalled. Marking this trial as STUCK."
                % (ns, stale)
            )
            self._log_robot_info(
                ns,
                "Guard tripped with 0 rejected poses — this is NOT an AMCL divergence. The "
                "robot stopped moving and AMCL went silent as a result. Recorded as stuck; "
                "check the Nav2 abort log and lift_state.json for the real cause.",
            )
        self._write_result_report()

    def _coordination_step(self) -> None:
        try:
            if self._mission_state is None:
                return
            # 회차가 이미 끝났으면(마지막 팔레트 소멸) 어떤 워치독도 다시 제어를
            # 걸어선 안 된다. 다음 trial_seq 가 상태를 리셋할 때까지 정지 유지.
            if self._experiment_finished_seq == self._current_trial_seq:
                return
            # 회차가 끊긴 상태에서는 어떤 재디스패치도 하지 않는다(다음 trial_seq 가 해제).
            if self._motion_inhibited:
                return

            self._check_amcl_pose_guard()
            # Nav2 결과를 못 받아도 실제로 슬롯에 서 있으면 귀가로 인정한다.
            self._check_home_arrival_fallback()
            # 배달을 끝내고 스테이션을 벗어났으면 선점을 풀어 상대에게 넘긴다.
            self._check_packing_release()
            self._log_pre_dock_tracking_once_per_second()

            amr1_namespace = self._mission_state.get("amr1_namespace")
            if not amr1_namespace:
                return

            amr1_pose = self._latest_amcl_pose_by_namespace.get(amr1_namespace)
            blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
            amr1_goal_context = self._mission_state.get("amr1_goal_context")
            if amr1_pose is None or blocker_pre_dock_process is None:
                return

            if (
                self._docking_state is not None
                and self._docking_state.get("phase") == "one_amr_reverse_move"
                and self._docking_state.get("namespace") == amr1_namespace
                and amr1_namespace in self._manual_control_namespaces
            ):
                self._log_robot_info(
                    amr1_namespace,
                    "Coordination watchdog is re-issuing RETURNING reverse control while one_amr_reverse_move is active.",
                )
                self._one_amr_reverse_move_step(amr1_pose)
                return

            if (
                self._docking_state is not None
                and self._docking_state.get("namespace") == amr1_namespace
                and self._docking_state.get("phase") in {"pre_turn_forward", "stay_align", "target_wait_align", "target_wait_pickup_align"}
                and amr1_namespace in self._manual_control_namespaces
            ):
                phase = self._docking_state.get("phase")
                bootstrap_until = self._docking_state.get("align_bootstrap_until")
                now_sec = self.get_clock().now().nanoseconds / 1e9
                if bootstrap_until is not None and now_sec <= bootstrap_until:
                    self._log_robot_info(
                        amr1_namespace,
                        "Coordination watchdog is re-issuing %s during its %.2fs bootstrap window."
                        % (
                            phase,
                            self.align_bootstrap_duration_sec,
                        ),
                    )
                    if phase == "pre_turn_forward":
                        self._pre_turn_forward_step(amr1_pose)
                    elif phase == "target_wait_pickup_align":
                        self._target_wait_pickup_align_step(amr1_pose)
                    elif phase == "stay_align":
                        self._stay_align_step(amr1_pose)
                    else:
                        self._target_wait_align_step(amr1_pose)
                    return

            blocker_pre_dock_pose = blocker_pre_dock_process.pre_dock_pose
            amr1_dist = math.hypot(
                amr1_pose[0] - blocker_pre_dock_pose.x,
                amr1_pose[1] - blocker_pre_dock_pose.y,
            )

            if (
                self._docking_state is None
                and amr1_dist <= self.pre_dock_position_handoff_tolerance
                and not self._mission_state.get("relocate")
                and amr1_goal_context is not None
                and amr1_goal_context.get("stage") == "amr1_pre_dock"
            ):
                amr1_robot = self._mission_state.get("amr1_robot")
                blocker = self._mission_state.get("blocker")
                if amr1_robot is not None and blocker is not None:
                    goal_handle = amr1_goal_context.get("goal_handle")
                    if goal_handle is not None:
                        goal_handle.cancel_goal_async()
                        amr1_goal_context["planner_manual_handoff"] = True
                    self._publish_stop(amr1_namespace)
                    self.get_logger().info(
                        "AMR1 reached pre-dock position tolerance (distance=%.3f m <= %.3f m). Stopping at pre-dock and switching from Nav2 pre-dock to manual docking."
                        % (
                            amr1_dist,
                            self.pre_dock_position_handoff_tolerance,
                        )
                    )
                    self._start_docking_from_current_pose(
                        namespace=amr1_namespace,
                        robot=amr1_robot,
                        blocker=blocker,
                        pre_dock_process=blocker_pre_dock_process,
                        current_pose=amr1_pose,
                        reason="AMR1 pre-dock position tolerance reached",
                    )
                    return
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                "Unhandled exception in coordination_step: %s\n%s"
                % (exc, traceback.format_exc())
            )
            if self._mission_state is not None and self._mission_state.get("amr1_namespace") is not None:
                self._append_robot_log(
                    self._mission_state["amr1_namespace"],
                    "ERROR",
                    "Unhandled exception in coordination_step: %s\n%s"
                    % (exc, traceback.format_exc()),
                )

    def _maybe_start_amr2(self) -> None:
        if self._mission_state is None:
            return
        if self._mission_state.get("amr2_started"):
            return
        amr1_goal_sent_time = self._mission_state.get("amr1_goal_sent_time")
        if amr1_goal_sent_time is None:
            return
        elapsed = (self.get_clock().now() - amr1_goal_sent_time).nanoseconds / 1e9
        if elapsed < self.amr2_start_delay_sec:
            return

        amr2_robot = self._mission_state.get("amr2_robot")
        amr2_namespace = self._mission_state.get("amr2_namespace")
        target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
        if amr2_robot is None or amr2_namespace is None or target_pre_dock_process is None:
            self.get_logger().info("AMR2 is not available. Continuing with AMR1 only.")
            return

        context = {
            "stage": "amr2_pre_dock",
            "robot": amr2_robot,
            "namespace": amr2_namespace,
            "blocker": self._mission_state["target"],
            "target": self._mission_state["target"],
            "pre_dock_process": target_pre_dock_process,
        }
        self._mission_state["amr2_started"] = True
        self._mission_state["amr2_goal_context"] = context
        self._set_robot_mission_state(
            amr2_namespace,
            "MOVE_TO_PRE_DOCK",
            "AMR2 finished its delayed wait and is moving toward the shared pre_dock.",
        )
        self.get_logger().info(
            "AMR1 started. After %.1fs delay, starting AMR2 toward blocker pre-dock. AMR2 will stop at the first point where its distance to pre-dock becomes %.1f m or less."
            % (self.amr2_start_delay_sec, self.amr2_wait_trigger_distance)
        )
        self._send_nav_goal(context)

    def _maybe_resume_amr2(self) -> None:
        if self._mission_state is None:
            return
        if self._mission_state.get("amr2_docking_started"):
            return

        if self._mission_state.get("amr2_at_pre_dock") and self._docking_state is None:
            amr2_namespace = self._mission_state.get("amr2_namespace")
            current_pose = None if amr2_namespace is None else self._latest_amcl_pose_by_namespace.get(amr2_namespace)
            if current_pose is not None:
                self.get_logger().info(
                    "AMR2 is already at pre-dock and the manual docking slot is free. Starting target docking."
                )
                self._start_amr2_target_docking(current_pose)
            return

        if self._mission_state.get("amr2_waiting"):
            amr2_robot = self._mission_state.get("amr2_robot")
            amr2_namespace = self._mission_state.get("amr2_namespace")
            target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
            if amr2_robot is not None and amr2_namespace is not None and target_pre_dock_process is not None:
                context = {
                    "stage": "amr2_pre_dock",
                    "robot": amr2_robot,
                    "namespace": amr2_namespace,
                    "blocker": self._mission_state["target"],
                    "target": self._mission_state["target"],
                    "pre_dock_process": target_pre_dock_process,
                }
                self.get_logger().info(
                    "AMR1 is clear of blocker pre-dock. Resuming AMR2 from its hold point toward target pre-dock."
                )
                self._mission_state["amr2_waiting"] = False
                self._mission_state["amr2_goal_context"] = context
                self._send_nav_goal(context)

    def _start_amr2_target_docking(self, current_pose: tuple[float, float, float]) -> None:
        if self._mission_state is None or self._mission_state.get("amr2_docking_started"):
            return
        amr2_namespace = self._mission_state.get("amr2_namespace")
        amr2_robot = self._mission_state.get("amr2_robot")
        target = self._mission_state.get("target")
        target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
        if amr2_namespace is None or amr2_robot is None or target is None or target_pre_dock_process is None:
            return
        self._mission_state["amr2_docking_started"] = True
        self._set_robot_mission_state(
            amr2_namespace,
            "DIGGING",
            "AMR2 reached the shared pre_dock and is starting its rotate-forward-lift digging flow.",
        )
        self._log_robot_info(
            amr2_namespace,
            "AMR2 target docking flow: pre_dock -> pre_turn_forward -> dock -> lift_align -> lift -> reverse"
        )
        self._start_docking_from_current_pose(
            namespace=amr2_namespace,
            robot=amr2_robot,
            blocker=target,
            pre_dock_process=target_pre_dock_process,
            current_pose=current_pose,
            reason="AMR2 target pre-dock goal succeeded",
        )

    def _compute_target_pre_dock_pose(
        self,
        pallet,
        approach_axis: str,
        docking_sign: int,
        distance: float,
    ) -> Pose3D:
        if approach_axis == "x":
            return Pose3D(
                pallet.pose.x - (docking_sign * distance),
                pallet.pose.y,
                pallet.pose.z,
            )
        return Pose3D(
            pallet.pose.x,
            pallet.pose.y - (docking_sign * distance),
            pallet.pose.z,
        )

    def _compute_wait_pose_before_pre_dock(
        self,
        pre_dock_pose: Pose3D,
        approach_axis: str,
        reference_robot_pose: Pose3D | None,
        distance_before_pre_dock: float,
    ) -> Pose3D:
        if approach_axis == "x":
            wait_sign = -1 if reference_robot_pose is not None and reference_robot_pose.y < pre_dock_pose.y else 1
            return Pose3D(
                pre_dock_pose.x,
                pre_dock_pose.y + (wait_sign * distance_before_pre_dock),
                pre_dock_pose.z,
            )
        wait_sign = -1 if reference_robot_pose is not None and reference_robot_pose.x < pre_dock_pose.x else 1
        return Pose3D(
            pre_dock_pose.x + (wait_sign * distance_before_pre_dock),
                pre_dock_pose.y,
                pre_dock_pose.z,
            )

    def _compute_amr1_retreat_pose(self, amr1_pose: tuple[float, float, float]) -> tuple[Pose3D, float]:
        mission = self._mission_state
        pre_dock_pose = mission["blocker_pre_dock_process"].pre_dock_pose
        approach_axis = mission["blocker_pre_dock_process"].approach_axis
        packing_pose = self._compute_packing_station_pose()

        if approach_axis == "x":
            positive_candidate = Pose3D(
                pre_dock_pose.x,
                pre_dock_pose.y + self.amr1_retreat_distance,
                pre_dock_pose.z,
            )
            negative_candidate = Pose3D(
                pre_dock_pose.x,
                pre_dock_pose.y - self.amr1_retreat_distance,
                pre_dock_pose.z,
            )
            positive_distance = math.hypot(
                positive_candidate.x - packing_pose.x,
                positive_candidate.y - packing_pose.y,
            )
            negative_distance = math.hypot(
                negative_candidate.x - packing_pose.x,
                negative_candidate.y - packing_pose.y,
            )
            retreat_sign = 1 if positive_distance >= negative_distance else -1
            retreat_pose = positive_candidate if retreat_sign > 0 else negative_candidate
            stay_heading = self._axis_heading("y", -retreat_sign)
        else:
            positive_candidate = Pose3D(
                pre_dock_pose.x + self.amr1_retreat_distance,
                pre_dock_pose.y,
                pre_dock_pose.z,
            )
            negative_candidate = Pose3D(
                pre_dock_pose.x - self.amr1_retreat_distance,
                pre_dock_pose.y,
                pre_dock_pose.z,
            )
            positive_distance = math.hypot(
                positive_candidate.x - packing_pose.x,
                positive_candidate.y - packing_pose.y,
            )
            negative_distance = math.hypot(
                negative_candidate.x - packing_pose.x,
                negative_candidate.y - packing_pose.y,
            )
            retreat_sign = 1 if positive_distance >= negative_distance else -1
            retreat_pose = positive_candidate if retreat_sign > 0 else negative_candidate
            stay_heading = self._axis_heading("x", -retreat_sign)

        return retreat_pose, stay_heading

    def _compute_target_pallet_wait_pose(self) -> tuple[Pose3D, float]:
        retreat_pose, stay_heading = self._compute_amr1_retreat_pose((0.0, 0.0, 0.0))
        mission = self._mission_state
        pre_dock_pose = mission["blocker_pre_dock_process"].pre_dock_pose
        target_wait_pose = Pose3D(
            (2.0 * pre_dock_pose.x) - retreat_pose.x,
            (2.0 * pre_dock_pose.y) - retreat_pose.y,
            pre_dock_pose.z,
        )
        target_wait_heading = self._normalize_angle(stay_heading + math.pi)
        return target_wait_pose, target_wait_heading

    def _compute_blocker_wait_axis_heading(self) -> float:
        blocker_wait_pose, _blocker_wait_heading = self._compute_amr1_retreat_pose((0.0, 0.0, 0.0))
        target_wait_pose, _target_wait_heading = self._compute_target_pallet_wait_pose()
        return math.atan2(
            blocker_wait_pose.y - target_wait_pose.y,
            blocker_wait_pose.x - target_wait_pose.x,
        )

    def _remember_wait_pose_drop_position(
        self,
        key: str,
        current_pose: tuple[float, float, float],
        pallet=None,
    ) -> Pose3D | None:
        if self._mission_state is None:
            return None
        pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        fallback_z = 0.0 if pre_dock_process is None else pre_dock_process.pre_dock_pose.z
        pose = Pose3D(
            current_pose[0],
            current_pose[1],
            fallback_z if pallet is None else pallet.pose.z,
        )
        self._mission_state[key] = pose
        # 드롭 당시 실제 heading(AMCL yaw)도 함께 기억 → 재픽업 시 동일 자세로 정렬.
        # key 예: "blocker_wait_drop_pose" → heading_key "blocker_wait_drop_heading".
        heading_key = key.replace("_pose", "_heading")
        self._mission_state[heading_key] = float(current_pose[2])
        return pose

    def _current_pallet_line(self) -> str | None:
        """현재 주문의 팔레트 라인 문자. "PalletBin_E_02" → "E"."""
        parts = (self.target_pallet or "").split("_")
        if len(parts) < 3:
            return None
        return parts[1].strip().upper() or None

    @staticmethod
    def _pallet_line_of(pallet_name: str) -> str | None:
        """팔레트 이름 → 라인 문자. "PalletBin_E_01" → "E".

        _current_pallet_line 은 '현재 주문'만 보므로, 로드 시점에 전 팔레트를 훑는
        보정에는 쓸 수 없다.
        """
        parts = (pallet_name or "").split("_")
        if len(parts) < 3:
            return None
        return parts[1].strip().upper() or None

    def _apply_pallet_pose_corrections(self, pallets: dict) -> dict:
        """prim_structure 로 읽은 팔레트 좌표에 라인별 보정을 더해 돌려준다.

        이 보정은 **팔레트 좌표 자체**를 옮기므로 pre_dock 계산, 도킹 접근 목표,
        재배치 목표 등 팔레트 pose 를 쓰는 모든 경로에 한 번에 반영된다. 예전에
        Map01_prim_structure.txt 를 직접 고쳐 얻던 효과와 동일하되, main.py 의
        재생성으로 날아가지 않는다.

        재픽업 보정(_repickup_lateral_offset_x)과는 별개다 — 그쪽은 '임시배치했다가
        다시 집을 때'의 목표에만 걸리고, 이쪽은 팔레트의 기준 좌표 자체다.
        """
        lines = [
            str(line).strip().upper()
            for line in (self.get_parameter("pallet_pose_correction_lines").value or [])
            if str(line).strip()
        ]
        if not lines:
            return pallets
        dx = list(self.get_parameter("pallet_pose_correction_x").value or [])
        dy = list(self.get_parameter("pallet_pose_correction_y").value or [])
        if len(dx) != len(lines) or len(dy) != len(lines):
            self.get_logger().error(
                "pallet_pose_correction_* length mismatch: lines=%d x=%d y=%d. "
                "Disabling the pallet pose correction for every line."
                % (len(lines), len(dx), len(dy))
            )
            return pallets

        corrections = {
            line: (float(dx[index]), float(dy[index]))
            for index, line in enumerate(lines)
        }
        corrected = {}
        applied = []
        for name, pallet in pallets.items():
            entry = corrections.get(self._pallet_line_of(name))
            if entry is None or (abs(entry[0]) < 1e-9 and abs(entry[1]) < 1e-9):
                corrected[name] = pallet
                continue
            corrected[name] = PalletSpec(
                name=pallet.name,
                prim_path=pallet.prim_path,
                pose=Pose3D(
                    pallet.pose.x + entry[0],
                    pallet.pose.y + entry[1],
                    pallet.pose.z,
                ),
            )
            applied.append(
                "%s (%.6f, %.6f) -> (%.6f, %.6f)"
                % (
                    name,
                    pallet.pose.x,
                    pallet.pose.y,
                    corrected[name].pose.x,
                    corrected[name].pose.y,
                )
            )
        if applied:
            self.get_logger().info(
                "Pallet pose correction applied to %d pallet(s) on lines %s: %s"
                % (len(applied), ", ".join(sorted(corrections)), "; ".join(applied))
            )
        return corrected

    def _load_repickup_lateral_offsets(self) -> dict:
        """라인 → (blocker_x, target_x) 보정 맵.

        세 파라미터(lines / blocker_x / target_x)를 **인덱스로** 대응시킨다. 길이가
        어긋나면 어느 라인에 어느 값이 걸릴지 보장할 수 없으므로 보정 전체를 끈다 —
        엉뚱한 라인에 반대 부호가 걸려 팔레트를 치는 것보다 안전하다.
        """
        lines = [
            str(line).strip().upper()
            for line in (self.get_parameter("repickup_lateral_offset_lines").value or [])
            if str(line).strip()
        ]
        blocker_x = list(
            self.get_parameter("repickup_lateral_offset_blocker_x").value or []
        )
        target_x = list(
            self.get_parameter("repickup_lateral_offset_target_x").value or []
        )
        if not lines:
            return {}
        if len(blocker_x) != len(lines) or len(target_x) != len(lines):
            self.get_logger().error(
                "repickup_lateral_offset_* length mismatch: lines=%d blocker_x=%d "
                "target_x=%d. Disabling the re-pickup lateral offset for every line."
                % (len(lines), len(blocker_x), len(target_x))
            )
            return {}
        return {
            line: (float(blocker_x[index]), float(target_x[index]))
            for index, line in enumerate(lines)
        }

    def _repickup_lateral_offset_x(self, pallet_key: str) -> float:
        """임시배치 팔레트 재픽업 목표에 더할 월드 x 보정량.

        보정 맵에 없는 라인은 0.0 을 돌려주므로, 지금 정상 동작하는 라인(B/H 등)의
        경로는 전혀 바뀌지 않는다.
        """
        line = self._current_pallet_line()
        entry = None if line is None else self.repickup_lateral_offsets.get(line)
        if entry is None:
            return 0.0
        return entry[0] if pallet_key == "blocker" else entry[1]

    def _get_reacquire_pallet_pose(self, pallet_key: str) -> Pose3D | None:
        if self._mission_state is None:
            return None
        remembered_key = (
            "blocker_wait_drop_pose" if pallet_key == "blocker" else "target_wait_drop_pose"
        )
        remembered_pose = self._mission_state.get(remembered_key)
        if not isinstance(remembered_pose, Pose3D):
            return None
        # target 재픽업 시 base_link forward-shift 보정 (blocker_repickup_forward_offset 대칭).
        offset = (
            self.target_repickup_forward_offset if pallet_key == "target" else 0.0
        )
        heading = self._get_reacquire_pallet_heading(pallet_key)
        if heading is None:
            # 드롭 heading 미기록 → forward 보정은 방향을 모르니 포기하고, 축이 고정된
            # x 편심 보정만 적용한다.
            offset = 0.0
            heading = 0.0
        lateral_x = self._repickup_lateral_offset_x(pallet_key)
        if abs(offset) < 1e-6 and abs(lateral_x) < 1e-6:
            return remembered_pose
        return Pose3D(
            remembered_pose.x + (offset * math.cos(heading)) + lateral_x,
            remembered_pose.y + (offset * math.sin(heading)),
            remembered_pose.z,
        )

    def _get_reacquire_pallet_heading(self, pallet_key: str) -> float | None:
        """재픽업 시 정렬 목표 heading — 드롭 당시 기억해 둔 실제 AMCL yaw.

        None 이면 호출부에서 in-place 정렬을 사실상 no-op(현재 yaw)로 두게 되므로,
        드롭 heading 이 기록돼 있을 때만 유효한 정렬 목표가 된다.
        """
        if self._mission_state is None:
            return None
        heading_key = (
            "blocker_wait_drop_heading"
            if pallet_key == "blocker"
            else "target_wait_drop_heading"
        )
        heading = self._mission_state.get(heading_key)
        if isinstance(heading, (int, float)):
            return float(heading)
        return None

    def _get_blocker_repickup_destination(self, target_heading: float) -> Pose3D | None:
        # 기존 +0.5 m forward push 가 AMR 을 pallet 너머로 보내 충돌을 유발하던 문제 수정.
        # target_pallet 의 _get_reacquire_pallet_pose 와 동일하게 drop pose 자체를 반환.
        # offset 이 필요하면 blocker_repickup_forward_offset 파라미터로 조정.
        if self._mission_state is None:
            return None
        remembered_pose = self._mission_state.get("blocker_wait_drop_pose")
        if isinstance(remembered_pose, Pose3D):
            offset = self.blocker_repickup_forward_offset
            lateral_x = self._repickup_lateral_offset_x("blocker")
            if abs(offset) < 1e-6 and abs(lateral_x) < 1e-6:
                return remembered_pose
            return Pose3D(
                remembered_pose.x + (offset * math.cos(target_heading)) + lateral_x,
                remembered_pose.y + (offset * math.sin(target_heading)),
                remembered_pose.z,
            )
        return None

    def _compute_blocker_pickup_waypoints(
        self,
    ) -> tuple[Pose3D | None, Pose3D | None, float | None]:
        """장애물 재픽업을 2단계 직선 삽입 경로로 계산한다.

        타겟 wait pose 에서 장애물 wait pose 로 대각선 이동할 때 바퀴가 팔레트에
        부딪히지 않도록, 마지막 접근을 "기억된 drop heading 을 향한 직선 삽입"으로
        만든다. 기준점 P = blocker_wait_drop_pose(드롭 당시 base_link pose),
        û = drop heading 단위벡터, d = blocker_repickup_forward_offset(=0.3 m):

        - approach(경유점) = P - d·û  → 팔레트 0.3 m '앞'(아직 도달 전). 여기를
          0.1 m(pre_dock_position_handoff_tolerance) 이내로 통과.
        - insert(삽입점)   = P + d·û  → 팔레트보다 0.3 m 더 '들어간' 최종 지점.

        drop pose/heading 이 아직 기록되지 않았으면 (None, None, None).
        """
        drop_pose = self._get_reacquire_pallet_pose("blocker")  # blocker_wait_drop_pose (+x 편심 보정)
        heading = self._get_reacquire_pallet_heading("blocker")  # blocker_wait_drop_heading
        if drop_pose is None or heading is None:
            return None, None, None
        distance = self.blocker_repickup_forward_offset
        unit_x = math.cos(heading)
        unit_y = math.sin(heading)
        approach_pose = Pose3D(
            drop_pose.x - (distance * unit_x),
            drop_pose.y - (distance * unit_y),
            drop_pose.z,
        )
        insert_pose = Pose3D(
            drop_pose.x + (distance * unit_x),
            drop_pose.y + (distance * unit_y),
            drop_pose.z,
        )
        return approach_pose, insert_pose, heading

    def _compute_packing_station_pose(self) -> Pose3D:
        prim_pose = load_named_prim_pose(
            self.prim_structure_file,
            self.packing_station_prim,
        )
        if prim_pose is not None:
            return prim_pose

        if self.packing_station_prim.endswith("PackingStation"):
            legacy_prim_pose = load_named_prim_pose(
                self.prim_structure_file,
                self.packing_station_prim.replace("PackingStation", "PackingStaion"),
            )
            if legacy_prim_pose is not None:
                return legacy_prim_pose

        self.get_logger().warning(
            "PackingStation prim %s was not found in %s. Falling back to configured coordinates."
            % (self.packing_station_prim, self.prim_structure_file)
        )
        return Pose3D(self.packing_station_x, self.packing_station_y, 0.0)

    def _build_amr1_replace_context(self):
        if self._mission_state is None:
            return None
        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        target = self._mission_state.get("target")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or target is None
            or blocker_pre_dock_process is None
        ):
            return None
        return {
            "stage": "amr1_replace_pre_dock",
            "robot": amr1_robot,
            "namespace": amr1_namespace,
            "blocker": target,
            "target": target,
            "pre_dock_process": blocker_pre_dock_process,
        }

    def _maybe_start_amr1_replace_flow(self) -> None:
        if self._mission_state is None or self._mission_state.get("amr1_replace_started"):
            return
        amr1_namespace = self._mission_state.get("amr1_namespace")
        current_pose = (
            None
            if amr1_namespace is None
            else self._latest_amcl_pose_by_namespace.get(amr1_namespace)
        )
        if current_pose is None:
            return
        self._mission_state["amr1_replace_started"] = True
        self._mission_state["amr1_replace_waiting_for_clearance"] = False
        self._record_result_event(
            "amr1_move_to_relocation_start_time",
            "AMR1 entered MOVE_TO_RELOCATION (manual drive toward shared pre_dock for blocker re-placement).",
        )
        if self._mission_state.get("amr2_namespace") is None:
            self.get_logger().info(
                "Single-AMR mode: AMR1 will now manually drive back to the shared blocker pre_dock so the blocker pallet can be placed into the former target pallet slot."
            )
        else:
            self.get_logger().info(
                "AMR2 is safely clear. AMR1 will now manually drive back to the shared blocker pre_dock so the blocker pallet can be placed into the former target pallet slot."
            )
        self._start_move_to_relocation(current_pose)

    def _maybe_resume_amr1_replace_flow(self) -> None:
        if (
            self._mission_state is None
            or not self._mission_state.get("amr1_replace_started")
            or not self._mission_state.get("amr1_replace_waiting_for_clearance")
        ):
            return
        amr1_namespace = self._mission_state.get("amr1_namespace")
        current_pose = (
            None
            if amr1_namespace is None
            else self._latest_amcl_pose_by_namespace.get(amr1_namespace)
        )
        if current_pose is None:
            return
        self._mission_state["amr1_replace_waiting_for_clearance"] = False
        if self._mission_state.get("amr2_namespace") is None:
            self.get_logger().info(
                "Single-AMR mode: resuming AMR1 manual drive toward the shared blocker pre_dock."
            )
        else:
            self.get_logger().info(
                "AMR2 is safely clear again. Resuming AMR1 manual drive toward the shared blocker pre_dock."
            )
        self._start_move_to_relocation(current_pose)

    def _start_move_to_relocation(self, current_pose: tuple[float, float, float]) -> None:
        if self._mission_state is None:
            return
        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        target = self._mission_state.get("target")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or target is None
            or blocker_pre_dock_process is None
        ):
            return

        active_context = self._active_nav_context_by_namespace.get(amr1_namespace)
        if active_context is not None:
            goal_handle = active_context.get("goal_handle")
            if goal_handle is not None:
                goal_handle.cancel_goal_async()
                active_context["planner_manual_handoff"] = True

        self._manual_control_namespaces.add(amr1_namespace)

        pre_dock_pose = blocker_pre_dock_process.pre_dock_pose
        target_heading = math.atan2(
            pre_dock_pose.y - current_pose[1],
            pre_dock_pose.x - current_pose[0],
        )

        self._set_robot_mission_state(
            amr1_namespace,
            "MOVE_TO_RELOCATION",
            "AMR1 is manually driving from blocker_pallet_wait_pose back to the shared pre_dock with the blocker pallet still raised.",
        )
        self._log_robot_info(
            amr1_namespace,
            "Starting manual move_to_relocation: current=(%.3f, %.3f, %.3f) -> pre_dock=(%.3f, %.3f) target_heading=%.3f"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
                pre_dock_pose.x,
                pre_dock_pose.y,
                target_heading,
            ),
        )
        self._docking_state = {
            "phase": "move_to_relocation",
            "namespace": amr1_namespace,
            "robot": amr1_robot,
            "blocker": target,
            "approach_axis": blocker_pre_dock_process.approach_axis,
            "approach_sign": blocker_pre_dock_process.approach_sign,
            "start_pose": current_pose,
            "pre_dock_pose": pre_dock_pose,
            "target_heading": target_heading,
            "carrying_load": True,
            "post_reverse_stage": "amr1_return_home",
            "lift_target_position": 0.0,
        }
        self._move_to_relocation_step(current_pose)

    def _start_manual_return_to_pre_dock_for_target_dig(
        self, current_pose: tuple[float, float, float]
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        target = self._mission_state.get("target")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or target is None
            or blocker_pre_dock_process is None
        ):
            return

        self._manual_control_namespaces.add(amr1_namespace)
        pre_dock_pose = blocker_pre_dock_process.pre_dock_pose
        travel_heading = math.atan2(
            pre_dock_pose.y - current_pose[1],
            pre_dock_pose.x - current_pose[0],
        )
        self._mission_state["one_amr_sequence"] = "return_for_target_dig"
        self._start_one_amr_manual_move(
            current_pose=current_pose,
            destination_pose=pre_dock_pose,
            target_heading=travel_heading,
            mission_state_name="RETURNING",
            mission_state_message="AMR1 lowered the blocker pallet at blocker_pallet_wait_pose and is moving forward empty to the shared pre_dock for the second digging cycle.",
            sequence="return_for_target_dig",
            carrying_load=False,
            blocker_for_logs=target,
        )

    def _start_loaded_reverse_to_pre_dock_for_relocation(
        self, current_pose: tuple[float, float, float]
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        blocker = self._mission_state.get("blocker")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or blocker is None
            or blocker_pre_dock_process is None
        ):
            return

        pre_dock_pose = blocker_pre_dock_process.pre_dock_pose
        # option A 재픽업 후 로봇은 blocker_wait 에서 이미 pre_dock 방향(= drop heading)을
        # 바라본다. 따라서 pre_dock 으로 '전진'하면 된다 — 후진이면 반대편(위)으로 간다.
        # 도착은 _move_to_relocation_step 이 return_with_blocker_for_relocation 을 처리해
        # RELOCATING 도킹(pre_dock 에서 pre_turn 재정렬)으로 넘긴다.
        travel_heading = math.atan2(
            pre_dock_pose.y - current_pose[1],
            pre_dock_pose.x - current_pose[0],
        )
        self._start_one_amr_manual_move(
            current_pose=current_pose,
            destination_pose=pre_dock_pose,
            target_heading=travel_heading,
            mission_state_name="MOVE_TO_RELOCATION",
            mission_state_message="AMR1 lifted the blocker pallet and is moving forward toward the shared pre_dock before relocation.",
            sequence="return_with_blocker_for_relocation",
            carrying_load=True,
            blocker_for_logs=blocker,
        )

    def _start_relocation_docking_from_shared_pre_dock(
        self, current_pose: tuple[float, float, float]
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        target = self._mission_state.get("target")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or target is None
            or blocker_pre_dock_process is None
        ):
            return

        if not self._mission_state.get("amr1_replace_started"):
            self._mission_state["amr1_replace_started"] = True
            self._mission_state["amr1_replace_waiting_for_clearance"] = False
            self._record_result_event(
                "amr1_move_to_relocation_start_time",
                "AMR1 returned to the shared pre_dock with the blocker pallet and is starting blocker re-placement.",
            )

        self._start_docking_from_current_pose(
            namespace=amr1_namespace,
            robot=amr1_robot,
            blocker=target,
            pre_dock_process=blocker_pre_dock_process,
            current_pose=current_pose,
            reason="AMR1 returned to the shared pre_dock with the blocker pallet after blocker wait-pose pickup",
            lift_target_position=0.0,
            initial_carrying_load=True,
            post_reverse_stage="amr1_return_home",
        )

    def _start_one_amr_manual_move(
        self,
        current_pose: tuple[float, float, float],
        destination_pose: Pose3D,
        target_heading: float,
        mission_state_name: str,
        mission_state_message: str,
        sequence: str,
        carrying_load: bool,
        blocker_for_logs,
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or blocker_pre_dock_process is None
        ):
            return

        self._manual_control_namespaces.add(amr1_namespace)
        self._mission_state["one_amr_sequence"] = sequence
        self._set_robot_mission_state(
            amr1_namespace,
            mission_state_name,
            mission_state_message,
        )
        self._log_robot_info(
            amr1_namespace,
            "Starting one-AMR manual move: current=(%.3f, %.3f, %.3f) -> target=(%.3f, %.3f) heading=%.3f sequence=%s carrying_load=%s"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
                destination_pose.x,
                destination_pose.y,
                target_heading,
                sequence,
                carrying_load,
            ),
        )
        self._docking_state = {
            "phase": "move_to_relocation",
            "namespace": amr1_namespace,
            "robot": amr1_robot,
            "blocker": blocker_for_logs,
            "approach_axis": blocker_pre_dock_process.approach_axis,
            "approach_sign": blocker_pre_dock_process.approach_sign,
            "start_pose": current_pose,
            "pre_dock_pose": destination_pose,
            "target_heading": target_heading,
            "carrying_load": carrying_load,
            "post_reverse_stage": sequence,
            "lift_target_position": self.lift_target_position if not carrying_load else 0.0,
        }
        self._move_to_relocation_step(current_pose)

    def _start_one_amr_manual_move_with_align(
        self,
        current_pose: tuple[float, float, float],
        destination_pose: Pose3D,
        target_heading: float,
        align_phase: str,
        align_state_name: str,
        align_state_message: str,
        move_state_name: str,
        move_state_message: str,
        sequence: str,
        carrying_load: bool,
        blocker_for_logs,
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or blocker_pre_dock_process is None
        ):
            return

        self._manual_control_namespaces.add(amr1_namespace)
        self._mission_state["one_amr_sequence"] = sequence
        self._set_robot_mission_state(
            amr1_namespace,
            align_state_name,
            align_state_message,
        )
        self._log_robot_info(
            amr1_namespace,
            "Starting aligned one-AMR manual move: current=(%.3f, %.3f, %.3f) -> target=(%.3f, %.3f) heading=%.3f sequence=%s carrying_load=%s"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
                destination_pose.x,
                destination_pose.y,
                target_heading,
                sequence,
                carrying_load,
            ),
        )
        self._docking_state = {
            "phase": align_phase,
            "namespace": amr1_namespace,
            "robot": amr1_robot,
            "blocker": blocker_for_logs,
            "approach_axis": blocker_pre_dock_process.approach_axis,
            "approach_sign": blocker_pre_dock_process.approach_sign,
            "start_pose": current_pose,
            "pre_dock_pose": destination_pose,
            "target_heading": target_heading,
            "carrying_load": carrying_load,
            "post_reverse_stage": sequence,
            "lift_target_position": self.lift_target_position if not carrying_load else 0.0,
            "manual_move_state_name": move_state_name,
            "manual_move_state_message": move_state_message,
            "align_bootstrap_until": (self.get_clock().now().nanoseconds / 1e9)
            + self.align_bootstrap_duration_sec,
        }
        self._target_wait_pickup_align_step(current_pose)

    def _start_blocker_repickup_return(self, current_pose, blocker) -> None:
        """블로커 재픽업(옵션 A): pre_dock 으로 전진 복귀 → (도착 후) 180° 정렬 +
        후진으로 포크를 블로커 팔레트 밑에 넣고 lift.

        드롭 때 pre_dock → stay_align → stay_reverse 로 blocker_wait 에 놓은 경로를
        그대로 되짚는다. 전진으로 다가가면 후미(rear) 포크가 팔레트 반대편에 와서
        제대로 안 실리는 문제를 회피한다. 도착 라우팅은 sequence="blocker_repickup_return"
        으로 _move_to_relocation_step 이 처리한다.
        """
        if self._mission_state is None:
            return
        pre_dock_pose = self._mission_state["blocker_pre_dock_process"].pre_dock_pose
        travel_heading = math.atan2(
            pre_dock_pose.y - current_pose[1],
            pre_dock_pose.x - current_pose[0],
        )
        self._start_one_amr_manual_move(
            current_pose=current_pose,
            destination_pose=pre_dock_pose,
            target_heading=travel_heading,
            mission_state_name="RETURNING",
            mission_state_message="AMR1 dropped the target at wait pose and is returning to pre_dock to re-pick the blocker (180deg turn + reverse insertion).",
            sequence="blocker_repickup_return",
            carrying_load=False,
            blocker_for_logs=blocker,
        )

    def _start_one_amr_reverse_move(
        self,
        current_pose: tuple[float, float, float],
        destination_pose: Pose3D,
        target_heading: float,
        mission_state_name: str,
        mission_state_message: str,
        sequence: str,
        blocker_for_logs,
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or blocker_pre_dock_process is None
        ):
            return

        self._manual_control_namespaces.add(amr1_namespace)
        self._mission_state["one_amr_sequence"] = sequence
        self._set_robot_mission_state(
            amr1_namespace,
            mission_state_name,
            mission_state_message,
        )
        self._log_robot_info(
            amr1_namespace,
            "Starting one-AMR reverse move: current=(%.3f, %.3f, %.3f) -> target=(%.3f, %.3f) heading=%.3f sequence=%s"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
                destination_pose.x,
                destination_pose.y,
                target_heading,
                sequence,
            ),
        )
        self._log_robot_info(
            amr1_namespace,
            "Prepared reverse state: sequence=%s start=(%.3f, %.3f, %.3f) destination=(%.3f, %.3f, %.3f) reverse_heading=%.3f"
            % (
                sequence,
                current_pose[0],
                current_pose[1],
                current_pose[2],
                destination_pose.x,
                destination_pose.y,
                destination_pose.z,
                target_heading,
            ),
        )
        self._docking_state = {
            "phase": "one_amr_reverse_move",
            "namespace": amr1_namespace,
            "robot": amr1_robot,
            "blocker": blocker_for_logs,
            "approach_axis": blocker_pre_dock_process.approach_axis,
            "approach_sign": blocker_pre_dock_process.approach_sign,
            "start_pose": current_pose,
            "reverse_destination_pose": destination_pose,
            "reverse_start_pose": current_pose,
            "reverse_target_heading": target_heading,
            "carrying_load": False,
            "post_reverse_stage": sequence,
            "lift_target_position": self.lift_target_position,
        }
        bootstrap_distance = math.hypot(
            current_pose[0] - destination_pose.x,
            current_pose[1] - destination_pose.y,
        )
        if bootstrap_distance > self.stay_zone_arrive_tolerance:
            self._log_robot_info(
                amr1_namespace,
                "Bootstrapping one-AMR reverse move by executing its control step immediately (distance=%.3f m)."
                % bootstrap_distance,
            )
        self._one_amr_reverse_move_step(current_pose)

    def _start_one_amr_wait_pose_lift(
        self,
        current_pose: tuple[float, float, float],
        pallet,
        lift_target_position: float,
        carrying_load: bool,
        post_reverse_stage: str,
        align_before_lift: bool = False,
        target_heading: float | None = None,
        allow_lift_flip: bool = False,
    ) -> None:
        if self._mission_state is None:
            return

        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        if (
            amr1_robot is None
            or amr1_namespace is None
            or blocker_pre_dock_process is None
        ):
            return

        # Capstone_workspace RELOCATING 패턴: 적재 상태에서 align_before_lift=True 면
        # in-place lift_align 대신 forward dock 모션(선형 + heading 보정)으로 yaw 를
        # 미세조정한 뒤 lift_align 진입. 적재 마찰로 in-place 회전 못 하는 문제 회피.
        use_forward_align = bool(align_before_lift and carrying_load)
        if use_forward_align:
            initial_phase = "wait_pose_align_forward"
        elif align_before_lift:
            initial_phase = "pre_lift_stop"
        else:
            initial_phase = "lift"

        self._manual_control_namespaces.add(amr1_namespace)
        resolved_target_heading = (
            current_pose[2] if target_heading is None else target_heading
        )
        self._docking_state = {
            "phase": initial_phase,
            "namespace": amr1_namespace,
            "robot": amr1_robot,
            "blocker": pallet,
            "approach_axis": blocker_pre_dock_process.approach_axis,
            "approach_sign": blocker_pre_dock_process.approach_sign,
            "start_pose": current_pose,
            "pre_dock_pose": blocker_pre_dock_process.pre_dock_pose,
            "target_heading": resolved_target_heading,
            "lift_publish_remaining": self.lift_publish_count,
            "last_lift_publish_time": None,
            "lift_target_position": lift_target_position,
            "carrying_load": carrying_load,
            "post_reverse_stage": post_reverse_stage,
            "allow_lift_flip": bool(allow_lift_flip),
        }
        if use_forward_align:
            self._docking_state["wait_pose_align_start_pose"] = current_pose
            self._docking_state["wait_pose_align_forward_distance"] = (
                self.wait_pose_align_forward_distance
            )
            self._docking_state["wait_pose_align_stop_start_time"] = (
                self.get_clock().now()
            )
            self._log_robot_info(
                amr1_namespace,
                "Wait-pose forward-dock alignment started: target_heading=%.3f, "
                "forward_distance=%.3f m, current_yaw=%.3f (yaw_error=%.4f rad). "
                "Holding cmd_vel=0 for %.2fs to absorb reverse-motion momentum before forward dock."
                % (
                    resolved_target_heading,
                    self.wait_pose_align_forward_distance,
                    current_pose[2],
                    self._normalize_angle(resolved_target_heading - current_pose[2]),
                    self.wait_pose_align_initial_stop_sec,
                ),
            )
            self._publish_cmd_vel(amr1_namespace, 0.0, 0.0)
        elif align_before_lift:
            self._docking_state["pre_lift_stop_start_time"] = self.get_clock().now()
            self._publish_cmd_vel(amr1_namespace, 0.0, 0.0)
        else:
            self._lift_step()

    def _send_one_amr_target_packing_goal(
        self, current_pose: tuple[float, float, float]
    ) -> None:
        if self._mission_state is None:
            return
        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        target = self._mission_state.get("target")
        if amr1_robot is None or amr1_namespace is None or target is None:
            return

        # 배달지는 선착순 선점이다(안쪽 먼저). 선점에 실패하면 설정된 단일
        # 스테이션으로 떨어진다 — 단독 실행/후보 1개 상황의 기존 동작.
        packing_pose = self._claim_packing_station(
            amr1_namespace, self._compute_packing_station_pose()
        )
        packing_label = self._packing_station_label(packing_pose)
        packing_heading = math.atan2(
            packing_pose.y - current_pose[1],
            packing_pose.x - current_pose[0],
        )
        context = {
            "stage": "one_amr_target_packing_station",
            "robot": amr1_robot,
            "namespace": amr1_namespace,
            "blocker": target,
            "target": target,
            "pre_dock_process": PreDockProcessResult(
                blocker_name=target.name,
                target_name=target.name,
                approach_axis=self._mission_state["blocker_pre_dock_process"].approach_axis,
                approach_sign=self._mission_state["blocker_pre_dock_process"].approach_sign,
                pre_dock_pose=packing_pose,
                pre_dock_yaw=packing_heading,
            ),
        }
        self.get_logger().info(
            "AMR1 picked the target pallet at target wait pose. Sending Nav2 goal to "
            "PackingStation at (%.3f, %.3f), yaw=%.3f. [claimed %s]"
            % (packing_pose.x, packing_pose.y, packing_heading, packing_label)
        )
        self._log_robot_info(
            amr1_namespace,
            "Claimed PackingStation %s at (%.3f, %.3f) for this delivery."
            % (packing_label, packing_pose.x, packing_pose.y),
        )
        self._manual_control_namespaces.discard(amr1_namespace)
        self._docking_state = None
        self._send_nav_goal(context)

    def _move_to_relocation_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]

        if (
            self._mission_state is not None
            and self._mission_state.get("amr1_replace_waiting_for_clearance")
        ):
            self._publish_stop(namespace)
            return

        pre_dock_pose = self._docking_state["pre_dock_pose"]
        stored_heading = self._docking_state["target_heading"]
        current_x, current_y, current_yaw = current_pose
        one_amr_sequence = (
            None if self._mission_state is None else self._mission_state.get("one_amr_sequence")
        )

        # (구) move_to_blocker/target_wait_pickup 목적지 매-cycle override 제거:
        #   - move_to_blocker_wait_pickup: Option A(blocker_repickup_return)로 대체돼 사문.
        #   - move_to_target_wait_pickup: _get_reacquire_pallet_pose("target") 는
        #     drop + 0.25·(drop heading ≈ +y) = pre_dock 쪽(팔레트 앞) 이라, 시작 시점에
        #     잡은 올바른 목적지(drop + 0.25·travel = 팔레트 지난 −y 지점)를 덮어써서
        #     로봇이 팔레트 앞에서 멈추던 버그였다. → 시작 시 세팅한 pre_dock_pose 를 그대로 사용.

        distance = math.hypot(pre_dock_pose.x - current_x, pre_dock_pose.y - current_y)

        # 팔레트 도착 repickup_mid_align_distance(1.0 m) 전 중간 정렬점: 잠시 멈춰
        # flip-aware(0/180) yaw 재정렬 후 최종 접근을 재개한다(바퀴-팔레트 충돌 방지).
        # 타겟 재픽업 직진 접근에만 적용(pending 플래그로 게이트), 1회만.
        # 정지 기준은 '드롭(재획득) 위치'(offset 적용 전)로 측정 → target_repickup_forward_offset
        # 만큼 목적지가 팔레트를 지나 있어도 정확히 드롭 위치 1.0 m 전에서 멈춘다.
        mid_align_ref = self._docking_state.get("repickup_mid_align_ref_pose")
        if mid_align_ref is not None:
            distance_to_mid_ref = math.hypot(
                mid_align_ref.x - current_x, mid_align_ref.y - current_y
            )
        else:
            distance_to_mid_ref = distance
        if (
            self._docking_state.get("repickup_mid_align_pending")
            and distance_to_mid_ref <= self.repickup_mid_align_distance
            and distance > self.pre_dock_position_handoff_tolerance
        ):
            self._publish_stop(namespace)
            self._docking_state["repickup_mid_align_pending"] = False
            self._docking_state["repickup_mid_align_resume_phase"] = "move_to_relocation"
            self._docking_state["repickup_mid_align_target_heading"] = stored_heading
            self._docking_state["repickup_mid_align_still_since"] = None
            self._docking_state["phase"] = "repickup_mid_align"
            self._log_robot_info(
                namespace,
                "Reached %.2f m before the target pallet (distance=%.3f m). Stopping for flip-aware mid-course re-alignment before final forward approach."
                % (self.repickup_mid_align_distance, distance),
            )
            self._repickup_mid_align_step(current_pose)
            return

        # Option A: target_heading 을 매 cycle 마다 current → pre_dock 방향으로
        # 재계산하여 측면 drift 시 pre_dock 을 항상 향하게 한다. arrival tolerance
        # 안에서는 noise/oscillation 방지를 위해 stored_heading 사용.
        if distance > max(self.pre_dock_position_handoff_tolerance, 0.05):
            base_heading = math.atan2(
                pre_dock_pose.y - current_y,
                pre_dock_pose.x - current_x,
            )
        else:
            base_heading = stored_heading

        if distance <= self.pre_dock_position_handoff_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Manual move_to_relocation reached pre_dock (distance=%.3f m <= %.3f m). Switching to manual docking for blocker re-placement."
                % (distance, self.pre_dock_position_handoff_tolerance),
            )
            mission = self._mission_state
            target = None if mission is None else mission.get("target")
            blocker_pre_dock_process = (
                None if mission is None else mission.get("blocker_pre_dock_process")
            )
            target_pre_dock_process = (
                None if mission is None else mission.get("target_pre_dock_process")
            )
            robot = self._docking_state.get("robot")
            if robot is None or target is None:
                self._manual_control_namespaces.discard(namespace)
                self._docking_state = None
                return
            one_amr_sequence = None if mission is None else mission.get("one_amr_sequence")
            if one_amr_sequence == "return_with_blocker_for_relocation":
                # option A: 블로커 싣고 전진으로 pre_dock 도착 → RELOCATING 도킹 시작
                # (pre_dock 에서 pre_turn 으로 재정렬하므로 도착 방향 무관).
                self._log_robot_info(
                    namespace,
                    "AMR1 returned to the shared pre_dock with the blocker pallet (forward move). Starting relocation docking from pre_dock."
                )
                self._start_relocation_docking_from_shared_pre_dock(current_pose)
                return
            if one_amr_sequence == "blocker_repickup_return":
                blocker = None if mission is None else mission.get("blocker")
                if blocker is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                # 재픽업(옵션 A): pre_dock 도착 → 드롭 때 blocker 를 놓은 자세로 180° 정렬한
                # 뒤 후진(stay_reverse)으로 포크를 팔레트 밑에 넣고 lift 한다.
                blocker_wait_pose = self._get_reacquire_pallet_pose("blocker")
                blocker_wait_heading = self._get_reacquire_pallet_heading("blocker")
                if blocker_wait_pose is None or blocker_wait_heading is None:
                    # 드롭 pose 미기록 → retreat 재계산으로 대체. 이 경로에는 x 편심
                    # 보정이 들어가지 않는다(보정은 드롭 pose 기준으로만 의미가 있다).
                    retreat_pose, retreat_yaw = self._compute_amr1_retreat_pose(current_pose)
                    blocker_wait_pose = retreat_pose
                    blocker_wait_heading = retreat_yaw
                else:
                    blocker_lateral_x = self._repickup_lateral_offset_x("blocker")
                    if abs(blocker_lateral_x) >= 1e-6:
                        self._log_robot_info(
                            namespace,
                            "Blocker re-pickup lateral offset applied for line %s: x %+.3f m "
                            "(drop pose → (%.3f, %.3f))."
                            % (
                                self._current_pallet_line(),
                                blocker_lateral_x,
                                blocker_wait_pose.x,
                                blocker_wait_pose.y,
                            ),
                        )
                # 중간정렬 정지 기준 = offset 적용 전 드롭(재획득) 위치. offset 만큼 목적지가
                # 팔레트 밑으로 더 들어가 있어도 정확히 드롭 위치 1.0 m 전에서 멈추도록 한다.
                self._docking_state["repickup_mid_align_ref_pose"] = blocker_wait_pose
                # 후진 방향(= facing +π)으로 blocker_repickup_forward_offset(0.25) 만큼 더
                # 깊이 들어간 지점을 목적지로 → 포크가 팔레트 밑에 더 깊게 삽입된다.
                reverse_dir = self._normalize_angle(blocker_wait_heading + math.pi)
                blocker_wait_pose = Pose3D(
                    blocker_wait_pose.x
                    + self.blocker_repickup_forward_offset * math.cos(reverse_dir),
                    blocker_wait_pose.y
                    + self.blocker_repickup_forward_offset * math.sin(reverse_dir),
                    blocker_wait_pose.z,
                )
                mission["one_amr_sequence"] = "blocker_wait_pickup_reverse"
                self._docking_state["phase"] = "stay_align"
                self._docking_state["stay_align_settle_still_since"] = None
                self._docking_state["blocker_wait_pose"] = blocker_wait_pose
                self._docking_state["blocker_wait_heading"] = blocker_wait_heading
                self._docking_state["blocker_wait_start_pose"] = current_pose
                # 블로커 재픽업(후진 삽입): 팔레트 0.5 m 전에 flip-aware 중간 정렬 1회.
                # 후진 중 누적된 yaw drift 를 팔레트 밑 삽입 직전에 바로잡아 바퀴-팔레트 충돌 방지.
                self._docking_state["repickup_mid_align_pending"] = True
                self._docking_state["allow_lift_flip"] = True
                # 재픽업 전용 저속: pre_dock 180° 회전 = 1 rad/s, 팔레트 밑 후진 삽입 = 0.5 m/s.
                self._docking_state["stay_align_max_angular_speed_override"] = (
                    self.repickup_align_max_angular_speed
                )
                self._docking_state["stay_reverse_speed_override"] = (
                    self.repickup_reverse_speed
                )
                self._docking_state["align_bootstrap_until"] = (
                    self.get_clock().now().nanoseconds / 1e9
                ) + self.align_bootstrap_duration_sec
                self._set_robot_mission_state(
                    namespace,
                    "ALIGNING_TO_BLOCKER_WAIT_PICKUP",
                    "AMR1 returned to pre_dock and is rotating 180deg to reverse-insert the fork under the blocker pallet.",
                )
                self._stay_align_step(current_pose)
                return
            if one_amr_sequence == "return_for_target_dig":
                if target_pre_dock_process is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                if mission is not None:
                    mission["one_amr_sequence"] = "target_second_dig"
                    mission["amr1_retreat_sent"] = False
                self._start_docking_from_current_pose(
                    namespace=namespace,
                    robot=robot,
                    blocker=target,
                    pre_dock_process=target_pre_dock_process,
                    current_pose=current_pose,
                    reason="AMR1 returned empty to the shared pre_dock for second target digging",
                )
                # Target dig 시 AMR base_link 의 forward shift 보정 — dock_forward 끝점
                # 에서 추가 거리 만큼 더 이동해서 lift 를 pallet 중앙에 정렬.
                if (
                    self._docking_state is not None
                    and self.target_dig_extra_forward_distance > 0.0
                ):
                    self._docking_state["dock_forward_extra_distance"] = (
                        self.target_dig_extra_forward_distance
                    )
                    self._log_robot_info(
                        namespace,
                        "Target second dig: applying +%.3f m extra forward distance "
                        "(AMR base_link forward-shift compensation)."
                        % self.target_dig_extra_forward_distance,
                    )
                return
            if one_amr_sequence == "move_to_blocker_wait_pickup":
                blocker = None if mission is None else mission.get("blocker")
                if blocker is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                # 후진 삽입/approach 경유 제거: 이미 드롭 + offset(진행방향) 지점에
                # 전진으로 도착했으므로, 여기서 바로 flip 허용 정렬(0/180 중 현재 yaw 에
                # 가까운 축)로 미세 정렬한 뒤 lift 한다. 별도 삽입 이동/후진/제자리 180°
                # 스핀 없음. 팔레트 축 정렬 + lift 발동은 _lift_align_step 이 담당한다.
                if mission is not None:
                    mission["one_amr_sequence"] = "blocker_wait_pickup"
                self._log_robot_info(
                    namespace,
                    "AMR1 reached the blocker re-pickup point (drop + %.2f m along the travel "
                    "heading). Aligning to the nearest pallet axis (flip-allowed) before lift_up."
                    % self.blocker_repickup_forward_offset,
                )
                self._start_one_amr_wait_pose_lift(
                    current_pose=current_pose,
                    pallet=blocker,
                    lift_target_position=self.lift_target_position,
                    carrying_load=False,
                    post_reverse_stage="one_amr_after_blocker_wait_pickup",
                    align_before_lift=True,
                    target_heading=self._get_reacquire_pallet_heading("blocker"),
                    allow_lift_flip=True,
                )
                return
            if one_amr_sequence == "move_to_target_wait_pickup":
                if mission is None or target is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                mission["one_amr_sequence"] = "target_wait_pickup"
                self._log_robot_info(
                    namespace,
                    "AMR1 reached target wait pose. Aligning to the remembered drop heading before lift_up for the target pallet."
                )
                self._start_one_amr_wait_pose_lift(
                    current_pose=current_pose,
                    pallet=target,
                    lift_target_position=self.lift_target_position,
                    carrying_load=False,
                    post_reverse_stage="one_amr_after_target_wait_pickup",
                    align_before_lift=True,
                    target_heading=self._get_reacquire_pallet_heading("target"),
                    allow_lift_flip=True,
                )
                return
            if blocker_pre_dock_process is None:
                self._manual_control_namespaces.discard(namespace)
                self._docking_state = None
                return
            self._start_docking_from_current_pose(
                namespace=namespace,
                robot=robot,
                blocker=target,
                pre_dock_process=blocker_pre_dock_process,
                current_pose=current_pose,
                reason="Manual move_to_relocation arrived at shared pre_dock",
                lift_target_position=0.0,
                initial_carrying_load=True,
                post_reverse_stage="amr1_return_home",
            )
            return

        direction_x = math.cos(base_heading)
        direction_y = math.sin(base_heading)
        along_remaining = (
            direction_x * (pre_dock_pose.x - current_x)
            + direction_y * (pre_dock_pose.y - current_y)
        )
        relative_x = current_x - pre_dock_pose.x
        relative_y = current_y - pre_dock_pose.y
        cross_track_error = (-direction_y * relative_x) + (direction_x * relative_y)
        heading_correction = math.atan(
            self.dock_cross_track_heading_gain * cross_track_error
        )
        near_target = distance <= self.dock_line_acquire_distance
        axis_lock_active = (
            distance <= self.dock_axis_lock_distance
            and abs(cross_track_error) <= self.dock_cross_track_tolerance
        )
        heading_limit = self.dock_cross_track_heading_limit
        angular_gain = self.dock_on_move_heading_gain
        angular_limit = self.dock_on_move_max_angular_speed
        if near_target:
            heading_limit = self.dock_near_cross_track_heading_limit
            angular_gain = self.dock_near_heading_gain
            angular_limit = self.dock_near_max_angular_speed
        if axis_lock_active:
            heading_correction = 0.0
        else:
            heading_correction = max(
                -heading_limit,
                min(heading_limit, heading_correction),
            )
        desired_heading = self._normalize_angle(base_heading - heading_correction)
        yaw_error = self._normalize_angle(desired_heading - current_yaw)

        if self._docking_state.get("move_to_relocation_start_time") is None:
            self._docking_state["move_to_relocation_start_time"] = self.get_clock().now()
        ramp_elapsed = (
            self.get_clock().now() - self._docking_state["move_to_relocation_start_time"]
        ).nanoseconds / 1e9
        ramp_progress = min(1.0, ramp_elapsed / max(self.dock_ramp_duration_sec, 1e-6))
        base_speed = self.dock_speed * self.loaded_motion_scale
        ramped_max_speed = self.dock_creep_speed + (
            base_speed - self.dock_creep_speed
        ) * ramp_progress

        linear_x = base_speed * (self.dock_min_linear_ratio if near_target else 1.0)
        linear_x = min(linear_x, ramped_max_speed)
        if distance <= self.dock_creep_distance:
            linear_x = min(linear_x, self.dock_creep_speed)
        linear_x = self._apply_terminal_linear_brake(linear_x, distance)
        # 재픽업 전용 접근 속도 상한(예: 타겟 직진 접근 0.5 m/s).
        move_speed_override = self._docking_state.get("move_speed_override")
        if move_speed_override is not None:
            linear_x = min(linear_x, move_speed_override)

        # loaded_rotation_speed_scale 은 적재 상태일 때만 적용.
        # 빈 상태(예: MOVE_TO_BLOCKER_WAIT_POSE, MOVE_TO_TARGET_WAIT_POSE)에서는
        # 회전 cap 을 그대로 사용해서 측면 drift 보정 능력 확보.
        carrying_load = bool(self._docking_state.get("carrying_load"))
        rot_scale = self.loaded_rotation_speed_scale if carrying_load else 1.0
        max_angular = angular_limit * rot_scale
        angular_z = max(
            -max_angular,
            min(max_angular, angular_gain * yaw_error),
        )

        self._publish_cmd_vel(namespace, linear_x, angular_z)

    def _send_amr1_home_goal(self, current_pose: tuple[float, float, float]) -> None:
        if self._mission_state is None or self._mission_state.get("amr1_home_sent"):
            return
        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        if amr1_robot is None or amr1_namespace is None:
            return
        self._mission_state["amr1_home_sent"] = True
        current_yaw = current_pose[2]
        own_home = Pose3D(amr1_robot.pose.x, amr1_robot.pose.y, amr1_robot.pose.z)
        # ★ 복귀 슬롯 선착순 배정: 먼저 복귀 상태가 된 AMR 이 안쪽 자리를 가져간다.
        # 자기 초기위치로 고정하면 나중에 오는 AMR 이 이미 주차한 AMR 을 피해 돌아야 한다.
        home_pose = self._claim_home_pose(amr1_namespace, own_home)
        context = {
            "stage": "amr1_return_home",
            "robot": amr1_robot,
            "namespace": amr1_namespace,
            "blocker": self._mission_state.get("blocker"),
            "target": self._mission_state.get("target"),
            "pre_dock_process": PreDockProcessResult(
                blocker_name=amr1_robot.name,
                target_name=amr1_robot.name,
                approach_axis="x",
                approach_sign=1,
                pre_dock_pose=home_pose,
                pre_dock_yaw=current_yaw,
            ),
        }
        swapped = (
            abs(home_pose.x - own_home.x) > 1e-6 or abs(home_pose.y - own_home.y) > 1e-6
        )
        self.get_logger().info(
            "AMR1 finished placing the blocker pallet into the former target pallet slot. "
            "Sending Nav2 goal back to the claimed return slot at (%.3f, %.3f)%s."
            % (
                home_pose.x,
                home_pose.y,
                " [inner slot claimed first; own initial position was (%.3f, %.3f)]"
                % (own_home.x, own_home.y)
                if swapped
                else " [own initial position]",
            )
        )
        self._send_nav_goal(context)

    # === packing 도착 후처리(멀티오더): delete → lift_down → 180 turn → 다음 주문 ===
    def _start_one_amr_packing_post_sequence(self, namespace, current_pose) -> None:
        # 같은 배달에 대해 두 번 들어오면 delivered_count 가 부풀어 회차가 조기 종료된다.
        # _mission_state 는 주문마다 새로 만들어지므로 주문 단위 가드로 충분하다.
        if self._mission_state is not None:
            if self._mission_state.get("packing_post_started"):
                return
            self._mission_state["packing_post_started"] = True
        delivered_target = (
            None if self._mission_state is None else self._mission_state.get("target")
        )
        target_prim_path = (
            delivered_target.prim_path if delivered_target is not None else ""
        )
        marks = {}
        if target_prim_path:
            self._write_pallet_delete_command(target_prim_path)
            self.get_logger().info(
                "Wrote pallet delete command for delivered target %s." % target_prim_path
            )
            # 팔레트가 사라지는 이 시점이 회차의 측정 종료점이다. 공유 마크에 배달을
            # 기록하고, 이번이 주문 큐의 마지막이면 all_delivered 가 선다.
            marks = self._mark_delivery(self._current_ros_time_sec())
        self._publish_stop(namespace)
        self._set_robot_mission_state(
            namespace,
            "PACKING_FINALIZING",
            "AMR at PackingStation: deleting pallet, preparing lift_down + 180 turn.",
        )
        if marks.get("all_delivered"):
            # ★ 2026-08-04: 마지막 주문도 **아래 정상 경로를 그대로 탄다.**
            # 예전에는 여기서 180° 회전/귀가를 건너뛰고 즉시 _finish_experiment_trial 을
            # 불렀는데, 그러면 (a) 사용자가 요구한 '복귀까지 포함한 회차 종료'가 안 되고
            # (b) 마지막 배달이 아닌 **다른 로봇의 리프트다운이 중도 절단**됐다
            # (실측 trial_18: PACKING_LIFTDOWN 4562.65 → COMPLETED 4563.0, 0.35 초).
            # 이제는 packing_delete_wait → packing_liftdown → packing_turn 을 거쳐
            # _packing_turn_step 이 주문 큐가 빈 것을 확인하고 _send_amr1_home_goal 로
            # 넘긴다. 회차는 전원이 귀가한 뒤 _experiment_finish_step 이 끝낸다.
            # 측정 종료점(last_delivery_sec)은 팔레트가 사라진 이 시점 그대로다.
            #
            # 아래 즉시 리프트다운 명령은 **안전망으로 남긴다**(정상 하강은
            # _packing_liftdown_step 이 검증까지 한다).
            # ★ 2026-08-02 실측: 브리지 리셋이 내부 target 을 0 으로 만들어도 곧바로
            # stale 한 lift_cmd_<ns>.json(0.04)을 다시 읽어 되돌린다.
            #   t=217.28 COMPLETED  lift=0.0400  → t=234.13 회차2 시작  lift=0.0400
            # 포크가 4 cm 올라간 채 다음 회차가 시작되면 블로커 도킹 때 포크가
            # 팔레트 구멍 높이를 지나 위를 들이받는다(B_01 충돌의 직접 원인).
            # 여기서 명령 파일을 0 으로 써 두면 회차가 도중에 끊겨도 그 문제가 없다.
            self._log_robot_info(
                namespace,
                "Last order pallet delivered (%d/%d). Continuing with lift down, "
                "180 turn and the return home before the trial ends."
                % (
                    int(marks.get("delivered_count", 0) or 0),
                    int(marks.get("order_total", 0) or 0),
                ),
            )
            self._write_lift_cmd(namespace, 0.0)
            self._log_robot_info(
                namespace,
                "Commanded lift down (0.0) immediately as a safety net so the next trial "
                "does not start with the fork raised even if the trial is cut short.",
            )
        self._docking_state = {
            "phase": "packing_delete_wait",
            "stage": "one_amr_packing_post",
            "namespace": namespace,
            "carrying_load": True,
            "delete_start_time": self.get_clock().now(),
            "delivered_target_prim_path": target_prim_path,
            "packing_turn_start_yaw": current_pose[2],
            "packing_turn_target_yaw": self._normalize_angle(
                current_pose[2] + self.packing_turn_target_offset_rad
            ),
            "lift_command_sent": False,
        }

    def _packing_delete_wait_step(self, current_pose) -> None:
        if self._docking_state is None:
            return
        namespace = self._docking_state["namespace"]
        self._publish_stop(namespace)
        start_time = self._docking_state.get("delete_start_time")
        if start_time is None:
            self._docking_state["delete_start_time"] = self.get_clock().now()
            return
        elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
        if elapsed < self.packing_post_delete_wait_sec:
            return
        self._docking_state["phase"] = "packing_liftdown"
        self._docking_state["lift_command_sent"] = False
        self._set_robot_mission_state(
            namespace,
            "PACKING_LIFTDOWN",
            "AMR commanded lift_down at PackingStation after pallet deletion.",
        )

    def _packing_liftdown_step(self, current_pose) -> None:
        if self._docking_state is None:
            return
        namespace = self._docking_state["namespace"]
        self._publish_stop(namespace)
        now = self.get_clock().now()
        if not self._docking_state.get("lift_command_sent"):
            self._write_lift_cmd(namespace, 0.0)
            self._docking_state["lift_command_sent"] = True
            self._docking_state["lift_request_time"] = now
            self._log_robot_info(
                namespace,
                "PackingStation lift_down command issued (target=0.0). Waiting for state.",
            )
            return
        current_lift = self._read_lift_state(namespace)
        elapsed = (now - self._docking_state["lift_request_time"]).nanoseconds / 1e9
        lowered = current_lift is not None and current_lift <= max(
            self.lift_lower_completion_tolerance, 0.005
        )
        timed_out = elapsed >= self.lift_verify_timeout_sec
        if lowered or timed_out:
            self._log_robot_info(
                namespace,
                "PackingStation lift_down complete (lift=%s, elapsed=%.2fs, timed_out=%s). Starting 180 turn."
                % (
                    "n/a" if current_lift is None else "%.4f" % current_lift,
                    elapsed,
                    timed_out,
                ),
            )
            self._docking_state["phase"] = "packing_turn"
            self._docking_state["carrying_load"] = False
            self._docking_state["packing_turn_start_yaw"] = current_pose[2]
            self._docking_state["packing_turn_target_yaw"] = self._normalize_angle(
                current_pose[2] + self.packing_turn_target_offset_rad
            )
            self._set_robot_mission_state(
                namespace,
                "PACKING_TURN_180",
                "AMR performing in-place 180 turn at PackingStation before next order.",
            )

    def _packing_turn_step(self, current_pose) -> None:
        if self._docking_state is None:
            return
        namespace = self._docking_state["namespace"]
        target_yaw = self._docking_state["packing_turn_target_yaw"]
        yaw_error = self._normalize_angle(target_yaw - current_pose[2])
        if abs(yaw_error) <= self.packing_turn_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "PackingStation 180 turn complete (yaw_error=%.3f). Next order or finishing."
                % yaw_error,
            )
            self._docking_state = None
            # 멀티오더: 다음 미예약 주문 예약 → 미션 재시작. 없으면 완료.
            if self._order_list:
                self._mark_order_status(self.target_pallet, "done")
                next_order = self._reserve_next_order()
                if next_order:
                    self.target_pallet = next_order
                    self._mark_order_status(next_order, "in_progress")
                    self._mission_state = None
                    self._log_robot_info(
                        namespace,
                        "Next order %s reserved. Restarting mission." % next_order,
                    )
                    self._plan_blocker_assignment()
                    return
            # 더 처리할 주문이 없다 → PackingStation 에 머물지 말고 Nav2 로 초기위치로 귀가.
            # 이 시점엔 blocker 재배치도 끝난 상태(blocker_relocation_complete →
            # target_to_packing 순서). 도착하면 amr1_return_home 핸들러가 COMPLETED +
            # home_arrival 을 기록한다. amr1_home_sent 를 리셋해 가드에 막히지 않게 한다.
            if self._mission_state is not None:
                self._mission_state["amr1_home_sent"] = False
                self._log_robot_info(
                    namespace,
                    "No more orders to process -> returning to initial position.",
                )
                self._send_amr1_home_goal(current_pose)
                return
            # 안전장치: mission_state 가 없으면 그대로 완료 처리(초기위치 귀가 불가).
            self._record_result_event(
                "amr1_home_arrival_time",
                "AMR reached PackingStation and finished (packing post-sequence).",
            )
            self._set_robot_mission_state(
                namespace,
                "COMPLETED",
                "AMR finished at PackingStation; no more orders.",
            )
            return
        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="packing_turn",
            current_pose=current_pose,
            target_heading=target_yaw,
            stop_tolerance=self.packing_turn_tolerance,
            gain=self.packing_turn_gain,
            max_speed=self.packing_turn_max_angular_speed,
            reason="One-AMR in-place 180 turn at PackingStation",
        )

    def _docking_step(self) -> None:
        try:
            # 회차가 끊긴 상태에서는 phase 를 진행시키지도 않는다. 명령은
            # _publish_cmd_vel 이 0 으로 눌러주지만, 상태머신이 계속 돌면 텔레포트된
            # 좌표를 기준으로 phase 가 잘못 전이돼 다음 회차까지 오염된다.
            if self._motion_inhibited:
                return
            if self._docking_state is None:
                return

            namespace = self._docking_state["namespace"]
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                return

            self._log_manual_phase_state_once_per_second(current_pose)
            phase = self._docking_state["phase"]
            if phase == "pre_dock_fine_approach":
                self._pre_dock_fine_approach_step(current_pose)
            elif phase == "align":
                self._align_step(current_pose)
            elif phase == "pre_turn_forward":
                self._pre_turn_forward_step(current_pose)
            elif phase == "start_settle":
                self._start_settle_step()
            elif phase == "dock":
                self._dock_forward_step(current_pose)
            elif phase == "wait_pose_align_forward":
                self._wait_pose_align_forward_step(current_pose)
            elif phase == "pre_lift_stop":
                self._pre_lift_stop_step(current_pose)
            elif phase == "lift_align":
                self._lift_align_step(current_pose)
            elif phase == "settle":
                self._settle_before_lift_step()
            elif phase == "lift":
                self._lift_step()
            elif phase == "reverse":
                self._reverse_step(current_pose)
            elif phase == "packing_backoff":
                self._packing_backoff_step(current_pose)
            elif phase == "stay_align":
                self._stay_align_step(current_pose)
            elif phase == "stay_reverse":
                self._stay_reverse_step(current_pose)
            elif phase == "repickup_mid_align":
                self._repickup_mid_align_step(current_pose)
            elif phase == "target_wait_align":
                self._target_wait_align_step(current_pose)
            elif phase == "target_wait_pickup_align":
                self._target_wait_pickup_align_step(current_pose)
            elif phase == "target_wait_reverse":
                self._target_wait_reverse_step(current_pose)
            elif phase == "one_amr_reverse_move":
                self._log_robot_info(
                    self._docking_state["namespace"],
                    "Dispatching docking_step for one_amr_reverse_move (post_reverse_stage=%s)."
                    % self._docking_state.get("post_reverse_stage"),
                )
                self._one_amr_reverse_move_step(current_pose)
            elif phase == "move_to_relocation":
                self._move_to_relocation_step(current_pose)
            elif phase == "packing_delete_wait":
                self._packing_delete_wait_step(current_pose)
            elif phase == "packing_liftdown":
                self._packing_liftdown_step(current_pose)
            elif phase == "packing_turn":
                self._packing_turn_step(current_pose)
        except Exception as exc:  # noqa: BLE001
            namespace = None if self._docking_state is None else self._docking_state.get("namespace")
            self.get_logger().error(
                "Unhandled exception in docking_step: %s\n%s"
                % (exc, traceback.format_exc())
            )
            if namespace is not None:
                self._append_robot_log(
                    namespace,
                    "ERROR",
                    "Unhandled exception in docking_step: %s\n%s"
                    % (exc, traceback.format_exc()),
                )

    def _start_pre_dock_fine_approach(
        self,
        namespace: str,
        robot,
        blocker,
        pre_dock_process,
        current_pose: tuple[float, float, float],
        reason: str,
        lift_target_position: float | None,
        initial_carrying_load: bool,
        post_reverse_stage: str | None,
        gap: float,
    ) -> None:
        """Nav2 가 남긴 pre_dock 위치 오차를 수동 주행으로 마저 좁힌다."""
        active_context = self._active_nav_context_by_namespace.get(namespace)
        if active_context is not None:
            goal_handle = active_context.get("goal_handle")
            if goal_handle is not None:
                goal_handle.cancel_goal_async()
                active_context["planner_manual_handoff"] = True
        self._manual_control_namespaces.add(namespace)
        self._docking_state = {
            "phase": "pre_dock_fine_approach",
            "namespace": namespace,
            "robot": robot,
            "blocker": blocker,
            "pre_dock_process": pre_dock_process,
            # 진행상황 로그(_log_manual_phase_state_once_per_second)가 pre_dock 잔여거리를
            # 찍을 수 있도록 같은 키 이름으로 넣어 둔다.
            "pre_dock_pose": pre_dock_process.pre_dock_pose,
            "carrying_load": initial_carrying_load,
            "fine_approach_start_time": self.get_clock().now(),
            "fine_approach_args": {
                "namespace": namespace,
                "robot": robot,
                "blocker": blocker,
                "pre_dock_process": pre_dock_process,
                "reason": reason,
                "lift_target_position": lift_target_position,
                "initial_carrying_load": initial_carrying_load,
                "post_reverse_stage": post_reverse_stage,
            },
        }
        self._log_robot_info(
            namespace,
            "Nav2 stopped %.3f m from pre_dock (%.3f, %.3f). Fine-approaching manually to within %.3f m before docking."
            % (
                gap,
                pre_dock_process.pre_dock_pose.x,
                pre_dock_process.pre_dock_pose.y,
                self.pre_dock_fine_approach_tolerance,
            ),
        )

    def _pre_dock_fine_approach_step(
        self, current_pose: tuple[float, float, float]
    ) -> None:
        if self._docking_state is None:
            return
        namespace = self._docking_state["namespace"]
        pre_dock_process = self._docking_state["pre_dock_process"]
        target = pre_dock_process.pre_dock_pose
        current_x, current_y, current_yaw = current_pose
        delta_x = target.x - current_x
        delta_y = target.y - current_y
        distance = math.hypot(delta_x, delta_y)

        elapsed = (
            self.get_clock().now() - self._docking_state["fine_approach_start_time"]
        ).nanoseconds / 1e9
        timed_out = elapsed >= self.pre_dock_fine_approach_timeout_sec

        if distance <= self.pre_dock_fine_approach_tolerance or timed_out:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Fine approach finished: residual=%.3f m elapsed=%.2fs timed_out=%s. Starting docking."
                % (distance, elapsed, timed_out),
            )
            args = self._docking_state["fine_approach_args"]
            self._docking_state = None
            self._start_docking_from_current_pose(
                current_pose=current_pose, skip_fine_approach=True, **args
            )
            return

        # 남은 거리가 짧으므로 전/후진 중 회전이 적은 쪽을 고른다(180° 제자리 회전 회피).
        bearing = math.atan2(delta_y, delta_x)
        forward_error = self._normalize_angle(bearing - current_yaw)
        if abs(forward_error) <= math.pi / 2.0:
            direction = 1.0
            yaw_error = forward_error
        else:
            direction = -1.0
            yaw_error = self._normalize_angle(bearing + math.pi - current_yaw)

        max_angular = self.pre_dock_fine_approach_max_angular_speed
        angular_z = max(
            -max_angular,
            min(max_angular, self.pre_dock_fine_approach_heading_gain * yaw_error),
        )
        if abs(yaw_error) > self.pre_dock_fine_approach_align_tolerance:
            # 아직 방향이 많이 어긋남 → 제자리 회전만.
            linear_x = 0.0
        else:
            linear_x = direction * min(
                self.pre_dock_fine_approach_speed,
                # 목표 근처에서 자연 감속(1초 안에 도달할 속도로 캡).
                max(distance, self.pre_dock_fine_approach_tolerance),
            )
        self._publish_cmd_vel(namespace, linear_x, angular_z)

    def _start_docking_from_current_pose(
        self,
        namespace: str,
        robot,
        blocker,
        pre_dock_process,
        current_pose: tuple[float, float, float],
        reason: str,
        lift_target_position: float | None = None,
        initial_carrying_load: bool = False,
        post_reverse_stage: str | None = None,
        skip_fine_approach: bool = False,
    ) -> None:
        # Nav2 가 xy_goal_tolerance 안에서 멈춰 pre_dock 과 어긋나 있으면, 먼저 정확한
        # pre_dock 좌표까지 수동으로 기어간 뒤(_pre_dock_fine_approach_step) 여기로
        # 되돌아온다. 모든 도킹 진입점이 이 함수를 거치므로 훅이 한 곳이면 충분하다.
        if not skip_fine_approach and self.pre_dock_fine_approach_enabled:
            gap = math.hypot(
                pre_dock_process.pre_dock_pose.x - current_pose[0],
                pre_dock_process.pre_dock_pose.y - current_pose[1],
            )
            if gap > self.pre_dock_fine_approach_tolerance:
                self._start_pre_dock_fine_approach(
                    namespace=namespace,
                    robot=robot,
                    blocker=blocker,
                    pre_dock_process=pre_dock_process,
                    current_pose=current_pose,
                    reason=reason,
                    lift_target_position=lift_target_position,
                    initial_carrying_load=initial_carrying_load,
                    post_reverse_stage=post_reverse_stage,
                    gap=gap,
                )
                return
        if (
            self._mission_state is not None
            and namespace == self._mission_state.get("amr1_namespace")
            and self._mission_state.get("relocate")
            and post_reverse_stage != "amr1_return_home"
        ):
            target = self._mission_state.get("target")
            if target is not None:
                blocker = target
            lift_target_position = 0.0
            initial_carrying_load = True
            post_reverse_stage = "amr1_return_home"
            self._log_robot_info(
                namespace,
                "Override docking args because relocate=True (caller did not pass relocation stage). Forcing RELOCATING flow with lift_target=0.0 and post_reverse_stage=amr1_return_home.",
            )
        active_context = self._active_nav_context_by_namespace.get(namespace)
        if active_context is not None:
            goal_handle = active_context.get("goal_handle")
            if goal_handle is not None:
                goal_handle.cancel_goal_async()
                active_context["planner_manual_handoff"] = True
                self.get_logger().info(
                    "Canceled active Nav2 goal for %s before switching to manual docking."
                    % namespace
                )
        self._manual_control_namespaces.add(namespace)
        docking_sign = -pre_dock_process.approach_sign
        axis_heading = self._axis_heading(
            pre_dock_process.approach_axis,
            docking_sign,
        )
        current_yaw = current_pose[2]
        yaw_error = self._normalize_angle(axis_heading - current_yaw)
        initial_phase = "pre_turn_forward"
        self._log_robot_info(
            namespace,
            "%s for %s. Starting docking phase (%s -> dock), axis_heading=%.3f current_yaw=%.3f error=%.3f blocker=(%.3f, %.3f) pre_dock=(%.3f, %.3f, %.3f)"
            % (
                reason,
                robot.prim_path,
                initial_phase,
                axis_heading,
                current_yaw,
                yaw_error,
                blocker.pose.x,
                blocker.pose.y,
                pre_dock_process.pre_dock_pose.x,
                pre_dock_process.pre_dock_pose.y,
                pre_dock_process.pre_dock_yaw,
            ),
        )
        self._log_robot_info(
            namespace,
            "Pre-turn forward start pose: pos=(%.3f, %.3f) yaw=%.3f"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
            ),
        )
        if post_reverse_stage == "amr1_return_home":
            self._set_robot_mission_state(
                namespace,
                "RELOCATING",
                "AMR1 is using the shared pre_dock before placing the blocker pallet into the former target pallet slot.",
            )
        else:
            self._set_robot_mission_state(
                namespace,
                "DIGGING",
                "This AMR reached the shared pre_dock and is starting its rotate-forward-lift digging flow.",
            )
        if self._is_initial_amr1_blocker_docking(
            namespace=namespace,
            blocker=blocker,
            post_reverse_stage=post_reverse_stage,
        ):
            self._record_result_event(
                "amr1_first_pre_dock_arrival_time",
                "AMR1 switched from Nav2 pre_dock travel to manual docking at the shared pre_dock.",
            )
            self._record_result_event(
                "amr1_digging_start_time",
                "AMR1 entered DIGGING at the shared pre_dock.",
            )
        self._docking_state = {
            "phase": initial_phase,
            "namespace": namespace,
            "robot": robot,
            "blocker": blocker,
            "approach_axis": pre_dock_process.approach_axis,
            "approach_sign": docking_sign,
            "start_pose": current_pose,
            "pre_dock_pose": pre_dock_process.pre_dock_pose,
            "align_start_pose": current_pose,
            "target_heading": axis_heading,
            "reverse_heading": axis_heading,
            "pre_turn_forward_start_pose": current_pose,
            "lift_publish_remaining": self.lift_publish_count,
            "last_lift_publish_time": None,
            "last_heading_log_time": None,
            "align_start_time": self.get_clock().now(),
            "start_settle_start_time": self.get_clock().now(),
            "align_bootstrap_until": (self.get_clock().now().nanoseconds / 1e9)
            + self.align_bootstrap_duration_sec,
            "lift_target_position": self.lift_target_position if lift_target_position is None else lift_target_position,
            "carrying_load": initial_carrying_load,
            "post_reverse_stage": post_reverse_stage,
        }
        self._pre_turn_forward_step(current_pose)

    def _pre_turn_forward_step(self, current_pose: tuple[float, float, float]) -> None:
        """Pre-dock 제자리 회전 — Capstone_workspace 방식.

        - |yaw_error| ≤ stop_tolerance: 바퀴 정지 + dock 진입.
        - 정지마찰 안 깬 상태: boost ramp (0.7→2.0) 으로 stiction-break.
        - boost 끝난 상태: 감속 단계 없이 post_breakthrough_ceiling 일정 속도로 회전.
        """

        namespace = self._docking_state["namespace"]
        current_x, current_y, current_yaw = current_pose
        desired_heading = self._docking_state["target_heading"]
        yaw_error = self._normalize_angle(desired_heading - current_yaw)
        abs_err = abs(yaw_error)

        # 정지 톨러런스 안: 정지 + dock 직행 (start_settle 없음).
        if abs_err <= self.pre_turn_heading_stop_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Pre-dock heading alignment finished at current=(%.3f, %.3f, %.3f) "
                "(|yaw_error|=%.4f ≤ tol=%.4f). Starting pallet-axis docking immediately."
                % (
                    current_x,
                    current_y,
                    current_yaw,
                    abs_err,
                    self.pre_turn_heading_stop_tolerance,
                ),
            )
            self._docking_state["phase"] = "dock"
            self._dock_forward_step(current_pose)
            return

        # 정지마찰 안 깬 상태: 기존 rotation_step (boost ramp 0.7→2.0) 사용.
        boost_done = bool(self._docking_state.get("rotation_breakaway_boost_done", False))
        if not boost_done:
            self._run_forward_in_place_rotation_step(
                namespace=namespace,
                phase="pre_turn_forward",
                current_pose=current_pose,
                target_heading=desired_heading,
                stop_tolerance=self.pre_turn_brake_tolerance,
                gain=self.pre_turn_heading_gain,
                max_speed=self.pre_turn_max_angular_speed,
                reason="Pre-turn initial stiction-break boost",
            )
            return

        # boost 끝난 상태 → 감속 단계 없이 일정 속도로 회전.
        # (v4_2 방식: cruise stall 재부스트 복구 루프 없음. 정지마찰은 첫 boost 로만
        #  깨고, 이후에는 고정 cruise 속도로 5° 도달까지 회전한다.)
        carrying_load = bool(self._docking_state.get("carrying_load"))
        if carrying_load:
            cmd_mag = self.in_place_breakaway_post_breakthrough_ceiling_loaded
        else:
            cmd_mag = self.in_place_breakaway_post_breakthrough_ceiling_unloaded

        cmd_angular = math.copysign(cmd_mag, yaw_error)
        self._publish_cmd_vel(namespace, 0.0, cmd_angular)

        # boost 끝나고 cruise 진입 시 1회만 로그 (반복 spam 방지).
        if not self._docking_state.get("pre_turn_cruise_logged"):
            self._docking_state["pre_turn_cruise_logged"] = True
            self._log_robot_info(
                namespace,
                "Pre-turn cruise (post-breakthrough): cmd_angular=%.3f rad/s "
                "(carrying_load=%s). Will hold until |yaw_error| ≤ %.4f rad (%.1f deg)."
                % (
                    cmd_angular,
                    carrying_load,
                    self.pre_turn_heading_stop_tolerance,
                    math.degrees(self.pre_turn_heading_stop_tolerance),
                ),
            )

    def _align_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        current_x, current_y, current_yaw = current_pose
        base_target_yaw = self._docking_state["target_heading"]
        desired_heading = base_target_yaw
        yaw_error = self._normalize_angle(desired_heading - current_yaw)
        align_start_time = self._docking_state.get("align_start_time")
        align_elapsed_sec = 0.0
        if align_start_time is not None:
            align_elapsed_sec = (
                self.get_clock().now() - align_start_time
            ).nanoseconds / 1e9
        align_start_pose = self._docking_state.get("align_start_pose", current_pose)
        drift = math.hypot(current_x - align_start_pose[0], current_y - align_start_pose[1])

        if abs(yaw_error) <= self.dock_initial_heading_skip_tolerance:
            self.get_logger().info(
                "Alignment phase finished at pos=(%.3f, %.3f) yaw=%.3f desired_heading=%.3f drift_from_pre_dock=%.3f. Starting forward docking motion immediately."
                % (
                    current_x,
                    current_y,
                    current_yaw,
                    desired_heading,
                    drift,
                )
            )
            self._docking_state["phase"] = "dock"
            self._docking_state["target_heading"] = base_target_yaw
            return

        if align_elapsed_sec >= self.dock_align_timeout_sec:
            self.get_logger().info(
                "Alignment timeout reached after %.2fs at pos=(%.3f, %.3f) yaw=%.3f desired_heading=%.3f with yaw_error=%.3f rad and drift_from_pre_dock=%.3f m. "
                "Starting forward docking motion immediately and correcting while moving."
                % (
                    align_elapsed_sec,
                    current_x,
                    current_y,
                    current_yaw,
                    desired_heading,
                    yaw_error,
                    drift,
                )
            )
            self._docking_state["phase"] = "dock"
            self._docking_state["target_heading"] = base_target_yaw
            return

        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="align",
            current_pose=current_pose,
            target_heading=desired_heading,
            stop_tolerance=self.dock_initial_heading_skip_tolerance,
            gain=self.dock_unloaded_align_heading_gain,
            max_speed=self.dock_unloaded_align_max_angular_speed,
            reason=(
                "Rotate in place toward pallet approach axis "
                f"(blocker=({self._docking_state['blocker'].pose.x:.3f}, "
                f"{self._docking_state['blocker'].pose.y:.3f}), "
                f"axis={self._docking_state['approach_axis']}, "
                f"sign={self._docking_state['approach_sign']:+d})"
            ),
        )

    def _target_wait_pickup_align_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        current_x, current_y, current_yaw = current_pose
        desired_heading = self._docking_state["target_heading"]
        yaw_error = self._normalize_angle(desired_heading - current_yaw)

        if abs(yaw_error) <= self.pre_turn_heading_stop_tolerance:
            self._publish_stop(namespace)
            # 회전 완료 후 곧바로 출발하지 않고, yaw 가 target_wait_pickup_settle_sec 동안
            # '변화 없이' 유지될 때까지 정지 대기한다. 회전 직후 잔여 각속도가 남은 채
            # 0.5 m/s 직진을 시작하면 팔레트 슬롯에 비스듬히 진입해 팔레트 다리(바퀴)에
            # 부딪히므로, yaw 가 완전히 멈춘 것을 확인한 뒤에만 접근을 시작한다.
            now = self.get_clock().now()
            settle_since = self._docking_state.get("target_wait_pickup_settle_since")
            ref_yaw = self._docking_state.get("target_wait_pickup_settle_ref_yaw")
            if settle_since is None or ref_yaw is None:
                self._docking_state["target_wait_pickup_settle_since"] = now
                self._docking_state["target_wait_pickup_settle_ref_yaw"] = current_yaw
                self._log_robot_info(
                    namespace,
                    "Target wait pickup alignment reached (yaw_err=%.4f). Holding stop for %.2fs yaw-settle before starting the %.2f m/s approach."
                    % (
                        yaw_error,
                        self.target_wait_pickup_settle_sec,
                        self.target_repickup_approach_speed,
                    ),
                )
                return
            dyaw = self._normalize_angle(current_yaw - ref_yaw)
            if abs(dyaw) > self.start_settle_yaw_stable_threshold:
                # 아직 yaw 가 흔들리는 중 → 기준 갱신 + 정지 타이머 리셋
                self._docking_state["target_wait_pickup_settle_since"] = now
                self._docking_state["target_wait_pickup_settle_ref_yaw"] = current_yaw
                return
            elapsed_settle = (now - settle_since).nanoseconds / 1e9
            if elapsed_settle < self.target_wait_pickup_settle_sec:
                return
            # yaw-settle 완료 → 상태 클리어 후 직진 접근 시작
            self._docking_state["target_wait_pickup_settle_since"] = None
            self._docking_state["target_wait_pickup_settle_ref_yaw"] = None
            move_state_name = self._docking_state.get("manual_move_state_name", "MOVE_TO_TARGET_WAIT_POSE")
            move_state_message = self._docking_state.get(
                "manual_move_state_message",
                "AMR1 finished aligning at the shared pre_dock and is moving toward the remembered target wait location.",
            )
            self._set_robot_mission_state(
                namespace,
                move_state_name,
                move_state_message,
            )
            self._log_robot_info(
                namespace,
                "Target wait pickup alignment settled for %.2fs (yaw still). Starting straight manual move at current=(%.3f, %.3f, %.3f)."
                % (
                    elapsed_settle,
                    current_x,
                    current_y,
                    current_yaw,
                ),
            )
            self._docking_state["phase"] = "move_to_relocation"
            self._move_to_relocation_step(current_pose)
            return

        # 아직 회전 중 → settle 상태를 클리어해, 다시 정렬 범위에 들어오면 1초를 새로 센다.
        if self._docking_state.get("target_wait_pickup_settle_since") is not None:
            self._docking_state["target_wait_pickup_settle_since"] = None
            self._docking_state["target_wait_pickup_settle_ref_yaw"] = None

        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="target_wait_pickup_align",
            current_pose=current_pose,
            target_heading=desired_heading,
            stop_tolerance=self.pre_turn_brake_tolerance,
            gain=self.pre_turn_heading_gain,
            # ★ 2026-08-04: pre_turn_max_angular_speed(1.1) 를 빌려 쓰던 것을 재픽업
            # 전용 상한으로 바꾼다. blocker 쪽 stay_align 은 이미 이 값을 쓰고 있어
            # (stay_align_max_angular_speed_override) 두 재픽업 정렬의 속도가 통일된다.
            # 첫 도킹의 pre_turn_forward 는 계속 1.1 을 쓴다 — 그쪽은 문제가 없다.
            max_speed=self.repickup_align_max_angular_speed,
            reason="Rotate in place toward the straight-line heading before starting the target wait pickup approach",
        )

    def _start_settle_step(self) -> None:
        """Pre-dock 정렬 후 dock 진입 전에 pose 안정 검증 (v4_2 방식).

        yaw, x, y 세 가지 모두 thresh 안에 머물러야
        start_settle_pose_stable_duration_sec 카운트가 진행되며, 하나라도 thresh를
        초과하면 reference 갱신 + 타이머 리셋.
        """

        namespace = self._docking_state["namespace"]
        self._publish_stop(namespace)

        current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        if current_pose is None:
            return

        now = self.get_clock().now()
        ref_pose = self._docking_state.get("start_settle_ref_pose")
        stable_since = self._docking_state.get("start_settle_stable_since")

        if ref_pose is None or stable_since is None:
            # 진입 시점 기준 등록 + 카운터 시작
            self._docking_state["start_settle_ref_pose"] = current_pose
            self._docking_state["start_settle_stable_since"] = now
            self._log_robot_info(
                namespace,
                "Pre-dock stop hold: starting %0.2fs pose stability check (yaw=%.3f pos=(%.3f, %.3f))."
                % (
                    self.start_settle_pose_stable_duration_sec,
                    current_pose[2],
                    current_pose[0],
                    current_pose[1],
                ),
            )
            return

        # ref와 비교: yaw/x/y 어느 하나라도 thresh 초과면 리셋
        dx = current_pose[0] - ref_pose[0]
        dy = current_pose[1] - ref_pose[1]
        dyaw = self._normalize_angle(current_pose[2] - ref_pose[2])

        moved = (
            abs(dx) > self.start_settle_xy_stable_threshold
            or abs(dy) > self.start_settle_xy_stable_threshold
            or abs(dyaw) > self.start_settle_yaw_stable_threshold
        )

        if moved:
            elapsed_so_far = (now - stable_since).nanoseconds / 1e9
            # 1회만 (또는 1초마다) 로그
            last_reset_log = self._docking_state.get("start_settle_last_reset_log_time")
            if last_reset_log is None or (now - last_reset_log).nanoseconds / 1e9 >= 1.0:
                self._docking_state["start_settle_last_reset_log_time"] = now
                self._log_robot_info(
                    namespace,
                    "Pre-dock stop hold: pose moved (dx=%.4f dy=%.4f dyaw=%.4f). Resetting %0.2fs timer (was %.2fs)."
                    % (dx, dy, dyaw, self.start_settle_pose_stable_duration_sec, elapsed_so_far),
                )
            self._docking_state["start_settle_ref_pose"] = current_pose
            self._docking_state["start_settle_stable_since"] = now
            return

        # pose 안정 유지 중 - duration 채웠는지 확인
        elapsed_stable = (now - stable_since).nanoseconds / 1e9
        if elapsed_stable < self.start_settle_pose_stable_duration_sec:
            return

        # 안정 검증 완료 - dock 진입
        self._log_robot_info(
            namespace,
            "Pre-dock stop hold finished: pose stable for %.2fs (yaw=%.3f pos=(%.3f, %.3f)). Starting forward docking motion."
            % (elapsed_stable, current_pose[2], current_pose[0], current_pose[1]),
        )
        self._log_robot_info(
            namespace,
            "Forward docking start pose: pos=(%.3f, %.3f) yaw=%.3f"
            % (current_pose[0], current_pose[1], current_pose[2]),
        )
        # 다음 settle 위해 reset
        self._docking_state["start_settle_ref_pose"] = None
        self._docking_state["start_settle_stable_since"] = None
        self._docking_state["start_settle_last_reset_log_time"] = None
        self._docking_state["phase"] = "dock"
        self._dock_forward_step(current_pose)

    def _dock_forward_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        blocker = self._docking_state["blocker"]
        approach_axis = self._docking_state["approach_axis"]
        approach_sign = self._docking_state["approach_sign"]
        current_x, current_y, current_yaw = current_pose

        direction_x = 0.0
        direction_y = 0.0
        if approach_axis == "x":
            direction_x = float(approach_sign)
        else:
            direction_y = float(approach_sign)

        relative_x = current_x - blocker.pose.x
        relative_y = current_y - blocker.pose.y
        cross_track_error = (-direction_y * relative_x) + (direction_x * relative_y)
        # AMR base_link 의 forward shift 보정용 추가 forward 거리.
        # target_second_dig 등 일부 시나리오에서 docking_state 에 미리 세팅.
        extra_forward = float(self._docking_state.get("dock_forward_extra_distance", 0.0))
        target_x = blocker.pose.x + (direction_x * (self.dock_entry_offset + extra_forward))
        target_y = blocker.pose.y + (direction_y * (self.dock_entry_offset + extra_forward))
        along_remaining = (
            direction_x * (target_x - current_x)
            + direction_y * (target_y - current_y)
        )
        target_distance = math.hypot(target_x - current_x, target_y - current_y)
        lift_target_position = self._docking_state.get(
            "lift_target_position",
            self.lift_target_position,
        )
        lift_action_label = (
            "lowering the lift for pallet placement"
            if lift_target_position <= self.lift_completion_tolerance
            else "raising the lift for pallet pickup"
        )

        if along_remaining <= self.blocker_reach_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Reached blocker pallet target: target=(%.3f, %.3f) distance=%.3f along=%.3f cross=%.3f. Holding wheels at zero for %.2fs before final alignment for %s."
                % (
                    target_x,
                    target_y,
                    target_distance,
                    along_remaining,
                    cross_track_error,
                    self.pre_lift_stop_duration_sec,
                    lift_action_label,
                ),
            )
            self._docking_state["phase"] = "pre_lift_stop"
            self._docking_state["dock_start_time"] = None
            self._docking_state["pre_lift_stop_start_time"] = self.get_clock().now()
            return

        base_heading = self._docking_state["target_heading"]
        axis_heading = base_heading
        axis_error = self._normalize_angle(axis_heading - current_yaw)
        # heading_correction 은 linear_x(전진속도) 확정 후 아래에서 예측(lead) 항으로 계산.

        near_blocker = along_remaining <= self.dock_line_acquire_distance
        axis_lock_active = (
            along_remaining <= self.dock_axis_lock_distance
            and abs(cross_track_error) <= self.dock_cross_track_tolerance
        )
        if along_remaining < -self.dock_max_overshoot:
            self.get_logger().warning(
                "Docking overshoot exceeded %.3f m (along=%.3f, cross=%.3f). Stopping docking."
                % (
                    self.dock_max_overshoot,
                    along_remaining,
                    cross_track_error,
                )
            )
            self._publish_stop(namespace)
            self._docking_state = None
            return

        if self._docking_state.get("dock_start_time") is None:
            self._docking_state["dock_start_time"] = self.get_clock().now()
        ramp_elapsed = (
            self.get_clock().now() - self._docking_state["dock_start_time"]
        ).nanoseconds / 1e9
        ramp_progress = min(1.0, ramp_elapsed / max(self.dock_ramp_duration_sec, 1e-6))
        ramped_max_speed = self.dock_creep_speed + (self.dock_speed - self.dock_creep_speed) * ramp_progress

        linear_ratio = self.dock_min_linear_ratio if near_blocker else 1.0
        alignment_focused = (
            not near_blocker
            and abs(axis_error) > self.dock_heading_correction_tolerance
        )
        if alignment_focused:
            linear_ratio = min(linear_ratio, self.dock_start_alignment_speed_ratio)
        linear_x = self.dock_speed * linear_ratio
        linear_x = min(linear_x, ramped_max_speed)
        if along_remaining <= self.dock_creep_distance:
            linear_x = min(linear_x, self.dock_creep_speed)
        # 예측(lead) 항: 현재 전진속도·정렬오차로 lookahead 후 cross 를 추정한다. 이미
        # 정렬선으로 수렴 중이면(cross_rate 가 cross 반대부호) predicted_cross < cross →
        # 보정을 미리 줄여 오버슈트/진동(hunting)을 감쇠한다. lookahead=0 이면 기존 순수 P.
        #   dC/dt = -v·sin(axis_error)  (cross축=(-dy,dx), 전진속도 v·(cos,sin) 기하 유도)
        cross_rate = -linear_x * math.sin(axis_error)
        predicted_cross = (
            cross_track_error + cross_rate * self.dock_cross_track_lookahead_sec
        )
        heading_correction = math.atan(
            self.dock_cross_track_heading_gain * predicted_cross
        )
        heading_limit = self.dock_cross_track_heading_limit
        angular_gain = self.dock_on_move_heading_gain
        angular_limit = self.dock_on_move_max_angular_speed
        if alignment_focused:
            heading_limit = min(heading_limit, self.dock_start_alignment_heading_limit)
        if along_remaining <= self.dock_creep_distance:
            heading_limit = self.dock_near_cross_track_heading_limit
            angular_gain = self.dock_near_heading_gain
            angular_limit = self.dock_near_max_angular_speed
        one_amr_sequence = (
            None if self._mission_state is None else self._mission_state.get("one_amr_sequence")
        )
        if one_amr_sequence == "target_second_dig":
            angular_limit = max(angular_limit, self.second_dig_dock_max_angular_speed)
        if axis_lock_active:
            heading_correction = 0.0
        else:
            heading_correction = max(
                -heading_limit,
                min(heading_limit, heading_correction),
            )
        desired_heading = self._normalize_angle(base_heading - heading_correction)
        yaw_error = self._normalize_angle(desired_heading - current_yaw)
        angular_z = max(
            -angular_limit,
            min(angular_limit, angular_gain * yaw_error),
        )

        self._log_heading_once_per_second(
            namespace=namespace,
            current_x=current_x,
            current_y=current_y,
            current_yaw=current_yaw,
            axis_heading=axis_heading,
            axis_error=axis_error,
            target_heading=desired_heading,
            yaw_error=yaw_error,
            distance_to_blocker=max(along_remaining, 0.0),
            cross_track_error=cross_track_error,
        )
        self._publish_cmd_vel(namespace, linear_x, angular_z)

    def _pre_lift_stop_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        self._publish_cmd_vel(namespace, 0.0, 0.0)
        start_time = self._docking_state.get("pre_lift_stop_start_time")
        if start_time is None:
            self._docking_state["pre_lift_stop_start_time"] = self.get_clock().now()
            return
        elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
        if elapsed < self.pre_lift_stop_duration_sec:
            return
        lift_target_position = self._docking_state.get(
            "lift_target_position",
            self.lift_target_position,
        )
        lift_action_label = (
            "lift lowering"
            if lift_target_position <= self.lift_completion_tolerance
            else "lift raising"
        )
        self._log_robot_info(
            namespace,
            "Pre-lift stop hold finished (%.2fs of zero cmd). Starting final in-place alignment before %s."
            % (self.pre_lift_stop_duration_sec, lift_action_label),
        )
        self._docking_state["phase"] = "lift_align"
        self._docking_state["pre_lift_stop_start_time"] = None
        self._lift_align_step(current_pose)

    def _repickup_mid_align_step(self, current_pose: tuple[float, float, float]) -> None:
        """팔레트 0.5 m 전 중간 정렬점: 제자리에서 flip-aware yaw 재정렬 후 접근 재개.

        - target(직진)/blocker(후진) 재픽업 공통. 정렬 목표는 팔레트 축 heading 이고,
          allow_lift_flip 이 켜져 있어 현재 yaw 가 180° 뒤집힌 상태여도 '잘못된 방향'으로
          보지 않고 {heading, heading+π} 중 가까운 축으로 스냅(불필요한 180° 스핀 방지).
        - yaw 오차가 tolerance 안에서 repickup_mid_align_settle_sec 동안 유지되면
          resume_phase(move_to_relocation / stay_reverse)로 복귀하고, 접근 ramp 를
          재시작(속도 점프 방지)한다.
        """
        namespace = self._docking_state["namespace"]
        _, _, current_yaw = current_pose
        stored_heading = self._docking_state.get(
            "repickup_mid_align_target_heading", current_yaw
        )
        target_heading = self._resolve_lift_align_target_heading(stored_heading, current_yaw)
        yaw_error = self._normalize_angle(target_heading - current_yaw)
        now = self.get_clock().now()

        if abs(yaw_error) <= self.repickup_mid_align_yaw_tolerance:
            self._publish_stop(namespace)
            still_since = self._docking_state.get("repickup_mid_align_still_since")
            if still_since is None:
                self._docking_state["repickup_mid_align_still_since"] = now
                still_since = now
            still_elapsed = (now - still_since).nanoseconds / 1e9
            if still_elapsed >= self.repickup_mid_align_settle_sec:
                resume_phase = self._docking_state.get(
                    "repickup_mid_align_resume_phase", "move_to_relocation"
                )
                self._log_robot_info(
                    namespace,
                    "Mid-course re-alignment finished (yaw_error=%.4f rad, target=%.3f). Resuming %s toward the pallet."
                    % (yaw_error, target_heading, resume_phase),
                )
                # 접근 ramp 재시작 → 정지 상태에서 부드럽게 재가속.
                self._docking_state["move_to_relocation_start_time"] = None
                self._docking_state["stay_reverse_ramp_start_time"] = None
                self._docking_state["repickup_mid_align_still_since"] = None
                self._docking_state["phase"] = resume_phase
                if resume_phase == "stay_reverse":
                    self._stay_reverse_step(current_pose)
                else:
                    self._move_to_relocation_step(current_pose)
            return

        # 아직 정렬 안 됨 → 정지 타이머 리셋 후 제자리 회전(빈 상태 기준 속도).
        self._docking_state["repickup_mid_align_still_since"] = None
        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="repickup_mid_align",
            current_pose=current_pose,
            target_heading=target_heading,
            stop_tolerance=self.pre_turn_brake_tolerance,
            gain=self.pre_turn_heading_gain,
            max_speed=self.pre_turn_max_angular_speed,
            reason="Flip-aware mid-course yaw re-alignment 0.5 m before the pallet (avoid wheel-pallet contact)",
        )

    def _resolve_lift_align_target_heading(
        self, target_heading: float, current_yaw: float
    ) -> float:
        """포크 양방향 삽입을 허용할 때 target_heading 을 현재 yaw 에 가까운 축(±π)으로 스냅.

        재픽업처럼 드롭 당시와 180° 반대로 진입해도 유효한 경우, 단일 heading 비교로는
        yaw_error≈π 가 되어 180° 제자리 회전을 시도(→ 파레트 바퀴 충돌)한다. flip 이
        허용되면 target_heading 과 target_heading+π 중 현재 yaw 에 가까운 쪽을 목표로
        삼아 불필요한 회전을 없앤다. 전역 파라미터와 현재 docking_state 플래그가 모두
        켜졌을 때만 적용된다.
        """
        if not self.lift_align_allow_flip:
            return target_heading
        if not (self._docking_state or {}).get("allow_lift_flip"):
            return target_heading
        flipped = self._normalize_angle(target_heading + math.pi)
        if abs(self._normalize_angle(flipped - current_yaw)) < abs(
            self._normalize_angle(target_heading - current_yaw)
        ):
            return flipped
        return target_heading

    def _lift_align_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        _, _, current_yaw = current_pose
        target_heading = self._resolve_lift_align_target_heading(
            self._docking_state["target_heading"], current_yaw
        )
        lift_target_position = self._docking_state.get(
            "lift_target_position",
            self.lift_target_position,
        )
        lift_action_label = (
            "lift lowering"
            if lift_target_position <= self.lift_completion_tolerance
            else "lift raising"
        )
        yaw_error = self._normalize_angle(target_heading - current_yaw)
        effective_gain = self._compute_lift_align_heading_gain(yaw_error)

        now = self.get_clock().now()
        last_log_time = self._docking_state.get("last_lift_align_log_time")
        if last_log_time is None or (now - last_log_time).nanoseconds / 1e9 >= 1.0:
            self._docking_state["last_lift_align_log_time"] = now
            self._log_robot_info(
                namespace,
                "Lift alignment state before %s: current_yaw=%.3f axis_heading=%.3f axis_error=%.3f brake_tolerance=%.3f completion_tolerance=%.3f gain=%.3f"
                % (
                    lift_action_label,
                    current_yaw,
                    target_heading,
                    yaw_error,
                    self.lift_align_tolerance,
                    self.lift_align_completion_tolerance,
                    effective_gain,
                ),
            )

        if abs(yaw_error) <= self.lift_align_completion_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Lift alignment finished for %s at yaw=%.3f target=%.3f within strict completion tolerance %.3f. Waiting for %.1fs of continuous yaw stillness before commanding the lift."
                % (
                    lift_action_label,
                    current_yaw,
                    target_heading,
                    self.lift_align_completion_tolerance,
                    self.lift_stillness_confirm_sec,
                ),
            )
            self._docking_state["phase"] = "settle"
            self._docking_state["settle_reference_pose"] = current_pose
            self._docking_state["settle_stable_since"] = self.get_clock().now()
            # per-tick yaw 무변화 검사 기준 시드 + 리셋 로그 스로틀 초기화.
            self._docking_state["settle_prev_pose"] = current_pose
            self._docking_state["settle_last_reset_log_time"] = None
            self._reset_lift_align_stall_state()
            return

        # 사용자 요청: lift_align 을 일정 각속도(YAML lift_align_rotation_speed, 현재 20°/6초 ≈ 0.0582 rad/s)로 구동.
        # 브레이크/floor/정지마찰 돌파 부스트가 얽힌 _run_forward_in_place_rotation_step
        # 을 우회하고 상수 속도를 직접 발행한다 (적재·무적재 동일). 완료 판정은 위쪽의
        # lift_align_completion_tolerance 게이트가 담당하므로 별도 감속 불필요.
        angular_z = math.copysign(self.lift_align_rotation_speed, yaw_error)
        angular_z = self._apply_lift_align_stall_boost(namespace, current_yaw, angular_z)
        self._publish_cmd_vel(namespace, 0.0, angular_z)

    def _reset_lift_align_stall_state(self) -> None:
        """lift_align 정체 감지 상태 초기화. lift_align 을 벗어날 때마다 호출."""
        if self._docking_state is None:
            return
        for key in (
            "lift_align_stall_prev_yaw",
            "lift_align_stall_since",
            "lift_align_stall_speed",
            "lift_align_stall_log_time",
        ):
            self._docking_state.pop(key, None)

    def _apply_lift_align_stall_boost(
        self, namespace: str, current_yaw: float, angular_z: float
    ) -> float:
        """lift_align 이 정지마찰에 걸려 안 돌면 각속도를 단계적으로 올린다.

        ★ 2026-08-07: lift_align 은 게인·브레이크·돌파 부스트를 전부 우회하고
        lift_align_rotation_speed(0.0873 rad/s = 5.0°/s) 상수만 발행한다. 그런데 이
        값이 Isaac 차동구동의 정지마찰 돌파 임계 근처라, 남은 오차가 1~2° 밖에
        안 되는데도 로봇이 물리적으로 한 발짝도 못 도는 사례가 반복됐다.
        속도 지령이 낮다 → 토크가 부족하다 → 안 움직인다 → 오차 그대로라 같은 낮은
        지령이 다시 나간다, 로 빠져나올 수 없는 고리가 된다.
        실측:
          - 2026-07-31 이전(0.0582 = 3.33°/s): 남은 오차 1.8°, 210초 정지, 6회 중 4회 실패
            → 0.0873 로 1.5배 올려 완화했으나 임계 근처라 재발
          - 2026-08-07 One_AMR 4주문 2회차: 남은 오차 1.83°(완료까지 1.03°만 남음),
            angular=0.087 을 206초 발행, current_yaw 가 소수 셋째 자리까지 불변
          - 같은 원인으로 3주문 10회 중 4회차 실패
        상수를 더 올리는 대신(또 임계 근처면 재발하고, 완료 임계가 0.8°로 촘촘해
        overshoot 위험) **안 도는 게 관측될 때만** 올린다. yaw 가 다시 움직이는 순간
        기본 속도로 되돌리므로 정지마찰만 깨고 정밀도는 그대로 유지된다.

        정체 판정은 'yaw 변화 < epsilon 이 stall_sec 연속'이다. AMCL update_min_a 가
        0.5°(0.0087 rad)이고 기본 속도가 5°/s 라 정상 회전 중에는 0.1초마다 pose 가
        갱신된다 — epsilon(0.2°)보다 크므로 오탐하지 않는다. 반대로 로봇이 완전히
        멈추면 AMCL 이 발행을 멈춰 yaw 가 그대로 굳으므로 확실히 잡힌다.
        """
        if self._docking_state is None or self.lift_align_stall_detect_sec <= 0.0:
            return angular_z
        base = abs(self.lift_align_rotation_speed)
        ceiling = max(base, self.in_place_breakaway_lift_align_static_max_angular_speed)
        now = self.get_clock().now()
        prev_yaw = self._docking_state.get("lift_align_stall_prev_yaw")
        stall_since = self._docking_state.get("lift_align_stall_since")
        speed = self._docking_state.get("lift_align_stall_speed")
        if prev_yaw is None or stall_since is None or speed is None:
            # 이 lift_align 진입의 첫 틱 — 기준만 심고 기본 속도로 나간다.
            self._docking_state["lift_align_stall_prev_yaw"] = current_yaw
            self._docking_state["lift_align_stall_since"] = now
            self._docking_state["lift_align_stall_speed"] = base
            return angular_z

        moved = (
            abs(self._normalize_angle(current_yaw - float(prev_yaw)))
            >= self.lift_align_stall_yaw_epsilon
        )
        if moved:
            # 돌기 시작했다 → 부스트 해제. 남은 미세 정렬은 기본 속도로 한다.
            if speed > base:
                self._log_robot_info(
                    namespace,
                    "lift_align started rotating again; dropping the stall boost "
                    "%.4f -> %.4f rad/s (%.2f -> %.2f deg/s)."
                    % (speed, base, math.degrees(speed), math.degrees(base)),
                )
            speed = base
            self._docking_state["lift_align_stall_since"] = now
        elif (now - stall_since).nanoseconds / 1e9 >= self.lift_align_stall_detect_sec:
            boosted = min(speed * self.lift_align_stall_boost_scale, ceiling)
            self._docking_state["lift_align_stall_since"] = now
            if boosted > speed:
                self._log_robot_info(
                    namespace,
                    "lift_align stalled for %.1fs with no yaw change (static friction). "
                    "Boosting angular speed %.4f -> %.4f rad/s (%.2f -> %.2f deg/s, "
                    "ceiling %.4f)."
                    % (
                        self.lift_align_stall_detect_sec,
                        speed,
                        boosted,
                        math.degrees(speed),
                        math.degrees(boosted),
                        ceiling,
                    ),
                )
            speed = boosted
        self._docking_state["lift_align_stall_prev_yaw"] = current_yaw
        self._docking_state["lift_align_stall_speed"] = speed
        return math.copysign(speed, angular_z)

    def _wait_pose_align_forward_step(self, current_pose: tuple[float, float, float]) -> None:
        """Capstone_workspace RELOCATING 패턴: reverse 로 wait_pose 도착 후 forward dock.

        - 선형 forward 모션 중 heading 보정으로 yaw 미세 정렬.
        - wait_pose_align_forward_distance 만큼 전진하면 pre_lift_stop 으로 전환.
        - 적재 상태로 in-place 회전이 마찰에 막히는 문제를 회피.
        """

        namespace = self._docking_state["namespace"]
        target_heading = self._docking_state["target_heading"]
        start_pose = self._docking_state.get("wait_pose_align_start_pose", current_pose)
        forward_distance_target = self._docking_state.get(
            "wait_pose_align_forward_distance",
            self.wait_pose_align_forward_distance,
        )
        current_x, current_y, current_yaw = current_pose
        dx = current_x - start_pose[0]
        dy = current_y - start_pose[1]
        along = math.cos(target_heading) * dx + math.sin(target_heading) * dy
        yaw_error = self._normalize_angle(target_heading - current_yaw)

        now = self.get_clock().now()

        # Option E: stay_reverse 의 -1.2 m/s 운동량이 forward dock 시작 시점까지
        # 남아있어 AMR 이 reverse 방향으로 추가 drift 하는 문제 회피.
        # 진입 후 wait_pose_align_initial_stop_sec 동안 cmd_vel=0 만 발행해서
        # 관성을 완전히 흡수한 뒤 전진을 시작한다.
        stop_start_time = self._docking_state.get("wait_pose_align_stop_start_time")
        if stop_start_time is None:
            self._docking_state["wait_pose_align_stop_start_time"] = now
            stop_start_time = now
        stop_elapsed = max(0.0, (now - stop_start_time).nanoseconds / 1e9)
        if stop_elapsed < self.wait_pose_align_initial_stop_sec:
            self._publish_cmd_vel(namespace, 0.0, 0.0)
            # 운동량 흡수 단계에서 위치가 계속 drift 하므로 start_pose 를 매 cycle
            # 갱신해서 forward 거리 측정이 "정지 해소된 순간부터" 시작되게 한다.
            self._docking_state["wait_pose_align_start_pose"] = current_pose
            return
        last_log_time = self._docking_state.get("wait_pose_align_last_log_time")
        if last_log_time is None or (now - last_log_time).nanoseconds / 1e9 >= 1.0:
            self._docking_state["wait_pose_align_last_log_time"] = now
            self._log_robot_info(
                namespace,
                "Wait-pose forward-dock state: along=%.3f / %.3f m, current_yaw=%.3f, "
                "target_heading=%.3f, yaw_error=%.4f rad."
                % (
                    along,
                    forward_distance_target,
                    current_yaw,
                    target_heading,
                    yaw_error,
                ),
            )

        if along >= forward_distance_target:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Wait-pose forward-dock finished (along=%.3f >= %.3f). Entering pre_lift_stop "
                "for fine lift_align with yaw_error=%.4f rad (%.2f deg)."
                % (
                    along,
                    forward_distance_target,
                    yaw_error,
                    math.degrees(yaw_error),
                ),
            )
            self._docking_state["phase"] = "pre_lift_stop"
            self._docking_state["pre_lift_stop_start_time"] = self.get_clock().now()
            self._docking_state["wait_pose_align_last_log_time"] = None
            return

        angular_z = max(
            -self.wait_pose_align_max_angular_speed,
            min(
                self.wait_pose_align_max_angular_speed,
                self.wait_pose_align_heading_gain * yaw_error,
            ),
        )
        self._publish_cmd_vel(
            namespace, self.wait_pose_align_forward_speed, angular_z
        )

    def _compute_lift_align_heading_gain(self, yaw_error: float) -> float:
        min_gain = self.lift_align_heading_gain
        max_gain = max(min_gain, self.lift_align_heading_gain_max)
        ramp_error = max(self.lift_align_deadband, self.lift_align_heading_gain_ramp_error)
        error_mag = abs(yaw_error)
        if max_gain <= min_gain or ramp_error <= self.lift_align_deadband:
            return min_gain

        normalized = (error_mag - self.lift_align_deadband) / (
            ramp_error - self.lift_align_deadband
        )
        normalized = max(0.0, min(1.0, normalized))
        return min_gain + ((max_gain - min_gain) * normalized)

    def _settle_before_lift_step(self) -> None:
        namespace = self._docking_state["namespace"]
        self._publish_stop(namespace)
        current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        if current_pose is None:
            return

        now = self.get_clock().now()

        # === 절대 yaw 재검증 (틀어진 채 리프트 방지) ===
        # 아래 drift 검사는 'settle 기준점으로부터 얼마나 움직였나'만 보므로, lift_align
        # 이 노이즈 낀 단발 샘플(<lift_align_completion_tolerance=0.005)로 조기 통과하면
        # 틀어진 pose 가 그대로 기준점이 되어 그 상태로 리프트된다. 여기서 매 틱 최신
        # AMCL 로 target_heading 대비 '절대' 오차를 다시 재서, 허용치를 넘으면 lift_align
        # 으로 되돌려 재정렬한다. => settle_sec 내내 target 대비 정렬을 유지해야만 리프트.
        target_heading = self._docking_state.get("target_heading")
        if target_heading is not None:
            target_heading = self._resolve_lift_align_target_heading(
                target_heading, current_pose[2]
            )
            abs_yaw_error = abs(self._normalize_angle(target_heading - current_pose[2]))
            if abs_yaw_error > self.lift_align_settle_yaw_tolerance:
                self._docking_state["phase"] = "lift_align"
                self._docking_state["settle_reference_pose"] = None
                self._docking_state["settle_stable_since"] = None
                self._docking_state["settle_prev_pose"] = None
                self._log_robot_info(
                    namespace,
                    "Settle yaw re-check FAILED: |target-yaw|=%.4f rad > settle tolerance %.4f rad. "
                    "Returning to lift_align for re-correction instead of lifting misaligned."
                    % (abs_yaw_error, self.lift_align_settle_yaw_tolerance),
                )
                self._lift_align_step(current_pose)
                return

        # === yaw 2초 안정 게이트 ===
        # 사용자 요구: 리프트 조건은 "yaw 가 confirm_sec 동안 변함이 없는지"로 판정한다.
        # AMCL 만 있으므로(속도 데이터 없음) 연속 AMCL yaw 샘플 차이로 무운동을 추정한다.
        # 2초 창은 AMCL 지연을 흡수: 진입 시 아직 회전 중이면 창 내에서 AMCL 이 반영해
        # 타이머가 리셋되고, 진짜로 멈춘 로봇만 2초 연속 안정 샘플을 만든다. (위치는 미사용)
        settle_reference_pose = self._docking_state.get("settle_reference_pose")
        settle_stable_since = self._docking_state.get("settle_stable_since")
        if settle_reference_pose is None or settle_stable_since is None:
            self._docking_state["settle_reference_pose"] = current_pose
            self._docking_state["settle_stable_since"] = now
            self._docking_state["settle_prev_pose"] = current_pose
            return

        prev_pose = self._docking_state.get("settle_prev_pose") or current_pose
        # (2) per-tick yaw 무변화: 직전 틱 대비 yaw 변화 (yaw-rate ≈ 0 프록시)
        tick_dyaw = abs(self._normalize_angle(current_pose[2] - prev_pose[2]))
        self._docking_state["settle_prev_pose"] = current_pose
        # (3) 창 시작점 대비 yaw 누적 drift: per-tick 임계 밑으로 느리게 도는 creep 차단
        settle_yaw_drift = abs(
            self._normalize_angle(current_pose[2] - settle_reference_pose[2])
        )

        if (
            tick_dyaw > self.lift_stillness_yaw_rate_tolerance
            or settle_yaw_drift > self.lift_precheck_yaw_tolerance
        ):
            elapsed_so_far = (now - settle_stable_since).nanoseconds / 1e9
            self._docking_state["settle_reference_pose"] = current_pose
            self._docking_state["settle_stable_since"] = now
            last_reset_log = self._docking_state.get("settle_last_reset_log_time")
            if last_reset_log is None or (now - last_reset_log).nanoseconds / 1e9 >= 1.0:
                self._docking_state["settle_last_reset_log_time"] = now
                self._log_robot_info(
                    namespace,
                    "Lift yaw-stillness reset (was %.2fs): tick_dyaw=%.4f rad yaw_drift=%.4f rad "
                    "exceeded tol (%.4f rad / %.4f rad). yaw still changing — restarting %.1fs window."
                    % (
                        elapsed_so_far,
                        tick_dyaw,
                        settle_yaw_drift,
                        self.lift_stillness_yaw_rate_tolerance,
                        self.lift_precheck_yaw_tolerance,
                        self.lift_stillness_confirm_sec,
                    ),
                )
            return

        elapsed = (now - settle_stable_since).nanoseconds / 1e9
        if elapsed < self.lift_stillness_confirm_sec:
            return

        self._log_robot_info(
            namespace,
            "Yaw stillness confirmed for %.1fs continuously (tick_dyaw=%.4f rad yaw_drift=%.4f rad). Starting lift phase."
            % (self.lift_stillness_confirm_sec, tick_dyaw, settle_yaw_drift),
        )
        self._docking_state["settle_reference_pose"] = None
        self._docking_state["settle_stable_since"] = None
        self._docking_state["settle_prev_pose"] = None
        self._docking_state["settle_last_reset_log_time"] = None
        self._docking_state["phase"] = "lift"
        self._docking_state["last_lift_publish_time"] = None
        self._lift_step()

    def _lift_step(self) -> None:
        namespace = self._docking_state["namespace"]
        now = self.get_clock().now()
        lift_requested = self._docking_state.get("lift_requested", False)
        lift_target_position = self._docking_state.get("lift_target_position", self.lift_target_position)
        lifting_upward = lift_target_position > self.lift_completion_tolerance
        post_reverse_stage = self._docking_state.get("post_reverse_stage")
        is_amr1_relocation_lowering = (
            not lifting_upward
            and self._mission_state is not None
            and namespace == self._mission_state.get("amr1_namespace")
            and post_reverse_stage == "amr1_return_home"
        )
        lift_completion_threshold = max(
            0.0,
            lift_target_position - self.lift_completion_tolerance,
        )
        lower_completion_threshold = max(0.0, self.lift_lower_completion_tolerance)

        if not lift_requested:
            self._write_lift_cmd(namespace, lift_target_position)
            self._docking_state["lift_requested"] = True
            self._docking_state["lift_request_time"] = now
            self._docking_state["last_lift_state_log_time"] = None
            self._docking_state["lift_peak_position"] = 0.0
            self._docking_state["lift_lowest_position"] = None
            if lifting_upward:
                self._set_robot_mission_state(
                    namespace,
                    "LIFTING_UP",
                    "Lift was commanded upward and the pallet is being picked while the AMR prepares to reverse.",
                )
                if (
                    self._mission_state is not None
                    and namespace == self._mission_state.get("amr2_namespace")
                ):
                    self._mission_state["relocate"] = True
                    self._log_robot_info(
                        namespace,
                        "AMR2 lift_up triggered relocate=True; subsequent AMR1 docking must enter RELOCATING flow.",
                    )
            else:
                self._set_robot_mission_state(
                    namespace,
                    "LOWERING",
                    "Lift was commanded down to place the pallet into the slot.",
                )
            self._log_robot_info(
                namespace,
                "Started lift phase for %s -> file command %s (%s=%.3f). Lift verification timer starts now."
                % (
                    self._docking_state["robot"].prim_path,
                    self.lift_cmd_file,
                    self.lift_joint_name,
                    lift_target_position,
                ),
            )
            return

        current_lift = self._read_lift_state(namespace)
        peak_lift = float(self._docking_state.get("lift_peak_position", 0.0))
        lowest_lift = self._docking_state.get("lift_lowest_position")
        if current_lift is not None:
            peak_lift = max(peak_lift, current_lift)
            self._docking_state["lift_peak_position"] = peak_lift
            if lowest_lift is None:
                lowest_lift = current_lift
            else:
                lowest_lift = min(float(lowest_lift), current_lift)
            self._docking_state["lift_lowest_position"] = lowest_lift
        last_log_time = self._docking_state.get("last_lift_state_log_time")
        if current_lift is not None:
            if last_log_time is None or (now - last_log_time).nanoseconds / 1e9 >= 1.0:
                self._docking_state["last_lift_state_log_time"] = now
                if lifting_upward:
                    self._log_robot_info(
                        namespace,
                        "Lift state: current=%.4f target=%.4f complete_at>=%.4f"
                        % (
                            current_lift,
                            lift_target_position,
                            lift_completion_threshold,
                        ),
                    )
                else:
                    self._log_robot_info(
                        namespace,
                        "Lift state: current=%.4f target=%.4f complete_at<=%.4f"
                        % (
                            current_lift,
                            lift_target_position,
                            lower_completion_threshold,
                        ),
                    )
            lift_complete = False
            if lifting_upward:
                lift_complete = current_lift >= lift_completion_threshold
            else:
                # 하강(내려놓기) 이중 게이트: (1) 완전히 내려오고(<= lower_completion_threshold)
                # (2) lift 가 lift_lower_settle_still_sec 동안 '움직임 없이'(연속 샘플 변화
                # < epsilon) 유지돼야 완료. 포크가 아직 내려오는 중(값이 계속 변함)에 로봇이
                # 움직여 팔레트를 끌지 않도록, 완전히 멈춘 뒤에만 다음 동작으로 넘어간다.
                fully_down = (
                    current_lift is not None
                    and current_lift <= lower_completion_threshold
                )
                if fully_down:
                    prev_lift = self._docking_state.get("lift_lower_prev_position")
                    still_since = self._docking_state.get("lift_lower_still_since")
                    moving = (
                        prev_lift is None
                        or still_since is None
                        or abs(current_lift - float(prev_lift))
                        > self.lift_lower_settle_still_epsilon
                    )
                    if moving:
                        # 아직 미세하게 움직이는 중(또는 첫 진입) → 정지 타이머 리셋
                        still_since = now
                        self._docking_state["lift_lower_still_since"] = now
                    self._docking_state["lift_lower_prev_position"] = current_lift
                    still_elapsed = (now - still_since).nanoseconds / 1e9
                    lift_complete = still_elapsed >= self.lift_lower_settle_still_sec
                    if not lift_complete:
                        if last_log_time is None or (now - last_log_time).nanoseconds / 1e9 >= 1.0:
                            self._log_robot_info(
                                namespace,
                                "Lift fully down (%.4f m <= %.4f m); waiting for %.2fs of stillness "
                                "before moving (still for %.2fs so far)."
                                % (
                                    current_lift,
                                    lower_completion_threshold,
                                    self.lift_lower_settle_still_sec,
                                    still_elapsed,
                                ),
                            )
                else:
                    # 아직 완전히 안 내려옴 → 정지 타이머/기준값 클리어
                    self._docking_state["lift_lower_still_since"] = None
                    self._docking_state["lift_lower_prev_position"] = None
            if lift_complete:
                if lifting_upward and post_reverse_stage == "one_amr_after_blocker_wait_pickup":
                    if self._mission_state is not None:
                        self._mission_state["one_amr_sequence"] = "return_with_blocker_for_relocation"
                    self._log_robot_info(
                        namespace,
                        "Blocker pallet pickup at wait pose verified. Reversing directly back toward the shared pre_dock before relocation."
                    )
                    self._start_loaded_reverse_to_pre_dock_for_relocation(
                        self._latest_amcl_pose_by_namespace[namespace]
                    )
                    return
                if lifting_upward and post_reverse_stage == "one_amr_after_target_wait_pickup":
                    if self._mission_state is not None:
                        self._mission_state["one_amr_sequence"] = "target_to_packing"
                    self._log_robot_info(
                        namespace,
                        "Target pallet pickup at target wait pose verified. Sending Nav2 goal to PackingStation."
                    )
                    self._send_one_amr_target_packing_goal(
                        self._latest_amcl_pose_by_namespace[namespace]
                    )
                    return
                if (
                    not lifting_upward
                    and post_reverse_stage == "one_amr_return_for_target_dig"
                ):
                    blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                    self._remember_wait_pose_drop_position(
                        "blocker_wait_drop_pose",
                        self._latest_amcl_pose_by_namespace[namespace],
                        blocker,
                    )
                    self._log_robot_info(
                        namespace,
                        "blocker_pallet_wait_pose lift lowering verified. Starting empty manual return to the shared pre_dock for the second digging cycle."
                    )
                    self._start_manual_return_to_pre_dock_for_target_dig(
                        self._latest_amcl_pose_by_namespace[namespace]
                    )
                    return
                if (
                    not lifting_upward
                    and post_reverse_stage == "one_amr_after_target_wait_drop"
                ):
                    current_pose = self._latest_amcl_pose_by_namespace[namespace]
                    retreat_pose, _retreat_yaw = self._compute_amr1_retreat_pose(current_pose)
                    blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                    target = None if self._mission_state is None else self._mission_state.get("target")
                    self._remember_wait_pose_drop_position(
                        "target_wait_drop_pose",
                        current_pose,
                        target,
                    )
                    self._log_robot_info(
                        namespace,
                        "Target pallet lowering at target wait pose verified. Returning to pre_dock to re-pick the blocker via 180deg turn + reverse insertion (mirror of the blocker drop)."
                    )
                    self._start_blocker_repickup_return(current_pose, blocker)
                    return
                if (
                    is_amr1_relocation_lowering
                ):
                    if self._mission_state is not None and self._mission_state.get("amr2_namespace") is None:
                        self._mission_state["one_amr_sequence"] = "blocker_relocation_complete"
                    self._record_result_event(
                        "amr1_relocation_placed_time",
                        "AMR1 finished lowering the blocker pallet into the former target pallet slot.",
                    )
                self._log_robot_info(
                    namespace,
                    "Lift phase verified: current=%.4f target=%.4f threshold=%.4f. Starting reverse phase immediately."
                    % (
                        current_lift,
                        lift_target_position,
                        lift_completion_threshold if lifting_upward else lower_completion_threshold,
                    ),
                )
                self._docking_state["phase"] = "reverse"
                self._docking_state["start_pose"] = self._latest_amcl_pose_by_namespace[namespace]
                self._docking_state["carrying_load"] = lift_target_position > self.lift_state_tolerance
                if not lifting_upward:
                    self._set_robot_mission_state(
                        namespace,
                        "RETURNING",
                        "Lift was lowered successfully. The AMR is reversing back toward the shared pre_dock.",
                    )
                elif self._mission_state is not None:
                    self._set_robot_mission_state(
                        namespace,
                        "TRANSPORTING",
                        "Lift was raised successfully. The AMR is reversing back toward the shared pre_dock with the lifted pallet.",
                    )
                return

        request_time = self._docking_state.get("lift_request_time")
        if request_time is not None:
            elapsed = (now - request_time).nanoseconds / 1e9
            if elapsed >= self.lift_verify_timeout_sec:
                best_observed_lift = peak_lift
                if current_lift is not None:
                    best_observed_lift = max(best_observed_lift, current_lift)
                best_observed_lower = lowest_lift
                if current_lift is not None:
                    best_observed_lower = current_lift if best_observed_lower is None else min(float(best_observed_lower), current_lift)
                if lifting_upward:
                    if best_observed_lift >= self.lift_timeout_reverse_min_position:
                        # 재픽업(옵션 A/타겟) 라우팅: 리프트가 threshold 까지는 못 갔지만
                        # lift_timeout_reverse_min_position 이상 올라왔으면 팔레트는 실려 있다.
                        # success-path(4222/4233) 와 동일하게 post_reverse_stage 를 먼저 확인해
                        # relocation/packing 으로 넘긴다. 이게 없으면 timeout 경로가 generic
                        # reverse 로 떨어져 초기 블로커 운반→ALIGNING_TO_BLOCKER_WAIT→드롭 흐름을
                        # 재실행하고, 방금 재픽업한 팔레트를 다시 내려놓는다.
                        if post_reverse_stage == "one_amr_after_blocker_wait_pickup":
                            if self._mission_state is not None:
                                self._mission_state["one_amr_sequence"] = (
                                    "return_with_blocker_for_relocation"
                                )
                            self._log_robot_warning(
                                namespace,
                                "Blocker re-pickup lift verify timed out but reached %.4f m (>= %.4f m). Moving forward toward the shared pre_dock for relocation (not re-dropping)."
                                % (
                                    best_observed_lift,
                                    self.lift_timeout_reverse_min_position,
                                ),
                            )
                            self._start_loaded_reverse_to_pre_dock_for_relocation(
                                self._latest_amcl_pose_by_namespace[namespace]
                            )
                            return
                        if post_reverse_stage == "one_amr_after_target_wait_pickup":
                            if self._mission_state is not None:
                                self._mission_state["one_amr_sequence"] = "target_to_packing"
                            self._log_robot_warning(
                                namespace,
                                "Target re-pickup lift verify timed out but reached %.4f m (>= %.4f m). Sending Nav2 goal to PackingStation (not re-dropping)."
                                % (
                                    best_observed_lift,
                                    self.lift_timeout_reverse_min_position,
                                ),
                            )
                            self._send_one_amr_target_packing_goal(
                                self._latest_amcl_pose_by_namespace[namespace]
                            )
                            return
                        self._log_robot_warning(
                            namespace,
                            "Lift verify timeout after %.1fs, but lift reached %.4f m (threshold %.4f m). Proceeding to reverse phase."
                            % (
                                self.lift_verify_timeout_sec,
                                best_observed_lift,
                                self.lift_timeout_reverse_min_position,
                            ),
                        )
                        self._docking_state["phase"] = "reverse"
                        self._docking_state["start_pose"] = self._latest_amcl_pose_by_namespace[namespace]
                        self._docking_state["carrying_load"] = True
                        self._set_robot_mission_state(
                            namespace,
                        "TRANSPORTING",
                        "Lift verify timed out near the pickup threshold; the AMR is reversing back toward the shared pre_dock with the lifted pallet.",
                    )
                        return
                else:
                    if (
                        best_observed_lower is not None
                        and float(best_observed_lower) <= lower_completion_threshold
                    ):
                        if post_reverse_stage == "one_amr_return_for_target_dig":
                            blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                            self._remember_wait_pose_drop_position(
                                "blocker_wait_drop_pose",
                                self._latest_amcl_pose_by_namespace[namespace],
                                blocker,
                            )
                            self._log_robot_warning(
                                namespace,
                                "blocker_pallet_wait_pose lift lowering timed out near the placement threshold, but the AMR is close enough to continue with the empty return to the shared pre_dock."
                            )
                            self._start_manual_return_to_pre_dock_for_target_dig(
                                self._latest_amcl_pose_by_namespace[namespace]
                            )
                            return
                        if post_reverse_stage == "one_amr_after_target_wait_drop":
                            current_pose = self._latest_amcl_pose_by_namespace[namespace]
                            retreat_pose, _retreat_yaw = self._compute_amr1_retreat_pose(current_pose)
                            blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                            target = None if self._mission_state is None else self._mission_state.get("target")
                            self._remember_wait_pose_drop_position(
                                "target_wait_drop_pose",
                                current_pose,
                                target,
                            )
                            self._log_robot_warning(
                                namespace,
                                "Target wait-pose lowering timed out; returning to pre_dock to re-pick the blocker via 180deg turn + reverse insertion."
                            )
                            self._start_blocker_repickup_return(current_pose, blocker)
                            return
                        self._log_robot_warning(
                            namespace,
                            "Lift lower verify timeout after %.1fs, but lift descended to %.4f m (threshold %.4f m). Proceeding to reverse phase."
                            % (
                                self.lift_verify_timeout_sec,
                                float(best_observed_lower),
                                lower_completion_threshold,
                            ),
                        )
                        if (
                            namespace == (None if self._mission_state is None else self._mission_state.get("amr1_namespace"))
                            and self._docking_state.get("post_reverse_stage") == "amr1_return_home"
                        ):
                            self._record_result_event(
                                "amr1_relocation_placed_time",
                                "AMR1 finished lowering the blocker pallet into the former target pallet slot.",
                            )
                        self._docking_state["phase"] = "reverse"
                        self._docking_state["start_pose"] = self._latest_amcl_pose_by_namespace[namespace]
                        self._docking_state["carrying_load"] = False
                        self._set_robot_mission_state(
                            namespace,
                            "RETURNING",
                            "Lift lowering timed out near the placement threshold, but the AMR is close enough to reverse back toward the shared pre_dock.",
                        )
                        return
                self._log_robot_warning(
                    namespace,
                    "Lift verify timeout after %.1fs. state_file=%s current=%s"
                    % (
                        self.lift_verify_timeout_sec,
                        self.lift_state_file,
                        "N/A" if current_lift is None else f"{current_lift:.4f}",
                    ),
                )
                self._log_robot_warning(
                    namespace,
                    "Best observed lift during the %.1fs window was %.4f m and lowest observed lift was %s, but the completion threshold is %s%.4f m."
                    % (
                        self.lift_verify_timeout_sec,
                        best_observed_lift,
                        "N/A" if best_observed_lower is None else f"{float(best_observed_lower):.4f}",
                        ">=" if lifting_upward else "<=",
                        lift_completion_threshold if lifting_upward else lower_completion_threshold,
                    ),
                )
                self._log_robot_warning(
                    namespace,
                    "Run isaac_lift_bridge.py in Isaac Sim Script Editor and verify Dynamic Control can find lift_joint.",
                )
                if not lifting_upward and post_reverse_stage == "one_amr_return_for_target_dig":
                    blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                    self._remember_wait_pose_drop_position(
                        "blocker_wait_drop_pose",
                        self._latest_amcl_pose_by_namespace[namespace],
                        blocker,
                    )
                    self._log_robot_warning(
                        namespace,
                        "blocker_pallet_wait_pose lift lowering did not reach the strict threshold before timeout, but the AMR will still reverse empty to the shared pre_dock so the second digging cycle can continue."
                    )
                    self._start_manual_return_to_pre_dock_for_target_dig(
                        self._latest_amcl_pose_by_namespace[namespace]
                    )
                    return
                self._log_robot_warning(
                    namespace,
                    "Lift verify failed but proceeding to reverse phase so the AMR can leave the slot.",
                )
                if not lifting_upward and post_reverse_stage == "one_amr_after_target_wait_drop":
                    current_pose = self._latest_amcl_pose_by_namespace[namespace]
                    retreat_pose, _retreat_yaw = self._compute_amr1_retreat_pose(current_pose)
                    blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                    target = None if self._mission_state is None else self._mission_state.get("target")
                    self._remember_wait_pose_drop_position(
                        "target_wait_drop_pose",
                        current_pose,
                        target,
                    )
                    self._start_blocker_repickup_return(current_pose, blocker)
                    return
                if (
                    not lifting_upward
                    and namespace == (None if self._mission_state is None else self._mission_state.get("amr1_namespace"))
                    and self._docking_state.get("post_reverse_stage") == "amr1_return_home"
                ):
                    self._record_result_event(
                        "amr1_relocation_placed_time",
                        "AMR1 lift lower verification failed; proceeding to reverse anyway to clear the slot.",
                    )
                self._docking_state["phase"] = "reverse"
                self._docking_state["start_pose"] = self._latest_amcl_pose_by_namespace[namespace]
                self._docking_state["carrying_load"] = lifting_upward
                self._set_robot_mission_state(
                    namespace,
                    "TRANSPORTING" if lifting_upward else "RETURNING",
                    "Lift verify failed; reversing to clear the slot regardless.",
                )

    def _compute_ramped_reverse_speed(self, ramp_key: str) -> float:
        if self._docking_state.get(ramp_key) is None:
            self._docking_state[ramp_key] = self.get_clock().now()
        elapsed_sec = (
            self.get_clock().now() - self._docking_state[ramp_key]
        ).nanoseconds / 1e9
        progress = min(1.0, elapsed_sec / max(self.reverse_ramp_duration_sec, 1e-6))
        ramped = self.reverse_ramp_start_speed + (
            self.reverse_speed - self.reverse_ramp_start_speed
        ) * progress
        return min(self.reverse_speed, ramped)

    def _apply_linear_stall_boost(
        self, namespace: str, current_x: float, current_y: float, speed: float
    ) -> float:
        """직선 이동 stall 복구 부스트 (회전용 breakaway 의 직선 버전).

        이동 명령이 나가는데도 linear_stall_window_sec 동안 실제 이동이
        linear_stall_progress_threshold 미만이면 '멈춤'으로 보고 속도 상한을 풀어
        speed*boost_scale 로 밀어 정지마찰/드래그를 돌파한다. threshold 이상 진전이
        감지되면 부스트 해제 후 정상 상한(reverse_speed)으로 복귀한다. 부스트 상태는
        docking_state 에 저장되며, 새 이동 시 docking_state 가 새로 만들어져 초기화된다.
        """
        if self._docking_state is None:
            return speed
        now = self.get_clock().now()
        last_pos = self._docking_state.get("linear_stall_checkpoint_pos")
        last_time = self._docking_state.get("linear_stall_checkpoint_time")
        boosting = bool(self._docking_state.get("linear_stall_boosting", False))
        if last_pos is None or last_time is None:
            self._docking_state["linear_stall_checkpoint_pos"] = (current_x, current_y)
            self._docking_state["linear_stall_checkpoint_time"] = now
            return speed
        moved = math.hypot(current_x - last_pos[0], current_y - last_pos[1])
        if moved >= self.linear_stall_progress_threshold:
            # 정상 진전 → 체크포인트 갱신 + 부스트 해제(정상 상한 복귀).
            self._docking_state["linear_stall_checkpoint_pos"] = (current_x, current_y)
            self._docking_state["linear_stall_checkpoint_time"] = now
            if boosting:
                self._docking_state["linear_stall_boosting"] = False
                self._log_robot_info(
                    namespace,
                    "Linear stall boost released: motion resumed (moved %.3f m ≥ %.3f m). Back to normal speed cap."
                    % (moved, self.linear_stall_progress_threshold),
                )
            return speed
        stalled_sec = max(0.0, (now - last_time).nanoseconds / 1e9)
        if stalled_sec >= self.linear_stall_window_sec:
            if not boosting:
                self._docking_state["linear_stall_boosting"] = True
                self._log_robot_info(
                    namespace,
                    "Linear stall detected: moved only %.3f m (< %.3f m) in %.1fs while commanding motion. "
                    "Boosting speed to %.1fx to break free."
                    % (
                        moved,
                        self.linear_stall_progress_threshold,
                        stalled_sec,
                        self.linear_stall_boost_scale,
                    ),
                )
            return speed * self.linear_stall_boost_scale
        return speed

    def _apply_terminal_linear_brake(self, speed: float, distance_remaining: float) -> float:
        if distance_remaining <= 0.0:
            return 0.0

        braked_speed = speed
        if distance_remaining < self.manual_terminal_brake_distance:
            brake_progress = max(
                0.0,
                min(
                    1.0,
                    distance_remaining / max(self.manual_terminal_brake_distance, 1e-6),
                ),
            )
            brake_scale = brake_progress ** 2
            brake_target = self.manual_terminal_creep_speed + (
                speed - self.manual_terminal_creep_speed
            ) * brake_scale
            braked_speed = min(braked_speed, brake_target)

        if distance_remaining < self.manual_terminal_final_brake_distance:
            final_progress = max(
                0.0,
                min(
                    1.0,
                    distance_remaining
                    / max(self.manual_terminal_final_brake_distance, 1e-6),
                ),
            )
            final_scale = final_progress ** 2
            final_target = self.manual_terminal_final_speed + (
                self.manual_terminal_creep_speed - self.manual_terminal_final_speed
            ) * final_scale
            braked_speed = min(braked_speed, final_target)

        return max(self.manual_terminal_final_speed, braked_speed)

    def _apply_dock_style_reverse_brake(
        self,
        speed: float,
        distance_remaining: float,
        creep_distance: float,
        creep_speed: float,
    ) -> float:
        """전진 도킹(_dock_forward_step)과 동일한 '단계형(step-cap)' 감속을 후진 이동에 적용.

        기존 후진 감속(선형/지수 taper + _apply_terminal_linear_brake 연속 감속) 대신,
        전진 도킹처럼 creep_distance 밖에서는 램프 속도를 그대로 쓰고, creep_distance
        안으로 들어오면 creep_speed 로 속도 상한을 '평평하게' 고정(flat creep)한다.
        최종 정지는 각 스텝의 도착 판정(_publish_stop)이 담당하므로 여기서는 감속만 한다.
        (참고: _dock_forward_step line 3474 의 `if along_remaining <= dock_creep_distance` 로직)
        """
        if distance_remaining <= creep_distance:
            return min(speed, creep_speed)
        return speed

    def _apply_staged_reverse_brake(
        self, speed: float, distance_remaining: float
    ) -> float:
        """임시배치(2.2m) 후진 이동용 2단계 감속 상한.

        멀리서부터 단계적으로 상한을 낮춰 flat-cap(0.6m→0.12)의 급격한 컷으로 인한
        오버슈트/재이동을 없앤다:
          - distance > stage1_distance         : 램프 속도 그대로 (전속)
          - stage2_distance < distance ≤ stage1: stage1_speed 로 캡 (기본 1.0m→0.3)
          - distance ≤ stage2_distance         : stage2_speed 로 캡 (기본 0.5m→0.2)
        """
        if distance_remaining <= self.stay_reverse_brake_stage2_distance:
            return min(speed, self.stay_reverse_brake_stage2_speed)
        if distance_remaining <= self.stay_reverse_brake_stage1_distance:
            return min(speed, self.stay_reverse_brake_stage1_speed)
        return speed

    def _reverse_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        robot = self._docking_state["robot"]
        blocker = self._docking_state["blocker"]
        approach_axis = self._docking_state["approach_axis"]
        approach_sign = self._docking_state["approach_sign"]
        current_x, current_y, current_yaw = current_pose
        pre_dock_pose = self._docking_state["pre_dock_pose"]
        distance_to_pre_dock = math.hypot(
            current_x - pre_dock_pose.x,
            current_y - pre_dock_pose.y,
        )
        if approach_axis == "x":
            along_signed = approach_sign * (current_x - pre_dock_pose.x)
        else:
            along_signed = approach_sign * (current_y - pre_dock_pose.y)
        if along_signed <= self.reverse_arrive_tolerance:
            self._publish_stop(namespace)
            if (
                self._docking_state.get("post_reverse_stage") == "amr1_return_home"
                and self._mission_state is not None
                and namespace == self._mission_state.get("amr1_namespace")
            ):
                if self._mission_state.get("amr2_namespace") is None and self._mission_state.get("one_amr_sequence") == "blocker_relocation_complete":
                    target_wait_pose, _target_wait_heading = self._compute_target_pallet_wait_pose()
                    # 목적지 = 타겟 드롭 지점 + '이동방향(pre_dock→타겟, 이번엔 −y)'으로
                    # target_repickup_forward_offset(0.25) 만큼 더 간 지점 → 팔레트를 지나 정지
                    # 후 lift. drop heading 방향 offset(_get_reacquire_pallet_pose)은 pre_dock
                    # 쪽(팔레트 앞)으로 가서 팔레트 전에 멈추므로 쓰지 않는다. 정렬 heading 도
                    # 이 진행방향(atan2(drop−cur))으로 맞춘다.
                    target_drop_pose = self._mission_state.get("target_wait_drop_pose")
                    if not isinstance(target_drop_pose, Pose3D):
                        target_drop_pose = target_wait_pose
                    # ★ 2026-08-04: D/E/F 임시배치 x 편심 보정. 여기서 한 번 되밀어 두면
                    # 진행 heading·최종 목적지·중간정렬 기준점이 모두 같은 기준을 쓴다.
                    target_lateral_x = self._repickup_lateral_offset_x("target")
                    if abs(target_lateral_x) >= 1e-6:
                        target_drop_pose = Pose3D(
                            target_drop_pose.x + target_lateral_x,
                            target_drop_pose.y,
                            target_drop_pose.z,
                        )
                        self._log_robot_info(
                            namespace,
                            "Target re-pickup lateral offset applied for line %s: x %+.3f m "
                            "(drop pose → (%.3f, %.3f))."
                            % (
                                self._current_pallet_line(),
                                target_lateral_x,
                                target_drop_pose.x,
                                target_drop_pose.y,
                            ),
                        )
                    target_wait_pickup_heading = math.atan2(
                        target_drop_pose.y - current_pose[1],
                        target_drop_pose.x - current_pose[0],
                    )
                    target_destination_pose = Pose3D(
                        target_drop_pose.x
                        + self.target_repickup_forward_offset * math.cos(target_wait_pickup_heading),
                        target_drop_pose.y
                        + self.target_repickup_forward_offset * math.sin(target_wait_pickup_heading),
                        target_drop_pose.z,
                    )
                    self.get_logger().info(
                        "AMR1 returned to the shared pre_dock after blocker relocation. Starting in-place alignment first, then straight manual move to target wait pose at (%.3f, %.3f), travel_heading=%.3f."
                        % (
                            target_destination_pose.x,
                            target_destination_pose.y,
                            target_wait_pickup_heading,
                        )
                    )
                    self._start_one_amr_manual_move_with_align(
                        current_pose=current_pose,
                        destination_pose=target_destination_pose,
                        target_heading=target_wait_pickup_heading,
                        align_phase="target_wait_pickup_align",
                        align_state_name="ALIGNING_TO_TARGET_WAIT_PICKUP",
                        align_state_message="AMR1 finished blocker relocation and is rotating at the shared pre_dock to face the remembered target wait location.",
                        move_state_name="MOVE_TO_TARGET_WAIT_POSE",
                        move_state_message="AMR1 finished blocker relocation and is moving toward the target wait pose to pick the target pallet again.",
                        sequence="move_to_target_wait_pickup",
                        carrying_load=False,
                        blocker_for_logs=self._mission_state.get("target"),
                    )
                    # 타겟 재픽업(직진 접근): 접근 속도 0.5 m/s 로 제한 + 팔레트 0.5 m 전에
                    # flip-aware 중간 정렬 1회. 바퀴가 팔레트에 닿지 않도록 최종 삽입 전에
                    # yaw 를 팔레트 축으로 재정렬한다.
                    if self._docking_state is not None:
                        self._docking_state["move_speed_override"] = (
                            self.target_repickup_approach_speed
                        )
                        self._docking_state["repickup_mid_align_pending"] = True
                        # 중간정렬 정지 기준 = offset 적용 전 드롭 위치(target_drop_pose).
                        # 목적지는 드롭+offset 이지만 정지는 드롭 위치 1.0 m 전에서.
                        self._docking_state["repickup_mid_align_ref_pose"] = target_drop_pose
                        self._docking_state["allow_lift_flip"] = True
                    return
                self.get_logger().info(
                    "AMR1 returned to target pre-dock after blocker re-placement. Sending Nav2 goal to AMR1 initial position from pre-dock directly."
                )
                self._manual_control_namespaces.discard(namespace)
                self._docking_state = None
                self._send_amr1_home_goal(current_pose)
                return
            if (
                self._mission_state is not None
                and namespace == self._mission_state.get("amr1_namespace")
                and not self._mission_state.get("amr1_retreat_sent")
            ):
                one_amr_sequence = self._mission_state.get("one_amr_sequence")
                if one_amr_sequence == "target_second_dig":
                    self._record_result_event(
                        "amr1_target_returned_pre_dock_with_load_time",
                        "AMR1 returned to the shared pre_dock after lifting the target pallet during the second digging cycle.",
                    )
                    retreat_pose, retreat_yaw = self._compute_target_pallet_wait_pose()
                    self._mission_state["one_amr_sequence"] = "target_transport_to_wait_pose"
                    phase_label = "target wait pose"
                    mission_message = "AMR1 returned to the shared pre_dock with the lifted target pallet and is rotating to face target wait pose."
                else:
                    retreat_pose, retreat_yaw = self._compute_amr1_retreat_pose(current_pose)
                    self._mission_state["amr1_retreat_sent"] = True
                    self._mission_state["amr1_departed_pre_dock_with_load"] = True
                    phase_label = "blocker_pallet_wait_pose"
                    mission_message = "AMR1 returned to the shared pre_dock with the lifted blocker pallet and is rotating to face blocker_pallet_wait_pose."
                self.get_logger().info(
                    "AMR1 returned to pre-dock with lifted pallet. Starting reverse %s phase toward (%.3f, %.3f), reverse_heading=%.3f while keeping lift raised."
                    % (
                        phase_label,
                        retreat_pose.x,
                        retreat_pose.y,
                        retreat_yaw,
                    )
                )
                if one_amr_sequence == "target_second_dig":
                    self._set_robot_mission_state(
                        namespace,
                        "ALIGNING_TO_TARGET_WAIT",
                        mission_message,
                    )
                    self._docking_state["phase"] = "target_wait_align"
                    self._docking_state["target_wait_align_settle_still_since"] = None
                    self._docking_state["target_wait_pose"] = retreat_pose
                    self._docking_state["target_wait_heading"] = retreat_yaw
                    self._docking_state["target_wait_start_pose"] = current_pose
                    self._docking_state["align_bootstrap_until"] = (
                        self.get_clock().now().nanoseconds / 1e9
                    ) + self.align_bootstrap_duration_sec
                    self._target_wait_align_step(current_pose)
                else:
                    self._set_robot_mission_state(
                        namespace,
                        "ALIGNING_TO_BLOCKER_WAIT",
                        "AMR1 returned to the shared pre_dock with the lifted blocker pallet and is rotating to face blocker_pallet_wait_pose.",
                    )
                    self._docking_state["phase"] = "stay_align"
                    self._docking_state["stay_align_settle_still_since"] = None
                    self._docking_state["blocker_wait_pose"] = retreat_pose
                    self._docking_state["blocker_wait_heading"] = retreat_yaw
                    self._docking_state["blocker_wait_start_pose"] = current_pose
                    self._docking_state["align_bootstrap_until"] = (
                        self.get_clock().now().nanoseconds / 1e9
                    ) + self.align_bootstrap_duration_sec
                    self._stay_align_step(current_pose)
                return
            if (
                self._mission_state is not None
                and namespace == self._mission_state.get("amr2_namespace")
                and not self._mission_state.get("amr2_packing_sent")
            ):
                self._record_result_event(
                    "amr2_returned_pre_dock_with_target_time",
                    "AMR2 returned to the shared pre_dock after lifting the target pallet.",
                )
                packing_pose = self._compute_packing_station_pose()
                packing_heading = math.atan2(
                    packing_pose.y - current_pose[1],
                    packing_pose.x - current_pose[0],
                )
                self._mission_state["amr2_packing_sent"] = True
                self.get_logger().info(
                    "AMR2 returned to pre-dock with target pallet. Sending Nav2 goal to PackingStation immediately from pre-dock at (%.3f, %.3f), yaw=%.3f."
                    % (
                        packing_pose.x,
                        packing_pose.y,
                        packing_heading,
                    )
                )
                context = {
                    "stage": "amr2_packing_station",
                    "robot": robot,
                    "namespace": namespace,
                    "blocker": blocker,
                    "target": blocker,
                    "pre_dock_process": PreDockProcessResult(
                        blocker_name=blocker.name,
                        target_name=blocker.name,
                        approach_axis=self._docking_state["approach_axis"],
                        approach_sign=self._docking_state["approach_sign"],
                        pre_dock_pose=packing_pose,
                        pre_dock_yaw=packing_heading,
                    ),
                }
                self._manual_control_namespaces.discard(namespace)
                self._docking_state = None
                self._send_nav_goal(context)
                return
            self.get_logger().info(
                "Reverse phase finished at pre-dock distance %.3f m. Docking sequence completed."
                % distance_to_pre_dock
            )
            self._manual_control_namespaces.discard(namespace)
            self._docking_state = None
            return

        direction_x = 0.0
        direction_y = 0.0
        if approach_axis == "x":
            direction_x = float(approach_sign)
        else:
            direction_y = float(approach_sign)

        base_heading = self._docking_state["target_heading"]
        relative_x = current_x - blocker.pose.x
        relative_y = current_y - blocker.pose.y
        cross_track_error = (-direction_y * relative_x) + (direction_x * relative_y)
        heading_correction = math.atan(
            self.dock_cross_track_heading_gain * cross_track_error
        )
        heading_limit = self.dock_near_cross_track_heading_limit
        heading_correction = max(
            -heading_limit,
            min(heading_limit, heading_correction),
        )
        desired_heading = self._normalize_angle(base_heading + heading_correction)
        yaw_error = self._normalize_angle(desired_heading - current_yaw)
        angular_z = max(
            -self.dock_near_max_angular_speed,
            min(self.dock_near_max_angular_speed, self.dock_near_heading_gain * yaw_error),
        )

        ramped_speed = self._compute_ramped_reverse_speed("reverse_ramp_start_time")
        # 전진 도킹 방식 감속: reverse_brake_distance 안에서 reverse_creep_speed 로 상한 고정.
        ramped_speed = self._apply_dock_style_reverse_brake(
            ramped_speed,
            max(along_signed, 0.0),
            self.reverse_brake_distance,
            self.reverse_creep_speed,
        )
        self._publish_cmd_vel(namespace, -ramped_speed, angular_z)

    def _packing_backoff_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        robot = self._docking_state["robot"]
        blocker = self._docking_state["blocker"]
        start_pose = self._docking_state.get("packing_backoff_start_pose", current_pose)
        traveled = math.hypot(
            current_pose[0] - start_pose[0],
            current_pose[1] - start_pose[1],
        )
        base_heading = self._docking_state["target_heading"]
        approach_axis = self._docking_state["approach_axis"]
        approach_sign = self._docking_state["approach_sign"]
        direction_x = 0.0
        direction_y = 0.0
        if approach_axis == "x":
            direction_x = float(approach_sign)
        else:
            direction_y = float(approach_sign)
        current_x, current_y, current_yaw = current_pose
        relative_x = current_x - blocker.pose.x
        relative_y = current_y - blocker.pose.y
        cross_track_error = (-direction_y * relative_x) + (direction_x * relative_y)
        heading_correction = math.atan(
            self.dock_cross_track_heading_gain * cross_track_error
        )
        heading_limit = self.dock_near_cross_track_heading_limit
        heading_correction = max(
            -heading_limit,
            min(heading_limit, heading_correction),
        )
        desired_heading = self._normalize_angle(base_heading + heading_correction)
        yaw_error = self._normalize_angle(desired_heading - current_yaw)
        angular_z = max(
            -self.dock_near_max_angular_speed,
            min(self.dock_near_max_angular_speed, self.dock_near_heading_gain * yaw_error),
        )

        if traveled >= self.amr2_packing_backoff_distance:
            self._publish_stop(namespace)
            packing_pose = self._compute_packing_station_pose()
            packing_heading = math.atan2(
                packing_pose.y - current_pose[1],
                packing_pose.x - current_pose[0],
            )
            if self._mission_state is not None:
                self._mission_state["amr2_packing_sent"] = True
            self.get_logger().info(
                "AMR2 finished %.2f m packing backoff. Sending Nav2 goal to PackingStation at (%.3f, %.3f), yaw=%.3f."
                % (
                    traveled,
                    packing_pose.x,
                    packing_pose.y,
                    packing_heading,
                )
            )
            context = {
                "stage": "amr2_packing_station",
                "robot": robot,
                "namespace": namespace,
                "blocker": blocker,
                "target": blocker,
                "pre_dock_process": PreDockProcessResult(
                    blocker_name=blocker.name,
                    target_name=blocker.name,
                    approach_axis=self._docking_state["approach_axis"],
                    approach_sign=self._docking_state["approach_sign"],
                    pre_dock_pose=packing_pose,
                    pre_dock_yaw=packing_heading,
                ),
            }
            self._docking_state = None
            self._send_nav_goal(context)
            return

        ramped_speed = self._compute_ramped_reverse_speed("packing_backoff_ramp_start_time")
        self._publish_cmd_vel(namespace, -ramped_speed, angular_z)

    def _stay_align_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        current_yaw = current_pose[2]
        # 목표는 반드시 raw blocker_wait_heading(=후진하면 blocker_wait_pose 로 들어가는 축).
        # flip-aware 로 0/180 가까운 축에 스냅하면 안 된다: _stay_reverse_step 은 항상 raw
        # heading 기준으로 음의 linear(후진)만 명령하므로, 반대 축에 정렬되면 후진이 blocker
        # 반대(타겟) 방향으로 나가버린다. 드롭 경로를 되짚어 reverse-insert 하려면 필요 시 180°
        # 제자리 회전 후 후진하는 것이 정상 동작이다.
        is_repickup = bool((self._docking_state or {}).get("allow_lift_flip"))
        target_heading = self._docking_state["blocker_wait_heading"]
        # 재픽업이면 1°(stay_align_final_yaw_tolerance)까지 수렴 후에만 후진, 최초 후퇴(적재)는 기존 값.
        align_tolerance = (
            self.stay_align_final_yaw_tolerance
            if is_repickup
            else self.stay_align_stop_tolerance
        )
        yaw_error = self._normalize_angle(target_heading - current_yaw)
        if abs(yaw_error) <= align_tolerance:
            # heading 정렬 완료 → 후진 전에 제자리에서 완전 정지 & 정착(settle).
            # 회전 감속 램프의 잔여 각속도를 stay_align_settle_sec 동안 0 명령으로 소거해,
            # 각속도를 안은 채 비스듬히 후진하는 것을 막는다(팔레트-바퀴 충돌 방지).
            self._publish_stop(namespace)
            now = self.get_clock().now()
            still_since = self._docking_state.get("stay_align_settle_still_since")
            if still_since is None:
                self._docking_state["stay_align_settle_still_since"] = now
                still_since = now
            still_elapsed = (now - still_since).nanoseconds / 1e9
            if still_elapsed < self.stay_align_settle_sec:
                # 아직 정착 대기 중 → 정지 명령만 유지하고 다음 tick 재확인.
                return
            self._docking_state["stay_align_settle_still_since"] = None
            self._docking_state["phase"] = "stay_reverse"
            self._docking_state["blocker_wait_start_pose"] = current_pose
            self._log_robot_info(
                namespace,
                "Blocker pallet wait-pose alignment finished at yaw=%.3f and fully stopped for %.2fs. Starting reverse to blocker_pallet_wait_pose."
                % (current_yaw, self.stay_align_settle_sec),
            )
            self._set_robot_mission_state(
                namespace,
                "MOVING_TO_BLOCKER_WAIT",
                "AMR1 finished aligning at the shared pre_dock and is reversing toward blocker_pallet_wait_pose.",
            )
            self._stay_reverse_step(current_pose)
            return
        # 아직 정렬 안 됨 → 정착 타이머 리셋 후 제자리 회전.
        self._docking_state["stay_align_settle_still_since"] = None
        self._run_reverse_in_place_rotation_step(
            namespace=namespace,
            phase="stay_align",
            current_pose=current_pose,
            target_heading=target_heading,
            stop_tolerance=self.stay_align_brake_tolerance,
            gain=self.stay_align_heading_gain,
            max_speed=self._docking_state.get(
                "stay_align_max_angular_speed_override", self.stay_align_max_angular_speed
            ),
            reason="Align in place toward blocker_pallet_wait_pose reverse heading",
        )

    def _target_wait_align_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        current_yaw = current_pose[2]
        # 목표는 반드시 raw target_wait_heading. _target_wait_reverse_step 이 항상 raw heading
        # 기준으로 후진하므로 flip-aware 로 반대 축에 스냅하면 후진 방향이 뒤집힌다(위 stay_align 과 동일).
        is_repickup = bool((self._docking_state or {}).get("allow_lift_flip"))
        target_heading = self._docking_state["target_wait_heading"]
        # 재픽업이면 1°(stay_align_final_yaw_tolerance)까지 수렴 후에만 후진, 그 외는 기존 값.
        align_tolerance = (
            self.stay_align_final_yaw_tolerance
            if is_repickup
            else self.stay_align_stop_tolerance
        )
        yaw_error = self._normalize_angle(target_heading - current_yaw)
        if abs(yaw_error) <= align_tolerance:
            # heading 정렬 완료 → 후진 전에 제자리에서 완전 정지 & 정착(settle).
            # 회전 감속 램프의 잔여 각속도를 stay_align_settle_sec 동안 0 명령으로 소거한다.
            self._publish_stop(namespace)
            now = self.get_clock().now()
            still_since = self._docking_state.get("target_wait_align_settle_still_since")
            if still_since is None:
                self._docking_state["target_wait_align_settle_still_since"] = now
                still_since = now
            still_elapsed = (now - still_since).nanoseconds / 1e9
            if still_elapsed < self.stay_align_settle_sec:
                # 아직 정착 대기 중 → 정지 명령만 유지하고 다음 tick 재확인.
                return
            self._docking_state["target_wait_align_settle_still_since"] = None
            self._docking_state["phase"] = "target_wait_reverse"
            self._docking_state["target_wait_start_pose"] = current_pose
            self._log_robot_info(
                namespace,
                "Target wait pose alignment finished at yaw=%.3f and fully stopped for %.2fs. Starting reverse to target wait pose."
                % (current_yaw, self.stay_align_settle_sec),
            )
            self._set_robot_mission_state(
                namespace,
                "MOVING_TO_TARGET_WAIT",
                "AMR1 finished aligning at the shared pre_dock and is reversing toward the target wait pose.",
            )
            self._target_wait_reverse_step(current_pose)
            return
        # 아직 정렬 안 됨 → 정착 타이머 리셋 후 제자리 회전(오차 1° 초과 시 재정렬).
        self._docking_state["target_wait_align_settle_still_since"] = None
        self._run_reverse_in_place_rotation_step(
            namespace=namespace,
            phase="target_wait_align",
            current_pose=current_pose,
            target_heading=target_heading,
            stop_tolerance=self.stay_align_brake_tolerance,
            gain=self.stay_align_heading_gain,
            max_speed=self.stay_align_max_angular_speed,
            reason="Align in place toward target wait pose reverse heading",
        )

    def _stay_reverse_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        blocker_wait_pose = self._docking_state["blocker_wait_pose"]
        blocker_wait_start_pose = self._docking_state.get("blocker_wait_start_pose", current_pose)
        target_heading = self._docking_state["blocker_wait_heading"]
        distance_to_blocker_wait = math.hypot(
            current_pose[0] - blocker_wait_pose.x,
            current_pose[1] - blocker_wait_pose.y,
        )

        # 팔레트 도착 repickup_mid_align_distance(1.0 m) 전 중간 정렬점: 후진을 잠시 멈춰
        # flip-aware yaw 재정렬 후 후진 삽입을 재개(바퀴-팔레트 충돌 방지). 1회만.
        # 정지 기준은 '드롭(재획득) 위치'(offset 적용 전)로 측정 → blocker_repickup_forward_offset
        # 만큼 목적지가 팔레트 밑으로 더 들어가 있어도 정확히 드롭 위치 1.0 m 전에서 멈춘다.
        mid_align_ref = self._docking_state.get("repickup_mid_align_ref_pose")
        if mid_align_ref is not None:
            distance_to_mid_ref = math.hypot(
                current_pose[0] - mid_align_ref.x,
                current_pose[1] - mid_align_ref.y,
            )
        else:
            distance_to_mid_ref = distance_to_blocker_wait
        if (
            self._docking_state.get("repickup_mid_align_pending")
            and distance_to_mid_ref <= self.repickup_mid_align_distance
            and distance_to_mid_ref > self.stay_zone_arrive_tolerance
        ):
            self._publish_stop(namespace)
            self._docking_state["repickup_mid_align_pending"] = False
            self._docking_state["repickup_mid_align_resume_phase"] = "stay_reverse"
            self._docking_state["repickup_mid_align_target_heading"] = target_heading
            self._docking_state["repickup_mid_align_still_since"] = None
            self._docking_state["phase"] = "repickup_mid_align"
            self._log_robot_info(
                namespace,
                "Reached %.2f m before the blocker pallet in reverse (distance=%.3f m). Stopping for flip-aware mid-course re-alignment before final reverse insertion."
                % (self.repickup_mid_align_distance, distance_to_blocker_wait),
            )
            self._repickup_mid_align_step(current_pose)
            return

        target_dx = blocker_wait_pose.x - blocker_wait_start_pose[0]
        target_dy = blocker_wait_pose.y - blocker_wait_start_pose[1]
        target_distance = math.hypot(target_dx, target_dy)
        progress_along_target = 0.0
        if target_distance > 1e-6:
            progress_along_target = (
                (current_pose[0] - blocker_wait_start_pose[0]) * (target_dx / target_distance)
                + (current_pose[1] - blocker_wait_start_pose[1]) * (target_dy / target_distance)
            )
        if (
            distance_to_blocker_wait <= self.stay_zone_arrive_tolerance
            or progress_along_target >= (target_distance - self.stay_zone_arrive_tolerance)
        ):
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Reached blocker_pallet_wait_pose at distance %.3f m with %.3f m progress along the planned retreat."
                % (distance_to_blocker_wait, progress_along_target),
            )
            if self._mission_state is not None:
                self._mission_state["amr1_retreat_complete"] = True
            self._record_result_event(
                "amr1_blocker_wait_arrival_time",
                "AMR1 reached blocker_pallet_wait_pose after transporting the blocker pallet.",
            )
            one_amr_sequence = (
                None if self._mission_state is None else self._mission_state.get("one_amr_sequence")
            )
            self._set_robot_mission_state(
                namespace,
                "WAIT",
                "AMR1 reached its temporary wait pose and is ready for the next one-AMR handoff step.",
            )
            robot = self._docking_state.get("robot")
            blocker = self._docking_state.get("blocker")
            if self._mission_state is not None and self._mission_state.get("amr2_namespace") is None:
                if one_amr_sequence == "blocker_wait_pickup_reverse":
                    # 재픽업(옵션 A): 후진으로 포크가 블로커 팔레트 밑에 들어갔다 → lift(올리기).
                    self.get_logger().info(
                        "Single-AMR mode: reverse-inserted the fork under the blocker pallet at wait pose. Lifting to re-pick before relocation."
                    )
                    self._mission_state["one_amr_sequence"] = "blocker_wait_pickup"
                    self._start_one_amr_wait_pose_lift(
                        current_pose=current_pose,
                        pallet=blocker,
                        lift_target_position=self.lift_target_position,
                        carrying_load=False,
                        post_reverse_stage="one_amr_after_blocker_wait_pickup",
                        align_before_lift=True,
                        target_heading=target_heading,
                        allow_lift_flip=True,
                    )
                elif one_amr_sequence == "target_transport_to_wait_pose":
                    self.get_logger().info(
                        "Single-AMR mode: target wait pose reached. Starting forward-dock yaw alignment (Capstone_workspace RELOCATING pattern) before lift lowering for the target pallet."
                    )
                    self._mission_state["one_amr_sequence"] = "target_drop_at_wait_pose"
                    self._start_one_amr_wait_pose_lift(
                        current_pose=current_pose,
                        pallet=blocker,
                        lift_target_position=0.0,
                        carrying_load=True,
                        post_reverse_stage="one_amr_after_target_wait_drop",
                        align_before_lift=True,
                        target_heading=target_heading,
                    )
                else:
                    self.get_logger().info(
                        "Single-AMR mode: blocker_pallet_wait_pose reached. Starting forward-dock yaw alignment (Capstone_workspace RELOCATING pattern) before lift lowering."
                    )
                    self._mission_state["one_amr_sequence"] = "blocker_drop_at_stay"
                    self._start_one_amr_wait_pose_lift(
                        current_pose=current_pose,
                        pallet=blocker,
                        lift_target_position=0.0,
                        carrying_load=True,
                        post_reverse_stage="one_amr_return_for_target_dig",
                        align_before_lift=True,
                        target_heading=target_heading,
                    )
            else:
                self._manual_control_namespaces.discard(namespace)
                self._docking_state = None
                self._maybe_resume_amr2()
            return
        yaw_error = self._normalize_angle(target_heading - current_pose[2])
        angular_z = max(
            -self.dock_near_max_angular_speed,
            min(self.dock_near_max_angular_speed, self.dock_near_heading_gain * yaw_error),
        )
        ramped_speed = self._compute_ramped_reverse_speed("stay_reverse_ramp_start_time")
        # 2단계 감속 상한: 1.0m→0.3, 0.5m→0.2 (멀리서부터 단계 감속, 오버슈트/재이동 방지).
        ramped_speed = self._apply_staged_reverse_brake(
            ramped_speed,
            distance_to_blocker_wait,
        )
        # 재픽업(옵션 A) 전용 저속 상한: 팔레트 밑으로 천천히 후진 삽입.
        speed_cap = self._docking_state.get("stay_reverse_speed_override")
        if speed_cap is not None:
            ramped_speed = min(ramped_speed, speed_cap)
        self._publish_cmd_vel(namespace, -ramped_speed, angular_z)

    def _target_wait_reverse_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        target_wait_pose = self._docking_state["target_wait_pose"]
        target_wait_start_pose = self._docking_state.get("target_wait_start_pose", current_pose)
        target_heading = self._docking_state["target_wait_heading"]
        distance_to_target_wait = math.hypot(
            current_pose[0] - target_wait_pose.x,
            current_pose[1] - target_wait_pose.y,
        )
        target_dx = target_wait_pose.x - target_wait_start_pose[0]
        target_dy = target_wait_pose.y - target_wait_start_pose[1]
        target_distance = math.hypot(target_dx, target_dy)
        progress_along_target = 0.0
        if target_distance > 1e-6:
            progress_along_target = (
                (current_pose[0] - target_wait_start_pose[0]) * (target_dx / target_distance)
                + (current_pose[1] - target_wait_start_pose[1]) * (target_dy / target_distance)
            )
        if (
            distance_to_target_wait <= self.stay_zone_arrive_tolerance
            or progress_along_target >= (target_distance - self.stay_zone_arrive_tolerance)
        ):
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Reached target wait pose at distance %.3f m with %.3f m progress along the planned retreat."
                % (distance_to_target_wait, progress_along_target),
            )
            self._set_robot_mission_state(
                namespace,
                "WAIT",
                "AMR1 reached the target wait pose and is ready to place the target pallet.",
            )
            self.get_logger().info(
                "Single-AMR mode: target wait pose reached. Starting forward-dock yaw alignment (Capstone_workspace RELOCATING pattern) before lift lowering for the target pallet."
            )
            if self._mission_state is not None:
                self._mission_state["one_amr_sequence"] = "target_drop_at_wait_pose"
            self._start_one_amr_wait_pose_lift(
                current_pose=current_pose,
                pallet=self._docking_state.get("blocker"),
                lift_target_position=0.0,
                carrying_load=True,
                post_reverse_stage="one_amr_after_target_wait_drop",
                align_before_lift=True,
                target_heading=target_heading,
            )
            return
        yaw_error = self._normalize_angle(target_heading - current_pose[2])
        angular_z = max(
            -self.dock_near_max_angular_speed,
            min(self.dock_near_max_angular_speed, self.dock_near_heading_gain * yaw_error),
        )
        ramped_speed = self._compute_ramped_reverse_speed("stay_reverse_ramp_start_time")
        # 2단계 감속 상한: 1.0m→0.3, 0.5m→0.2 (멀리서부터 단계 감속, 오버슈트/재이동 방지).
        ramped_speed = self._apply_staged_reverse_brake(
            ramped_speed,
            distance_to_target_wait,
        )
        self._publish_cmd_vel(namespace, -ramped_speed, angular_z)

    def _one_amr_reverse_move_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        destination_pose = self._docking_state["reverse_destination_pose"]
        start_pose = self._docking_state.get("reverse_start_pose", current_pose)
        target_heading = self._docking_state["reverse_target_heading"]
        distance_to_destination = math.hypot(
            current_pose[0] - destination_pose.x,
            current_pose[1] - destination_pose.y,
        )
        target_dx = destination_pose.x - start_pose[0]
        target_dy = destination_pose.y - start_pose[1]
        target_distance = math.hypot(target_dx, target_dy)
        progress_along_target = 0.0
        if target_distance > 1e-6:
            progress_along_target = (
                (current_pose[0] - start_pose[0]) * (target_dx / target_distance)
                + (current_pose[1] - start_pose[1]) * (target_dy / target_distance)
            )
        self._log_robot_info(
            namespace,
            "one_amr_reverse_move step: current=(%.3f, %.3f, %.3f) start=(%.3f, %.3f) destination=(%.3f, %.3f) distance=%.3f progress=%.3f/%.3f heading=%.3f sequence=%s"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
                start_pose[0],
                start_pose[1],
                destination_pose.x,
                destination_pose.y,
                distance_to_destination,
                progress_along_target,
                target_distance,
                target_heading,
                None if self._mission_state is None else self._mission_state.get("one_amr_sequence"),
            ),
        )

        if (
            distance_to_destination <= self.stay_zone_arrive_tolerance
            or progress_along_target >= (target_distance - self.stay_zone_arrive_tolerance)
        ):
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Reached one-AMR reverse destination at distance %.3f m with %.3f m progress."
                % (distance_to_destination, progress_along_target),
            )
            one_amr_sequence = (
                None if self._mission_state is None else self._mission_state.get("one_amr_sequence")
            )
            if one_amr_sequence == "blocker_wait_pickup_reverse_insert":
                blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                if blocker is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                if self._mission_state is not None:
                    self._mission_state["one_amr_sequence"] = "blocker_wait_pickup"
                self._log_robot_info(
                    namespace,
                    "AMR1 reverse-inserted to the blocker pickup pose without an in-place spin. "
                    "Lifting the blocker pallet in the flipped orientation (allow_lift_flip)."
                )
                self._start_one_amr_wait_pose_lift(
                    current_pose=current_pose,
                    pallet=blocker,
                    lift_target_position=self.lift_target_position,
                    carrying_load=False,
                    post_reverse_stage="one_amr_after_blocker_wait_pickup",
                    align_before_lift=True,
                    target_heading=self._get_reacquire_pallet_heading("blocker"),
                    allow_lift_flip=True,
                )
                return
            if one_amr_sequence == "move_to_blocker_wait_pickup":
                blocker = None if self._mission_state is None else self._mission_state.get("blocker")
                if blocker is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                if self._mission_state is not None:
                    self._mission_state["one_amr_sequence"] = "blocker_wait_pickup"
                self._log_robot_info(
                    namespace,
                    "AMR1 reached blocker wait pose by reverse-aligned motion. Aligning to the remembered drop heading before lift_up for the blocker pallet."
                )
                self._start_one_amr_wait_pose_lift(
                    current_pose=current_pose,
                    pallet=blocker,
                    lift_target_position=self.lift_target_position,
                    carrying_load=False,
                    post_reverse_stage="one_amr_after_blocker_wait_pickup",
                    align_before_lift=True,
                    target_heading=self._get_reacquire_pallet_heading("blocker"),
                    allow_lift_flip=True,
                )
                return
            if one_amr_sequence == "return_for_target_dig":
                mission = self._mission_state
                target = None if mission is None else mission.get("target")
                target_pre_dock_process = (
                    None if mission is None else mission.get("target_pre_dock_process")
                )
                robot = self._docking_state.get("robot")
                if robot is None or target is None or target_pre_dock_process is None:
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    return
                mission["one_amr_sequence"] = "target_second_dig"
                mission["amr1_retreat_sent"] = False
                self._start_docking_from_current_pose(
                    namespace=namespace,
                    robot=robot,
                    blocker=target,
                    pre_dock_process=target_pre_dock_process,
                    current_pose=current_pose,
                    reason="AMR1 returned empty to the shared pre_dock for second target digging",
                )
                return
            if one_amr_sequence == "return_with_blocker_for_relocation":
                self._log_robot_info(
                    namespace,
                    "AMR1 returned to the shared pre_dock with the blocker pallet by reverse motion. Starting relocation docking from pre_dock."
                )
                self._start_relocation_docking_from_shared_pre_dock(current_pose)
                return
            self._manual_control_namespaces.discard(namespace)
            self._docking_state = None
            return
        self._log_robot_info(
            namespace,
            "Publishing axis-tracked reverse cmd toward destination (remaining=%.3f m, target_heading=%.3f)."
            % (distance_to_destination, target_heading),
        )
        self._publish_axis_tracked_reverse_cmd(
            namespace=namespace,
            phase="one_amr_reverse_move",
            current_pose=current_pose,
            start_pose=start_pose,
            destination_pose=destination_pose,
            robot_reverse_heading=target_heading,
            distance_remaining=distance_to_destination,
            ramp_key="reverse_ramp_start_time",
        )

    def _publish_axis_tracked_reverse_cmd(
        self,
        namespace: str,
        phase: str,
        current_pose: tuple[float, float, float],
        start_pose: tuple[float, float, float],
        destination_pose: Pose3D,
        robot_reverse_heading: float,
        distance_remaining: float,
        ramp_key: str,
    ) -> None:
        current_x, current_y, current_yaw = current_pose
        reverse_heading = self._normalize_angle(robot_reverse_heading + math.pi)
        reverse_dir_x = math.cos(reverse_heading)
        reverse_dir_y = math.sin(reverse_heading)

        relative_x = current_x - start_pose[0]
        relative_y = current_y - start_pose[1]
        cross_track_error = (-reverse_dir_y * relative_x) + (reverse_dir_x * relative_y)

        desired_dest_dx = destination_pose.x - current_x
        desired_dest_dy = destination_pose.y - current_y
        along_remaining = (
            reverse_dir_x * desired_dest_dx
            + reverse_dir_y * desired_dest_dy
        )

        heading_limit = self.dock_near_cross_track_heading_limit
        angular_gain = self.dock_near_heading_gain
        angular_limit = self.dock_near_max_angular_speed
        if distance_remaining > self.dock_creep_distance:
            heading_limit = self.dock_cross_track_heading_limit
            angular_gain = self.dock_on_move_heading_gain
            angular_limit = self.dock_on_move_max_angular_speed

        if phase == "target_wait_reverse":
            angular_gain = max(angular_gain, self.target_wait_reverse_heading_gain)
            angular_limit = max(angular_limit, self.target_wait_reverse_max_angular_speed)

        heading_correction = math.atan(self.dock_cross_track_heading_gain * cross_track_error)
        heading_correction = max(-heading_limit, min(heading_limit, heading_correction))
        desired_reverse_heading = self._normalize_angle(reverse_heading - heading_correction)
        desired_robot_heading = self._normalize_angle(desired_reverse_heading + math.pi)
        yaw_error = self._normalize_angle(desired_robot_heading - current_yaw)
        angular_z = max(
            -angular_limit,
            min(angular_limit, angular_gain * yaw_error),
        )

        ramped_speed = self._compute_ramped_reverse_speed(ramp_key)

        if phase == "target_wait_reverse":
            cross_mag = abs(cross_track_error)
            if cross_mag > self.target_wait_reverse_cross_slowdown_start:
                slowdown_progress = min(
                    1.0,
                    (cross_mag - self.target_wait_reverse_cross_slowdown_start)
                    / max(
                        self.target_wait_reverse_cross_slowdown_full
                        - self.target_wait_reverse_cross_slowdown_start,
                        1e-6,
                    ),
                )
                slowdown_scale = (1.0 - slowdown_progress) ** 2
                cross_limited_speed = self.target_wait_reverse_cross_min_speed + (
                    ramped_speed - self.target_wait_reverse_cross_min_speed
                ) * slowdown_scale
                ramped_speed = max(
                    self.target_wait_reverse_cross_min_speed,
                    min(ramped_speed, cross_limited_speed),
                )

        # 2단계 감속 상한: 1.0m→0.3, 0.5m→0.2 (멀리서부터 단계 감속, 오버슈트/재이동 방지).
        # (위 cross-track slowdown 으로 이미 낮아진 속도에도 단계 상한을 함께 적용)
        ramped_speed = self._apply_staged_reverse_brake(
            ramped_speed,
            distance_remaining,
        )
        # 직선 후진 stall 복구 부스트: 이동 명령 중인데 2s 간 진전이 없으면 속도
        # 상한을 풀어 2배로 밀어 돌파, 이동 재개되면 정상 상한(1.0)으로 복귀.
        ramped_speed = self._apply_linear_stall_boost(
            namespace, current_x, current_y, ramped_speed
        )
        self._log_heading_once_per_second(
            namespace=namespace,
            current_x=current_x,
            current_y=current_y,
            current_yaw=current_yaw,
            axis_heading=desired_robot_heading,
            axis_error=yaw_error,
            target_heading=desired_robot_heading,
            yaw_error=yaw_error,
            distance_to_blocker=max(along_remaining, 0.0),
            cross_track_error=cross_track_error,
        )
        self._publish_cmd_vel(namespace, -ramped_speed, angular_z)

    def _reset_robot_log_files(self) -> None:
        try:
            os.makedirs(self.robot_log_dir, exist_ok=True)
            for path in self._robot_log_paths.values():
                with open(path, "w", encoding="utf-8") as handle:
                    handle.write("")
            self.get_logger().info(
                "Reset AMR log files at startup in %s" % self.robot_log_dir
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to reset robot log files in %s: %s"
                % (self.robot_log_dir, exc)
            )

    def _reset_result_log_files(self) -> None:
        try:
            os.makedirs(self.result_dir, exist_ok=True)
            with open(self._result_log_path, "w", encoding="utf-8") as handle:
                handle.write("# Result Log\n")
                handle.write("# 이동 시간: AMR1 MOVE 시작 -> AMR1 첫 shared pre_dock 도착\n")
                handle.write("# DIGGING 시간: AMR1 DIGGING 시작 -> AMR1 blocker_pallet_wait_pose 도착\n")
                handle.write("# RELOCATE 시간: AMR1 MOVE_TO_RELOCATION 시작 -> AMR1 blocker pallet 재배치 완료\n")
                handle.write("# 전체 시간: AMR1 MOVE 시작 -> AMR1 초기 위치 복귀 완료\n")
            self._append_result_log("INFO", "Result tracking log initialized.")
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to reset result log file in %s: %s"
                % (self.result_dir, exc)
            )

    def _append_robot_log(self, namespace: str, level: str, message: str) -> None:
        path = self._robot_log_paths.get(namespace)
        if path is None:
            return
        try:
            os.makedirs(os.path.dirname(path), exist_ok=True)
            timestamp = self.get_clock().now().nanoseconds / 1e9
            with open(path, "a", encoding="utf-8") as handle:
                handle.write(f"[{timestamp:10.3f}] [{level}] {message}\n")
        except Exception:
            pass

    def _append_result_log(self, level: str, message: str) -> None:
        try:
            os.makedirs(os.path.dirname(self._result_log_path), exist_ok=True)
            timestamp = self.get_clock().now().nanoseconds / 1e9
            with open(self._result_log_path, "a", encoding="utf-8") as handle:
                handle.write(f"[{timestamp:10.3f}] [{level}] {message}\n")
        except Exception:
            pass

    def _log_robot_info(self, namespace: str, message: str) -> None:
        self.get_logger().info(message)
        self._append_robot_log(namespace, "INFO", message)

    def _log_robot_warning(self, namespace: str, message: str) -> None:
        self.get_logger().warning(message)
        self._append_robot_log(namespace, "WARN", message)

    def _get_cmd_vel_publisher(self, namespace: str):
        publisher = self._cmd_vel_publishers.get(namespace)
        if publisher is None:
            publisher = self.create_publisher(Twist, f"/{namespace}/cmd_vel", 10)
            self._cmd_vel_publishers[namespace] = publisher
        return publisher

    def _get_lift_trigger_publisher(self, namespace: str):
        publisher = self._lift_trigger_publishers.get(namespace)
        if publisher is None:
            publisher = self.create_publisher(
                Bool,
                f"/{namespace}/{self.lift_trigger_topic_suffix}",
                10,
            )
            self._lift_trigger_publishers[namespace] = publisher
        return publisher

    def _forward_nav_cmd_vel(self, msg: Twist, namespace: str) -> None:
        """Nav2(collision_monitor)의 cmd_vel_nav_out 을 로봇 /{ns}/cmd_vel 로 forward.

        수동 도킹 중(namespace 가 _manual_control_namespaces 에 포함)엔 forward 하지
        않는다 → 그 동안은 planner 의 _publish_cmd_vel 만 cmd_vel 을 발행하므로 Nav2 의
        idle 0-속도가 planner 명령을 상쇄하던 문제가 사라진다. 자율주행(비-수동) 중엔
        Nav2 명령을 그대로 흘려보내 기존 동작을 유지한다.
        """
        if namespace in self._manual_control_namespaces:
            return
        self._get_cmd_vel_publisher(namespace).publish(msg)

    def _handle_peer_pose(self, msg, namespace: str) -> None:
        """상대 로봇 pose 수신 (근접 가드 전용, 제어 판단에는 쓰지 않는다)."""
        q = msg.pose.pose.orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        )
        self._peer_pose_by_namespace[namespace] = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            yaw,
        )
        self._peer_pose_time_by_namespace[namespace] = self.get_clock().now()

    def _peer_pose_for_guard(self, namespace: str):
        """상대 로봇의 최신 pose. 없으면 None.

        pose 가 오래됐어도(AMCL 이 정지로 침묵) 마지막 위치를 그대로 쓴다 — 멈춘 로봇은
        그 자리에 있으므로 오래된 값이 오히려 정확하다. 가드를 끄는 쪽이 훨씬 위험하다.
        """
        for other, pose in self._peer_pose_by_namespace.items():
            if other == namespace:
                continue
            return pose
        return None

    def _apply_peer_proximity_guard(
        self, namespace: str, linear_x: float, angular_z: float
    ) -> tuple[float, float]:
        """상대 footprint 에 가까워지는 명령이면 전진 성분을 막는다.

        ★ 2026-08-13 v4_2 에서 이식. 멀어지는 명령은 항상 통과시킨다 — 양쪽을 무조건
        세우면 서로 빠져나가지 못해 영구 정지한다. 회전도 완전히 막지 않고 상한만 건다
        (제자리 회전으로 탈출해야 하는 국면이 있다).
        """
        if not self.peer_guard_enabled:
            return linear_x, angular_z
        own_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        peer_pose = self._peer_pose_for_guard(namespace)
        if own_pose is None or peer_pose is None:
            return linear_x, angular_z

        clearance = rect_clearance(own_pose, peer_pose, self.robot_footprint)
        was_active = self._peer_guard_active.get(namespace, False)
        # 정지거리를 명령 속도에 연동한다. 상수만 쓰면 빠른 후진 구간에서 가드가 걸린
        # 뒤에도 관성으로 밀려 관통하고, 그러면 양쪽 명령이 영구 차단된다.
        brake_clearance = (
            abs(linear_x) * self.peer_guard_brake_time_sec + self.peer_guard_brake_margin
        )
        stop_clearance = max(self.peer_guard_stop_clearance, brake_clearance)
        resume_clearance = stop_clearance + max(
            0.0, self.peer_guard_resume_clearance - self.peer_guard_stop_clearance
        )
        threshold = resume_clearance if was_active else stop_clearance
        if clearance > threshold:
            if was_active:
                self._peer_guard_active[namespace] = False
                self._log_robot_info(
                    namespace,
                    "Peer guard released: footprint clearance %.3f m > %.3f m."
                    % (clearance, threshold),
                )
            return linear_x, angular_z

        # 명령을 짧게 적분해 "가까워지는가"를 판정한다(유니사이클).
        dt = self.peer_guard_predict_horizon_sec
        predicted = (
            own_pose[0] + linear_x * math.cos(own_pose[2]) * dt,
            own_pose[1] + linear_x * math.sin(own_pose[2]) * dt,
            self._normalize_angle(own_pose[2] + angular_z * dt),
        )
        predicted_clearance = rect_clearance(predicted, peer_pose, self.robot_footprint)
        if predicted_clearance >= clearance:
            return linear_x, angular_z  # 멀어지거나 유지 → 통과

        guarded_angular = max(
            -self.peer_guard_max_angular_speed,
            min(self.peer_guard_max_angular_speed, angular_z),
        )
        self._peer_guard_active[namespace] = True
        now = self.get_clock().now()
        last_log = self._peer_guard_last_log_time.get(namespace)
        if last_log is None or (now - last_log).nanoseconds / 1e9 >= 1.0:
            self._peer_guard_last_log_time[namespace] = now
            self._log_robot_info(
                namespace,
                "Peer guard: footprint clearance %.3f m <= %.3f m and the command closes it "
                "(predicted %.3f m). Blocking linear %.3f -> 0.000, angular %.3f -> %.3f."
                % (
                    clearance,
                    threshold,
                    predicted_clearance,
                    linear_x,
                    angular_z,
                    guarded_angular,
                ),
            )
        return 0.0, guarded_angular

    def _publish_cmd_vel(self, namespace: str, linear_x: float, angular_z: float) -> None:
        # ★ 플래너가 내보내는 모든 명령이 지나는 유일한 지점이다. 회차가 끊긴 상태
        # (abort)에서는 무조건 0 으로 눌러야 한다 — 상위에서 _publish_stop 을 걸어도
        # 도킹 타이머가 다음 틱에 곧바로 덮어쓴다.
        if self._motion_inhibited:
            linear_x = 0.0
            angular_z = 0.0
        else:
            linear_x, angular_z = self._apply_peer_proximity_guard(
                namespace, linear_x, angular_z
            )
        publisher = self._get_cmd_vel_publisher(namespace)
        msg = Twist()
        msg.linear.x = linear_x
        msg.angular.z = angular_z
        publisher.publish(msg)
        self._log_manual_cmd_publish(namespace, msg.linear.x, msg.angular.z)

    def _publish_stop(self, namespace: str) -> None:
        self._publish_cmd_vel(namespace, 0.0, 0.0)

    def _write_pallet_delete_command(self, prim_path: str) -> None:
        """운반 완료된 팔레트 삭제 명령을 pallet_delete.json 에 쓴다 (v4_2 동일).

        lift_bridge 가 이 파일을 읽어 해당 prim 을 MakeInvisible 하고, Stop→Play 후
        브리지 재실행 시 _restore_all_pallet_visibility 로 되돌린다.
        """
        payload = {"target_prim_path": prim_path}
        try:
            target_dir = os.path.dirname(self.pallet_delete_cmd_file)
            if target_dir:
                os.makedirs(target_dir, exist_ok=True)
            with open(self.pallet_delete_cmd_file, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to write pallet delete command file %s: %s"
                % (self.pallet_delete_cmd_file, exc)
            )

    def _write_lift_cmd(self, namespace: str, target_height: float) -> None:
        try:
            cmd_dir = os.path.dirname(self.lift_cmd_file)
            if cmd_dir:
                os.makedirs(cmd_dir, exist_ok=True)
            try:
                with open(self.lift_cmd_file, "r", encoding="utf-8") as f:
                    cmds = json.load(f)
            except (FileNotFoundError, json.JSONDecodeError):
                cmds = {}
            cmds[namespace] = target_height
            with open(self.lift_cmd_file, "w", encoding="utf-8") as f:
                json.dump(cmds, f)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().error(
                "Failed to write lift command file %s: %s" % (self.lift_cmd_file, exc)
            )

    def _reset_lift_command_files(self) -> None:
        # 옵션 B: 자기 네임스페이스만 리셋한다. 로봇별 lift_cmd/state 파일이면 자기
        # 파일에 자기 키만 쓰므로 다른 인스턴스의 명령(픽업 중 lift)을 지우지 않는다.
        namespaces = set(self._active_namespaces)
        try:
            cmd_dir = os.path.dirname(self.lift_cmd_file)
            if cmd_dir:
                os.makedirs(cmd_dir, exist_ok=True)
            reset_cmds = {namespace: 0.0 for namespace in namespaces}
            with open(self.lift_cmd_file, "w", encoding="utf-8") as f:
                json.dump(reset_cmds, f)

            state_dir = os.path.dirname(self.lift_state_file)
            if state_dir:
                os.makedirs(state_dir, exist_ok=True)
            reset_states = {namespace: 0.0 for namespace in namespaces}
            with open(self.lift_state_file, "w", encoding="utf-8") as f:
                json.dump(reset_states, f)

            self.get_logger().info(
                "Reset lift command/state files to 0.0 at startup: %s, %s"
                % (self.lift_cmd_file, self.lift_state_file)
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to reset lift command/state files at startup: %s" % exc
            )

    def _read_lift_state(self, namespace: str):
        try:
            with open(self.lift_state_file, "r", encoding="utf-8") as f:
                states = json.load(f)
            value = states.get(namespace)
            if value is None:
                return None
            value = float(value)
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return None
        # ★ 2026-08-10: Isaac 브리지의 articulation 핸들이 끊기면 lift_state 에 NaN 이
        # 실려 온다(json 은 NaN 을 그대로 파싱한다). NaN 은 어떤 비교도 False 라 리프트
        # 완료 판정이 영영 성립하지 않고, 로봇은 출발도 못 한 채 회차 타임아웃까지
        # 방치된다. 브리지 쪽에도 재바인딩 워치독을 넣었지만, 그게 실패하는 경우
        # (headless 라 Script Editor 로 손댈 수 없다) 회차를 빨리 접는 쪽이 훨씬 싸다.
        if not math.isfinite(value):
            self._note_lift_nan(namespace)
            return None
        self._lift_nan_since.pop(namespace, None)
        return value

    def _note_lift_nan(self, namespace: str) -> None:
        """lift_state 가 NaN 인 상태가 이어지면 회차를 stuck 으로 접는다."""
        if self._lift_stall_tripped.get(namespace):
            return
        now = self.get_clock().now()
        first = self._lift_nan_since.get(namespace)
        if first is None:
            self._lift_nan_since[namespace] = now
            self._log_robot_warning(
                namespace,
                "lift_state.json reports NaN — the Isaac lift bridge lost its articulation "
                "handle. Watching for %.0fs before failing this trial."
                % self.lift_stall_timeout_sec,
            )
            return
        stalled = (now - first).nanoseconds / 1e9
        if stalled < self.lift_stall_timeout_sec:
            return
        self._lift_stall_tripped[namespace] = True
        self._publish_stop(namespace)
        self.get_logger().error(
            "Lift bridge STALLED for %s: lift_state has been NaN for %.0fs. The robot "
            "cannot lift and will never finish. Marking this trial as stuck. Recovery "
            "requires restarting Isaac (headless has no Script Editor)."
            % (namespace, stalled)
        )
        self._log_robot_warning(
            namespace,
            "Lift bridge stalled (lift_state=NaN for %.0fs) — trial recorded as stuck."
            % stalled,
        )
        self._write_result_report()

    def _format_lift_state_for_log(self, namespace: str) -> str:
        current_lift = self._read_lift_state(namespace)
        if current_lift is None:
            return "N/A"
        return f"{current_lift:.4f}"

    def _log_heading_once_per_second(
        self,
        namespace: str,
        current_x: float,
        current_y: float,
        current_yaw: float,
        axis_heading: float,
        axis_error: float,
        target_heading: float,
        yaw_error: float,
        distance_to_blocker: float,
        cross_track_error: float,
    ) -> None:
        now = self.get_clock().now()
        last_log_time = self._docking_state.get("last_heading_log_time")
        if last_log_time is not None:
            elapsed = (now - last_log_time).nanoseconds / 1e9
            if elapsed < 1.0:
                return
        self._docking_state["last_heading_log_time"] = now
        current_lift = self._format_lift_state_for_log(namespace)
        self.get_logger().info(
            "Docking state for %s: pos=(%.3f, %.3f) current_yaw=%.3f axis_heading=%.3f "
            "axis_error=%.3f target_yaw=%.3f yaw_error=%.3f along=%.3f cross=%.3f phase=%s lift=%s lift_done=%s"
            % (
                namespace,
                current_x,
                current_y,
                current_yaw,
                axis_heading,
                axis_error,
                target_heading,
                yaw_error,
                distance_to_blocker,
                cross_track_error,
                self._docking_state["phase"],
                current_lift,
                self._docking_state.get("lift_publish_remaining", 1) <= 0,
            )
        )
        self._append_robot_log(
            namespace,
            "INFO",
            "Docking state: pos=(%.3f, %.3f) current_yaw=%.3f axis_heading=%.3f axis_error=%.3f target_yaw=%.3f yaw_error=%.3f along=%.3f cross=%.3f phase=%s lift=%s lift_done=%s"
            % (
                current_x,
                current_y,
                current_yaw,
                axis_heading,
                axis_error,
                target_heading,
                yaw_error,
                distance_to_blocker,
                cross_track_error,
                self._docking_state["phase"],
                current_lift,
                self._docking_state.get("lift_publish_remaining", 1) <= 0,
            ),
        )

    def _log_pre_dock_tracking_once_per_second(self) -> None:
        if self._mission_state is None:
            return

        now = self.get_clock().now()
        last_log_time = self._mission_state.get("last_pre_dock_tracking_log_time")
        if last_log_time is not None and (now - last_log_time).nanoseconds / 1e9 < 1.0:
            return
        self._mission_state["last_pre_dock_tracking_log_time"] = now

        for namespace_key, process_key, label in (
            ("amr1_namespace", "blocker_pre_dock_process", "amr1_pre_dock"),
            ("amr2_namespace", "target_pre_dock_process", "amr2_pre_dock"),
        ):
            namespace = self._mission_state.get(namespace_key)
            pre_dock_process = self._mission_state.get(process_key)
            if namespace is None or pre_dock_process is None:
                continue

            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                self.get_logger().info(
                    "%s tracking for %s: current_pose unavailable (stage=nav2_pre_dock)"
                    % (label, namespace)
                )
                continue

            target_pose = pre_dock_process.pre_dock_pose
            target_yaw = pre_dock_process.pre_dock_yaw
            distance = math.hypot(
                current_pose[0] - target_pose.x,
                current_pose[1] - target_pose.y,
            )
            yaw_error = self._normalize_angle(target_yaw - current_pose[2])
            current_lift = self._format_lift_state_for_log(namespace)
            mission_state = self._get_robot_mission_state(namespace)
            phase = "manual_docking" if (
                self._docking_state is not None
                and self._docking_state.get("namespace") == namespace
            ) else "nav2_pre_dock"
            self.get_logger().info(
                "%s tracking for %s: state=%s phase=%s current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) distance=%.3f yaw_error=%.3f lift=%s"
                % (
                    label,
                    namespace,
                    "UNSET" if mission_state is None else mission_state,
                    phase,
                    current_pose[0],
                    current_pose[1],
                    current_pose[2],
                    target_pose.x,
                    target_pose.y,
                    target_yaw,
                    distance,
                    yaw_error,
                    current_lift,
                )
            )
            self._append_robot_log(
                namespace,
                "INFO",
                "%s tracking: state=%s phase=%s current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) distance=%.3f yaw_error=%.3f lift=%s"
                % (
                    label,
                    "UNSET" if mission_state is None else mission_state,
                    phase,
                    current_pose[0],
                    current_pose[1],
                    current_pose[2],
                    target_pose.x,
                    target_pose.y,
                    target_yaw,
                    distance,
                    yaw_error,
                    current_lift,
                ),
            )

    def _log_manual_phase_state_once_per_second(
        self,
        current_pose: tuple[float, float, float],
    ) -> None:
        if self._docking_state is None:
            return

        now = self.get_clock().now()
        last_log_time = self._docking_state.get("last_manual_phase_state_log_time")
        if last_log_time is not None and (now - last_log_time).nanoseconds / 1e9 < 1.0:
            return
        self._docking_state["last_manual_phase_state_log_time"] = now

        namespace = self._docking_state["namespace"]
        pre_dock_pose = self._docking_state.get("pre_dock_pose")
        target_heading = self._get_active_phase_target_heading()
        blocker = self._docking_state.get("blocker")
        blocker_x = float("nan") if blocker is None else blocker.pose.x
        blocker_y = float("nan") if blocker is None else blocker.pose.y
        pre_dock_distance = float("nan")
        yaw_error = float("nan")
        if pre_dock_pose is not None:
            pre_dock_distance = math.hypot(
                current_pose[0] - pre_dock_pose.x,
                current_pose[1] - pre_dock_pose.y,
            )
        if target_heading is not None:
            yaw_error = self._normalize_angle(target_heading - current_pose[2])
        current_lift = self._format_lift_state_for_log(namespace)

        self.get_logger().info(
            "Manual docking state for %s: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%s yaw_error=%s pre_dock_distance=%s lift=%s blocker=(%.3f, %.3f)"
            % (
                namespace,
                self._docking_state.get("phase", "unknown"),
                current_pose[0],
                current_pose[1],
                current_pose[2],
                "N/A" if target_heading is None else f"{target_heading:.3f}",
                "N/A" if math.isnan(yaw_error) else f"{yaw_error:.3f}",
                "N/A" if math.isnan(pre_dock_distance) else f"{pre_dock_distance:.3f}",
                current_lift,
                blocker_x,
                blocker_y,
            )
        )
        self._append_robot_log(
            namespace,
            "INFO",
            "Manual docking state: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%s yaw_error=%s pre_dock_distance=%s lift=%s blocker=(%.3f, %.3f)"
            % (
                self._docking_state.get("phase", "unknown"),
                current_pose[0],
                current_pose[1],
                current_pose[2],
                "N/A" if target_heading is None else f"{target_heading:.3f}",
                "N/A" if math.isnan(yaw_error) else f"{yaw_error:.3f}",
                "N/A" if math.isnan(pre_dock_distance) else f"{pre_dock_distance:.3f}",
                current_lift,
                blocker_x,
                blocker_y,
            ),
        )

    def _get_active_phase_target_heading(self) -> float | None:
        if self._docking_state is None:
            return None
        phase = self._docking_state.get("phase")
        if phase == "stay_align":
            return self._docking_state.get("blocker_wait_heading")
        if phase == "target_wait_align":
            return self._docking_state.get("target_wait_heading")
        return self._docking_state.get("target_heading")

    def _log_manual_rotation_once_per_second(
        self,
        namespace: str,
        phase: str,
        current_pose: tuple[float, float, float],
        target_heading: float,
        yaw_error: float,
        angular_z: float,
        reason: str,
    ) -> None:
        now = self.get_clock().now()
        last_log_time = self._docking_state.get("last_manual_rotation_log_time")
        if last_log_time is not None:
            elapsed = (now - last_log_time).nanoseconds / 1e9
            if elapsed < 1.0:
                return
        self._docking_state["last_manual_rotation_log_time"] = now
        current_x, current_y, current_yaw = current_pose
        current_lift = self._format_lift_state_for_log(namespace)
        blocker = self._docking_state.get("blocker")
        blocker_x = float("nan") if blocker is None else blocker.pose.x
        blocker_y = float("nan") if blocker is None else blocker.pose.y
        pre_dock_pose = self._docking_state.get("pre_dock_pose")
        pre_dock_x = float("nan") if pre_dock_pose is None else pre_dock_pose.x
        pre_dock_y = float("nan") if pre_dock_pose is None else pre_dock_pose.y
        self.get_logger().info(
            "Manual rotation for %s: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%.3f yaw_error=%.3f cmd_angular=%.3f lift=%s blocker=(%.3f, %.3f) pre_dock=(%.3f, %.3f) reason=%s"
            % (
                namespace,
                phase,
                current_x,
                current_y,
                current_yaw,
                target_heading,
                yaw_error,
                angular_z,
                current_lift,
                blocker_x,
                blocker_y,
                pre_dock_x,
                pre_dock_y,
                reason,
            )
        )
        self._append_robot_log(
            namespace,
            "INFO",
            "Manual rotation: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%.3f yaw_error=%.3f cmd_angular=%.3f lift=%s blocker=(%.3f, %.3f) pre_dock=(%.3f, %.3f) reason=%s"
            % (
                phase,
                current_x,
                current_y,
                current_yaw,
                target_heading,
                yaw_error,
                angular_z,
                current_lift,
                blocker_x,
                blocker_y,
                pre_dock_x,
                pre_dock_y,
                reason,
            ),
        )

    def _log_manual_cmd_publish(self, namespace: str, linear_x: float, angular_z: float) -> None:
        if self._docking_state is None or self._docking_state.get("namespace") != namespace:
            return

        now = self.get_clock().now()
        current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        phase = self._docking_state.get("phase", "unknown")
        target_heading = self._get_active_phase_target_heading()
        blocker = self._docking_state.get("blocker")
        blocker_x = float("nan") if blocker is None else blocker.pose.x
        blocker_y = float("nan") if blocker is None else blocker.pose.y

        last_log_time = self._docking_state.get("last_manual_cmd_log_time")
        force_log = phase == "one_amr_reverse_move"
        if force_log or last_log_time is None or (now - last_log_time).nanoseconds / 1e9 >= 1.0:
            self._docking_state["last_manual_cmd_log_time"] = now
            if current_pose is None:
                self.get_logger().info(
                    "Manual cmd for %s: phase=%s cmd=(linear=%.3f, angular=%.3f) target_heading=%s blocker=(%.3f, %.3f) current_pose=unavailable"
                    % (
                        namespace,
                        phase,
                        linear_x,
                        angular_z,
                        "N/A" if target_heading is None else f"{target_heading:.3f}",
                        blocker_x,
                        blocker_y,
                    )
                )
                self._append_robot_log(
                    namespace,
                    "INFO",
                    "Manual cmd: phase=%s cmd=(linear=%.3f, angular=%.3f) target_heading=%s blocker=(%.3f, %.3f) current_pose=unavailable"
                    % (
                        phase,
                        linear_x,
                        angular_z,
                        "N/A" if target_heading is None else f"{target_heading:.3f}",
                        blocker_x,
                        blocker_y,
                    ),
                )
            else:
                yaw_error = None
                if target_heading is not None:
                    yaw_error = self._normalize_angle(target_heading - current_pose[2])
                self.get_logger().info(
                    "Manual cmd for %s: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%s yaw_error=%s cmd=(linear=%.3f, angular=%.3f) blocker=(%.3f, %.3f)"
                    % (
                        namespace,
                        phase,
                        current_pose[0],
                        current_pose[1],
                        current_pose[2],
                        "N/A" if target_heading is None else f"{target_heading:.3f}",
                        "N/A" if yaw_error is None else f"{yaw_error:.3f}",
                        linear_x,
                        angular_z,
                        blocker_x,
                        blocker_y,
                    )
                )
                self._append_robot_log(
                    namespace,
                    "INFO",
                    "Manual cmd: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%s yaw_error=%s cmd=(linear=%.3f, angular=%.3f) blocker=(%.3f, %.3f)"
                    % (
                        phase,
                        current_pose[0],
                        current_pose[1],
                        current_pose[2],
                        "N/A" if target_heading is None else f"{target_heading:.3f}",
                        "N/A" if yaw_error is None else f"{yaw_error:.3f}",
                        linear_x,
                        angular_z,
                        blocker_x,
                        blocker_y,
                    ),
                )

        last_diag_time = self._docking_state.get("last_motion_diag_time")
        last_diag_pose = self._docking_state.get("last_motion_diag_pose")
        last_diag_cmd = self._docking_state.get("last_motion_diag_cmd")
        if (
            current_pose is not None
            and last_diag_time is not None
            and last_diag_pose is not None
            and last_diag_cmd is not None
            and (now - last_diag_time).nanoseconds / 1e9 >= 1.0
        ):
            position_delta = math.hypot(
                current_pose[0] - last_diag_pose[0],
                current_pose[1] - last_diag_pose[1],
            )
            yaw_delta = abs(self._normalize_angle(current_pose[2] - last_diag_pose[2]))
            if (
                abs(last_diag_cmd[0]) > 0.01 or abs(last_diag_cmd[1]) > 0.01
            ) and position_delta < 0.01 and yaw_delta < 0.03:
                self.get_logger().warning(
                    "Manual cmd may not be taking effect for %s: phase=%s previous_cmd=(linear=%.3f, angular=%.3f) pose_change=(%.3f m, %.3f rad) over %.2fs. Check cmd_vel consumer, controller override, TF/pose updates, or collision/cost constraints."
                    % (
                        namespace,
                        phase,
                        last_diag_cmd[0],
                        last_diag_cmd[1],
                        position_delta,
                        yaw_delta,
                        (now - last_diag_time).nanoseconds / 1e9,
                    )
                )
                self._append_robot_log(
                    namespace,
                    "WARN",
                    "Manual cmd may not be taking effect: phase=%s previous_cmd=(linear=%.3f, angular=%.3f) pose_change=(%.3f m, %.3f rad) over %.2fs"
                    % (
                        phase,
                        last_diag_cmd[0],
                        last_diag_cmd[1],
                        position_delta,
                        yaw_delta,
                        (now - last_diag_time).nanoseconds / 1e9,
                    ),
                )

        if current_pose is not None:
            self._docking_state["last_motion_diag_pose"] = current_pose
        self._docking_state["last_motion_diag_time"] = now
        self._docking_state["last_motion_diag_cmd"] = (linear_x, angular_z)

    def _approach_amr2_wait_gate_manually(
        self,
        namespace: str,
        current_pose: tuple[float, float, float],
        pre_dock_pose: Pose3D,
        distance_to_pre_dock: float,
    ) -> None:
        desired_heading = math.atan2(
            pre_dock_pose.y - current_pose[1],
            pre_dock_pose.x - current_pose[0],
        )
        yaw_error = self._normalize_angle(desired_heading - current_pose[2])
        angular_z = max(
            -self.amr2_wait_manual_approach_max_angular_speed,
            min(
                self.amr2_wait_manual_approach_max_angular_speed,
                self.amr2_wait_manual_approach_heading_gain * yaw_error,
            ),
        )
        heading_ratio = max(
            0.0,
            1.0 - (abs(yaw_error) / max(self.amr2_wait_manual_approach_heading_tolerance, 1e-6)),
        )
        linear_x = self.amr2_wait_manual_approach_speed * heading_ratio

        self._log_robot_info(
            namespace,
            "AMR2 wait-gate manual approach: current=(%.3f, %.3f, %.3f) pre_dock=(%.3f, %.3f) distance=%.3f desired_heading=%.3f yaw_error=%.3f cmd=(linear=%.3f, angular=%.3f)"
            % (
                current_pose[0],
                current_pose[1],
                current_pose[2],
                pre_dock_pose.x,
                pre_dock_pose.y,
                distance_to_pre_dock,
                desired_heading,
                yaw_error,
                linear_x,
                angular_z,
            ),
        )
        self._publish_cmd_vel(namespace, linear_x, angular_z)

    def _create_nav_goal(self, goal_x: float, goal_y: float, goal_yaw: float):
        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = PoseStamped()
        goal_msg.pose.header.frame_id = self.goal_frame_id
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = goal_x
        goal_msg.pose.pose.position.y = goal_y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = math.sin(goal_yaw * 0.5)
        goal_msg.pose.pose.orientation.w = math.cos(goal_yaw * 0.5)
        return goal_msg

    def _run_forward_in_place_rotation_step(
        self,
        namespace: str,
        phase: str,
        current_pose: tuple[float, float, float],
        target_heading: float,
        stop_tolerance: float,
        gain: float,
        max_speed: float,
        reason: str,
    ) -> None:
        yaw_error = self._normalize_angle(target_heading - current_pose[2])
        carrying_load = bool(self._docking_state and self._docking_state.get("carrying_load"))
        effective_max_speed = max_speed
        brake_start_override = max(self.angular_brake_start_tolerance * 0.7, stop_tolerance * 2.0)
        brake_exponent_override = 1.5
        min_speed_override = max(self.angular_brake_min_speed, 0.14)
        final_brake_start_override = max(self.angular_brake_final_tolerance * 0.8, stop_tolerance * 1.05)
        final_brake_exponent_override = 1.8
        final_min_speed_override = max(self.angular_brake_final_min_speed, 0.10)
        if phase == "pre_turn_forward":
            # Capstone_workspace 방식: 1단계 감속 floor (0.3 plateau) 제거.
            # min_speed_override / final_min_speed_override 모두 강제 0.0 으로 덮어쓰기 →
            # brake가 |yaw_error| 비례로 cmd를 자연스럽게 0까지 줄일 수 있음.
            min_speed_override = max(self.pre_turn_min_angular_speed, 0.0)
            final_min_speed_override = max(self.pre_turn_min_angular_speed, 0.0)
            brake_exponent_override = max(brake_exponent_override, 4.0)
            final_brake_exponent_override = max(final_brake_exponent_override, 6.0)
            brake_start_override = max(brake_start_override, stop_tolerance * 5.0)
            final_brake_start_override = max(final_brake_start_override, stop_tolerance * 2.5)
        if phase == "lift_align":
            min_speed_override = max(min_speed_override, self.lift_align_min_angular_speed)
            final_min_speed_override = max(final_min_speed_override, self.lift_align_min_angular_speed)
            effective_max_speed = min(effective_max_speed, max_speed * 0.6)
            effective_max_speed = max(effective_max_speed, min(0.5, max_speed))
            brake_exponent_override = max(brake_exponent_override, 5.0)
            final_brake_exponent_override = max(final_brake_exponent_override, 8.0)
            brake_start_override = max(brake_start_override, stop_tolerance * 6.0)
            final_brake_start_override = max(final_brake_start_override, stop_tolerance * 3.0)
        if carrying_load:
            effective_max_speed = max(0.08, max_speed * self.loaded_rotation_speed_scale)
            brake_start_override = max(self.angular_brake_start_tolerance * 1.25, stop_tolerance * 2.5)
            brake_exponent_override = max(self.angular_brake_exponent, 2.6)
            min_speed_override = max(self.angular_brake_min_speed * 0.8, 0.08)
            final_brake_start_override = max(self.angular_brake_final_tolerance * 1.25, stop_tolerance * 1.15)
            final_brake_exponent_override = max(self.angular_brake_final_exponent, 4.4)
            final_min_speed_override = max(self.angular_brake_final_min_speed, 0.03)
            if phase == "pre_turn_forward":
                effective_max_speed = max(
                    self.loaded_pre_turn_min_angular_speed,
                    max_speed * self.loaded_pre_turn_rotation_speed_scale,
                )
                min_speed_override = max(
                    min_speed_override,
                    self.loaded_pre_turn_min_angular_speed,
                )
                final_min_speed_override = max(
                    final_min_speed_override,
                    self.loaded_pre_turn_min_angular_speed,
                )
            if phase == "lift_align":
                effective_max_speed = max(
                    effective_max_speed,
                    min(0.5, max_speed),
                )
                min_speed_override = max(
                    min_speed_override,
                    self.lift_align_loaded_min_angular_speed,
                )
                final_min_speed_override = max(
                    final_min_speed_override,
                    self.lift_align_loaded_min_angular_speed,
                )
        angular_z = self._compute_braked_angular_z(
            yaw_error=yaw_error,
            gain=gain,
            max_speed=effective_max_speed,
            stop_tolerance=stop_tolerance,
            brake_start_override=brake_start_override,
            brake_exponent_override=brake_exponent_override,
            min_speed_override=min_speed_override,
            final_brake_start_override=final_brake_start_override,
            final_brake_exponent_override=final_brake_exponent_override,
            final_min_speed_override=final_min_speed_override,
            disable_final_brake=carrying_load,
        )
        if phase == "lift_align" and abs(yaw_error) > stop_tolerance * 1.5:
            if not carrying_load and abs(yaw_error) > self.lift_align_completion_tolerance:
                fixed_floor = min(0.4, effective_max_speed)
                if abs(angular_z) < fixed_floor:
                    angular_z = math.copysign(fixed_floor, yaw_error)
            else:
                breakaway_floor = (
                    self.lift_align_loaded_min_angular_speed
                    if carrying_load
                    else self.lift_align_min_angular_speed
                )
                error_scale = min(1.0, abs(yaw_error) / max(stop_tolerance * 2.0, 1e-6))
                scaled_floor = min(breakaway_floor * error_scale, effective_max_speed)
                if abs(angular_z) < scaled_floor:
                    angular_z = math.copysign(scaled_floor, yaw_error)
        if phase == "pre_turn_forward":
            if carrying_load and abs(yaw_error) > self.pre_turn_heading_stop_tolerance:
                fixed_floor = min(self.loaded_pre_turn_min_angular_speed, effective_max_speed)
                if abs(angular_z) < fixed_floor:
                    angular_z = math.copysign(fixed_floor, yaw_error)
            elif abs(yaw_error) > stop_tolerance * 1.5:
                breakaway_floor = self.pre_turn_min_angular_speed
                error_scale = min(1.0, abs(yaw_error) / max(stop_tolerance * 2.0, 1e-6))
                scaled_floor = min(breakaway_floor * error_scale, effective_max_speed)
                if abs(angular_z) < scaled_floor:
                    angular_z = math.copysign(scaled_floor, yaw_error)
        angular_z = self._apply_in_place_rotation_breakaway_boost(
            phase=phase,
            current_pose=current_pose,
            yaw_error=yaw_error,
            angular_z=angular_z,
            effective_max_speed=effective_max_speed,
            carrying_load=carrying_load,
        )
        self._log_manual_rotation_once_per_second(
            namespace=namespace,
            phase=phase,
            current_pose=current_pose,
            target_heading=target_heading,
            yaw_error=yaw_error,
            angular_z=angular_z,
            reason=reason,
        )
        self._publish_cmd_vel(namespace, 0.0, angular_z)

    def _run_reverse_in_place_rotation_step(
        self,
        namespace: str,
        phase: str,
        current_pose: tuple[float, float, float],
        target_heading: float,
        stop_tolerance: float,
        gain: float,
        max_speed: float,
        reason: str,
    ) -> None:
        yaw_error = self._normalize_angle(target_heading - current_pose[2])
        carrying_load = bool(self._docking_state and self._docking_state.get("carrying_load"))
        effective_max_speed = max_speed
        brake_start_override = max(self.angular_brake_start_tolerance, stop_tolerance * 4.5)
        brake_exponent_override = max(self.angular_brake_exponent, 2.4)
        min_speed_override = self.angular_brake_min_speed
        final_brake_start_override = None
        final_brake_exponent_override = None
        final_min_speed_override = None
        if carrying_load:
            effective_max_speed = max(0.08, max_speed * self.loaded_rotation_speed_scale)
            brake_start_override = max(self.angular_brake_start_tolerance * 1.35, stop_tolerance * 5.0)
            brake_exponent_override = max(self.angular_brake_exponent, 3.0)
            min_speed_override = max(self.angular_brake_min_speed * 0.75, 0.07)
            final_brake_start_override = max(self.angular_brake_final_tolerance * 1.35, stop_tolerance * 1.2)
            final_brake_exponent_override = max(self.angular_brake_final_exponent, 4.8)
            final_min_speed_override = max(self.angular_brake_final_min_speed, 0.025)
            if phase in {"stay_align", "target_wait_align"}:
                effective_max_speed = max(
                    self.loaded_stay_align_min_angular_speed,
                    max_speed * self.loaded_stay_align_rotation_speed_scale,
                )
                min_speed_override = max(
                    min_speed_override,
                    self.loaded_stay_align_min_angular_speed,
                )
                final_min_speed_override = max(
                    final_min_speed_override,
                    self.loaded_stay_align_min_angular_speed * 0.7,
                )
        angular_z = self._compute_braked_angular_z(
            yaw_error=yaw_error,
            gain=gain,
            max_speed=effective_max_speed,
            stop_tolerance=stop_tolerance,
            brake_start_override=brake_start_override,
            brake_exponent_override=brake_exponent_override,
            min_speed_override=min_speed_override,
            final_brake_start_override=final_brake_start_override,
            final_brake_exponent_override=final_brake_exponent_override,
            final_min_speed_override=final_min_speed_override,
            disable_final_brake=carrying_load,
        )
        if phase in {"stay_align", "target_wait_align"} and abs(yaw_error) > stop_tolerance:
            breakaway_floor = (
                self.loaded_stay_align_min_angular_speed
                if carrying_load
                else self.stay_align_min_angular_speed
            )
            error_scale = min(1.0, abs(yaw_error) / max(stop_tolerance * 2.0, 1e-6))
            scaled_floor = min(breakaway_floor * error_scale, effective_max_speed)
            if abs(angular_z) < scaled_floor:
                angular_z = math.copysign(scaled_floor, yaw_error)
        angular_z = self._apply_in_place_rotation_breakaway_boost(
            phase=phase,
            current_pose=current_pose,
            yaw_error=yaw_error,
            angular_z=angular_z,
            effective_max_speed=effective_max_speed,
            carrying_load=carrying_load,
        )
        self._log_manual_rotation_once_per_second(
            namespace=namespace,
            phase=phase,
            current_pose=current_pose,
            target_heading=target_heading,
            yaw_error=yaw_error,
            angular_z=angular_z,
            reason=reason,
        )
        self._publish_cmd_vel(namespace, 0.0, angular_z)

    def _compute_braked_angular_z(
        self,
        yaw_error: float,
        gain: float,
        max_speed: float,
        stop_tolerance: float,
        brake_start_override: float | None = None,
        brake_exponent_override: float | None = None,
        min_speed_override: float | None = None,
        final_brake_start_override: float | None = None,
        final_brake_exponent_override: float | None = None,
        final_min_speed_override: float | None = None,
        disable_final_brake: bool = False,
    ) -> float:
        raw_angular_z = gain * yaw_error
        abs_error = abs(yaw_error)
        limited_max_speed = max_speed
        brake_start_source = self.angular_brake_start_tolerance if brake_start_override is None else brake_start_override
        brake_start = max(brake_start_source, stop_tolerance * 1.5)
        brake_exponent = self.angular_brake_exponent if brake_exponent_override is None else brake_exponent_override
        min_speed = self.angular_brake_min_speed if min_speed_override is None else min_speed_override
        final_brake_start_source = (
            self.angular_brake_final_tolerance
            if final_brake_start_override is None
            else final_brake_start_override
        )
        final_brake_start = max(final_brake_start_source, stop_tolerance * 1.1)
        final_brake_exponent_source = (
            self.angular_brake_final_exponent
            if final_brake_exponent_override is None
            else final_brake_exponent_override
        )
        final_brake_exponent = max(final_brake_exponent_source, 1.0)
        final_min_speed_source = (
            self.angular_brake_final_min_speed
            if final_min_speed_override is None
            else final_min_speed_override
        )
        final_min_speed = min(min_speed, final_min_speed_source)

        if abs_error < brake_start and brake_start > 1e-6 and max_speed > 1e-6:
            progress = max(0.0, min(1.0, abs_error / brake_start))
            speed_scale = progress ** brake_exponent
            min_scale = max(0.0, min(1.0, min_speed / max_speed))
            limited_max_speed = max(min_speed, max_speed * max(min_scale, speed_scale))

        if (
            not disable_final_brake
            and abs_error < final_brake_start
            and final_brake_start > 1e-6
            and max_speed > 1e-6
        ):
            final_progress = max(0.0, min(1.0, abs_error / final_brake_start))
            final_speed_scale = final_progress ** final_brake_exponent
            final_min_scale = max(0.0, min(1.0, final_min_speed / max_speed))
            final_limited_speed = max(
                final_min_speed,
                max_speed * max(final_min_scale, final_speed_scale),
            )
            limited_max_speed = min(limited_max_speed, final_limited_speed)

        if abs_error <= stop_tolerance:
            limited_max_speed = min(limited_max_speed, final_min_speed)

        return max(-limited_max_speed, min(limited_max_speed, raw_angular_z))

    def _apply_in_place_rotation_breakaway_boost(
        self,
        phase: str,
        current_pose: tuple[float, float, float],
        yaw_error: float,
        angular_z: float,
        effective_max_speed: float,
        carrying_load: bool = False,
    ) -> float:
        if self._docking_state is None or abs(yaw_error) <= 1e-6:
            return angular_z

        now = self.get_clock().now()
        tracked_phase = self._docking_state.get("rotation_breakaway_phase")
        tracked_heading = self._docking_state.get("rotation_breakaway_target_heading")
        target_heading = self._docking_state.get("target_heading")
        if (
            tracked_phase != phase
            or tracked_heading is None
            or target_heading is None
            or abs(self._normalize_angle(target_heading - tracked_heading)) > 1e-6
        ):
            self._docking_state["rotation_breakaway_phase"] = phase
            self._docking_state["rotation_breakaway_target_heading"] = target_heading
            self._docking_state["rotation_breakaway_start_time"] = now
            self._docking_state["rotation_breakaway_start_yaw"] = current_pose[2]
            self._docking_state["rotation_breakaway_yaw_changed"] = False
            self._docking_state["rotation_breakaway_last_progress_time"] = now
            self._docking_state["rotation_breakaway_last_progress_yaw"] = current_pose[2]
            # 첫 breakthrough 발생 여부 추적 (pre_turn_forward / lift_align 전용).
            self._docking_state["rotation_breakaway_boost_done"] = False

        last_progress_yaw = self._docking_state.get(
            "rotation_breakaway_last_progress_yaw", current_pose[2]
        )
        last_progress_time = self._docking_state.get("rotation_breakaway_last_progress_time", now)
        progress_delta = abs(self._normalize_angle(current_pose[2] - last_progress_yaw))
        if progress_delta >= self.in_place_breakaway_yaw_delta_threshold:
            self._docking_state["rotation_breakaway_last_progress_time"] = now
            self._docking_state["rotation_breakaway_last_progress_yaw"] = current_pose[2]
            last_progress_time = now

        start_yaw = self._docking_state.get("rotation_breakaway_start_yaw", current_pose[2])
        yaw_changed = bool(self._docking_state.get("rotation_breakaway_yaw_changed", False))
        yaw_delta = abs(self._normalize_angle(current_pose[2] - start_yaw))
        if not yaw_changed and yaw_delta >= self.in_place_breakaway_yaw_delta_threshold:
            yaw_changed = True
            self._docking_state["rotation_breakaway_yaw_changed"] = True
            self._docking_state["rotation_breakaway_boost_done"] = True

        # Stall 재발동: pre_turn_forward 와 lift_align 은 첫 boost 이후 차단.
        # boost 일회성. 다른 phase (stay_align 등)는 기존 stall 재발동 유지.
        boost_done = bool(self._docking_state.get("rotation_breakaway_boost_done", False))
        phase_allows_rearm = phase not in ("pre_turn_forward", "lift_align")
        if yaw_changed and (phase_allows_rearm or not boost_done):
            stall_elapsed = max(0.0, (now - last_progress_time).nanoseconds / 1e9)
            if stall_elapsed >= self.in_place_breakaway_stall_window_sec:
                yaw_changed = False
                self._docking_state["rotation_breakaway_yaw_changed"] = False
                self._docking_state["rotation_breakaway_start_time"] = now
                self._docking_state["rotation_breakaway_start_yaw"] = current_pose[2]

        # Phase-specific breakaway boost ceiling.
        if phase == "lift_align":
            phase_static_max = self.in_place_breakaway_lift_align_static_max_angular_speed
        else:
            phase_static_max = self.in_place_breakaway_static_max_angular_speed

        boost_floor = self.in_place_breakaway_moving_floor
        boost_ceiling = effective_max_speed
        if not yaw_changed:
            start_time = self._docking_state.get("rotation_breakaway_start_time", now)
            elapsed = max(0.0, (now - start_time).nanoseconds / 1e9)
            # lift_align: ramp the breakaway speed up more slowly so the rotation
            # breaks static friction gently and does not snap/overshoot the target.
            ramp_sec = (
                self.in_place_breakaway_lift_align_ramp_sec
                if phase == "lift_align"
                else self.in_place_breakaway_ramp_sec
            )
            ramp_progress = min(1.0, elapsed / max(ramp_sec, 1e-6))
            boost_floor = self.in_place_breakaway_start_angular_speed + (
                (phase_static_max - self.in_place_breakaway_start_angular_speed)
                * ramp_progress
            )
            boost_ceiling = max(effective_max_speed, phase_static_max)
        else:
            # 정지마찰 깬 후 (moving 단계): |yaw_error| 가 작아질수록 floor도
            # 비례해서 줄여서 brake가 자연 감속할 수 있게 함.
            scale_window = self.in_place_breakaway_moving_floor_scale_window
            if scale_window > 0.0:
                error_scale = min(1.0, abs(yaw_error) / scale_window)
                boost_floor = self.in_place_breakaway_moving_floor * error_scale
            # pre_turn_forward / lift_align: post-breakthrough 하드 cap 적용.
            if phase in ("pre_turn_forward", "lift_align"):
                if carrying_load:
                    boost_ceiling = (
                        self.in_place_breakaway_post_breakthrough_ceiling_loaded
                    )
                else:
                    boost_ceiling = (
                        self.in_place_breakaway_post_breakthrough_ceiling_unloaded
                    )
            else:
                boost_ceiling = max(effective_max_speed, self.in_place_breakaway_moving_floor)

        boost_floor = min(boost_floor, boost_ceiling)
        if abs(angular_z) < boost_floor:
            angular_z = math.copysign(boost_floor, yaw_error)
        angular_z = max(-boost_ceiling, min(boost_ceiling, angular_z))
        return angular_z

    @staticmethod
    def _yaw_from_quaternion(z: float, w: float) -> float:
        return 2.0 * math.atan2(z, w)

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        while angle > math.pi:
            angle -= 2.0 * math.pi
        while angle < -math.pi:
            angle += 2.0 * math.pi
        return angle

    @staticmethod
    def _axis_heading(approach_axis: str, approach_sign: int) -> float:
        if approach_axis == "x":
            return 0.0 if approach_sign >= 0 else math.pi
        return math.pi * 0.5 if approach_sign >= 0 else -math.pi * 0.5


def main(args=None) -> None:
    rclpy.init(args=args)
    node = CapstoneTaskPlanner()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
