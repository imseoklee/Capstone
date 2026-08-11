from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
import json
from nav2_msgs.action import NavigateToPose
import math
import os
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from std_msgs.msg import Bool, Int32

from amr_navigation.capstone_logic import (
    NAV2_NAMESPACE_BY_ROBOT,
    PRIM_STRUCTURE_FILE,
    ROBOT_STRUCTURE_FILE,
    Pose3D,
    PreDockProcessResult,
    blocker_name_from_target,
    load_named_prim_pose,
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


# Lift IPC json files are shared with isaac_lift_bridge.py, which runs inside
# Isaac Sim (no ROS/ament). Both sides resolve them from $CAPSTONE_LIFT_DIR.
_LIFT_CONFIG_DIR = _env_path(
    "CAPSTONE_LIFT_DIR",
    "~/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation/config",
)
_CAPSTONE_ROOT = _env_path("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")


class CapstoneTaskPlanner(Node):
    def __init__(self) -> None:
        super().__init__("capstone_task_planner")

        self.declare_parameter("target_pallet", "PalletBin_B_02")
        # 주문 소스 = PalletBin_Order 파일(launch 가 경로 주입). 비었거나 없으면 단일
        # target_pallet fallback. 처리 순서 = 파일에 적힌 순서 그대로(FIFO, 재정렬 없음).
        self.declare_parameter("order_file", "")
        self.declare_parameter(
            "pallet_delete_cmd_file",
            os.path.join(_LIFT_CONFIG_DIR, "pallet_delete.json"),
        )
        self.declare_parameter("amr2_packing_post_delete_wait_sec", 0.5)
        self.declare_parameter("amr2_packing_turn_target_offset_rad", math.pi)
        self.declare_parameter("amr2_packing_turn_tolerance", 0.05)
        self.declare_parameter("amr2_packing_turn_gain", 1.5)
        self.declare_parameter("amr2_packing_turn_max_angular_speed", 0.9)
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
        # === AMCL 발산 방어 (One_AMR 에서 이식) ===
        # One_AMR 30회 실험 실측: AMCL 이 수치적으로 폭발해 pose 가 (118378, -1221452)
        # 로 나왔고(맵 |좌표| 최대 11 m), 플래너가 그 값을 그대로 믿고 목표까지 100만 m 인
        # 주행을 계속하다 멈췄다. 그 로봇은 남은 회차를 시작조차 못 해 **한 번의 발산이
        # 실험 전체를 죽였다**(실패 6건 중 3건이 그 여파).
        # v4_2 는 플래너가 두 로봇을 함께 관리하므로 한 대만 발산해도 미션 전체가 멈춘다.
        self.declare_parameter("amcl_pose_guard_enabled", True)
        self.declare_parameter("amcl_pose_max_abs_coordinate", 100.0)
        self.declare_parameter("amcl_pose_max_covariance", 5.0)
        self.declare_parameter("amcl_pose_guard_timeout_sec", 30.0)
        self.declare_parameter("dock_distance", 1.0)
        self.declare_parameter("dock_speed", 0.12)
        self.declare_parameter("dock_ramp_duration_sec", 1.0)
        self.declare_parameter("dock_heading_gain", 1.5)
        self.declare_parameter("dock_heading_stop_tolerance", 0.2)
        self.declare_parameter("dock_initial_heading_skip_tolerance", math.radians(10.0))
        self.declare_parameter("stay_align_stop_tolerance", math.radians(6.0))
        self.declare_parameter("stay_align_heading_gain", 2.8)
        self.declare_parameter("stay_align_max_angular_speed", 3.0)
        self.declare_parameter("stay_align_brake_tolerance", 0.08)
        self.declare_parameter("stay_align_min_angular_speed", 0.6)
        self.declare_parameter("loaded_stay_align_rotation_speed_scale", 0.2)
        self.declare_parameter("loaded_stay_align_min_angular_speed", 0.1)
        # packing_align: MAIN 이 타겟을 들고 pre_dock 까지 후진해 나온 뒤, Nav2 로 넘기기
        # 전에 PackingStation 방향으로 제자리 회전하는 단계. 회전이 수렴하지 못해도
        # 미션이 멈추지 않도록 타임아웃 후 그대로 Nav2 에 인계한다.
        # 포크 양방향 삽입 허용 시 lift_align 목표를 현재 yaw 에 가까운 축(±pi)으로 스냅.
        # One_AMR 에서 가져왔다. 전역 True 여도 docking_state 의 allow_lift_flip 플래그가
        # 켜진 케이스에서만 동작하므로, 켜지 않으면 기존 동작과 완전히 같다.
        self.declare_parameter("lift_align_allow_flip", True)
        self.declare_parameter("packing_heading_align_stop_tolerance", math.radians(6.0))
        self.declare_parameter("packing_heading_align_timeout_sec", 40.0)
        # move_to_relocation 폭주 안전망: 시작 지점보다 이만큼 더 멀어지면 강제 정지.
        self.declare_parameter("move_to_relocation_runaway_margin", 1.5)
        self.declare_parameter("dock_unloaded_align_heading_gain", 3.0)
        self.declare_parameter("dock_unloaded_align_max_angular_speed", 3.0)
        self.declare_parameter("dock_align_timeout_sec", 2.0)
        self.declare_parameter("dock_start_settle_sec", 0.4)
        self.declare_parameter("loaded_dock_start_settle_sec", 1.0)
        self.declare_parameter("pre_turn_forward_distance", 0.2)
        self.declare_parameter("pre_turn_forward_speed", 0.12)
        self.declare_parameter("pre_turn_heading_stop_tolerance", math.radians(4.0))
        self.declare_parameter("pre_turn_heading_gain", 2.6)
        self.declare_parameter("pre_turn_max_angular_speed", 0.9)
        self.declare_parameter("pre_turn_brake_tolerance", 0.06)
        self.declare_parameter("pre_turn_min_angular_speed", 0.3)
        self.declare_parameter("loaded_pre_turn_rotation_speed_scale", 1.0)
        self.declare_parameter("loaded_pre_turn_min_angular_speed", 0.45)
        self.declare_parameter("angular_brake_start_tolerance", math.radians(20.0))
        self.declare_parameter("angular_brake_exponent", 1.7)
        self.declare_parameter("angular_brake_min_speed", 0.08)
        self.declare_parameter("angular_brake_final_tolerance", math.radians(10.0))
        self.declare_parameter("angular_brake_final_exponent", 4.2)
        self.declare_parameter("angular_brake_final_min_speed", 0.02)
        self.declare_parameter("in_place_breakaway_start_angular_speed", 0.7)
        self.declare_parameter("in_place_breakaway_static_max_angular_speed", 2.0)
        self.declare_parameter("in_place_breakaway_moving_floor", 0.45)
        self.declare_parameter("in_place_breakaway_ramp_sec", 1.0)
        self.declare_parameter("in_place_breakaway_yaw_delta_threshold", 0.01)
        self.declare_parameter("in_place_breakaway_stall_window_sec", 0.5)
        # |yaw_error| 가 이 값 이상이면 moving_floor 풀로 적용,
        # 미만이면 비례해서 floor 감소 (brake가 풀로 작동하게 함).
        # 0이면 floor 항상 풀 적용 (이전 동작).
        self.declare_parameter("in_place_breakaway_moving_floor_scale_window", 0.30)
        # pre_turn_forward / lift_align: 첫 stiction-break 이후 cmd cap.
        self.declare_parameter(
            "in_place_breakaway_post_breakthrough_ceiling_unloaded", 0.45
        )
        self.declare_parameter(
            "in_place_breakaway_post_breakthrough_ceiling_loaded", 0.5
        )
        # start_settle: pose-verification 1초 정지.
        self.declare_parameter("start_settle_pose_stable_duration_sec", 1.0)
        self.declare_parameter("start_settle_yaw_stable_threshold", 0.005)
        self.declare_parameter("start_settle_xy_stable_threshold", 0.005)
        # pre_turn 3-step decel: > mid_decel_threshold → ceiling, between
        # stop_tolerance and threshold → mid_decel_speed, ≤ stop_tolerance → 0.
        self.declare_parameter("pre_turn_mid_decel_threshold_rad", 0.3490658504)
        self.declare_parameter("pre_turn_mid_decel_speed", 0.30)
        self.declare_parameter("dock_cross_track_heading_limit", math.radians(8.0))
        self.declare_parameter("dock_start_alignment_heading_limit", math.radians(15.0))
        self.declare_parameter("dock_start_alignment_speed_ratio", 0.7)
        self.declare_parameter("dock_on_move_heading_gain", 0.9)
        self.declare_parameter("dock_on_move_max_angular_speed", 0.55)
        self.declare_parameter("dock_axis_follow_heading_limit", math.radians(4.0))
        self.declare_parameter("dock_axis_follow_heading_gain", 0.45)
        self.declare_parameter("dock_axis_follow_max_angular_speed", 0.22)
        # 도킹 진입 자세 재확인/재조정(start_settle 통과 후 축 기준 오차 검사).
        self.declare_parameter("dock_entry_align_tolerance", 0.0261799388)   # 1.5°
        self.declare_parameter("dock_entry_align_max_retries", 3)
        self.declare_parameter("dock_near_heading_gain", 0.55)
        self.declare_parameter("dock_near_max_angular_speed", 0.22)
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
        self.declare_parameter("lift_align_max_angular_speed", 0.6)
        self.declare_parameter("lift_align_loaded_max_angular_speed", 0.6)
        self.declare_parameter("lift_align_min_angular_speed", 0.4)
        self.declare_parameter("lift_align_loaded_min_angular_speed", 1.2)
        # lift_align 전용 boost 상한 (다른 phase는 in_place_breakaway_static_max 사용).
        self.declare_parameter(
            "in_place_breakaway_lift_align_static_max_angular_speed", 1.2
        )
        # lift_align 전용 breakaway 속도 상승 ramp (다른 phase는 in_place_breakaway_ramp_sec).
        self.declare_parameter("in_place_breakaway_lift_align_ramp_sec", 3.0)
        # lift_align 전용 cruise 각속도: stiction 돌파(breakaway) 이후의 정렬 회전 속도를
        # 이 값으로 캡한다. 6초에 20도(=0.349rad) → 0.0582 rad/s. lift_up 직전(unloaded)과
        # lift_down 직전(loaded) 양쪽 lift_align 에 모두 적용. 초기 breakaway 임펄스는 유지.
        self.declare_parameter("lift_align_cruise_angular_speed", 0.0582)
        # ★ One_AMR 기준 통일(2026-07-30). lift_align 을 이 상수 각속도로 직접 구동한다.
        # breakaway/brake/floor 가 얽힌 _run_forward_in_place_rotation_step 을 우회하므로
        # 위의 cruise 캡 경로는 lift_align 에서는 더 이상 타지 않는다(다른 phase 용으로 보존).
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
        # settle 단계에서 매 틱 target_heading 대비 '절대' yaw 오차를 재검증하는 허용치.
        # 반드시 lift_align_completion_tolerance 보다 커야 재보정 밴드가 생겨 핑퐁을 막는다.
        self.declare_parameter("lift_align_settle_yaw_tolerance", 0.01)
        # 리프트 조건을 '정지 위치 유지'가 아니라 'yaw 가 이 시간 동안 변하지 않음'으로 판정.
        self.declare_parameter("lift_stillness_confirm_sec", 2.0)
        # 직전 틱 대비 yaw 변화량 상한 (yaw-rate ≈ 0 프록시).
        self.declare_parameter("lift_stillness_yaw_rate_tolerance", 0.005)
        self.declare_parameter("lift_precheck_position_tolerance", 0.01)
        self.declare_parameter("lift_precheck_yaw_tolerance", 0.02)
        self.declare_parameter("reverse_arrive_tolerance", 0.08)
        self.declare_parameter("reverse_speed", 0.12)
        self.declare_parameter("reverse_ramp_duration_sec", 1.0)
        self.declare_parameter("reverse_ramp_start_speed", 0.12)
        self.declare_parameter("reverse_brake_distance", 0.6)
        self.declare_parameter("reverse_brake_exponent", 1.7)
        self.declare_parameter("reverse_creep_speed", 0.12)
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
        # 귀환 goal 이 실패해도 이 거리 안이면 도착으로 인정한다. 귀환은 다음 회차 준비일
        # 뿐이고 리셋이 어차피 teleport 하므로, 여기서 실험을 멈춰 세우면 안 된다.
        self.declare_parameter("home_arrival_slack_distance", 1.0)
        # 상호 근접 가드: 수동 도킹 구간은 cmd_vel 을 플래너가 직접 내보내 Nav2·costmap 을
        # 우회하므로 costmap 이 상대를 보고 있어도 소용이 없다. footprint 직사각형 간
        # 최단거리로 판정하고, **가까워지는 방향의 명령만** 막는다(멀어지는 명령을 막으면
        # 양쪽이 동시에 멈춰 데드락).
        self.declare_parameter("peer_guard_enabled", True)
        self.declare_parameter("peer_guard_stop_clearance", 0.35)
        self.declare_parameter("peer_guard_resume_clearance", 0.50)
        self.declare_parameter("peer_guard_predict_horizon_sec", 0.3)
        self.declare_parameter("peer_guard_max_angular_speed", 0.4)
        self.declare_parameter("peer_guard_pose_timeout_sec", 2.0)
        # 속도 연동 정지거리. 상수 0.35 m 는 reverse_speed(1.2 m/s)의 제동거리(실측
        # 0.72 m)를 못 덮어 stay_reverse 구간에서 관통이 났다. 자세한 근거는 YAML 주석.
        self.declare_parameter("peer_guard_brake_time_sec", 0.80)
        self.declare_parameter("peer_guard_brake_margin", 0.15)
        self.declare_parameter("robot_footprint_x_min", -1.25)
        self.declare_parameter("robot_footprint_x_max", 0.40)
        self.declare_parameter("robot_footprint_y_min", -0.40)
        self.declare_parameter("robot_footprint_y_max", 0.40)
        self.declare_parameter("amr2_start_delay_sec", 5.0)
        self.declare_parameter("amr2_wait_distance_before_pre_dock", 2.0)
        self.declare_parameter("amr2_wait_trigger_distance", 3.0)
        self.declare_parameter("amr2_wait_precancel_margin", 0.5)
        # SUPPORT 가 아직 pre_dock 에 도착하지 않았을 때 MAIN 이 멈춰 설 거리.
        # 3 m 게이트는 SUPPORT 의 진입 경로 위라 먼저 가서 서면 충돌한다.
        # far hold 는 **하나뿐**이다: SUPPORT 가 공유 pre_dock 에 도착할 때까지 MAIN 이
        # 여기서 대기하고, 도착하면 곧장 3 m 게이트로 전진한다. 중간 정지 지점은 없다.
        # 기본값을 YAML(8.0)과 일치시킨다 — 예전 6.0 이 남아 있으면 파라미터 파일이
        # 전달되지 않은 실행에서만 6 m 에 서는 유령 동작이 생긴다.
        self.declare_parameter("amr2_far_hold_distance", 8.0)
        # MAIN 대기 지점을 원(pre_dock 에서 3 m)이 아니라 **점 하나**로 고정하기 위한 값.
        # 근거와 부호 규약은 YAML 주석 참조.
        self.declare_parameter("amr2_wait_side", -1)
        self.declare_parameter("amr2_wait_arrival_tolerance", 0.20)
        self.declare_parameter("amr2_wait_manual_approach_speed", 0.08)
        self.declare_parameter("amr2_wait_manual_approach_heading_gain", 1.2)
        self.declare_parameter("amr2_wait_manual_approach_max_angular_speed", 0.35)
        self.declare_parameter("amr2_wait_manual_approach_heading_tolerance", 0.18)
        self.declare_parameter("stay_zone_arrive_tolerance", 0.1)
        self.declare_parameter("stay_reverse_brake_distance", 0.6)
        self.declare_parameter("stay_reverse_creep_speed", 0.12)
        self.declare_parameter("packing_station_prim", "/Root/PackingStation_01")
        self.declare_parameter("packing_station_x", -9.056734933448762)
        self.declare_parameter("packing_station_y", -11.017332251450735)
        self.declare_parameter("packing_station_yaw", 0.0)
        # PackingStation 도착 판정 거리(플래너 인수). Nav2 의 StoppedGoalChecker 는
        # 고속 통과 시 "정지" 조건을 못 채워 그냥 지나치므로 여기서 직접 판정한다.
        self.declare_parameter("packing_arrival_tolerance", 0.2)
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
        self.declare_parameter("lift_state_tolerance", 0.02)
        self.declare_parameter("lift_completion_tolerance", 0.001)
        self.declare_parameter("lift_lower_completion_tolerance", 0.02)
        # 하강 완료 이중 게이트(One_AMR 과 동일): 완전히 내려온 뒤 이 시간만큼 '움직임
        # 없이' 유지돼야 완료로 본다. 포크가 아직 내려오는 중에 로봇이 움직여 팔레트를
        # 끌지 않도록 하는 장치다.
        self.declare_parameter("lift_lower_settle_still_sec", 1.0)
        self.declare_parameter("lift_lower_settle_still_epsilon", 0.001)
        self.declare_parameter("lift_verify_timeout_sec", 5.0)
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
        self.order_file = str(self.get_parameter("order_file").value)
        cleaned_targets = load_order_list(self.order_file)
        if cleaned_targets:
            # 파일에 적힌 순서 그대로 처리(FIFO). 우선순위 재정렬 없음.
            self.target_pallets = list(cleaned_targets)
        else:
            self.target_pallets = [self.target_pallet] if self.target_pallet else []
        self.pallet_delete_cmd_file = str(self.get_parameter("pallet_delete_cmd_file").value)
        self.amr2_packing_post_delete_wait_sec = float(
            self.get_parameter("amr2_packing_post_delete_wait_sec").value
        )
        self.amr2_packing_turn_target_offset_rad = float(
            self.get_parameter("amr2_packing_turn_target_offset_rad").value
        )
        self.amr2_packing_turn_tolerance = float(
            self.get_parameter("amr2_packing_turn_tolerance").value
        )
        self.amr2_packing_turn_gain = float(self.get_parameter("amr2_packing_turn_gain").value)
        self.amr2_packing_turn_max_angular_speed = float(
            self.get_parameter("amr2_packing_turn_max_angular_speed").value
        )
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
        self.stay_align_brake_tolerance = float(
            self.get_parameter("stay_align_brake_tolerance").value
        )
        self.stay_align_min_angular_speed = float(
            self.get_parameter("stay_align_min_angular_speed").value
        )
        self.loaded_stay_align_rotation_speed_scale = float(
            self.get_parameter("loaded_stay_align_rotation_speed_scale").value
        )
        self.lift_align_allow_flip = bool(
            self.get_parameter("lift_align_allow_flip").value
        )
        self.packing_heading_align_stop_tolerance = float(
            self.get_parameter("packing_heading_align_stop_tolerance").value
        )
        self.packing_heading_align_timeout_sec = float(
            self.get_parameter("packing_heading_align_timeout_sec").value
        )
        self.move_to_relocation_runaway_margin = float(
            self.get_parameter("move_to_relocation_runaway_margin").value
        )
        self.loaded_stay_align_min_angular_speed = float(
            self.get_parameter("loaded_stay_align_min_angular_speed").value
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
        self.in_place_breakaway_yaw_delta_threshold = float(
            self.get_parameter("in_place_breakaway_yaw_delta_threshold").value
        )
        self.in_place_breakaway_stall_window_sec = float(
            self.get_parameter("in_place_breakaway_stall_window_sec").value
        )
        self.in_place_breakaway_moving_floor_scale_window = float(
            self.get_parameter("in_place_breakaway_moving_floor_scale_window").value
        )
        self.in_place_breakaway_post_breakthrough_ceiling_unloaded = float(
            self.get_parameter(
                "in_place_breakaway_post_breakthrough_ceiling_unloaded"
            ).value
        )
        self.in_place_breakaway_post_breakthrough_ceiling_loaded = float(
            self.get_parameter(
                "in_place_breakaway_post_breakthrough_ceiling_loaded"
            ).value
        )
        self.start_settle_pose_stable_duration_sec = float(
            self.get_parameter("start_settle_pose_stable_duration_sec").value
        )
        self.start_settle_yaw_stable_threshold = float(
            self.get_parameter("start_settle_yaw_stable_threshold").value
        )
        self.start_settle_xy_stable_threshold = float(
            self.get_parameter("start_settle_xy_stable_threshold").value
        )
        self.pre_turn_mid_decel_threshold_rad = float(
            self.get_parameter("pre_turn_mid_decel_threshold_rad").value
        )
        self.pre_turn_mid_decel_speed = float(
            self.get_parameter("pre_turn_mid_decel_speed").value
        )
        self.dock_cross_track_heading_limit = float(
            self.get_parameter("dock_cross_track_heading_limit").value
        )
        self.dock_start_alignment_heading_limit = float(
            self.get_parameter("dock_start_alignment_heading_limit").value
        )
        self.dock_start_alignment_speed_ratio = float(
            self.get_parameter("dock_start_alignment_speed_ratio").value
        )
        self.dock_on_move_heading_gain = float(
            self.get_parameter("dock_on_move_heading_gain").value
        )
        self.dock_on_move_max_angular_speed = float(
            self.get_parameter("dock_on_move_max_angular_speed").value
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
        self.dock_entry_align_tolerance = float(
            self.get_parameter("dock_entry_align_tolerance").value
        )
        self.dock_entry_align_max_retries = int(
            self.get_parameter("dock_entry_align_max_retries").value
        )
        self.dock_near_heading_gain = float(
            self.get_parameter("dock_near_heading_gain").value
        )
        self.dock_near_max_angular_speed = float(
            self.get_parameter("dock_near_max_angular_speed").value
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
        self.lift_align_loaded_max_angular_speed = float(
            self.get_parameter("lift_align_loaded_max_angular_speed").value
        )
        self.lift_align_min_angular_speed = float(
            self.get_parameter("lift_align_min_angular_speed").value
        )
        self.lift_align_loaded_min_angular_speed = float(
            self.get_parameter("lift_align_loaded_min_angular_speed").value
        )
        self.in_place_breakaway_lift_align_static_max_angular_speed = float(
            self.get_parameter(
                "in_place_breakaway_lift_align_static_max_angular_speed"
            ).value
        )
        self.in_place_breakaway_lift_align_ramp_sec = float(
            self.get_parameter("in_place_breakaway_lift_align_ramp_sec").value
        )
        self.lift_align_cruise_angular_speed = float(
            self.get_parameter("lift_align_cruise_angular_speed").value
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
        self.lift_align_settle_yaw_tolerance = float(
            self.get_parameter("lift_align_settle_yaw_tolerance").value
        )
        self.lift_stillness_confirm_sec = float(
            self.get_parameter("lift_stillness_confirm_sec").value
        )
        self.lift_stillness_yaw_rate_tolerance = float(
            self.get_parameter("lift_stillness_yaw_rate_tolerance").value
        )
        self.lift_precheck_position_tolerance = float(
            self.get_parameter("lift_precheck_position_tolerance").value
        )
        self.lift_precheck_yaw_tolerance = float(
            self.get_parameter("lift_precheck_yaw_tolerance").value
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
        self.home_arrival_slack_distance = float(
            self.get_parameter("home_arrival_slack_distance").value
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
        self.amr2_far_hold_distance = float(
            self.get_parameter("amr2_far_hold_distance").value
        )
        # 0 은 "고정 없음"이 아니라 pre_dock 자체가 되어 버리므로 부호만 취한다.
        self.amr2_wait_side = -1 if int(self.get_parameter("amr2_wait_side").value) < 0 else 1
        self.amr2_wait_arrival_tolerance = float(
            self.get_parameter("amr2_wait_arrival_tolerance").value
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
        self.packing_arrival_tolerance = float(
            self.get_parameter("packing_arrival_tolerance").value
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
        self.lift_state_tolerance = float(
            self.get_parameter("lift_state_tolerance").value
        )
        self.lift_completion_tolerance = float(
            self.get_parameter("lift_completion_tolerance").value
        )
        self.lift_lower_completion_tolerance = float(
            self.get_parameter("lift_lower_completion_tolerance").value
        )
        self.lift_lower_settle_still_sec = float(
            self.get_parameter("lift_lower_settle_still_sec").value
        )
        self.lift_lower_settle_still_epsilon = float(
            self.get_parameter("lift_lower_settle_still_epsilon").value
        )
        self.lift_verify_timeout_sec = float(
            self.get_parameter("lift_verify_timeout_sec").value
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
        self.pallets = load_top_level_pallets(self.prim_structure_file)
        self.robots = load_robot_specs(self.robot_structure_file)
        self._nav_clients: dict[str, ActionClient] = {}
        self._active_nav_context_by_namespace: dict[str, dict] = {}
        self._manual_control_namespaces: set[str] = set()
        self._cmd_vel_publishers: dict[str, object] = {}
        self._lift_trigger_publishers: dict[str, object] = {}
        self._pending_dispatch = None
        self._planning_started = False
        self._amcl_message_counts: dict[str, int] = {}
        self._amcl_first_msg_times: dict[str, object] = {}
        self._amcl_covariance_by_namespace: dict[str, float] = {}
        self._amcl_last_valid_time: dict[str, object] = {}
        self._amcl_reject_count: dict[str, int] = {}
        self._amcl_guard_tripped: dict[str, bool] = {}
        # ★ 회차 경계 방어: 러너가 리셋(텔레포트)을 걸었는데 플래너가 옛 명령을 계속
        # 내보내면, 홈으로 순간이동한 로봇이 직전 회차의 phase(예: reverse) 그대로
        # 주행한다. 실측: 가드 트립(85.8) → 텔레포트(≈86.0) 이후에도 홈 좌표에서
        # linear=-1.200 이 4초간 계속 나갔다(trial_seq 는 89.9 에나 도착).
        # 이 플래그가 서면 모든 주행이 원천 차단되고, _on_trial_seq 만 해제한다.
        self._motion_inhibited = False
        self._latest_amcl_pose_by_namespace: dict[str, tuple[float, float, float]] = {}
        self._latest_amcl_pose_time_by_namespace: dict[str, object] = {}
        # 근접 가드 발동 상태(히스테리시스 + 로그 스로틀)를 로봇별로 기억한다.
        self._peer_guard_active: dict[str, bool] = {}
        self._peer_guard_last_log_time: dict[str, object] = {}
        # Per-robot path length, integrated from successive AMCL poses while a
        # mission is active. Used as a "cost of collaboration" KPI in the result
        # report (distance_total_m) alongside the timing totals.
        self._distance_total_by_namespace: dict[str, float] = {}
        self._distance_last_pose_by_namespace: dict[str, tuple[float, float]] = {}
        self._amcl_subscriptions = []
        # 수동 도킹 상태는 **로봇별**로 보관한다. 예전에는 전역 1개라 두 AMR 이 동시에
        # 수동 도킹을 못 해서, 다음 주문을 띄우기 전 두 대가 모두 끝나길 기다리는
        # order barrier 가 필요했다. 로봇별로 나눠 그 제약을 없앤다.
        self._docking_states: dict[str, dict] = {}
        # _<phase>_step 들이 참조하는 "지금 처리 중인 로봇" 임시 포인터. _docking_step 이
        # 매 로봇마다 바인딩하고 순회가 끝나면 반드시 None 으로 되돌린다(stale 방지).
        self._docking_state = None
        self._mission_state = None
        self._order_queue: list[str] = list(self.target_pallets)
        self._completed_orders: list[str] = []
        self._robot_log_paths = {
            namespace: os.path.join(self.robot_log_dir, f"{namespace}_log")
            for namespace in NAV2_NAMESPACE_BY_ROBOT.values()
        }
        self._result_log_path = os.path.join(self.result_dir, "result_log")
        self._docking_timer = self.create_timer(0.05, self._docking_step)
        self._coordination_timer = self.create_timer(0.2, self._coordination_step)

        self._reset_robot_log_files()
        self._reset_result_log_files()
        self._reset_lift_command_files()
        self._reset_target_visual_command_file()

        for namespace in NAV2_NAMESPACE_BY_ROBOT.values():
            subscription = self.create_subscription(
                PoseWithCovarianceStamped,
                f"/{namespace}/amcl_pose",
                lambda msg, ns=namespace: self._handle_amcl_pose(msg, ns),
                10,
            )
            self._amcl_subscriptions.append(subscription)

        self.get_logger().info("Capstone task planner node started.")
        self._log_robot_inventory()
        self.get_logger().info(
            "Waiting for AMCL localization before starting the blocker planner."
        )
        self._amcl_wait_timer = self.create_timer(1.0, self._try_start_planning)
        self._dispatch_timer = self.create_timer(2.0, self._dispatch_pending_goal)
        # 반복 실험: coordinator 가 /experiment/trial_seq 를 올리면 미션 상태를 리셋하고
        # 재plan 한다(브리지 teleport + 초기측위 재발행 이후).
        self._current_trial_seq = 0
        self._trial_seq_sub = self.create_subscription(
            Int32, "/experiment/trial_seq", self._on_trial_seq, 10
        )
        # 러너는 teleport 를 걸기 **직전**에 /experiment/abort 를 올린다. trial_seq 는
        # 재측위 정착 이후에나 오기 때문에(실측 4초 늦음) 그 공백을 이 신호가 메운다.
        self._abort_sub = self.create_subscription(
            Bool, "/experiment/abort", self._on_experiment_abort, 10
        )

    def _on_experiment_abort(self, msg) -> None:
        """러너가 회차를 끊는다고 알려왔다 — 다음 trial_seq 까지 완전히 손을 뗀다.

        발산 리셋뿐 아니라 trial_timeout_sec 리셋 경로에도 동일하게 필요하다.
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

        한쪽만 끊으면 소용이 없다 — Nav2 만 취소하면 `_docking_step` 이 계속 cmd_vel 을
        내보내고, 도킹만 지우면 Nav2 가 계속 주행한다. 상태머신을 폐기까지 하는 이유는
        텔레포트 후 옛 phase 가 되살아나 홈에서 주행하는 것을 막기 위해서다.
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
        self._docking_states = {}
        self._docking_state = None
        self._manual_control_namespaces = set()
        self._pending_dispatch = None
        for namespace in NAV2_NAMESPACE_BY_ROBOT.values():
            self._publish_stop(namespace)
        self.get_logger().warning(
            "All motion halted (%s): Nav2 goals cancelled and manual docking state "
            "machines discarded for both robots." % reason
        )

    def _on_trial_seq(self, msg) -> None:
        """반복 실험: coordinator 가 다음 회차 seq 를 발행하면 미션을 초기화하고 재plan.
        teleport·초기측위는 coordinator/브리지가 먼저 끝낸 상태여야 한다.

        v4_2 는 협업(단일 미션)이라 타이밍/주문 metric 이 전부 _mission_state
        ["result_metrics"] 안에 있어 _mission_state=None 으로 함께 리셋된다. 그 밖에
        별도 인스턴스 변수(_completed_orders / _order_queue / _distance_*)만 추가로 되돌린다.
        """
        seq = int(msg.data)
        if seq == self._current_trial_seq:
            return
        self._current_trial_seq = seq
        self.get_logger().info(
            "Experiment trial %d: resetting mission state and re-planning." % seq
        )
        # abort 를 놓쳤거나(러너가 구버전) 취소가 늦은 경우에 대비해 여기서도 한 번 더
        # 끊는다 — 텔레포트는 이미 끝난 시점이라 옛 명령이 살아 있으면 홈에서 주행한다.
        self._halt_all_motion("trial %d start" % seq)
        self._planning_started = False
        self._mission_state = None
        # 협업 멀티오더 큐/완료목록 초기화(다음 회차가 전체 주문을 다시 처리하도록).
        self._completed_orders = []
        self._order_queue = list(self.target_pallets)
        # 주행거리 KPI 누적도 회차마다 초기화(직전 회차 거리 이월 방지).
        self._distance_total_by_namespace = {}
        self._distance_last_pose_by_namespace = {}
        # AMCL 재측위를 다시 기다리도록 카운트 초기화(teleport 후 새 위치 수렴 대기).
        self._amcl_message_counts = {}
        self._amcl_first_msg_times = {}
        self._amcl_covariance_by_namespace = {}
        # 발산 가드 해제 — 새 회차는 깨끗하게 시작한다.
        self._amcl_last_valid_time = {}
        self._amcl_reject_count = {}
        self._amcl_guard_tripped = {}
        # 주행 차단 해제 — 여기가 유일한 해제 지점이다(abort/가드 트립으로 걸린 것을 푼다).
        self._motion_inhibited = False
        # 최초 plan 후 취소됐던 AMCL 대기 타이머를 재생성 → 재측위 후 _try_start_planning.
        if self._amcl_wait_timer is None:
            self._amcl_wait_timer = self.create_timer(1.0, self._try_start_planning)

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
        # ★ 발산 방어: 쓰레기 pose 는 **저장 자체를 하지 않는다**. 저장하면 도킹·주행
        # 계산이 그 값을 쓰고, 목표까지 100만 m 같은 상태에 갇힌다.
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
        # 근접 가드가 "이 위치를 믿어도 되나"를 판단하려면 수신 시각이 필요하다.
        # AMCL 은 갱신될 때만 발행하고, 실제로 얼어붙은 전례가 있다.
        self._latest_amcl_pose_time_by_namespace[namespace] = self.get_clock().now()
        self._accumulate_distance(
            namespace, msg.pose.pose.position.x, msg.pose.pose.position.y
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

    def _accumulate_distance(self, namespace: str, x: float, y: float) -> None:
        """Integrate per-robot path length from successive AMCL poses.

        Only accumulates while a mission is active (so idle localization drift is
        not counted) and rejects single-step jumps > 0.5 m, which are AMCL
        relocalization snaps rather than real travel.
        """
        last = self._distance_last_pose_by_namespace.get(namespace)
        self._distance_last_pose_by_namespace[namespace] = (x, y)
        if last is None or self._mission_state is None:
            return
        step = math.hypot(x - last[0], y - last[1])
        if step > 0.5:
            return
        self._distance_total_by_namespace[namespace] = (
            self._distance_total_by_namespace.get(namespace, 0.0) + step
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
        # RETURNING 진입 시각. 진입 지점이 코드상 여러 곳(정상 경로 / lift 검증 실패
        # 폴백 등)이라 개별로 찍으면 누락되기 쉬워, 상태 전이의 단일 통로인 여기서
        # 한 번만 기록한다(_record_amr_phase 는 이미 값이 있으면 무시한다).
        if state == "RETURNING":
            self._record_amr_phase(
                "amr1" if namespace == self._mission_state.get("amr1_namespace") else "amr2",
                "returning_start",
                "블로커 배치를 마치고 pre_dock 으로 후진하기 시작했다.",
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

    AMR1_PHASE_KEYS = (
        "nav_to_predock_start",
        "nav_to_predock_end",
        "digging_start",
        "lift_up_complete",
        "stay_zone_arrival",
        "move_to_relocation_start",
        "relocation_dock_complete",
        "relocation_placed",
        # 주문 완수 이후 구간. 여기가 비어 있으면 간트에 주문 사이가 통째로 빈칸으로
        # 남아, 다음 주문 출발이 늦는 원인(역할 인계 대기 등)이 보이지 않는다.
        "returning_start",
        "role_finished",
    )
    AMR2_PHASE_KEYS = (
        "delay_start",
        "delay_end",
        "approaching_gate_start",
        "wait_at_gate_start",
        "resume_to_predock_start",
        "first_pre_dock_arrival",
        "digging_start",
        "lift_up_complete",
        "transport_back_complete",
        # pre_dock 에서 PackingStation 방향으로 제자리 회전하는 단계(packing_align).
        # 키가 없으면 _record_amr_phase 가 조용히 버린다(`phase_key not in slot` → return).
        "packing_align_complete",
        "nav_to_packing_start",
        "packing_arrival",
        # 주문 완수 이후 구간. 주의: 기존 키 `packing_arrival` 은 이름과 달리
        # **lift down 완료 시점**에 찍힌다(_packing_liftdown_step). 실제 순서는
        # nav_to_packing_start → packing_delete_done → packing_arrival → role_finished.
        "packing_delete_done",
        "role_finished",
    )

    def _build_order_metric_slot(self, plan: dict | None) -> dict:
        return {
            "target_name": None if plan is None else plan.get("target_name"),
            "blocker_name": (
                None
                if plan is None or plan.get("blocker") is None
                else plan["blocker"].name
            ),
            "amr1": {key: None for key in self.AMR1_PHASE_KEYS},
            "amr2": {key: None for key in self.AMR2_PHASE_KEYS},
        }

    def _build_result_metrics(self) -> dict:
        return {
            # Legacy flat keys retained so older consumers keep working.
            "amr1_move_start_time": None,
            "amr1_first_pre_dock_arrival_time": None,
            "amr1_digging_start_time": None,
            "amr2_returned_pre_dock_with_target_time": None,
            "amr1_move_to_relocation_start_time": None,
            "amr1_relocation_placed_time": None,
            "amr1_home_arrival_time": None,
            "amr2_home_arrival_time": None,
            "amr2_packing_arrival_time": None,
            "amr1_nav2_total_sec": 0.0,
            "amr2_nav2_total_sec": 0.0,
            "amr1_nav2_segment_start": None,
            "amr2_nav2_segment_start": None,
            "move_duration_logged": False,
            "digging_duration_logged": False,
            "relocate_duration_logged": False,
            "total_duration_logged": False,
            "report_completed": False,
            # New structured per-order, per-AMR layout.
            "mission_start_time": None,
            "amr1_idle_start_time": None,
            "amr2_idle_start_time": None,
            "orders": [],
        }

    def _seed_order_metric_slots(self, order_plans: list[dict]) -> None:
        if self._mission_state is None:
            return
        metrics = self._mission_state.setdefault(
            "result_metrics", self._build_result_metrics()
        )
        metrics["orders"] = [
            self._build_order_metric_slot(plan) for plan in order_plans
        ]

    def _order_index_for_target(self, target) -> int | None:
        """target 팔레트 이름으로 주문 인덱스를 찾는다.

        구멍 2 수정용. 다음 주문으로 **먼저 끝난 로봇이 즉시 출발**하는데, 공유 주문
        컨텍스트(=`*_order_index`)는 둘째 완료자가 끝나야 바뀐다. 그래서 그 시점에
        `_current_order_index_for_amr` 로 도장을 찍으면 **이전 주문 슬롯**을 가리키고,
        그 칸은 이미 차 있으므로 `_record_amr_phase` 가 조용히 버린다(실측: 2번째 주문의
        amr1.nav_to_predock_start 가 모든 trial 에서 None → 간트 이동 막대 소실).
        Nav2 goal context 가 들고 있는 target 으로 직접 인덱스를 찾으면 스왑 시점과
        무관하게 항상 올바른 주문에 찍힌다.
        """
        name = getattr(target, "name", None)
        if not name or self._mission_state is None:
            return None
        orders = (
            self._mission_state.get("result_metrics", {}).get("orders") or []
        )
        for idx, order in enumerate(orders):
            if order.get("target_name") == name:
                return idx
        return None

    def _current_order_index_for_amr(self, amr_key: str) -> int | None:
        if self._mission_state is None:
            return None
        idx = self._mission_state.get(f"{amr_key}_order_index")
        if not isinstance(idx, int):
            return None
        orders = (
            self._mission_state.get("result_metrics", {}).get("orders") or []
        )
        if idx < 0 or idx >= len(orders):
            return None
        return idx

    def _total_order_count(self) -> int:
        if self._mission_state is None:
            return 0
        orders = (
            self._mission_state.get("result_metrics", {}).get("orders") or []
        )
        return len(orders)

    def _record_amr_phase(
        self,
        amr_key: str,
        phase_key: str,
        description: str,
        order_index: int | None = None,
    ) -> None:
        """Record a per-AMR phase timestamp into the structured orders array.

        Does nothing silently if the order index is out of range or the slot is
        already populated. Always triggers a fresh result report so the file is
        kept up-to-date.
        """
        if self._mission_state is None:
            return
        metrics = self._mission_state.setdefault(
            "result_metrics", self._build_result_metrics()
        )
        orders = metrics.setdefault("orders", [])
        if order_index is None:
            order_index = self._current_order_index_for_amr(amr_key)
        if order_index is None or order_index < 0 or order_index >= len(orders):
            return
        slot = orders[order_index].get(amr_key)
        if not isinstance(slot, dict) or phase_key not in slot:
            return
        if slot[phase_key] is not None:
            return
        event_time = self._current_ros_time_sec()
        slot[phase_key] = event_time
        msg = (
            f"Phase event {amr_key}.{phase_key} (order#{order_index}, "
            f"target={orders[order_index].get('target_name')}) at "
            f"{event_time:.3f} ({description})"
        )
        self.get_logger().info(msg)
        self._append_result_log("INFO", msg)
        # Idle markers: AMR1 finishes when LAST order's relocation is placed,
        # AMR2 finishes when LAST order's target is dropped at PackingStation.
        last_order_index = len(orders) - 1
        if (
            amr_key == "amr1"
            and phase_key == "relocation_placed"
            and order_index == last_order_index
            and metrics.get("amr1_idle_start_time") is None
        ):
            metrics["amr1_idle_start_time"] = event_time
        if (
            amr_key == "amr2"
            and phase_key == "packing_arrival"
            and order_index == last_order_index
            and metrics.get("amr2_idle_start_time") is None
        ):
            metrics["amr2_idle_start_time"] = event_time
        self._write_result_report()

    def _start_nav2_segment(self, namespace: str | None) -> None:
        if self._mission_state is None or namespace is None:
            return
        metrics = self._mission_state.setdefault(
            "result_metrics", self._build_result_metrics()
        )
        amr1_namespace = self._mission_state.get("amr1_namespace")
        amr2_namespace = self._mission_state.get("amr2_namespace")
        key = None
        if namespace == amr1_namespace:
            key = "amr1_nav2_segment_start"
        elif namespace == amr2_namespace:
            key = "amr2_nav2_segment_start"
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
        amr2_namespace = self._mission_state.get("amr2_namespace")
        if namespace == amr1_namespace:
            seg_key = "amr1_nav2_segment_start"
            total_key = "amr1_nav2_total_sec"
        elif namespace == amr2_namespace:
            seg_key = "amr2_nav2_segment_start"
            total_key = "amr2_nav2_total_sec"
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

    def _append_result_duration_logs_if_ready(self, metrics: dict) -> None:
        move_start = metrics.get("amr1_move_start_time")
        digging_start = metrics.get("amr1_digging_start_time")
        amr2_return = metrics.get("amr2_returned_pre_dock_with_target_time")
        move_to_relocation_start = metrics.get("amr1_move_to_relocation_start_time")
        relocation_placed = metrics.get("amr1_relocation_placed_time")
        home_arrival = metrics.get("amr1_home_arrival_time")

        if (
            not metrics.get("digging_duration_logged", False)
            and digging_start is not None
            and amr2_return is not None
        ):
            self._append_result_log(
                "INFO",
                "DIGGING 시간 확정: %.3f s (AMR1 DIGGING 시작 -> AMR2 target pallet lift 후 shared pre_dock 도착)"
                % max(0.0, amr2_return - digging_start),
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
            and move_start is not None
            and home_arrival is not None
        ):
            self._append_result_log(
                "INFO",
                "전체 시간 확정: %.3f s (주문 시작 -> AMR1 초기 위치 도착)"
                % max(0.0, home_arrival - move_start),
            )
            metrics["total_duration_logged"] = True

    # === 간트/KPI 분류 (2026-07-30, 사용자 지정 6분류) ===
    # 역할·주문별로 잘게 쪼갠 라벨은 두 시스템(v4_2 협업 / One_AMR 독립) 비교를 어렵게
    # 만든다. 아래 6개로만 분류한다. 같은 분류가 한 역할 안에서 여러 번 나올 수 있으므로
    # phase_durations 는 **순서 있는 리스트**로 내보낸다(dict 이면 같은 라벨끼리 덮어써진다).
    CAT_MOVE = "이동"                    # Nav2 로 pre_dock 까지
    CAT_WAIT = "대기"                    # Nav2 주행 중 대기(출발 지연 포함)
    CAT_RELOCATE = "재배치"              # 도킹 중 이동은 전부 여기
    CAT_RELOCATE_WAIT = "재배치 중 대기"  # 재배치 도중 정지
    CAT_TO_PACKING = "PackingStation 이동"  # pre_dock → PackingStation (+도착 후 삭제/리프트다운)
    CAT_RETURN = "복귀"                  # pre_dock / PackingStation → 초기위치
    PHASE_CATEGORIES = (
        CAT_MOVE, CAT_WAIT, CAT_RELOCATE, CAT_RELOCATE_WAIT, CAT_TO_PACKING, CAT_RETURN,
    )

    AMR1_PHASE_TABLE = (
        (CAT_MOVE, "nav_to_predock_start", "nav_to_predock_end"),
        (CAT_RELOCATE, "digging_start", "lift_up_complete"),
        (CAT_RELOCATE, "lift_up_complete", "stay_zone_arrival"),
        (CAT_RELOCATE_WAIT, "stay_zone_arrival", "move_to_relocation_start"),
        (CAT_RELOCATE, "move_to_relocation_start", "relocation_dock_complete"),
        (CAT_RELOCATE, "relocation_dock_complete", "relocation_placed"),
        (CAT_RELOCATE, "relocation_placed", "returning_start"),
        (CAT_RETURN, "returning_start", "role_finished"),
    )
    AMR2_PHASE_TABLE = (
        (CAT_WAIT, "delay_start", "delay_end"),
        (CAT_MOVE, "delay_end", "approaching_gate_start"),
        # 구멍 1 수정: 예전 표는 `resume_to_predock_start` 를 경계로 썼는데 그 키를
        # **기록하는 코드가 어디에도 없어** 항상 None 이었다(모든 주문·모든 trial).
        # 그래서 "게이트 대기"와 "재개 후 pre_dock 이동" 두 막대가 한 번도 그려진 적이
        # 없다. 실제로 기록되는 `wait_at_gate_start` 를 경계로 바꿔 두 구간을 되살린다.
        #   접근 시작 → 게이트 정지  = 이동 (실측 t2/H_02: 24.8 s)
        #   게이트 정지 → pre_dock 도착 = 대기 + 최종 미세접근 (실측 20.0 s)
        (CAT_MOVE, "approaching_gate_start", "wait_at_gate_start"),
        (CAT_WAIT, "wait_at_gate_start", "first_pre_dock_arrival"),
        (CAT_RELOCATE, "digging_start", "lift_up_complete"),
        (CAT_RELOCATE, "lift_up_complete", "transport_back_complete"),
        (CAT_TO_PACKING, "transport_back_complete", "packing_align_complete"),
        (CAT_TO_PACKING, "nav_to_packing_start", "packing_delete_done"),
        (CAT_TO_PACKING, "packing_delete_done", "packing_arrival"),
        (CAT_RETURN, "packing_arrival", "role_finished"),
    )

    @staticmethod
    def _short_ros_time(value: float | None) -> str:
        if value is None:
            return "—"
        text = f"{float(value):.3f}"
        return f"…{text[-7:]}"

    @staticmethod
    def _format_seconds(value: float | None) -> str:
        if value is None:
            return "—"
        return f"{float(value):.3f} s"

    @staticmethod
    def _safe_delta(start: float | None, end: float | None) -> float | None:
        if start is None or end is None:
            return None
        return max(0.0, float(end) - float(start))

    def _render_phase_rows(
        self,
        slot: dict,
        phase_table: tuple,
    ) -> tuple[list[str], float]:
        rows: list[str] = []
        active_sum = 0.0
        for label, start_key, end_key in phase_table:
            start_val = slot.get(start_key)
            end_val = slot.get(end_key)
            duration = self._safe_delta(start_val, end_val)
            if duration is not None:
                active_sum += duration
            rows.append(
                "| %s | `%s` | `%s → %s` |"
                % (
                    label,
                    self._format_seconds(duration),
                    self._short_ros_time(start_val),
                    self._short_ros_time(end_val),
                )
            )
        return rows, active_sum

    def _compute_amr_cumulative(
        self,
        amr_key: str,
        phase_table: tuple,
        orders: list[dict],
    ) -> dict:
        """모든 주문을 합친 6분류 누적 시간.

        예전에는 phase 라벨 문자열을 하드코딩한 집합과 대조했는데, 라벨이 바뀌면 조용히
        0 이 되는 구조였다(실제로 "Nav2 → PackingStation" 은 이미 라벨이 바뀌어 누락돼
        있었다). 이제 표 자체가 분류를 들고 있으므로 그대로 합산한다.
        """
        totals = {cat: 0.0 for cat in self.PHASE_CATEGORIES}
        for order in orders:
            slot = order.get(amr_key) or {}
            for label, start_key, end_key in phase_table:
                d = self._safe_delta(slot.get(start_key), slot.get(end_key))
                if d is not None and label in totals:
                    totals[label] += d
        return totals

    def _category_totals(self, slot: dict, phase_table: tuple) -> dict:
        """한 주문·한 역할의 6분류별 합계."""
        totals = {cat: 0.0 for cat in self.PHASE_CATEGORIES}
        for label, start_key, end_key in phase_table:
            d = self._safe_delta(slot.get(start_key), slot.get(end_key))
            if d is not None and label in totals:
                totals[label] += d
        return {k: round(v, 3) for k, v in totals.items()}

    def _build_order_events_table(self, order: dict) -> list[str]:
        amr1 = order.get("amr1") or {}
        amr2 = order.get("amr2") or {}
        rows = [
            ("주문 시작 (AMR1 MOVE)", amr1.get("nav_to_predock_start")),
            ("AMR1 첫 pre_dock 도착", amr1.get("nav_to_predock_end")),
            ("AMR1 DIGGING 시작", amr1.get("digging_start")),
            ("AMR1 lift up 완료", amr1.get("lift_up_complete")),
            ("AMR1 stay_zone 도착", amr1.get("stay_zone_arrival")),
            ("AMR2 delay 시작", amr2.get("delay_start")),
            ("AMR2 delay 종료 (Nav2 시작)", amr2.get("delay_end")),
            ("AMR2 APPROACHING_GATE 시작", amr2.get("approaching_gate_start")),
            ("AMR2 WAIT_AT_GATE 시작", amr2.get("wait_at_gate_start")),
            ("AMR2 Nav2 resume", amr2.get("resume_to_predock_start")),
            ("AMR2 pre_dock 도착 (target)", amr2.get("first_pre_dock_arrival")),
            ("AMR2 lift up 완료 (target)", amr2.get("lift_up_complete")),
            ("AMR2 shared pre_dock 복귀 with target", amr2.get("transport_back_complete")),
            ("AMR1 MOVE_TO_RELOCATION 시작", amr1.get("move_to_relocation_start")),
            ("AMR1 relocation lift_align 완료", amr1.get("relocation_dock_complete")),
            ("AMR1 LOWERING 완료 (재배치)", amr1.get("relocation_placed")),
            ("AMR2 PackingStation 도착", amr2.get("packing_arrival")),
        ]
        lines = ["| 이벤트 | ROS time |", "|---|---|"]
        for label, value in rows:
            ts = "—" if value is None else f"`{float(value):.3f}`"
            lines.append(f"| {label} | {ts} |")
        return lines

    def _write_result_report(self) -> None:
        if self._mission_state is None:
            return

        metrics = self._mission_state.setdefault(
            "result_metrics",
            self._build_result_metrics(),
        )
        mission_start = metrics.get("mission_start_time")
        if mission_start is None:
            mission_start = metrics.get("amr1_move_start_time")
        amr1_idle = metrics.get("amr1_idle_start_time")
        amr2_idle = metrics.get("amr2_idle_start_time")
        amr1_nav2_total = float(metrics.get("amr1_nav2_total_sec", 0.0) or 0.0)
        amr2_nav2_total = float(metrics.get("amr2_nav2_total_sec", 0.0) or 0.0)
        orders = metrics.get("orders") or []

        # 회차 종료 판정: 두 AMR 이 모두 초기위치로 귀환(home 도착)했을 때만 completed.
        # (배달 완료가 아니라 물리적 귀환 완료가 종료 조건 — 다음 시뮬로 넘어가는 기준.)
        amr1_home = metrics.get("amr1_home_arrival_time")
        amr2_home = metrics.get("amr2_home_arrival_time")
        end_time = None
        if amr1_home is not None and amr2_home is not None:
            end_time = max(amr1_home, amr2_home)
        total_with_return_sec = self._safe_delta(mission_start, end_time)

        # ★ 2026-08-03 주 지표 재정의: KPI 측정 구간에서 **복귀를 제외**한다.
        #
        # 이유: One_AMR 은 1대가 순차 처리라 target 을 wait pose 에 내려놓고 blocker 를
        # 재배치한 뒤 다시 집어 배달한다 — 즉 재배치가 배달보다 **구조적으로 먼저**라,
        # One_AMR 의 종료점(마지막 배달)에 모든 재배치가 이미 포함된다. 반면 v4_2 는
        # 두 AMR 이 병렬이라 재배치가 배달보다 늦게 끝난다(실측 3회차 모두, 평균 12.1s).
        # 그래서 v4_2 만 "마지막 배달"로 끊으면 재배치를 통째로 빠뜨린다.
        #
        # 두 버전을 같은 기준으로 놓으려면 "모든 주문의 배달 + 재배치가 끝난 시각"이
        # 종료점이어야 하고, 그것이 곧 max(마지막 배달, 마지막 재배치) 다(makespan).
        # 평균을 쓰면 안 된다 — 실측 trial_1 에서 두 값의 평균(199.20)은 AMR1 이 아직
        # 도킹조차 못 끝낸(relocation_dock_complete=199.35) 시각이라 완료 시점이 아니다.
        #
        # 복귀는 (1) 마지막 주문 뒤 1회뿐이라 주문당 처리시간에 안 들어가고,
        # (2) 초기위치 배치라는 임의의 실험 설정에 종속되며, (3) One_AMR 의 KPI 에는
        # 아예 없어서 비교가 깨진다. 그래서 주 지표에서 빼고 보조지표로만 남긴다.
        # 단, **회차 종료 판정(status)은 그대로 복귀까지** 요구한다 — 다음 회차가 깨끗한
        # 초기상태에서 시작해야 하므로 "종료 조건"과 "측정 구간"을 분리한 것이다.
        work_end_time = None
        for order in orders:
            for slot_key, event_key in (
                ("amr2", "packing_delete_done"),
                ("amr1", "relocation_placed"),
            ):
                stamp = (order.get(slot_key) or {}).get(event_key)
                if isinstance(stamp, (int, float)):
                    if work_end_time is None or stamp > work_end_time:
                        work_end_time = stamp
        total_duration_sec = self._safe_delta(mission_start, work_end_time)
        # 주문 수가 다른 실험끼리 비교할 수 있게 주문당 평균도 함께 낸다.
        mean_order_processing_sec = None
        if total_duration_sec is not None and orders:
            mean_order_processing_sec = round(total_duration_sec / len(orders), 3)

        if mission_start is None:
            status = "initialized"
        elif total_with_return_sec is not None:
            status = "completed"
        else:
            status = "running"
        # ★ 발산 방어: 유효 pose 가 끊긴 회차는 결과에 그렇게 남긴다. 러너가 이를 보고
        # 곧바로 실패 처리하면 trial_timeout_sec(900초)을 기다리지 않아도 된다.
        if status != "completed" and any(self._amcl_guard_tripped.values()):
            status = "diverged"

        amr1_namespace = self._mission_state.get("amr1_namespace") or "amr1"
        amr2_namespace = self._mission_state.get("amr2_namespace") or "amr2"
        amr1_cum = self._compute_amr_cumulative("amr1", self.AMR1_PHASE_TABLE, orders)
        amr2_cum = self._compute_amr_cumulative("amr2", self.AMR2_PHASE_TABLE, orders)
        amr1_active_sec = self._safe_delta(mission_start, amr1_idle)
        amr2_active_sec = self._safe_delta(mission_start, amr2_idle)

        md: list[str] = ["# Result", ""]
        md.append(f"- 상태: `{status}`")
        md.append(
            f"- 마지막 갱신 ROS time: `{self._current_ros_time_sec():.3f}`"
        )
        if total_duration_sec is not None:
            md.append(
                f"- **총 처리 시간(주 지표): `{total_duration_sec:.3f} s`** "
                "(미션 시작 → 모든 주문의 배달·재배치 완료 / **복귀 제외**)"
            )
            if mean_order_processing_sec is not None:
                md.append(
                    f"- 주문당 평균: `{mean_order_processing_sec:.3f} s` "
                    f"({len(orders)}개 주문)"
                )
        else:
            md.append(
                "- **총 처리 시간(주 지표): `계산 대기 중`** "
                "(미션 시작 → 모든 주문의 배달·재배치 완료 / **복귀 제외**)"
            )
        if total_with_return_sec is not None:
            md.append(
                f"- 보조지표 — 복귀 포함: `{total_with_return_sec:.3f} s` "
                f"(그중 복귀 `{total_with_return_sec - (total_duration_sec or 0.0):.3f} s`)"
            )
        md.append(
            "- 기준: One_AMR 은 재배치가 배달보다 먼저라 '마지막 배달'이 곧 전체 완료다. "
            "v4_2 는 병렬이라 재배치가 뒤에 남으므로 `max(배달, 재배치)` 로 맞춘다."
        )
        md.append("")
        md.append("## AMR 역할 분담")
        md.append("")
        md.append("| AMR | 역할 | Idle 진입 조건 | Idle 진입 시점 |")
        md.append("|---|---|---|---|")
        md.append(
            f"| AMR1 (`/{amr1_namespace}`) | **장애물(blocker) 처리** | "
            f"마지막 주문의 blocker 재배치 LOWERING 완료 | `{self._short_ros_time(amr1_idle)}` |"
        )
        md.append(
            f"| AMR2 (`/{amr2_namespace}`) | **타겟(target) 처리** | "
            f"마지막 주문의 target 을 PackingStation 에 내려놓음 | `{self._short_ros_time(amr2_idle)}` |"
        )
        md.append("")
        md.append("> 총 처리 시간의 종료 시점 = `max(AMR1 idle, AMR2 idle)`")
        md.append("")
        md.append("## 주문별 KPI")
        md.append("")

        for idx, order in enumerate(orders):
            target_name = order.get("target_name") or "?"
            blocker_name = order.get("blocker_name") or "?"
            md.append(
                f"### Order {idx + 1} — target=`{target_name}`, blocker=`{blocker_name}`"
            )
            md.append("")
            md.append("#### AMR1 (장애물 담당)")
            md.append("| Phase | 소요 시간 | 시작 → 끝 |")
            md.append("|---|---|---|")
            amr1_rows, amr1_order_sum = self._render_phase_rows(
                order.get("amr1") or {}, self.AMR1_PHASE_TABLE
            )
            md.extend(amr1_rows)
            md.append(
                f"| **Order {idx + 1} AMR1 합계** | "
                f"**`{amr1_order_sum:.3f} s`** | |"
            )
            md.append("")
            md.append("#### AMR2 (타겟 담당)")
            md.append("| Phase | 소요 시간 | 시작 → 끝 |")
            md.append("|---|---|---|")
            amr2_rows, amr2_order_sum = self._render_phase_rows(
                order.get("amr2") or {}, self.AMR2_PHASE_TABLE
            )
            md.extend(amr2_rows)
            md.append(
                f"| **Order {idx + 1} AMR2 합계** | "
                f"**`{amr2_order_sum:.3f} s`** | |"
            )
            md.append("")

        md.append("## AMR별 누적 통계")
        md.append("")
        md.append("| KPI | AMR1 (장애물) | AMR2 (타겟) |")
        md.append("|---|---|---|")
        md.append(
            f"| Nav2 이동 시간 (모든 leg 합) | `{amr1_nav2_total:.3f} s` | "
            f"`{amr2_nav2_total:.3f} s` |"
        )
        for category in self.PHASE_CATEGORIES:
            md.append(
                f"| {category} | `{amr1_cum.get(category, 0.0):.3f} s` | "
                f"`{amr2_cum.get(category, 0.0):.3f} s` |"
            )
        amr1_distance = self._distance_total_by_namespace.get(amr1_namespace, 0.0)
        amr2_distance = self._distance_total_by_namespace.get(amr2_namespace, 0.0)
        md.append(
            f"| 이동 거리 (경로 적산) | `{amr1_distance:.3f} m` | "
            f"`{amr2_distance:.3f} m` |"
        )
        md.append(
            "| 활성 시간 (주문 시작 → idle) | "
            f"`{self._format_seconds(amr1_active_sec)}` | "
            f"`{self._format_seconds(amr2_active_sec)}` |"
        )
        md.append(
            f"| **Idle 진입 시점** | `{self._short_ros_time(amr1_idle)}` | "
            f"`{self._short_ros_time(amr2_idle)}` |"
        )
        md.append("")

        for idx, order in enumerate(orders):
            md.append(f"## 이벤트 타임스탬프 (Order {idx + 1})")
            md.append("")
            md.extend(self._build_order_events_table(order))
            md.append("")

        payload_orders = []
        for order in orders:
            order_payload = {
                "target_name": order.get("target_name"),
                "blocker_name": order.get("blocker_name"),
                "amr1": {
                    key: (None if order.get("amr1", {}).get(key) is None
                          else round(order["amr1"][key], 3))
                    for key in self.AMR1_PHASE_KEYS
                },
                "amr2": {
                    key: (None if order.get("amr2", {}).get(key) is None
                          else round(order["amr2"][key], 3))
                    for key in self.AMR2_PHASE_KEYS
                },
                # 순서 있는 리스트. 같은 분류가 한 역할에 여러 번 나오므로 dict 이면
                # 뒤엣것이 앞엣것을 덮어써 간트 막대가 사라진다.
                "amr1_phase_durations_sec": [
                    [label, self._safe_delta(
                        order.get("amr1", {}).get(s),
                        order.get("amr1", {}).get(e),
                    )]
                    for label, s, e in self.AMR1_PHASE_TABLE
                ],
                "amr2_phase_durations_sec": [
                    [label, self._safe_delta(
                        order.get("amr2", {}).get(s),
                        order.get("amr2", {}).get(e),
                    )]
                    for label, s, e in self.AMR2_PHASE_TABLE
                ],
                # 6분류 합계(표/비교용).
                "amr1_category_totals_sec": self._category_totals(
                    order.get("amr1") or {}, self.AMR1_PHASE_TABLE
                ),
                "amr2_category_totals_sec": self._category_totals(
                    order.get("amr2") or {}, self.AMR2_PHASE_TABLE
                ),
            }
            payload_orders.append(order_payload)

        payload = {
            "status": status,
            # 이 파일이 어떤 기준으로 시간을 쟀는지 스스로 밝힌다. 이 키가 없는 예전
            # 결과 파일은 total_processing_time_sec 이 **복귀 포함** 값이므로, 나중에
            # 섞어서 평균 내면 안 된다(실측: 같은 실행에서 183.8s vs 211.5s 차이).
            "kpi_basis": "work_completion_excl_return",
            "updated_ros_time_sec": round(self._current_ros_time_sec(), 3),
            "mission_start_time": (
                None if mission_start is None else round(mission_start, 3)
            ),
            # 주 지표의 종료점 = 모든 주문의 배달·재배치가 끝난 시각(makespan).
            "work_end_time": (
                None if work_end_time is None else round(work_end_time, 3)
            ),
            # 회차 종료(=두 AMR 이 초기위치 복귀 완료) 시각. 측정 구간이 아니라 종료 조건.
            "mission_end_time": (
                None if end_time is None else round(end_time, 3)
            ),
            # ★ 2026-08-05 사용자 결정: 두 프로젝트의 시간 지표를 같은 이름으로 통일한다.
            #   total_time_sec            = 복귀 **포함** (주 지표)
            #   total_processing_time_sec = 복귀 **제외**
            #   return_time_sec           = 복귀 구간만
            # One_AMR 도 같은 세 이름을 쓰므로 두 결과 파일을 그대로 대조할 수 있고,
            # 복귀 포함/미포함 어느 쪽으로도 재실행 없이 비교된다.
            # total_with_return_sec 은 기존 소비자(build_experiment_report 등)를 위해
            # total_time_sec 과 같은 값으로 남겨 둔다.
            "total_time_sec": (
                None if total_with_return_sec is None
                else round(total_with_return_sec, 3)
            ),
            # 복귀 제외 — 작업(배달·재배치)만의 makespan.
            "total_processing_time_sec": (
                None if total_duration_sec is None
                else round(total_duration_sec, 3)
            ),
            # 주문 수가 다른 실험끼리 비교하기 위한 정규화 지표.
            "mean_order_processing_time_sec": mean_order_processing_sec,
            # 하위호환 별칭(= total_time_sec).
            "total_with_return_sec": (
                None if total_with_return_sec is None
                else round(total_with_return_sec, 3)
            ),
            # 복귀 구간만 따로. 초기위치 배치에 종속되는 값이라 주 지표에서 뺀 부분.
            "return_time_sec": (
                None
                if (total_with_return_sec is None or total_duration_sec is None)
                else round(total_with_return_sec - total_duration_sec, 3)
            ),
            "amr1": {
                "namespace": amr1_namespace,
                "role": "blocker_remover",
                "idle_entry_condition": (
                    "last order LOWERING (blocker re-placed) complete"
                ),
                "idle_start_time": (
                    None if amr1_idle is None else round(amr1_idle, 3)
                ),
                "active_total_sec": (
                    None if amr1_active_sec is None
                    else round(amr1_active_sec, 3)
                ),
                "nav2_total_sec": round(amr1_nav2_total, 3),
                # 6분류 누적(전 주문 합). 예전의 manual/transport/wait 3키를 대체한다.
                "category_totals_sec": {
                    cat: round(amr1_cum.get(cat, 0.0), 3)
                    for cat in self.PHASE_CATEGORIES
                },
                "distance_total_m": round(
                    self._distance_total_by_namespace.get(amr1_namespace, 0.0), 3
                ),
            },
            "amr2": {
                "namespace": amr2_namespace,
                "role": "target_retriever",
                "idle_entry_condition": (
                    "last order target dropped at PackingStation"
                ),
                "idle_start_time": (
                    None if amr2_idle is None else round(amr2_idle, 3)
                ),
                "active_total_sec": (
                    None if amr2_active_sec is None
                    else round(amr2_active_sec, 3)
                ),
                "nav2_total_sec": round(amr2_nav2_total, 3),
                # 6분류 누적(전 주문 합). 예전의 manual/transport/wait 3키를 대체한다.
                "category_totals_sec": {
                    cat: round(amr2_cum.get(cat, 0.0), 3)
                    for cat in self.PHASE_CATEGORIES
                },
                "distance_total_m": round(
                    self._distance_total_by_namespace.get(amr2_namespace, 0.0), 3
                ),
            },
            "orders": payload_orders,
        }

        try:
            self._append_result_duration_logs_if_ready(metrics)
            os.makedirs(self.result_dir, exist_ok=True)
            markdown_path = os.path.join(self.result_dir, "latest_result.md")
            json_path = os.path.join(self.result_dir, "latest_result.json")
            with open(markdown_path, "w", encoding="utf-8") as handle:
                handle.write("\n".join(md) + "\n")
            with open(json_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle, indent=2, ensure_ascii=False)
            if status == "completed" and not metrics.get("report_completed", False):
                self._append_result_log(
                    "INFO",
                    "Mission completed: work=%.3fs (복귀 제외, 주 지표) "
                    "with_return=%.3fs amr1_idle=%.3f amr2_idle=%.3f "
                    "amr1_nav2=%.3fs amr2_nav2=%.3fs"
                    % (
                        total_duration_sec or 0.0,
                        total_with_return_sec or 0.0,
                        amr1_idle or 0.0,
                        amr2_idle or 0.0,
                        amr1_nav2_total,
                        amr2_nav2_total,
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

    def _try_start_planning(self) -> None:
        if self._planning_started:
            return

        required_namespaces = {
            namespace
            for robot_name, namespace in NAV2_NAMESPACE_BY_ROBOT.items()
            if robot_name in self.robots
        }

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

    def _build_order_plan(self, target_name: str) -> dict | None:
        """Return per-order plan dict (blocker/target/pre_dock processes) or None."""

        normalized = target_name if target_name.startswith("PalletBin_") else target_name
        if normalized not in self.pallets:
            self.get_logger().warning(
                "Target pallet %s was not found in %s"
                % (normalized, self.prim_structure_file)
            )
            return None
        blocker_name = blocker_name_from_target(normalized)
        if blocker_name is None:
            self.get_logger().warning(
                "Target pallet %s does not follow the *_02 naming rule" % normalized
            )
            return None
        blocker = self.pallets.get(blocker_name)
        if blocker is None:
            self.get_logger().warning(
                "Blocker pallet %s was not found in %s"
                % (blocker_name, self.prim_structure_file)
            )
            return None
        target = self.pallets[normalized]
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
            return None
        target_pre_dock_process = PreDockProcessResult(
            blocker_name=target.name,
            target_name=target.name,
            approach_axis=pre_dock_process.approach_axis,
            approach_sign=pre_dock_process.approach_sign,
            pre_dock_pose=pre_dock_process.pre_dock_pose,
            pre_dock_yaw=pre_dock_process.pre_dock_yaw,
        )
        return {
            "target_name": normalized,
            "blocker": blocker,
            "target": target,
            "blocker_pre_dock_process": pre_dock_process,
            "target_pre_dock_process": target_pre_dock_process,
        }

    def _plan_blocker_assignment(self) -> None:
        queue = list(self._order_queue) if self._order_queue else [self.target_pallet]
        # PalletBin_Order 에 적힌 순서 그대로(FIFO) 전개한다. 첫 줄이 첫 주문.
        ordered_queue = [name for name in queue if name]
        order_plans: list[dict] = []
        for name in ordered_queue:
            plan = self._build_order_plan(name)
            if plan is not None:
                order_plans.append(plan)
        if not order_plans:
            self.get_logger().warning(
                "No valid orders could be planned from %s" % ordered_queue
            )
            return

        first_plan = order_plans[0]
        blocker = first_plan["blocker"]
        target = first_plan["target"]
        pre_dock_process = first_plan["blocker_pre_dock_process"]
        target_pre_dock_process = first_plan["target_pre_dock_process"]

        if not self.robots:
            self.get_logger().warning(
                "No AMR prims were found in %s" % self.robot_structure_file
            )
            return

        # Update target_pallet to reflect the active first order so the rest of
        # the planner (logs, result metrics, target visual) keeps working.
        self.target_pallet = first_plan["target_name"]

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

        amr2_robot = None
        amr2_namespace = None
        if remaining_robots:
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
            "order_plans": order_plans,
            "amr1_order_index": 0,
            "amr2_order_index": 0,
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
            "amr1_home_sent": False,
            "amr2_home_sent": False,
            "robot_states": {},
            # 주문별 역할 부동(floating) 기록. idle_queue 는 각 로봇이 현재 주문에서
            # 자기 역할을 끝낸 **순서**를 보존한다 — 먼저 끝낸 쪽이 다음 주문의 SUPPORT,
            # 나중이 MAIN. 첫 완료자는 기다리지 않고 즉시 출발하고(barrier 없음), 공유
            # order 컨텍스트는 둘째 완료자가 나올 때 교체된다.
            "robot_availability": {},
            "idle_queue": [],
            "idle_pose": {},
            # 인계 전에 다음 주문 pre_dock 에 먼저 도착한 SUPPORT 를 보류해 두는 자리.
            "next_order_dock_pending": None,
            "next_support_namespace": None,
            # 다음 주문 pre_dock 의 8 m 링에 먼저 도달한 네임스페이스(= 그 주문의 SUPPORT).
            "next_order_ring_claim": None,
            # 네임스페이스별 배달 대상 — 공유 컨텍스트가 먼저 교체돼도 엉뚱한 팔레트를
            # 삭제하지 않도록 packing goal 발행 시점에 못 박아 둔다.
            "delivered_target_by_namespace": {},
            # MAIN 이 SUPPORT 도착 전이라 먼 거리에서 대기 중인지.
            "amr2_far_hold_active": False,
            "result_metrics": self._build_result_metrics(),
        }
        self._seed_order_metric_slots(order_plans)
        self.get_logger().info(
            "Order queue (priority desc): %s"
            % ", ".join(plan["target_name"] for plan in order_plans)
        )

        self.get_logger().info("Target pallet: %s" % self.target_pallet)
        all_target_prim_paths = [plan["target"].prim_path for plan in order_plans]
        self._write_target_visual_command(all_target_prim_paths)
        self.get_logger().info(
            "Target pallet highlight requested for %d order(s): %s"
            % (len(all_target_prim_paths), ", ".join(all_target_prim_paths))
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
            self._record_amr_phase(
                "amr2",
                "delay_start",
                "AMR2 begins WAIT_DELAYED_START.",
                order_index=0,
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
        self._write_target_visual_command([])

    def _write_target_visual_command(self, prim_paths) -> None:
        if isinstance(prim_paths, str):
            prim_paths = [prim_paths] if prim_paths else []
        cleaned = [str(p) for p in prim_paths if p]
        payload = {
            "target_prim_paths": cleaned,
            # Kept for backwards compatibility with older bridges expecting
            # the single-path field.
            "target_prim_path": cleaned[0] if cleaned else "",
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
        # MAIN 이 공유 pre_dock 으로 갈 때는 pre_dock 자체가 아니라 **고정 대기 지점**을
        # 목표로 준다. 예전처럼 pre_dock 을 목표로 주면 Nav2 가 어느 방향에서든 붙을 수 있어
        # 대기 위치가 stay_zone 쪽에 잡히는 경우가 생겼다(회차 20 데드락). 게이트 도달 후
        # pre_dock 까지의 마지막 구간은 _release_amr2_to_shared_pre_dock 의 수동 도킹이 맡는다.
        goal_pose = pre_dock_process.pre_dock_pose
        if stage == "amr2_pre_dock":
            goal_pose = self._compute_amr2_wait_pose(pre_dock_process)
        self.get_logger().info(
            "Sending %s Nav2 goal to %s for robot %s -> (%.3f, %.3f), yaw=%.3f%s"
            % (
                stage,
                action_name,
                robot.prim_path,
                goal_pose.x,
                goal_pose.y,
                nav_goal_yaw,
                " (pre_dock yaw alignment disabled)" if stage.endswith("pre_dock") else "",
            )
        )
        stage_to_state = {
            "amr1_pre_dock": "MOVE_TO_PRE_DOCK",
            "amr2_pre_dock": "MOVE_TO_PRE_DOCK",
            "amr2_packing_station": "MOVING_TO_PACKING",
            "amr1_return_home": "MOVING_HOME",
            "amr2_return_home": "MOVING_HOME",
            "amr1_replace_pre_dock": "MOVE_TO_RELOCATION",
            "amr1_next_order_pre_dock": "MOVE_TO_PRE_DOCK",
            "amr2_next_order_pre_dock": "MOVE_TO_PRE_DOCK",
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
            metrics = self._mission_state.setdefault(
                "result_metrics", self._build_result_metrics()
            ) if self._mission_state is not None else None
            if metrics is not None and metrics.get("mission_start_time") is None:
                metrics["mission_start_time"] = self._current_ros_time_sec()
            self._record_amr_phase(
                "amr1",
                "nav_to_predock_start",
                "AMR1 Nav2 dispatched toward the shared pre_dock for this order.",
                order_index=0,
            )
        if stage == "amr1_next_order_pre_dock":
            # 구멍 2: order_index 를 명시하지 않으면 아직 스왑 전인 이전 주문 슬롯에
            # 찍히려다 버려진다. goal context 의 target 으로 주문을 특정한다.
            self._record_amr_phase(
                "amr1",
                "nav_to_predock_start",
                "AMR1 Nav2 dispatched toward the next order's shared pre_dock.",
                order_index=self._order_index_for_target(context.get("target")),
            )
        if stage == "amr2_pre_dock":
            self._record_amr_phase(
                "amr2",
                "delay_end",
                "AMR2 finished its delay/gate wait and Nav2 dispatch resumed toward the shared pre_dock.",
            )
        if stage == "amr2_next_order_pre_dock":
            # 구멍 2 (main 쪽 동일 문제).
            self._record_amr_phase(
                "amr2",
                "delay_end",
                "AMR2 Nav2 dispatched toward the next order's shared pre_dock.",
                order_index=self._order_index_for_target(context.get("target")),
            )
        if stage == "amr2_packing_station":
            self._record_amr_phase(
                "amr2",
                "nav_to_packing_start",
                "AMR2 Nav2 dispatched toward the PackingStation.",
            )
        if stage == "amr2_packing_station":
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is not None:
                context["nav_start_pose"] = current_pose
        if self._mission_state is not None and stage == "amr1_pre_dock":
            self._mission_state["amr1_goal_context"] = context
        send_future = client.send_goal_async(
            self._create_nav_goal(
                goal_pose.x,
                goal_pose.y,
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
            if stage in ("amr1_return_home", "amr2_return_home"):
                self._handle_home_goal_failure(stage, namespace, context)
            return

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
            if namespace not in self._docking_states:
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
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                self.get_logger().warning(
                    "No AMCL pose for %s; skipping PackingStation post-sequence."
                    % namespace
                )
                return
            if namespace in self._docking_states:
                # The single manual-docking resource is still held by the other
                # AMR (e.g. SUPPORT is relocating the blocker). Starting the
                # packing post-sequence now would clobber it. Hold here and let
                # _coordination_step resume once the slot frees.
                self.get_logger().info(
                    "AMR2 reached PackingStation but the manual docking slot is busy (held by %s). Holding until it frees."
                    % self._docking_state.get("namespace")
                )
                if self._mission_state is not None:
                    self._mission_state["amr2_packing_post_pending"] = True
                self._publish_stop(namespace)
                self._set_robot_mission_state(
                    namespace,
                    "WAIT_FOR_SLOT",
                    "AMR2 is holding at the PackingStation until the manual docking slot becomes free.",
                )
                return
            self.get_logger().info(
                "AMR2 reached PackingStation. Starting post-arrival sequence (delete pallet -> lift_down -> 180-degree turn)."
            )
            self._start_amr2_packing_post_sequence(namespace, current_pose)
            return

        if stage == "amr2_next_order_pre_dock":
            if self._mission_state is not None:
                self._mission_state["amr2_at_pre_dock"] = True
                self._mission_state["amr2_waiting"] = False
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                self.get_logger().warning(
                    "No AMCL pose is available for %s, AMR2 next-order docking skipped."
                    % namespace
                )
                return
            self.get_logger().info(
                "AMR2 reached next-order pre_dock. Starting target docking for the new order."
            )
            self._start_amr2_target_docking(current_pose)
            return

        if stage == "amr1_next_order_pre_dock":
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                self.get_logger().warning(
                    "No AMCL pose is available for %s, AMR1 next-order docking skipped."
                    % namespace
                )
                return
            # blocker / pre_dock_process 는 핸들러 진입부에서 이미 goal context 로부터
            # 언팩돼 있다. 공유 _mission_state 로 덮어쓰면 안 된다 — SUPPORT 가 먼저
            # 출발한 경우 공유 필드는 아직 **이전 주문**을 가리키고 있기 때문이다.
            if blocker is None or pre_dock_process is None:
                self.get_logger().warning(
                    "Nav2 goal context is missing blocker/pre_dock for next-order docking."
                )
                return
            # 아직 상대가 이전 주문을 끝내지 못해 공유 상태가 교체되지 않았다면 여기서
            # 기다린다. 그대로 도킹을 시작하면 _start_docking_from_current_pose 의
            # relocate 오버라이드가 이전 주문 기준으로 걸려 엉뚱한 흐름을 탄다.
            goal_order_index = context.get("order_index")
            if (
                goal_order_index is not None
                and self._mission_state is not None
                and self._mission_state.get("amr1_order_index") != goal_order_index
            ):
                self._publish_stop(namespace)
                self._mission_state["next_order_dock_pending"] = dict(context)
                self._set_robot_mission_state(
                    namespace,
                    "WAIT_FOR_SLOT",
                    "SUPPORT reached the next order's pre_dock before the other AMR finished; holding until the order handover completes.",
                )
                self.get_logger().info(
                    "%s reached the order-%d pre_dock but the shared order context is still on order %s. Holding."
                    % (
                        namespace,
                        goal_order_index,
                        self._mission_state.get("amr1_order_index"),
                    )
                )
                return
            self._maybe_start_amr2()
            self._start_docking_from_current_pose(
                namespace=namespace,
                robot=robot,
                blocker=blocker,
                pre_dock_process=pre_dock_process,
                current_pose=current_pose,
                reason="AMR1 reached next-order pre_dock",
            )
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

        if stage in ("amr1_return_home", "amr2_return_home"):
            self._finish_home_arrival(stage, namespace, "Nav2 goal succeeded")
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
            # 로봇별 도킹 슬롯에 등록(전역 1개가 아니라 네임스페이스별).
            self._docking_states[namespace] = self._docking_state
            return

    def _check_amcl_pose_guard(self) -> None:
        """유효한 AMCL pose 가 끊긴 로봇을 세우고 미션을 발산으로 표시한다.

        콜백의 pose 거부만으로는 부족하다 — 거부하면 플래너가 **옛 pose 를 계속 들고**
        주행을 이어간다. v4_2 는 두 로봇이 한 미션을 나눠 하므로, 한 대라도 발산하면
        미션이 진행될 수 없다. 둘 다 세우고 회차를 끝낸다.
        """
        if not self.amcl_pose_guard_enabled or self._mission_state is None:
            return
        namespaces = list(NAV2_NAMESPACE_BY_ROBOT.values())
        if any(self._amcl_guard_tripped.get(ns) for ns in namespaces):
            for ns in namespaces:
                self._publish_stop(ns)   # 발동 후에는 계속 정지 유지
            return
        now = self.get_clock().now()
        for ns in namespaces:
            last = self._amcl_last_valid_time.get(ns)
            if last is None:
                continue   # 아직 한 번도 못 받음 = 기동 전. 출발 게이트가 담당한다.
            # ★ 2026-08-04: 임무를 마친 로봇은 검사 대상에서 뺀다.
            # AMCL 은 update_min_d(0.02 m) 미만으로 움직이면 필터를 갱신하지 않아
            # /amcl_pose 를 아예 발행하지 않는다. 즉 "정지 = 침묵"이 정상 동작이다.
            # COMPLETED 는 홈에 도착해 회차가 끝난 상태라 정지가 당연한데, 가드는 그
            # 침묵을 발산으로 읽어 **성공한 회차를 실패로 기록**한다.
            # 실측(2026-08-03 야간, 주문 4개): 3회차에서 두 로봇 모두 COMPLETED 로 홈
            # (6.900,-7.771)/(6.798,-9.933) 에 정지한 뒤 t=1844.2 에 트립 —
            # "AMCL pose rejected" 는 양 로봇 0건으로, 이상한 pose 는 하나도 없었다.
            # 주문 수가 2→4 로 늘며 회차가 sim 450 s 가 되자 300 s 타임아웃을 넘긴 것이다.
            # (타임아웃을 더 올리는 것은 주문이 늘면 다시 터지므로 해법이 아니다.)
            if self._get_robot_mission_state(ns) == "COMPLETED":
                continue
            stale = (now - last).nanoseconds / 1e9
            if stale < self.amcl_pose_guard_timeout_sec:
                continue
            self._amcl_guard_tripped[ns] = True
            # _publish_stop 만으로는 부족하다 — Nav2 는 계속 주행하고, 도킹 상태머신은
            # 다음 틱에 다시 명령을 낸다. 양쪽을 끊고 다음 trial_seq 까지 잠근다.
            self._motion_inhibited = True
            self._halt_all_motion("AMCL pose guard tripped for %s" % ns)
            self.get_logger().error(
                "AMCL pose guard TRIPPED for %s: no valid pose for %.1fs "
                "(%d rejected in a row). Stopping both robots and marking this trial "
                "as diverged." % (ns, stale, self._amcl_reject_count.get(ns, 0))
            )
            self._log_robot_info(
                ns,
                "AMCL pose guard tripped — both robots stopped. This trial is recorded "
                "as diverged; the next trial_seq will reset and recover.",
            )
            self._write_result_report()
            return

    def _coordination_step(self) -> None:
        if self._mission_state is None:
            return

        self._check_amcl_pose_guard()
        # 회차가 끊긴 상태에서는 어떤 재디스패치도 하지 않는다(다음 trial_seq 가 해제).
        if self._motion_inhibited:
            return
        self._log_pre_dock_tracking_once_per_second()
        # 다음 주문 SUPPORT 를 정할 8 m 링 선착순 판정(1회 claim, 이후 no-op).
        self._update_next_order_ring_claim()
        self._maybe_start_amr2()

        # 주문 인계가 끝나길 기다리며 다음 주문 pre_dock 에 서 있던 SUPPORT 를 재개한다.
        pending_context = self._mission_state.get("next_order_dock_pending")
        if pending_context is not None:
            if self._mission_state.get("amr1_order_index") == pending_context.get(
                "order_index"
            ):
                pending_ns = pending_context.get("namespace")
                pending_pose = (
                    self._latest_amcl_pose_by_namespace.get(pending_ns)
                    if pending_ns is not None
                    else None
                )
                if pending_ns is not None and pending_pose is not None:
                    self._mission_state["next_order_dock_pending"] = None
                    self.get_logger().info(
                        "Order handover complete. Resuming %s docking at the next order's pre_dock."
                        % pending_ns
                    )
                    self._maybe_start_amr2()
                    self._start_docking_from_current_pose(
                        namespace=pending_ns,
                        robot=pending_context["robot"],
                        blocker=pending_context["blocker"],
                        pre_dock_process=pending_context["pre_dock_process"],
                        current_pose=pending_pose,
                        reason="SUPPORT resumed after the order handover",
                    )
            return

        # Resume a PackingStation post-sequence that was deferred because MAIN's own
        # docking slot was still busy (e.g. it was mid pre_dock_fine_approach).
        packing_ns = self._mission_state.get("amr2_namespace")
        if (
            self._mission_state.get("amr2_packing_post_pending")
            and packing_ns is not None
            and packing_ns not in self._docking_states
        ):
            packing_pose = (
                self._latest_amcl_pose_by_namespace.get(packing_ns)
                if packing_ns is not None
                else None
            )
            if packing_ns is not None and packing_pose is not None:
                self._mission_state["amr2_packing_post_pending"] = False
                self.get_logger().info(
                    "Manual docking slot is now free. Resuming AMR2 PackingStation post-sequence."
                )
                self._start_amr2_packing_post_sequence(packing_ns, packing_pose)
            return

        amr2_namespace = self._mission_state.get("amr2_namespace")
        if not amr2_namespace:
            return

        # PackingStation 도착을 **플래너가 직접 판정**한다. Nav2 의 StoppedGoalChecker 는
        # "허용오차 안 + 정지" 를 동시에 요구하는데, MAIN 이 max_vel_x(1.0 m/s)로 통과하면
        # 0.25 m 반경 안에 있는 시간이 0.5초 남짓이라 정지 조건을 못 채우고 그냥 지나친다
        # (실측: 최근접 0.047 m 로 지나가고 2.5 m 밖에서 110초 방치).
        # pre_dock 구간이 이미 쓰는 인수 방식과 동일하게, 허용오차 안에 들어오면 Nav2 를
        # 취소하고 우리가 세운 뒤 후처리(삭제 → lift down → 180° 회전)를 시작한다.
        if (
            not self._mission_state.get("amr2_packing_post_pending")
            and amr2_namespace not in self._docking_states
        ):
            packing_context = self._active_nav_context_by_namespace.get(amr2_namespace)
            amr2_pose_now = self._latest_amcl_pose_by_namespace.get(amr2_namespace)
            if (
                packing_context is not None
                and packing_context.get("stage") == "amr2_packing_station"
                and amr2_pose_now is not None
            ):
                station = self._compute_packing_station_pose()
                packing_dist = math.hypot(
                    amr2_pose_now[0] - station.x, amr2_pose_now[1] - station.y
                )
                if packing_dist <= self.packing_arrival_tolerance:
                    goal_handle = packing_context.get("goal_handle")
                    if goal_handle is not None:
                        goal_handle.cancel_goal_async()
                        packing_context["planner_manual_handoff"] = True
                    self._publish_stop(amr2_namespace)
                    self.get_logger().info(
                        "MAIN reached the PackingStation (distance=%.3f m <= %.2f m). "
                        "Canceling Nav2 and starting the post-arrival sequence."
                        % (packing_dist, self.packing_arrival_tolerance)
                    )
                    self._start_amr2_packing_post_sequence(amr2_namespace, amr2_pose_now)
                    return

        if self._mission_state.get("amr2_waiting"):
            self._publish_stop(amr2_namespace)

        amr1_namespace = self._mission_state.get("amr1_namespace")
        if not amr1_namespace:
            return

        amr1_pose = self._latest_amcl_pose_by_namespace.get(amr1_namespace)
        amr2_pose = self._latest_amcl_pose_by_namespace.get(amr2_namespace)
        blocker_pre_dock_process = self._mission_state.get("blocker_pre_dock_process")
        target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
        amr1_goal_context = self._mission_state.get("amr1_goal_context")
        amr2_goal_context = self._mission_state.get("amr2_goal_context")
        if (
            amr1_pose is None
            or amr2_pose is None
            or blocker_pre_dock_process is None
            or target_pre_dock_process is None
        ):
            return

        blocker_pre_dock_pose = blocker_pre_dock_process.pre_dock_pose
        target_pre_dock_pose = target_pre_dock_process.pre_dock_pose
        amr1_dist = math.hypot(
            amr1_pose[0] - blocker_pre_dock_pose.x,
            amr1_pose[1] - blocker_pre_dock_pose.y,
        )
        amr2_dist = math.hypot(
            amr2_pose[0] - target_pre_dock_pose.x,
            amr2_pose[1] - target_pre_dock_pose.y,
        )
        amr_robot_separation = math.hypot(
            amr1_pose[0] - amr2_pose[0],
            amr1_pose[1] - amr2_pose[1],
        )
        amr1_state = self._get_robot_mission_state(amr1_namespace)
        amr2_state = self._get_robot_mission_state(amr2_namespace)

        if (
            amr1_namespace not in self._docking_states
            and amr1_dist <= self.pre_dock_position_handoff_tolerance
            and not self._mission_state.get("relocate")
            and amr1_goal_context is not None
            # 2번째 주문부터 SUPPORT 는 stage 가 "amr1_next_order_pre_dock" 로 바뀐다.
            # 예전에는 "amr1_pre_dock" 만 허용해서 그때부터 이 경로가 죽었고, Nav2 의
            # 도착 선언(StoppedGoalChecker: 위치 0.25 m + **정지**)만 남아 인계가 크게
            # 늦어졌다(실측: 주문1 지연 3.0 s vs 주문2 지연 54.5 s — 목표 10 cm 안에
            # 서 있으면서 54.5 초를 버림).
            # "amr1_replace_pre_dock"(재배치)와 "amr1_return_home"(귀가)은 pre_dock
            # 도킹이 아니므로 넣지 않는다 — 넣으면 귀가 중 pre_dock 근처를 지나갈 때
            # 엉뚱하게 도킹이 시작된다.
            and amr1_goal_context.get("stage") in (
                "amr1_pre_dock",
                "amr1_next_order_pre_dock",
            )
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
                self._maybe_start_amr2()
                self._start_docking_from_current_pose(
                    namespace=amr1_namespace,
                    robot=amr1_robot,
                    blocker=blocker,
                    pre_dock_process=blocker_pre_dock_process,
                    current_pose=amr1_pose,
                    reason="AMR1 pre-dock position tolerance reached",
                )
                return

        if (
            amr2_namespace not in self._docking_states
            and self._mission_state.get("amr2_at_pre_dock")
            and not self._mission_state.get("amr2_docking_started")
        ):
            # blocker 진입 가드는 _start_amr2_target_docking 안에 하나로 모여 있다
            # (호출처가 6곳이라 호출처마다 두면 반드시 빠뜨린다). 여기서는 그대로 호출한다.
            self.get_logger().info(
                "AMR2 is already holding at pre-dock. Starting manual target docking now that the manual docking slot is free."
            )
            self._start_amr2_target_docking(amr2_pose)
            return

        if (
            self._mission_state.get("amr2_waiting")
            and not self._mission_state.get("amr2_at_pre_dock")
            and not self._mission_state.get("amr2_docking_started")
            and amr1_state in ("ALIGNING_TO_STAY", "MOVING_TO_STAY", "WAIT")
            and amr2_state == "WAIT_AT_GATE"
            and amr1_dist > self.amr1_clear_distance_for_amr2
        ):
            amr2_robot = self._mission_state.get("amr2_robot")
            target = self._mission_state.get("target")
            target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
            if (
                amr2_robot is not None
                and target is not None
                and target_pre_dock_process is not None
            ):
                self.get_logger().info(
                    "AMR1 is in WAIT state and moved %.2f m away from the shared pre_dock. "
                    "Releasing AMR2 from WAIT toward the shared pre_dock." % amr1_dist
                )
                self._release_amr2_to_shared_pre_dock(amr2_pose)
                return

        # far hold 해제: SUPPORT 가 pre_dock 에 도착했으면 MAIN 을 3 m 게이트까지 전진시킨다.
        # 남은 거리가 5 m 안팎이라 수동 creep(0.08 m/s)으로는 1분 넘게 걸리므로 Nav2 goal 을
        # 다시 발행해 정상 흐름(3.5 m precancel → creep → 3 m 정지)을 그대로 태운다.
        if (
            self._mission_state.get("amr2_far_hold_active")
            and self._amr1_reached_pre_dock()
            and not self._mission_state.get("amr2_at_pre_dock")
            and not self._mission_state.get("amr2_docking_started")
        ):
            amr2_robot = self._mission_state.get("amr2_robot")
            target = self._mission_state.get("target")
            target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
            if (
                amr2_robot is not None
                and target is not None
                and target_pre_dock_process is not None
            ):
                self._mission_state["amr2_far_hold_active"] = False
                self._mission_state["amr2_wait_precanceled"] = False
                context = {
                    "stage": "amr2_pre_dock",
                    "robot": amr2_robot,
                    "namespace": amr2_namespace,
                    "blocker": target,
                    "target": target,
                    "pre_dock_process": target_pre_dock_process,
                }
                self._mission_state["amr2_goal_context"] = context
                self.get_logger().info(
                    "SUPPORT reached the shared pre_dock. Releasing MAIN from the %.1f m far hold "
                    "and sending it forward to the %.1f m wait gate."
                    % (self.amr2_far_hold_distance, self.amr2_wait_trigger_distance)
                )
                self._send_nav_goal(context)
                return

        if (
            not self._mission_state.get("amr2_wait_gate_triggered")
            and not self._mission_state.get("amr2_waiting")
            and not self._mission_state.get("amr2_at_pre_dock")
            and not self._mission_state.get("amr2_docking_started")
            and amr2_goal_context is not None
            and amr2_goal_context.get("stage") == "amr2_pre_dock"
        ):
            # SUPPORT 가 아직 공유 pre_dock 에 도착하지 않았다면 3 m 게이트까지 들어가면
            # 안 된다. 그 지점이 SUPPORT 의 **유일한 진입 경로 위**라서, 먼저 가서 서 있으면
            # 뒤늦게 오는 SUPPORT 가 들이받는다(실측: 84초간 최대 0.58 m 관통, 두 로봇 모두
            # Nav2 구간이라 플래너 근접 가드는 개입할 수 없었다). 도착 전에는 더 멀리서 대기.
            # ★ 2026-08-10: 근접 게이트는 "pre_dock 에서 3 m"(원)가 아니라 **고정 대기 지점
            # 도달**로 판정한다. 원으로 두면 Nav2 경로에 따라 대기 위치가 stay_zone 쪽에
            # 잡힐 수 있었고, 그때 SUPPORT 가 후진하며 들이받았다(회차 20).
            # far hold 는 "SUPPORT 진입 경로에서 멀리 떨어져 있기"가 목적이므로 그대로
            # pre_dock 기준 거리를 쓴다.
            near_gate = self._amr1_reached_pre_dock()
            amr2_wait_pose = self._compute_amr2_wait_pose(target_pre_dock_process)
            if near_gate:
                gate_distance = self.amr2_wait_arrival_tolerance
                gate_dist_now = math.hypot(
                    amr2_pose[0] - amr2_wait_pose.x,
                    amr2_pose[1] - amr2_wait_pose.y,
                )
                gate_approach_pose = amr2_wait_pose
            else:
                gate_distance = max(
                    self.amr2_far_hold_distance, self.amr2_wait_trigger_distance
                )
                gate_dist_now = amr2_dist
                gate_approach_pose = target_pre_dock_pose
            precancel_distance = gate_distance + self.amr2_wait_precancel_margin
            if (
                not self._mission_state.get("amr2_wait_precanceled")
                and gate_dist_now <= precancel_distance
                and gate_dist_now > gate_distance
            ):
                goal_handle = amr2_goal_context.get("goal_handle")
                if goal_handle is not None:
                    goal_handle.cancel_goal_async()
                self._mission_state["amr2_wait_precanceled"] = True
                self._mission_state["amr2_wait_canceled"] = True
                self._set_robot_mission_state(
                    amr2_namespace,
                    "APPROACHING_GATE",
                    "AMR2 canceled Nav2 in the pre-cancel margin and is now manually creeping toward the wait gate.",
                )
                self._record_amr_phase(
                    "amr2",
                    "approaching_gate_start",
                    "AMR2 entered APPROACHING_GATE (Nav2 precanceled at 3.5 m).",
                )
                self.get_logger().info(
                    "AMR2 entered the pre-cancel margin for the %s gate (remaining=%.3f m <= %.3f m, "
                    "gate_tolerance=%.2f m, SUPPORT at pre_dock=%s, gate_pose=(%.3f, %.3f)). "
                    "Canceling Nav2 early and switching to slow manual approach."
                    % (
                        "fixed wait-pose" if near_gate else "far-hold",
                        gate_dist_now,
                        precancel_distance,
                        gate_distance,
                        near_gate,
                        gate_approach_pose.x,
                        gate_approach_pose.y,
                    )
                )
                return

            if (
                self._mission_state.get("amr2_wait_precanceled")
                and gate_dist_now > gate_distance + self.amr2_wait_precancel_margin
            ):
                # 게이트가 8 m → 3 m 로 바뀌었는데(SUPPORT 가 pre_dock 에 도착) 아직 멀다.
                # 수동 creep 은 **게이트 직전 margin(0.5 m) 구간용 저속 주행**이지 장거리
                # 이동 수단이 아니다. 예전에는 이 경우에도 creep 분기로 빠져 4.4 m 를
                # 0.078 m/s 로 기어갔다(실측 56 초).
                #
                # far hold 해제 분기가 amr2_wait_precanceled 를 리셋하지만, 그건
                # amr2_far_hold_active 가 켜졌을 때 = AMR2 가 8 m 에 **실제로 멈춘** 경우만
                # 탄다. SUPPORT 가 그 전에 도착하면 플래그가 안 켜져 리셋이 영영 안 된다.
                # 여기서 그 구멍을 막는다: 남은 거리가 creep 담당 구간을 넘으면 Nav2 에 되돌린다.
                amr2_robot = self._mission_state.get("amr2_robot")
                target = self._mission_state.get("target")
                target_pre_dock_process = self._mission_state.get(
                    "target_pre_dock_process"
                )
                if (
                    amr2_robot is not None
                    and target is not None
                    and target_pre_dock_process is not None
                ):
                    self._mission_state["amr2_wait_precanceled"] = False
                    self._mission_state["amr2_far_hold_active"] = False
                    context = {
                        "stage": "amr2_pre_dock",
                        "robot": amr2_robot,
                        "namespace": amr2_namespace,
                        "blocker": target,
                        "target": target,
                        "pre_dock_process": target_pre_dock_process,
                    }
                    self._mission_state["amr2_goal_context"] = context
                    self._set_robot_mission_state(
                        amr2_namespace,
                        "MOVE_TO_PRE_DOCK",
                        "Wait gate moved closer while AMR2 was still far; handing the leg back to Nav2 "
                        "instead of creeping the whole way.",
                    )
                    self.get_logger().info(
                        "AMR2 wait gate switched to the fixed wait pose (tolerance %.2f m) but AMR2 is "
                        "still %.3f m away (> gate + margin %.3f m). Re-dispatching Nav2 instead of manual creep."
                        % (
                            gate_distance,
                            gate_dist_now,
                            gate_distance + self.amr2_wait_precancel_margin,
                        )
                    )
                    self._send_nav_goal(context)
                    return

            if (
                self._mission_state.get("amr2_wait_precanceled")
                and gate_dist_now > gate_distance
            ):
                # 근접 게이트에서는 pre_dock 이 아니라 고정 대기 지점으로 붙는다.
                self._approach_amr2_wait_gate_manually(
                    namespace=amr2_namespace,
                    current_pose=amr2_pose,
                    pre_dock_pose=gate_approach_pose,
                    distance_to_pre_dock=gate_dist_now,
                )
                return

            if gate_dist_now <= gate_distance:
                # ★ 2026-08-03: _publish_stop 만으로는 멈추지 않는다. 그것은 0 속도를
                # **한 번** 발행할 뿐이고 Nav2 컨트롤러는 20 Hz 로 계속 cmd_vel 을 내보내
                # 곧바로 덮어쓴다. 진행 중인 goal 을 반드시 취소해야 한다.
                #
                # 평소에는 precancel(gate+0.5 m)에서 이미 취소되지만, MAIN 이 게이트 안쪽
                # 에서 **디스패치되면** precancel 구간을 건너뛰어 goal 이 살아남는다.
                # 실측: 주문 2 에서 MAIN 이 t=221.8 에 dispatch 되자마자 같은 틱에
                # amr2_dist(7.84) <= gate(8.0) 으로 far hold 진입 → 상태만 WAIT_AT_GATE 가
                # 되고 Nav2 는 계속 주행 → t=233~242 에 7.75 m → 0.31 m 로 pre_dock 을
                # 점거했다. 그 결과 SUPPORT 가 2.14 m 앞에서 막혀 데드락(둘 다 정지).
                # 이때 far hold 해제 로그는 0 건, SUPPORT 는 10.5 m 밖이었다 — 즉 아무도
                # 보내지 않았고 취소되지 않은 goal 이 혼자 몰고 간 것이다.
                self._cancel_amr2_nav_goal(amr2_namespace)
                self._publish_stop(amr2_namespace)
                if not self._amr1_reached_pre_dock():
                    # **far hold**: SUPPORT 가 아직 pre_dock 에 도착하지 않았다. 여기서 멈추되
                    # 게이트 도달로 **래치하지 않는다** — SUPPORT 가 도착하면 3 m 게이트까지
                    # 다시 전진해야 하기 때문이다(_coordination_step 의 far-hold 재개 분기).
                    if not self._mission_state.get("amr2_far_hold_active"):
                        self._mission_state["amr2_far_hold_active"] = True
                        self._mission_state["amr2_wait_precanceled"] = False
                        self._set_robot_mission_state(
                            amr2_namespace,
                            "WAIT_AT_GATE",
                            "MAIN is holding far from the shared pre_dock until SUPPORT arrives there.",
                        )
                        self.get_logger().info(
                            "MAIN reached the %.1f m far hold (distance=%.3f m) while SUPPORT has not reached "
                            "the shared pre_dock yet. Holding here so it does not block SUPPORT's approach."
                            % (gate_distance, gate_dist_now)
                        )
                    return
                # far hold 와 같은 이유로 여기서도 goal 을 끊는다. 평소에는 precancel
                # (3.5 m)에서 이미 취소되지만, MAIN 이 3 m 안쪽에서 디스패치되면 그
                # 구간을 건너뛰어 goal 이 살아남고 게이트를 그대로 통과해 버린다.
                self._cancel_amr2_nav_goal(amr2_namespace)
                self._mission_state["amr2_wait_gate_triggered"] = True
                self._mission_state["amr2_waiting"] = True
                self._mission_state["amr2_wait_canceled"] = True
                self._mission_state["amr2_wait_precanceled"] = False
                self._mission_state["amr2_far_hold_active"] = False
                self._set_robot_mission_state(
                    amr2_namespace,
                    "WAIT_AT_GATE",
                    "AMR2 reached its pre_dock wait gate and is holding there until AMR1 clears the shared pre_dock.",
                )
                self._record_amr_phase(
                    "amr2",
                    "wait_at_gate_start",
                    "AMR2 stopped at the 3 m wait gate; holding until AMR1 clears the shared pre_dock.",
                )
                self.get_logger().info(
                    "AMR2 reached its fixed wait pose (%.3f, %.3f) — residual %.3f m, tolerance %.2f m, "
                    "%.3f m from the shared pre_dock. Holding here until AMR1 departs pre-dock with the lifted pallet."
                    % (
                        amr2_wait_pose.x,
                        amr2_wait_pose.y,
                        gate_dist_now,
                        gate_distance,
                        amr2_dist,
                    )
                )
                return

        if (
            not self._mission_state.get("amr2_docking_started")
            and amr2_dist <= self.amr2_pre_dock_position_handoff_tolerance
        ):
            amr2_robot = self._mission_state.get("amr2_robot")
            target = self._mission_state.get("target")
            if amr2_robot is not None and target is not None:
                if amr2_goal_context is not None:
                    goal_handle = amr2_goal_context.get("goal_handle")
                    if goal_handle is not None:
                        goal_handle.cancel_goal_async()
                self._mission_state["amr2_at_pre_dock"] = True
                self._mission_state["amr2_waiting"] = False
                self._mission_state["amr2_wait_canceled"] = True
                self._mission_state["amr2_wait_precanceled"] = False
                if amr2_namespace not in self._docking_states:
                    if amr2_goal_context is not None:
                        amr2_goal_context["planner_manual_handoff"] = True
                    self._publish_stop(amr2_namespace)
                    self.get_logger().info(
                        "AMR2 reached pre-dock position tolerance (distance=%.3f m <= %.3f m). Stopping at pre-dock and switching from Nav2 pre-dock to manual docking."
                        % (
                            amr2_dist,
                            self.amr2_pre_dock_position_handoff_tolerance,
                        )
                    )
                    self._start_amr2_target_docking(amr2_pose)
                else:
                    self._publish_stop(amr2_namespace)
                    self._set_robot_mission_state(
                        amr2_namespace,
                        "WAIT_FOR_SLOT",
                        "AMR2 is holding at the shared pre_dock until the manual docking slot becomes free.",
                    )
                    self.get_logger().info(
                        "AMR2 reached pre-dock position tolerance (distance=%.3f m <= %.3f m). Nav2 pre-dock is canceled and AMR2 is holding at pre-dock until the manual docking slot becomes free."
                        % (
                            amr2_dist,
                            self.amr2_pre_dock_position_handoff_tolerance,
                        )
                    )
                return

        # ★ 2026-08-03: 여기 있던 `if amr2_goal_context is None: return` 를 제거했다.
        # 그 값의 마지막 실제 사용처는 위쪽(L~3264)이고 아래 블록들은 전부
        # _active_nav_context_by_namespace 를 쓴다 — 즉 이 return 은 아무것도 보호하지
        # 않으면서 **재배치 트리거를 통째로 가로막고 있었다**.
        # 게이트→pre_dock 을 수동 도킹으로 바꾸며 amr2_goal_context 를 None 으로 정리한
        # 순간(그 자체는 옳다 — 진행 중인 Nav2 goal 이 없으므로) SUPPORT 가 WAIT 에서
        # 영영 못 나왔다. 실측: SUPPORT 가 t=53.65 WAIT 진입 후 t=173 까지 96 샘플 내내
        # WAIT, MOVE_TO_RELOCATION 0 회. 그 사이 재배치 조건은 14 초나 충족돼 있었다.

        if (
            amr1_namespace not in self._docking_states
            and not self._mission_state.get("amr1_replace_started")
            and amr2_namespace is not None
        ):
            # ★ 2026-08-03: 판정을 **단조 조건**으로 바꾼다.
            # 예전에는 `active_amr2_context.stage == "amr2_packing_station"` 과
            # `amr2_state == "MOVING_TO_PACKING"` 을 요구했는데, 후자는 과도 상태라
            # 실측에서 14 초짜리 창에 불과했다(t=95.2~109.2). MAIN 이 그 구간에서
            # 고착하거나 창이 닫힌 뒤 처음 판정이 돌면 재배치를 영영 못 잡는다.
            # amr2_packing_sent 는 MAIN 이 target 을 싣고 pre_dock 으로 복귀해 packing
            # 구간에 진입한 순간 True 가 되고 **주문이 끝날 때까지 유지**된다
            # (_launch_next_order 가 주문 전환 시 False 로 되돌린다). 따라서
            # MOVING_TO_PACKING / PACKING_* / 그 이후 어느 시점에 판정이 돌아도 성립한다.
            # amr1_state == "WAIT" 는 SUPPORT 쪽 준비 조건이라 그대로 둔다(stay_zone 에서
            # blocker 를 든 채 대기 중이라는 뜻이며, 재배치 시작 전까지 유지된다).
            if (
                self._mission_state.get("amr2_packing_sent")
                and amr1_state == "WAIT"
                and amr2_dist >= self.amr2_clear_distance_for_amr1_replace
            ):
                self.get_logger().info(
                    "AMR2 left the shared pre_dock with the target pallet and is %.2f m "
                    "away (>= %.2f m). AMR1 may leave WAIT and start RELOCATION now."
                    % (amr2_dist, self.amr2_clear_distance_for_amr1_replace)
                )
                self._maybe_start_amr1_replace_flow()

        active_amr1_context = self._active_nav_context_by_namespace.get(amr1_namespace)
        active_amr2_context = self._active_nav_context_by_namespace.get(amr2_namespace)
        if (
            active_amr1_context is not None
            and active_amr1_context.get("stage") == "amr1_replace_pre_dock"
            and active_amr2_context is not None
            and active_amr2_context.get("stage") == "amr2_packing_station"
            and amr_robot_separation <= self.amr1_replace_safety_stop_distance
        ):
            goal_handle = active_amr1_context.get("goal_handle")
            if goal_handle is not None:
                goal_handle.cancel_goal_async()
                active_amr1_context["planner_safety_stop"] = True
            self._publish_stop(amr1_namespace)
            self._mission_state["amr1_replace_waiting_for_clearance"] = True
            self.get_logger().warning(
                "AMR1 replace pre-dock Nav2 goal paused for safety: robot separation %.2f m <= %.2f m while AMR2 is leaving toward PackingStation."
                % (
                    amr_robot_separation,
                    self.amr1_replace_safety_stop_distance,
                )
            )
            return

        if (
            self._mission_state.get("amr1_replace_waiting_for_clearance")
            and active_amr2_context is not None
            and active_amr2_context.get("stage") == "amr2_packing_station"
            and amr_robot_separation >= self.amr1_replace_safety_resume_distance
        ):
            self._maybe_resume_amr1_replace_flow()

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

    def _amr1_reached_pre_dock(self) -> bool:
        """SUPPORT 가 공유 pre_dock 에 도달해 작업을 시작했는가.

        MAIN 이 3 m 게이트까지 들어가도 되는지 판단하는 근거. 도착 전에 들어가면 SUPPORT 의
        진입 경로를 막는다.
        """
        if self._mission_state is None:
            return False
        namespace = self._mission_state.get("amr1_namespace")
        if namespace is None:
            return False
        if namespace in self._docking_states:
            return True  # 수동 도킹 슬롯 보유 = pre_dock 에 도착해 작업 중
        return self._get_robot_mission_state(namespace) in (
            "DIGGING",
            "LIFTING_UP",
            "TRANSPORTING",
            "ALIGNING_TO_STAY",
            "MOVING_TO_STAY",
            "WAIT",
            "MOVE_TO_RELOCATION",
            "RELOCATING",
            "LOWERING",
            "RETURNING",
        )

    def _log_amr2_blocker_hold(self, amr1_state, amr1_dist) -> None:
        """MAIN 이 blocker 때문에 진입을 보류 중임을 1 초에 한 번 남긴다.

        이 로그가 없어서 E 라인 충돌을 진단할 때 상태 전이를 역추적해야 했다 —
        "왜 MAIN 이 기다리는가/왜 안 기다렸는가"가 로그에 드러나야 한다.
        """
        now = self.get_clock().now()
        last = getattr(self, "_amr2_blocker_hold_last_log", None)
        if last is not None and (now - last).nanoseconds / 1e9 < 1.0:
            return
        self._amr2_blocker_hold_last_log = now
        self.get_logger().info(
            "AMR2 is at pre_dock but holding: SUPPORT has not cleared the blocker yet "
            "(amr1_state=%s, amr1_dist=%.3f m, need state in "
            "ALIGNING_TO_STAY/MOVING_TO_STAY/WAIT and dist > %.3f m)."
            % (amr1_state, amr1_dist, self.amr1_clear_distance_for_amr2)
        )

    def _maybe_resume_amr2(self) -> None:
        if self._mission_state is None:
            return
        if self._mission_state.get("amr2_docking_started"):
            return

        amr2_namespace = self._mission_state.get("amr2_namespace")
        if (
            self._mission_state.get("amr2_at_pre_dock")
            and amr2_namespace is not None
            and amr2_namespace not in self._docking_states
        ):
            current_pose = self._latest_amcl_pose_by_namespace.get(amr2_namespace)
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
                current_pose = self._latest_amcl_pose_by_namespace.get(amr2_namespace)
                if current_pose is None:
                    return
                self.get_logger().info(
                    "AMR1 is clear of blocker pre-dock. Resuming AMR2 from its hold point "
                    "toward the shared pre_dock."
                )
                self._release_amr2_to_shared_pre_dock(current_pose)

    def _cancel_amr2_nav_goal(self, namespace: str) -> bool:
        """MAIN 의 진행 중인 Nav2 goal 을 취소한다. 취소했으면 True.

        게이트에서 멈추려면 _publish_stop(0 속도 1회)만으로는 부족하다 — Nav2 컨트롤러가
        20 Hz 로 계속 cmd_vel 을 내보내 즉시 덮어쓴다. goal 자체를 끊어야 멈춘다.

        _mission_state["amr2_goal_context"] 와 _active_nav_context_by_namespace 를 모두
        본다. 전자는 goal 발행 지점에서만 갱신되고 후자는 goal 수락/완료 시점에 관리되므로
        상황에 따라 한쪽만 살아 있을 수 있다.
        """
        cancelled = False
        contexts = []
        if self._mission_state is not None:
            contexts.append(self._mission_state.get("amr2_goal_context"))
        contexts.append(self._active_nav_context_by_namespace.get(namespace))
        seen = set()
        for context in contexts:
            if not context or id(context) in seen:
                continue
            seen.add(id(context))
            goal_handle = context.get("goal_handle")
            if goal_handle is None:
                continue
            try:
                goal_handle.cancel_goal_async()
                cancelled = True
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "Failed to cancel the Nav2 goal for %s at the wait gate: %s"
                    % (namespace, exc)
                )
        if cancelled:
            self._active_nav_context_by_namespace.pop(namespace, None)
        return cancelled

    def _release_amr2_to_shared_pre_dock(self, current_pose) -> bool:
        """게이트(3 m)에서 공유 pre_dock 까지의 **마지막 구간을 수동으로** 진행시킨다.

        이 마지막 3 m 를 Nav2 로 두면 DWB 가 깨진다 — min_vel_x=0 이면 "아무것도 안 함"이
        최고점이 되어 고정점에 갇히고(실측: 목표 2.16 m 앞 23초간 1 cm 이동), min_vel_x>0
        이면 정지·제자리회전을 못 해 목표 주위를 돈다(실측: 25초에 0.68 m, 회전 1005°).
        수동 도킹은 같은 구간을 경로효율 99% 로 주파한다.

        ★ 해제 경로가 두 곳(_coordination_step 의 WAIT 해제, _maybe_resume_amr2)이라
        여기 하나로 모은다 — 예전에 호출처 한쪽만 고쳤다가 다른 쪽이 그대로 Nav2 를 써서
        게이트→pre_dock 에 31초가 걸렸다(수동이면 7초).

        진입 가드에 막히면 **플래그를 건드리지 않고** False 를 돌려준다. 먼저 지워버리면
        다음 틱에 아무도 재개시키지 못하는 미아 상태가 된다.
        """
        if self._mission_state is None or current_pose is None:
            return False
        allowed, hold_state, hold_dist = self._amr2_may_enter_shared_pre_dock()
        if not allowed:
            self._log_amr2_blocker_hold(hold_state, hold_dist)
            return False
        self._mission_state["amr2_waiting"] = False
        self._mission_state["amr2_wait_precanceled"] = False
        self._mission_state["amr2_far_hold_active"] = False
        self._mission_state["amr2_goal_context"] = None
        self._record_amr_phase(
            "amr2",
            "resume_to_predock_start",
            "AMR2 resumed from the wait gate toward the shared pre_dock (manual) "
            "after AMR1 cleared.",
        )
        self._start_amr2_target_docking(current_pose)
        return True

    def _amr2_may_enter_shared_pre_dock(self):
        """MAIN 이 공유 pre_dock 에 진입해도 되는가 = SUPPORT 가 blocker 를 치우고 물러났는가.

        (ok, amr1_state, amr1_dist) 를 돌려준다. 판정에 필요한 정보가 없으면 기존 동작을
        유지하도록 통과시킨다(여기서 막으면 영구 정지가 된다).
        """
        if self._mission_state is None:
            return True, "n/a", float("inf")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        process = self._mission_state.get("blocker_pre_dock_process")
        if amr1_namespace is None or process is None:
            return True, "n/a", float("inf")
        amr1_pose = self._latest_amcl_pose_by_namespace.get(amr1_namespace)
        if amr1_pose is None:
            return True, "n/a", float("inf")
        pre_dock = process.pre_dock_pose
        dist = math.hypot(amr1_pose[0] - pre_dock.x, amr1_pose[1] - pre_dock.y)
        state = self._get_robot_mission_state(amr1_namespace)
        ok = (
            state in ("ALIGNING_TO_STAY", "MOVING_TO_STAY", "WAIT")
            and dist > self.amr1_clear_distance_for_amr2
        )
        return ok, state, dist

    def _start_amr2_target_docking(self, current_pose: tuple[float, float, float]) -> None:
        if self._mission_state is None or self._mission_state.get("amr2_docking_started"):
            return
        # ★ 2026-08-03 안전 가드 — **여기가 유일한 choke point 다.**
        # MAIN 의 dock 경로는 공유 pre_dock 에서 target 까지 직선인데 그 선상에 blocker 가
        # 놓여 있다(E 라인: pre_dock 2.911 → E_02 6.755 사이에 E_01 이 5.411). 따라서
        # SUPPORT 가 blocker 를 들고 물러난 뒤에만 진입해야 한다.
        # 이 함수는 6곳에서 호출되므로 호출처마다 가드를 두면 반드시 빠뜨린다 — 실제로
        # _coordination_step 한 곳만 막았더니 _maybe_resume_amr2 경로로 새어나가
        # MAIN 이 SUPPORT 보다 69초 먼저 pre_dock 에 진입, 두 로봇 footprint 가 0.406 m
        # 겹쳐 peer guard 가 양쪽 linear 을 0 으로 만드는 데드락이 났다.
        allowed, amr1_state, amr1_dist = self._amr2_may_enter_shared_pre_dock()
        if not allowed:
            self._log_amr2_blocker_hold(amr1_state, amr1_dist)
            return
        amr2_namespace = self._mission_state.get("amr2_namespace")
        amr2_robot = self._mission_state.get("amr2_robot")
        target = self._mission_state.get("target")
        target_pre_dock_process = self._mission_state.get("target_pre_dock_process")
        if amr2_namespace is None or amr2_robot is None or target is None or target_pre_dock_process is None:
            return
        self._mission_state["amr2_docking_started"] = True
        self._record_amr_phase(
            "amr2",
            "first_pre_dock_arrival",
            "AMR2 reached its shared pre_dock; manual docking begins.",
        )
        self._record_amr_phase(
            "amr2",
            "digging_start",
            "AMR2 DIGGING phase (manual docking) begins.",
        )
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

    @staticmethod
    def _perpendicular_offset_pose(
        pre_dock_pose: Pose3D, approach_axis: str, sign: int, distance: float
    ) -> Pose3D:
        """pre_dock 에서 접근축에 **수직**으로 sign*distance 만큼 떨어진 지점.

        approach_axis 는 blocker→pre_dock 의 축이므로 수직축은 그 반대다:
          "x" (blocker/target 이 y 를 공유)  → 수직축 y
          "y" (x 를 공유)                   → 수직축 x
        MAIN 대기 지점과 SUPPORT stay_zone 이 **같은 축·반대 부호**를 쓰도록 여기 하나로 모은다.
        """
        if approach_axis == "x":
            return Pose3D(pre_dock_pose.x, pre_dock_pose.y + sign * distance, pre_dock_pose.z)
        return Pose3D(pre_dock_pose.x + sign * distance, pre_dock_pose.y, pre_dock_pose.z)

    def _compute_amr2_wait_pose(self, pre_dock_process) -> Pose3D:
        """MAIN 이 SUPPORT 를 기다리는 **고정 지점**.

        기존에는 "pre_dock 에서 amr2_wait_trigger_distance(3 m)" 라는 원이라 Nav2 경로에
        따라 대기 위치가 달라졌고, stay_zone 과 같은 쪽에 서면 SUPPORT 가 후진하며 들이받았다
        (실측 6주문 20회차: L 라인에서 9회는 남쪽, 회차 20 만 북쪽 → 충돌 → 데드락 → 실패).
        이제 항상 amr2_wait_side 쪽 한 점이고, stay_zone 은 반대편이라 둘은
        amr1_retreat_distance + amr2_wait_trigger_distance 만큼 떨어진다.
        """
        return self._perpendicular_offset_pose(
            pre_dock_process.pre_dock_pose,
            pre_dock_process.approach_axis,
            self.amr2_wait_side,
            self.amr2_wait_trigger_distance,
        )

    def _compute_amr1_retreat_pose(self, amr1_pose: tuple[float, float, float]) -> tuple[Pose3D, float]:
        """SUPPORT 가 blocker 를 든 채 물러날 stay_zone 과 그때의 heading.

        ★ 2026-08-10: 예전에는 MAIN 의 **현재 위치**를 보고 반대쪽을 골랐다. 그런데 MAIN 의
        위치는 Nav2 경로에 따라 달라지고, 이 함수가 불리는 시점(SUPPORT 가 blocker 를 들고
        pre_dock 로 복귀한 순간)에는 MAIN 이 아직 이동 중일 수 있어 판정이 뒤집혔다.
        이제 MAIN 대기 지점이 amr2_wait_side 로 고정됐으므로 stay_zone 은 **무조건 그 반대편**
        이다. 실행 중 MAIN 이 어디 있든 결과가 바뀌지 않는다.
        """
        mission = self._mission_state
        blocker_process = mission["blocker_pre_dock_process"]
        pre_dock_pose = blocker_process.pre_dock_pose
        approach_axis = blocker_process.approach_axis

        retreat_sign = -self.amr2_wait_side
        retreat_pose = self._perpendicular_offset_pose(
            pre_dock_pose, approach_axis, retreat_sign, self.amr1_retreat_distance
        )
        # 후진으로 stay_zone 에 들어가므로 heading 은 진행 방향의 반대.
        stay_heading = self._axis_heading(
            "y" if approach_axis == "x" else "x", -retreat_sign
        )
        return retreat_pose, stay_heading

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
        self._record_amr_phase(
            "amr1",
            "move_to_relocation_start",
            "AMR1 begins MOVE_TO_RELOCATION (manual drive toward the empty target slot).",
        )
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
            "AMR1 is manually driving from stay_zone back to the shared pre_dock with the blocker pallet still raised.",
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
        # 로봇별 도킹 슬롯에 등록(전역 1개가 아니라 네임스페이스별).
        self._docking_states[amr1_namespace] = self._docking_state

    def _move_to_relocation_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]

        if (
            self._mission_state is not None
            and self._mission_state.get("amr1_replace_waiting_for_clearance")
        ):
            self._publish_stop(namespace)
            return

        pre_dock_pose = self._docking_state["pre_dock_pose"]
        base_heading = self._docking_state["target_heading"]
        current_x, current_y, current_yaw = current_pose

        distance = math.hypot(pre_dock_pose.x - current_x, pre_dock_pose.y - current_y)

        direction_x = math.cos(base_heading)
        direction_y = math.sin(base_heading)
        # 진행축 기준 남은 거리. 도착 시 0, **지나치면 음수**가 된다.
        # 예전에는 도착 판정이 `distance <= 0.1` 하나뿐이었는데, 이 반경 안으로
        # 들어가지 못하고 스쳐 지나가면 distance 가 그 뒤로 단조 증가라 판정이
        # 영원히 참이 되지 않았다 — 실측: 최근접 0.184 m 로 통과한 뒤 목표를
        # **16 m 지나쳐 linear=1.2 m/s 전속으로 계속 주행**. 타임아웃도 없었다.
        # _reverse_step 의 along_signed 검사와 같은 방식으로 오버슛을 잡는다.
        along_remaining = (
            direction_x * (pre_dock_pose.x - current_x)
            + direction_y * (pre_dock_pose.y - current_y)
        )
        # 최후 안전망: 축이 어긋나 along_remaining 도 안 걸리는 경우까지 대비해
        # 시작 지점보다 이만큼 더 멀어지면 무조건 멈춘다.
        start_distance = self._docking_state.setdefault(
            "move_to_relocation_start_distance", distance
        )
        runaway = distance > start_distance + self.move_to_relocation_runaway_margin

        if (
            distance <= self.pre_dock_position_handoff_tolerance
            or along_remaining <= self.pre_dock_position_handoff_tolerance
            or runaway
        ):
            self._publish_stop(namespace)
            if runaway:
                self._log_robot_warning(
                    namespace,
                    "Manual move_to_relocation RUNAWAY guard fired: distance=%.3f m exceeded "
                    "start distance %.3f m by more than %.3f m (along_remaining=%.3f m). "
                    "Stopping and handing over to docking from here."
                    % (
                        distance,
                        start_distance,
                        self.move_to_relocation_runaway_margin,
                        along_remaining,
                    ),
                )
            self._log_robot_info(
                namespace,
                "Manual move_to_relocation reached pre_dock (distance=%.3f m, along_remaining=%.3f m, "
                "tolerance=%.3f m). Switching to manual docking for blocker re-placement."
                % (distance, along_remaining, self.pre_dock_position_handoff_tolerance),
            )
            mission = self._mission_state
            target = None if mission is None else mission.get("target")
            blocker_pre_dock_process = (
                None if mission is None else mission.get("blocker_pre_dock_process")
            )
            robot = self._docking_state.get("robot")
            if target is None or blocker_pre_dock_process is None or robot is None:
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

        # direction_x/y, along_remaining 은 위 도착 판정에서 이미 계산했다.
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
        alignment_focused = (
            not near_target
            and abs(self._normalize_angle(base_heading - current_yaw)) > self.dock_heading_correction_tolerance
        )
        if alignment_focused:
            heading_limit = min(heading_limit, self.dock_start_alignment_heading_limit)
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

        linear_ratio = self.dock_min_linear_ratio if near_target else 1.0
        if alignment_focused:
            linear_ratio = min(linear_ratio, self.dock_start_alignment_speed_ratio)
        linear_x = base_speed * linear_ratio
        linear_x = min(linear_x, ramped_max_speed)
        if distance <= self.dock_creep_distance:
            linear_x = min(linear_x, self.dock_creep_speed)
        linear_x = self._apply_terminal_linear_brake(linear_x, distance)

        max_angular = angular_limit * self.loaded_rotation_speed_scale
        angular_z = max(
            -max_angular,
            min(max_angular, angular_gain * yaw_error),
        )

        self._publish_cmd_vel(namespace, linear_x, angular_z)

    def _next_order_plan_for_amr2(self) -> dict | None:
        if self._mission_state is None:
            return None
        plans = self._mission_state.get("order_plans") or []
        idx = self._mission_state.get("amr2_order_index", 0) + 1
        if 0 <= idx < len(plans):
            return plans[idx]
        return None

    def _reset_amr1_per_order_flags(self) -> None:
        if self._mission_state is None:
            return
        for key in (
            "amr1_retreat_complete",
            "amr1_retreat_sent",
            "amr1_departed_pre_dock_with_load",
            "amr1_replace_started",
            "amr1_replace_waiting_for_clearance",
            "amr1_replace_completed",
            "relocate",
            "amr1_home_sent",
        ):
            self._mission_state[key] = False
        self._mission_state["amr1_goal_context"] = None
        self._mission_state["amr1_goal_sent_time"] = None

    def _reset_amr2_per_order_flags(self) -> None:
        if self._mission_state is None:
            return
        for key in (
            "amr2_started",
            "amr2_waiting",
            "amr2_wait_canceled",
            "amr2_wait_gate_triggered",
            "amr2_wait_precanceled",
            "amr2_at_pre_dock",
            "amr2_packing_sent",
            "amr2_docking_started",
            "amr2_packing_post_pending",
            "amr2_far_hold_active",
        ):
            self._mission_state[key] = False
        self._mission_state["amr2_goal_context"] = None

        # Highlight list is set once at mission start with all order targets;
        # delivered pallets are hidden via pallet_delete, so no per-order swap
        # of the highlight is needed here.

    def _advance_amr1_to_next_order_or_home(
        self, current_pose: tuple[float, float, float]
    ) -> None:
        """SUPPORT 가 자기 역할을 끝냈을 때의 마무리 경로(fallback 진입점 포함).

        다음 주문이 남았으면 완료 순서 기반 디스패치로 넘기고(공유 상태는 둘째 완료자가
        바꾼다), 아니면 초기위치로 귀환한다.
        """
        if self._has_next_order() and self._mission_state is not None:
            namespace = self._mission_state.get("amr1_namespace")
            if namespace is not None:
                self._mark_role_finished_and_dispatch(namespace, current_pose)
                return
        self._send_amr1_home_goal(current_pose)

    # ------------------------------------------------------------------
    # Multi-order barrier + floating role reassignment
    # ------------------------------------------------------------------
    def _has_next_order(self) -> bool:
        """True if another order remains after the currently active one."""
        if self._mission_state is None:
            return False
        plans = self._mission_state.get("order_plans") or []
        return (self._mission_state.get("amr1_order_index", 0) + 1) < len(plans)

    def _mark_role_finished_and_dispatch(
        self, namespace: str, current_pose: tuple[float, float, float]
    ) -> None:
        """`namespace` 가 현재 주문에서 자기 역할을 끝냈다 → IDLE 로 세우고 배정을 시도한다.

        IDLE 로 바뀌는 시점(사용자 지정):
        - SUPPORT: 블로커 재배치 후 **후진으로 pre_dock 에 도착**했을 때 (`_reverse_step`)
        - MAIN:    PackingStation 에서 팔레트 삭제 → 리프트 하강 → **180° 제자리 회전 완료**
                   시점, 즉 Nav2 로 넘어가기 직전 (`_packing_turn_step`)

        **두 AMR 이 모두 IDLE 이 되어야** 다음 주문의 역할을 배정하고 출발시킨다. 먼저 끝낸
        쪽이 SUPPORT, 나중이 MAIN 이다(완료 순서 = `idle_queue`).

        주의: 공유 필드(blocker/target/pre_dock)는 이 시점에 한 번만 교체되므로,
        아직 order N 을 마무리 중인 상대가 엉뚱한 팔레트를 삭제하는 문제는 생기지 않는다.
        """
        if self._mission_state is None:
            return
        # 역할 종료 시각. 간트에서 "주문 완수 → 다음 주문 출발" 사이가 빈칸으로
        # 남지 않도록, 두 역할 모두 여기서 한 번에 찍는다.
        self._record_amr_phase(
            "amr1" if namespace == self._mission_state.get("amr1_namespace") else "amr2",
            "role_finished",
            "이 AMR 이 현재 주문에서 자기 역할을 마치고 IDLE 이 되었다.",
        )
        availability = self._mission_state.setdefault("robot_availability", {})
        availability[namespace] = "idle"
        finish_queue = self._mission_state.setdefault("idle_queue", [])
        if namespace not in finish_queue:
            finish_queue.append(namespace)
        self._mission_state.setdefault("idle_pose", {})[namespace] = current_pose

        # 어느 쪽이든 완료 즉시 정지시키고 중립 라벨로 바꾼다. IDLE 은 어떤 coordination
        # 분기도 키로 잡지 않는 상태라, 대기 중 다른 로직이 오작동하지 않는다.
        self._set_robot_mission_state(
            namespace,
            "IDLE",
            "AMR finished its role for the active order and is idle, waiting for the role handover.",
        )
        self._publish_stop(namespace)

        next_index = self._mission_state.get("amr1_order_index", 0) + 1
        plans = self._mission_state.get("order_plans") or []
        if not (0 <= next_index < len(plans)):
            return
        next_plan = plans[next_index]

        if len(finish_queue) < 2:
            # ★ 2026-08-03: 첫 완료자를 SUPPORT 로 **확정하지 않는다**. 역할은 다음 주문
            # pre_dock 에 대한 근접성으로 정한다(아래 _select_next_order_support).
            # 완료 순서로 정하면 멀리서 끝낸 쪽이 SUPPORT 가 되고 가까이서 끝낸 쪽이
            # MAIN 이 되어, MAIN 이 먼저 도착해 pre_dock 을 막는다.
            # 실측(주문 2): 먼저 완료 9.93 m → SUPPORT, 나중 완료 7.77 m → MAIN.
            # 가까운 MAIN 이 먼저 도착해 pre_dock 0.31 m 앞을 점거했고, 멀리 있던
            # SUPPORT 는 2.14 m 앞에서 막혀 양쪽이 정지했다.
            # 여기서는 다음 주문 pre_dock 으로 **보내기만** 한다. 공유 필드는 그대로 둔다
            # (상대가 order N 마무리 중 — Nav2 goal context 가 next_plan 을 들고 다닌다).
            self.get_logger().info(
                "%s is idle first → dispatching toward order %d (%s) blocker pre_dock. "
                "Role is NOT bound yet; it is decided by which AMR reaches the %.1f m ring first."
                % (namespace, next_index, next_plan["target_name"], self.amr2_far_hold_distance)
            )
            self._dispatch_next_order_support(namespace, next_plan, next_index)
            return

        # 둘째 완료자 → order N 종료. 이제 역할을 확정하고 공유 상태를 교체한다.
        support_namespace = self._select_next_order_support(finish_queue, next_plan)
        main_namespace = next(ns for ns in finish_queue if ns != support_namespace)
        already_en_route = finish_queue[0]   # 첫 완료자만 미리 출발해 있다
        self.get_logger().info(
            "%s finished second → order %d handover: support=%s, main=%s (first dispatched=%s)."
            % (namespace, next_index, support_namespace, main_namespace, already_en_route)
        )
        # ★ 선택된 SUPPORT 가 먼저 출발한 쪽이 아니면, 먼저 출발한 로봇은 이제 MAIN 이다.
        # 그 로봇은 `amr1_next_order_pre_dock` goal 로 pre_dock 을 향해 달리는 중이므로
        # **반드시 끊어야 한다** — 안 끊으면 MAIN 이 그대로 pre_dock 에 진입해 SUPPORT 의
        # 진입로를 막는다(이번에 관측된 데드락과 동일한 형태). 끊은 뒤 _launch_next_order
        # 가 MAIN 을 정상 경로(지연 → far hold → 게이트)로 다시 출발시킨다.
        if support_namespace != already_en_route:
            self.get_logger().info(
                "Ring selection overrode finish order: %s (dispatched first) becomes MAIN. "
                "Cancelling its next-order pre_dock goal so it does not block SUPPORT."
                % already_en_route
            )
            self._cancel_next_order_dispatch(already_en_route)
        self._launch_next_order(
            next_index,
            next_plan,
            support_namespace,
            main_namespace,
            # SUPPORT 가 이미 이동 중이면 재디스패치하지 않고, 아니면 여기서 보낸다.
            dispatch_support=(support_namespace != already_en_route),
        )

    def _next_order_pre_dock_distance(self, namespace: str, next_plan: dict):
        """`namespace` 에서 다음 주문 blocker pre_dock 까지의 거리(모르면 None)."""
        pose = self._latest_amcl_pose_by_namespace.get(namespace)
        process = (next_plan or {}).get("blocker_pre_dock_process")
        if pose is None or process is None:
            return None
        pre_dock = process.pre_dock_pose
        return math.hypot(pose[0] - pre_dock.x, pose[1] - pre_dock.y)

    def _update_next_order_ring_claim(self) -> None:
        """다음 주문 pre_dock 의 8 m 링에 **먼저 도달한** AMR 을 기록한다(선착순 1회).

        역할을 완료 순서로 정하면 멀리서 끝낸 쪽이 SUPPORT 가 되어 늦게 도착하고,
        가까이서 끝낸 MAIN 이 먼저 도착해 pre_dock 을 막는다(실측 데드락).
        링 도달 순서는 거리와 실제 주행 조건을 함께 반영하므로 더 정확한 기준이다.

        같은 틱에 둘 다 링 안이면 pre_dock 에 더 가까운 쪽을 고른다(결정적).
        """
        if self._mission_state is None or self._mission_state.get("next_order_ring_claim"):
            return
        next_index = self._mission_state.get("amr1_order_index", 0) + 1
        plans = self._mission_state.get("order_plans") or []
        if not (0 <= next_index < len(plans)):
            return
        next_plan = plans[next_index]
        availability = self._mission_state.get("robot_availability") or {}
        candidates = []
        for namespace, state in availability.items():
            if state != "idle":
                continue   # 아직 이전 주문 수행 중인 로봇은 후보가 아니다
            distance = self._next_order_pre_dock_distance(namespace, next_plan)
            if distance is not None and distance <= self.amr2_far_hold_distance:
                candidates.append((distance, namespace))
        if not candidates:
            return
        candidates.sort()
        claimed = candidates[0][1]
        self._mission_state["next_order_ring_claim"] = claimed
        self.get_logger().info(
            "%s reached the %.1f m ring of order %d blocker pre_dock first (%.2f m) → "
            "it will be SUPPORT for that order."
            % (claimed, self.amr2_far_hold_distance, next_index, candidates[0][0])
        )

    def _select_next_order_support(self, finish_queue, next_plan) -> str:
        """다음 주문의 SUPPORT 를 고른다 — **완료 순서가 아니라 pre_dock 근접성** 기준.

        1순위: 8 m 링에 먼저 도달해 claim 을 잡은 AMR.
        2순위: 아직 아무도 링에 못 갔으면 지금 pre_dock 에 더 가까운 AMR.
        3순위: 위치를 모르면 기존 동작(완료 순서)으로 폴백한다.
        """
        claim = self._mission_state.get("next_order_ring_claim")
        if claim in finish_queue:
            return claim
        best, best_distance = None, None
        for namespace in finish_queue:
            distance = self._next_order_pre_dock_distance(namespace, next_plan)
            if distance is None:
                continue
            if best_distance is None or distance < best_distance:
                best, best_distance = namespace, distance
        if best is None:
            return finish_queue[0]
        self.get_logger().info(
            "No ring claim yet; picking %s as SUPPORT (closest to the next blocker "
            "pre_dock at %.2f m)." % (best, best_distance)
        )
        return best

    def _cancel_next_order_dispatch(self, namespace: str) -> None:
        """다음 주문 pre_dock 으로 향하던 goal 을 끊고 그 자리에 세운다."""
        context = self._active_nav_context_by_namespace.get(namespace)
        goal_handle = (context or {}).get("goal_handle")
        if goal_handle is not None:
            try:
                goal_handle.cancel_goal_async()
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "Failed to cancel the next-order goal for %s: %s" % (namespace, exc)
                )
        self._active_nav_context_by_namespace.pop(namespace, None)
        self._mission_state["next_order_dock_pending"] = None
        self._publish_stop(namespace)

    def _dispatch_next_order_support(
        self, namespace: str, next_plan: dict, next_index: int
    ) -> None:
        """첫 완료자를 다음 주문의 blocker pre_dock 으로 즉시 보낸다(공유 상태 미변경).

        stage 를 `amr1_next_order_pre_dock` 로 두어, 도착 핸들러가 공유 `_mission_state`
        대신 이 context 의 blocker/pre_dock 을 쓰게 한다. 인계 전에 도착하면 그 핸들러가
        `next_order_dock_pending` 으로 보류했다가 인계 후 재개한다.
        """
        if self._mission_state is None:
            return
        robot_by_namespace = {
            self._mission_state.get("amr1_namespace"): self._mission_state.get("amr1_robot"),
            self._mission_state.get("amr2_namespace"): self._mission_state.get("amr2_robot"),
        }
        robot = robot_by_namespace.get(namespace)
        if robot is None:
            self.get_logger().warning(
                "Cannot dispatch %s to the next order: robot object not resolved." % namespace
            )
            return
        pre_dock_process = next_plan["blocker_pre_dock_process"]
        context = {
            "stage": "amr1_next_order_pre_dock",
            "robot": robot,
            "namespace": namespace,
            "blocker": next_plan["blocker"],
            "target": next_plan["target"],
            "pre_dock_process": pre_dock_process,
            "order_index": next_index,
        }
        self._set_robot_mission_state(
            namespace,
            "MOVE_TO_PRE_DOCK",
            "AMR was assigned SUPPORT for the next order and departed immediately.",
        )
        self.get_logger().info(
            "Sending %s to next order %s blocker pre_dock (%.3f, %.3f)."
            % (
                namespace,
                next_plan["target_name"],
                pre_dock_process.pre_dock_pose.x,
                pre_dock_process.pre_dock_pose.y,
            )
        )
        self._send_nav_goal(context)

    def _launch_next_order(
        self,
        next_index: int,
        next_plan: dict,
        support_namespace: str,
        main_namespace: str,
        dispatch_support: bool = True,
    ) -> None:
        """Bind roles by finish order and swap the shared context to `next_plan`.

        ``dispatch_support=False`` 이면 SUPPORT 는 이미 먼저 출발해 이동 중이므로 Nav2 goal
        을 다시 보내지 않는다(중복 디스패치 방지). MAIN 은 언제나 여기서부터
        ``_maybe_start_amr2`` 의 지연 + 웨이트 게이트를 거쳐 출발한다.
        """
        if self._mission_state is None:
            return
        # Resolve physical robot objects from the current slot bindings before
        # we overwrite them.
        robot_by_namespace = {
            self._mission_state.get("amr1_namespace"): self._mission_state.get("amr1_robot"),
            self._mission_state.get("amr2_namespace"): self._mission_state.get("amr2_robot"),
        }
        support_robot = robot_by_namespace.get(support_namespace)
        main_robot = robot_by_namespace.get(main_namespace)

        # Re-bind the role slots: amr1_* = SUPPORT, amr2_* = MAIN. Safe here
        # because both robots are stationary (idle) at the barrier.
        self._mission_state["amr1_namespace"] = support_namespace
        self._mission_state["amr1_robot"] = support_robot
        self._mission_state["amr2_namespace"] = main_namespace
        self._mission_state["amr2_robot"] = main_robot

        # Swap the shared active-order context to the next order.
        self._mission_state["blocker"] = next_plan["blocker"]
        self._mission_state["target"] = next_plan["target"]
        self._mission_state["blocker_pre_dock_process"] = next_plan["blocker_pre_dock_process"]
        self._mission_state["target_pre_dock_process"] = next_plan["target_pre_dock_process"]
        self.target_pallet = next_plan["target_name"]
        self._mission_state["amr1_order_index"] = next_index
        self._mission_state["amr2_order_index"] = next_index

        # Reset per-order flags (also clears amr1_goal_sent_time / relocate /
        # amr2_started so the fresh-order machinery re-arms correctly).
        self._reset_amr1_per_order_flags()
        self._reset_amr2_per_order_flags()

        # Clear the barrier bookkeeping and mark both robots busy again.
        self._mission_state["idle_queue"] = []
        self._mission_state["next_support_namespace"] = None
        # 링 claim 은 주문마다 새로 겨룬다.
        self._mission_state["next_order_ring_claim"] = None
        availability = self._mission_state.setdefault("robot_availability", {})
        availability[support_namespace] = "busy"
        availability[main_namespace] = "busy"

        self._set_robot_mission_state(
            support_namespace,
            "MOVE_TO_PRE_DOCK",
            "AMR was assigned SUPPORT (blocker) for the next order and is moving to the shared pre_dock.",
        )
        self._set_robot_mission_state(
            main_namespace,
            "WAIT_DELAYED_START",
            "AMR was assigned MAIN (target) for the next order and is waiting for its delayed start.",
        )
        self._record_amr_phase(
            "amr2",
            "delay_start",
            "MAIN AMR begins WAIT_DELAYED_START for the next order.",
            order_index=next_index,
        )

        if not dispatch_support:
            # SUPPORT 는 자기 역할을 먼저 끝낸 시점에 이미 출발했다. 여기서 다시 goal 을
            # 보내면 진행 중인 주행이 취소·재계획된다. 대신 MAIN 의 지연 기준 시각만
            # 지금(=MAIN 이 자기 역할을 끝낸 시각)으로 세운다 — 원래는 SUPPORT 의
            # amr1_pre_dock goal 발행 시점에 세워지던 값인데, 그 경로를 안 타기 때문이다.
            # 이 값이 없으면 _maybe_start_amr2 가 즉시 return 해 MAIN 이 영영 출발하지 않는다.
            self._mission_state["amr1_goal_sent_time"] = self.get_clock().now()
            self.get_logger().info(
                "SUPPORT %s is already en route to the next order's pre_dock; skipping re-dispatch. "
                "MAIN %s starts after %.1fs delay."
                % (support_namespace, main_namespace, self.amr2_start_delay_sec)
            )
            return
        if support_robot is None:
            self.get_logger().warning(
                "No support robot resolved for the next order; cannot dispatch the SUPPORT AMR."
            )
            return
        context = {
            "stage": "amr1_pre_dock",
            "robot": support_robot,
            "namespace": support_namespace,
            "blocker": next_plan["blocker"],
            "target": next_plan["target"],
            "pre_dock_process": next_plan["blocker_pre_dock_process"],
        }
        self.get_logger().info(
            "Launching next order %s: sending SUPPORT %s to blocker pre_dock (%.3f, %.3f). MAIN %s starts after the delay via the wait gate."
            % (
                next_plan["target_name"],
                support_namespace,
                next_plan["blocker_pre_dock_process"].pre_dock_pose.x,
                next_plan["blocker_pre_dock_process"].pre_dock_pose.y,
                main_namespace,
            )
        )
        self._send_nav_goal(context)

    def _finish_home_arrival(self, stage: str, namespace: str, reason: str) -> None:
        """귀환 완료 처리(성공 경로와 실패 복구 경로가 공유)."""
        label = "AMR1" if stage == "amr1_return_home" else "AMR2"
        self.get_logger().info(
            "%s returned to its initial position (%s). All orders are completed for %s."
            % (label, reason, label)
        )
        if stage == "amr1_return_home" and self._mission_state is not None:
            self._mission_state["amr1_replace_completed"] = True
        # 구멍 3: 마지막 주문에서는 `_mark_role_finished_and_dispatch` 를 타지 않고 바로
        # 귀가하므로 role_finished 가 영영 안 찍혔다. 그 결과 "복귀" 막대의 **끝점이 없어**
        # 마지막 주문 복귀 구간이 간트에서 통째로 빈칸이었다(실측 trial_2: returning_start
        # 193.517 이후 mission_end 218.4 까지 24.9 s 누락). 귀가 도착이 곧 복귀의 끝이므로
        # 여기서 찍는다. 마지막 주문 슬롯에 명시적으로 기록한다.
        amr_key = "amr1" if stage == "amr1_return_home" else "amr2"
        if self._mission_state is not None:
            orders = (
                self._mission_state.get("result_metrics", {}).get("orders") or []
            )
            if orders:
                self._record_amr_phase(
                    amr_key,
                    "role_finished",
                    "%s 가 초기위치에 도착해 마지막 주문의 복귀를 마쳤다." % label,
                    order_index=len(orders) - 1,
                )
        self._record_result_event(
            "%s_home_arrival_time" % ("amr1" if stage == "amr1_return_home" else "amr2"),
            "%s returned to its initial position." % label,
        )
        self._set_robot_mission_state(
            namespace,
            "COMPLETED",
            "%s returned to its initial position and finished the mission." % label,
        )

    def _handle_home_goal_failure(self, stage: str, namespace: str, context: dict) -> None:
        """귀환 Nav2 goal 이 실패했을 때의 복구.

        실측 사례: AMR2 가 집 앞 0.322 m 에서 멈췄는데 xy_goal_tolerance 가 0.25 m 라
        도달로 인정되지 않았고, DWB 가 min_vel_x=0.25 m/s 이하로 기어갈 수 없어 목표 주변에서
        진동하다 progress checker 에 걸려 ABORTED(status 6). 예전에는 경고만 찍고 끝나서
        로봇이 MOVING_HOME 에 영원히 머물렀고 → 미션이 completed 가 안 돼 **반복 실험이
        다음 회차로 넘어가지 못했다**.

        귀환은 미션 작업이 아니라 다음 회차 준비일 뿐이고, 리셋이 어차피 초기위치로
        teleport 한다. 그러니 실패해도 실험을 멈춰 세우지 않는다: 집 근처면 도착으로 인정하고,
        멀면 한 번 재시도한 뒤 그래도 안 되면 경고와 함께 완료 처리한다.
        """
        if self._mission_state is None:
            return
        pre_dock_process = context.get("pre_dock_process")
        current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        distance = None
        if pre_dock_process is not None and current_pose is not None:
            distance = math.hypot(
                current_pose[0] - pre_dock_process.pre_dock_pose.x,
                current_pose[1] - pre_dock_process.pre_dock_pose.y,
            )

        if distance is not None and distance <= self.home_arrival_slack_distance:
            self._finish_home_arrival(
                stage,
                namespace,
                "goal aborted %.3f m from home, within the %.2f m slack"
                % (distance, self.home_arrival_slack_distance),
            )
            return

        retry_key = "%s_retry_done" % stage
        if not self._mission_state.get(retry_key):
            self._mission_state[retry_key] = True
            # 재시도는 same-stage 로 한 번만. home_sent 플래그를 풀어야 재발행된다.
            self._mission_state["%s_home_sent" % stage.split("_")[0]] = False
            self.get_logger().warning(
                "%s failed %s from home; retrying the home goal once."
                % (stage, "at unknown distance" if distance is None else "%.3f m" % distance)
            )
            if current_pose is not None:
                if stage == "amr1_return_home":
                    self._send_amr1_home_goal(current_pose)
                else:
                    self._send_amr2_home_goal(current_pose)
            return

        self.get_logger().warning(
            "%s failed again (%s from home). Marking COMPLETED anyway so the repeat "
            "experiment is not blocked — the trial reset teleports the robot home."
            % (stage, "unknown distance" if distance is None else "%.3f m" % distance)
        )
        self._finish_home_arrival(stage, namespace, "goal aborted, accepted after retry")

    def _send_amr1_home_goal(self, current_pose: tuple[float, float, float]) -> None:
        if self._mission_state is None or self._mission_state.get("amr1_home_sent"):
            return
        amr1_robot = self._mission_state.get("amr1_robot")
        amr1_namespace = self._mission_state.get("amr1_namespace")
        if amr1_robot is None or amr1_namespace is None:
            return
        self._mission_state["amr1_home_sent"] = True
        current_yaw = current_pose[2]
        home_pose = Pose3D(amr1_robot.pose.x, amr1_robot.pose.y, amr1_robot.pose.z)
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
        self.get_logger().info(
            "AMR1 finished all orders. Sending Nav2 goal back to its initial position at (%.3f, %.3f)."
            % (home_pose.x, home_pose.y)
        )
        self._send_nav_goal(context)

    def _send_amr2_home_goal(self, current_pose: tuple[float, float, float]) -> None:
        if self._mission_state is None or self._mission_state.get("amr2_home_sent"):
            return
        amr2_robot = self._mission_state.get("amr2_robot")
        amr2_namespace = self._mission_state.get("amr2_namespace")
        if amr2_robot is None or amr2_namespace is None:
            return
        self._mission_state["amr2_home_sent"] = True
        current_yaw = current_pose[2]
        home_pose = Pose3D(amr2_robot.pose.x, amr2_robot.pose.y, amr2_robot.pose.z)
        context = {
            "stage": "amr2_return_home",
            "robot": amr2_robot,
            "namespace": amr2_namespace,
            "blocker": self._mission_state.get("blocker"),
            "target": self._mission_state.get("target"),
            "pre_dock_process": PreDockProcessResult(
                blocker_name=amr2_robot.name,
                target_name=amr2_robot.name,
                approach_axis="x",
                approach_sign=1,
                pre_dock_pose=home_pose,
                pre_dock_yaw=current_yaw,
            ),
        }
        self.get_logger().info(
            "AMR2 finished all orders. Sending Nav2 goal back to its initial position at (%.3f, %.3f)."
            % (home_pose.x, home_pose.y)
        )
        self._send_nav_goal(context)

    def _write_pallet_delete_command(self, prim_path: str) -> None:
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

    def _start_amr2_packing_post_sequence(
        self, namespace: str, current_pose: tuple[float, float, float]
    ) -> None:
        """Begin the AMR2 PackingStation post-arrival sequence.

        delete-bin -> lift_down -> 180-degree in-place turn -> next order or stop.
        """

        if self._mission_state is None:
            return
        # ★ 2026-08-03: 공유 필드 _mission_state["target"] 을 그대로 쓰면 안 된다.
        # 역할 배정이 "8 m 링 선착순"으로 바뀌면서, 이 AMR 이 아직 PackingStation 으로
        # 가는 도중에 상대가 다음 주문의 SUPPORT 로 확정돼 공유 컨텍스트가 **먼저**
        # 교체될 수 있다. 그러면 여기서 다음 주문의 타겟을 삭제해 버린다.
        # 배달 대상은 packing goal 을 낼 때 네임스페이스별로 못 박아 두고 그것을 쓴다.
        delivered_target = (self._mission_state.get("delivered_target_by_namespace") or {}).get(
            namespace
        )
        if delivered_target is None:
            delivered_target = self._mission_state.get("target")
        target_prim_path = delivered_target.prim_path if delivered_target is not None else ""
        if target_prim_path:
            self._write_pallet_delete_command(target_prim_path)
            self.get_logger().info(
                "Wrote pallet delete command for %s." % target_prim_path
            )
        self._set_robot_mission_state(
            namespace,
            "PACKING_FINALIZING",
            "AMR2 at PackingStation: deleted pallet, preparing lift_down and 180-degree turn.",
        )
        self._publish_stop(namespace)
        amr2_robot = self._mission_state.get("amr2_robot")
        next_plan_for_amr2 = self._next_order_plan_for_amr2()
        self._docking_state = {
            "phase": "packing_delete_wait",
            "stage": "amr2_packing_post",
            "namespace": namespace,
            "robot": amr2_robot,
            "carrying_load": True,
            "delete_start_time": self.get_clock().now(),
            "delivered_target_prim_path": target_prim_path,
            "packing_turn_start_yaw": current_pose[2],
            "packing_turn_target_yaw": self._normalize_angle(
                current_pose[2] + self.amr2_packing_turn_target_offset_rad
            ),
            "has_next_order": next_plan_for_amr2 is not None,
            "lift_command_sent": False,
            "lift_completion_sent_time": None,
        }
        # 로봇별 도킹 슬롯에 등록(전역 1개가 아니라 네임스페이스별).
        self._docking_states[namespace] = self._docking_state

    def _packing_delete_wait_step(self, current_pose: tuple[float, float, float]) -> None:
        if self._docking_state is None:
            return
        namespace = self._docking_state["namespace"]
        self._publish_stop(namespace)
        start_time = self._docking_state.get("delete_start_time")
        if start_time is None:
            self._docking_state["delete_start_time"] = self.get_clock().now()
            return
        elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
        if elapsed < self.amr2_packing_post_delete_wait_sec:
            return
        self._docking_state["phase"] = "packing_liftdown"
        self._docking_state["lift_command_sent"] = False
        self._set_robot_mission_state(
            namespace,
            "PACKING_LIFTDOWN",
            "AMR2 commanded lift_down at PackingStation after pallet deletion.",
        )
        self._record_amr_phase(
            "amr2",
            "packing_delete_done",
            "PackingStation 에서 팔레트 삭제가 확인되어 lift_down 으로 넘어간다.",
        )
        self._log_robot_info(
            namespace,
            "PackingStation delete-wait finished (%.2fs). Proceeding to lift_down."
            % elapsed,
        )

    def _packing_liftdown_step(self, current_pose: tuple[float, float, float]) -> None:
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
                "PackingStation lift_down command issued (target=0.0). Waiting for state to confirm.",
            )
            return
        current_lift = self._read_lift_state(namespace)
        elapsed = (now - self._docking_state["lift_request_time"]).nanoseconds / 1e9
        lowered_enough = current_lift is not None and current_lift <= max(
            self.lift_lower_completion_tolerance, 0.005
        )
        timed_out = elapsed >= self.lift_verify_timeout_sec
        if lowered_enough or timed_out:
            self._log_robot_info(
                namespace,
                "PackingStation lift_down complete (lift=%s, elapsed=%.2fs, timed_out=%s). Starting 180-degree turn."
                % (
                    "n/a" if current_lift is None else "%.4f" % current_lift,
                    elapsed,
                    timed_out,
                ),
            )
            # 배달 완료(delivery) 기록 — 다음 주문 유무와 무관하게 항상. KPI/idle 마커.
            self._record_result_event(
                "amr2_packing_arrival_time",
                "AMR2 finished delivery and lift_down at PackingStation.",
            )
            self._record_amr_phase(
                "amr2",
                "packing_arrival",
                "AMR2 finished delivery and lift_down at PackingStation.",
            )
            self._docking_state["phase"] = "packing_turn"
            self._docking_state["carrying_load"] = False
            self._docking_state["packing_turn_start_yaw"] = current_pose[2]
            self._docking_state["packing_turn_target_yaw"] = self._normalize_angle(
                current_pose[2] + self.amr2_packing_turn_target_offset_rad
            )
            self._docking_state["target_heading"] = self._docking_state[
                "packing_turn_target_yaw"
            ]
            self._docking_state["packing_turn_progress"] = 0.0
            # 다음 주문 유무와 무관하게 항상 180° 회전 수행. 회전 완료 후 _packing_turn_step
            # 에서 다음 주문(있으면) 또는 초기위치 귀환(없으면)으로 분기한다.
            self._set_robot_mission_state(
                namespace,
                "PACKING_TURN_180",
                "AMR2 performing in-place 180-degree turn at PackingStation.",
            )

    def _packing_turn_step(self, current_pose: tuple[float, float, float]) -> None:
        if self._docking_state is None:
            return
        namespace = self._docking_state["namespace"]
        target_yaw = self._docking_state["packing_turn_target_yaw"]
        start_yaw = self._docking_state.get("packing_turn_start_yaw", current_pose[2])
        total_delta = abs(self._normalize_angle(target_yaw - start_yaw))
        traveled = abs(self._normalize_angle(current_pose[2] - start_yaw))
        progress = 0.0 if total_delta <= 1e-6 else min(1.0, traveled / total_delta)
        yaw_error = self._normalize_angle(target_yaw - current_pose[2])
        if abs(yaw_error) <= self.amr2_packing_turn_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "PackingStation 180-degree turn complete (yaw_error=%.3f rad, progress=%.2f). Advancing to next order or finishing."
                % (yaw_error, progress),
            )
            if self._has_next_order():
                # Multi-order barrier: the MAIN AMR finished delivering the
                # target (packing post-sequence done). Mark it idle and wait for
                # the SUPPORT AMR to finish relocation before launching the next
                # order with idle-order role re-assignment.
                self.get_logger().info(
                    "AMR2 finished the PackingStation post-sequence. Marking it idle at the order barrier."
                )
                self._docking_state = None
                self._mark_role_finished_and_dispatch(namespace, current_pose)
                return
            # 남은 주문 없음 → 초기위치로 귀환(Nav2). 귀환 도착 시 COMPLETED.
            self._send_amr2_home_goal(current_pose)
            self._docking_state = None
            return
        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="packing_turn",
            current_pose=current_pose,
            target_heading=target_yaw,
            stop_tolerance=self.amr2_packing_turn_tolerance,
            gain=self.amr2_packing_turn_gain,
            max_speed=self.amr2_packing_turn_max_angular_speed,
            reason="AMR2 in-place 180-degree turn at PackingStation",
        )

    def _docking_step(self) -> None:
        """로봇별 도킹 슬롯을 순회하며 각자의 phase 를 진행한다.

        `_<phase>_step` 들은 전부 `self._docking_state` 를 보므로, 로봇마다 그 포인터를
        바인딩한 뒤 dispatch 하고 결과를 슬롯에 반영한다(step 안에서 `self._docking_state`
        를 None 으로 두면 = 그 로봇 도킹 종료). 순회가 끝나면 포인터를 반드시 None 으로
        되돌린다 — 남겨두면 0.2 s 주기의 `_coordination_step` 이 stale 포인터를 보고
        엉뚱한 로봇 기준으로 판정한다.
        """
        # 회차가 끊긴 상태에서는 phase 를 진행시키지도 않는다. 명령은 _publish_cmd_vel
        # 이 0 으로 눌러주지만, 상태머신이 계속 돌면 텔레포트된 좌표를 기준으로 phase 가
        # 잘못 전이돼(예: 홈에서 "pre_dock 도달") 다음 회차까지 오염된다.
        if self._motion_inhibited:
            return
        # step 안에서 슬롯이 추가·삭제될 수 있으므로 키를 스냅샷해 순회한다.
        for namespace in list(self._docking_states):
            state = self._docking_states.get(namespace)
            if state is None:
                continue
            current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
            if current_pose is None:
                continue
            self._docking_state = state
            self._dispatch_docking_phase(current_pose)
            if self._docking_state is None:
                self._docking_states.pop(namespace, None)
            else:
                self._docking_states[namespace] = self._docking_state
        self._docking_state = None

    def _dispatch_docking_phase(self, current_pose: tuple[float, float, float]) -> None:
        if self._docking_state is None:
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
        elif phase == "dock_entry_realign":
            self._dock_entry_realign_step(current_pose)
        elif phase == "dock":
            self._dock_forward_step(current_pose)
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
        elif phase == "move_to_relocation":
            self._move_to_relocation_step(current_pose)
        elif phase == "packing_delete_wait":
            self._packing_delete_wait_step(current_pose)
        elif phase == "packing_liftdown":
            self._packing_liftdown_step(current_pose)
        elif phase == "packing_turn":
            self._packing_turn_step(current_pose)
        elif phase == "packing_align":
            self._packing_align_step(current_pose)
        elif phase == "home_align":
            self._home_align_step(current_pose)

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
        # 로봇별 도킹 슬롯에 등록(전역 1개가 아니라 네임스페이스별).
        self._docking_states[namespace] = self._docking_state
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
            self._record_amr_phase(
                "amr1",
                "nav_to_predock_end",
                "AMR1 Nav2 → pre_dock arrival; manual docking begins.",
            )
            self._record_amr_phase(
                "amr1",
                "digging_start",
                "AMR1 DIGGING phase (manual docking) begins.",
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
            "lift_target_position": self.lift_target_position if lift_target_position is None else lift_target_position,
            "carrying_load": initial_carrying_load,
            "post_reverse_stage": post_reverse_stage,
        }
        # 로봇별 도킹 슬롯에 등록(전역 1개가 아니라 네임스페이스별).
        self._docking_states[namespace] = self._docking_state

    def _pre_turn_forward_step(self, current_pose: tuple[float, float, float]) -> None:
        """Pre-dock 제자리 회전 — 일정 속도 + 5° 정지 (사용자 요청).

        - |yaw_error| ≤ stop_tolerance (5°): 바퀴 정지 + dock 진입.
        - 그 외: post_breakthrough_ceiling 일정 속도로 회전 (감속 단계 없음).
          - unloaded: 0.5 rad/s
          - loaded:   0.5 rad/s
        - 정지마찰을 처음 깰 때까지는 boost ramp (0.7→2.0)을 사용. 휠 풀린
          이후로는 일정 속도로 회전하다가 5° 도달 시 즉시 정지.
        """

        namespace = self._docking_state["namespace"]
        current_x, current_y, current_yaw = current_pose
        desired_heading = self._docking_state["target_heading"]
        yaw_error = self._normalize_angle(desired_heading - current_yaw)
        abs_err = abs(yaw_error)

        # ±5° 안: 정지 + dock 직행 (start_settle 없음).
        if abs_err <= self.pre_turn_heading_stop_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Pre-dock heading alignment finished at current=(%.3f, %.3f, %.3f) "
                "(|yaw_error|=%.4f ≤ tol=%.4f). Holding for the pre-dock stop check "
                "before pallet-axis docking."
                % (
                    current_x,
                    current_y,
                    current_yaw,
                    abs_err,
                    self.pre_turn_heading_stop_tolerance,
                ),
            )
            # ★ 2026-08-03: 회전 완료 → **start_settle 로 넘긴다**(예전에는 곧바로 dock).
            # _start_settle_step 은 이미 완성돼 있었지만 `phase = "start_settle"` 대입이
            # 코드 어디에도 없어 한 번도 실행되지 않는 죽은 단계였다(로그 출현 0건).
            # 그래서 제자리 회전 직후의 잔여 각속도와 회전 중 밀린 위치를 그대로 안고
            # 1.2 m/s 로 출발했다. 실측(E_01): fine approach 는 residual 0.002 m 로
            # 정확히 끝났는데 dock 시작 위치가 pre_dock 보다 y 로 +7.7 cm 밀려 있었고,
            # cross 오차가 +0.077 → +0.014 → -0.062 로 부호를 바꾸며 흔들려 각속도가
            # B 라인의 2배(0.240)까지 올라갔다 — 접근 중 좌우로 넘나들다 팔레트에 접촉.
            # start_settle 은 x/y/yaw 세 값이 모두 임계(0.005 m / 0.005 rad) 안에서
            # 1.0 초 연속 유지돼야 통과시키므로, 정지와 자세를 함께 보증한다.
            self._docking_state["phase"] = "start_settle"
            self._start_settle_step()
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

    def _dock_entry_realign_step(self, current_pose: tuple[float, float, float]) -> None:
        """도킹 진입 직전 **미세 회전** 재조정. 목표 자세에 들면 start_settle 로 복귀한다.

        속도는 lift 직전 정렬과 같은 상수 각속도(`lift_align_rotation_speed`,
        0.0582 rad/s)를 쓴다. 이 속도의 관성 코스트는 w^2/(2*acc_lim_theta) = 0.03° 라
        `dock_entry_align_tolerance`(1.5°) 안에 자연히 들어온다. pre_turn_forward 의
        1.1 rad/s 는 코스트만 10.8° 라 어떤 허용치로도 맞출 수 없다 — 그래서 거친 회전
        뒤에 이 미세 단계를 한 번 더 두는 구조다.

        복귀 후 start_settle 이 정지와 자세를 다시 검증하므로, 필요하면 재조정이
        반복된다(`dock_entry_align_max_retries` 로 상한).
        """
        namespace = self._docking_state["namespace"]
        target_heading = self._docking_state.get("target_heading")
        if target_heading is None:
            self._docking_state["phase"] = "start_settle"
            return
        yaw_error = self._normalize_angle(target_heading - current_pose[2])
        if abs(yaw_error) <= self.dock_entry_align_tolerance:
            self._log_robot_info(
                namespace,
                "Dock entry re-align finished: yaw_error=%.4f rad (%.2f°) within "
                "tol %.2f°. Re-checking the stop hold before docking."
                % (
                    yaw_error,
                    math.degrees(yaw_error),
                    math.degrees(self.dock_entry_align_tolerance),
                ),
            )
            self._publish_stop(namespace)
            self._docking_state["phase"] = "start_settle"
            return
        now = self.get_clock().now()
        last_log = self._docking_state.get("last_dock_entry_realign_log_time")
        if last_log is None or (now - last_log).nanoseconds / 1e9 >= 1.0:
            self._docking_state["last_dock_entry_realign_log_time"] = now
            self._log_robot_info(
                namespace,
                "Dock entry re-align: yaw=%.3f target=%.3f error=%.4f rad (%.2f°) "
                "rotating at %.4f rad/s."
                % (
                    current_pose[2],
                    target_heading,
                    yaw_error,
                    math.degrees(yaw_error),
                    self.lift_align_rotation_speed,
                ),
            )
        self._publish_cmd_vel(
            namespace, 0.0, math.copysign(self.lift_align_rotation_speed, yaw_error)
        )

    def _start_settle_step(self) -> None:
        """Pre-dock 정렬 후 dock 진입 전에 1초간 완전 정지 검증.

        yaw, x, y 세 가지 모두 thresh 안에 머물러야 1초 카운트가 진행되며,
        하나라도 thresh를 초과하면 reference 갱신 + 타이머 리셋.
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

        # pose 안정 유지 중 - 1초 채웠는지 확인
        elapsed_stable = (now - stable_since).nanoseconds / 1e9
        if elapsed_stable < self.start_settle_pose_stable_duration_sec:
            return

        # ★ 2026-08-03: 정지가 확인됐으면 **맞게 멈췄는지**를 다시 본다.
        # 이 단계는 원래 안정성(직전 샘플 대비 변화량)만 검사했다. 기준점이 매 틱 현재
        # 위치로 갱신되므로 "축 기준으로 맞는 자세인가"는 판정 대상이 아니었고, 그 결과
        # pre_turn_forward(최대 1.1 rad/s, 관성 코스트 10.8°)의 오버슈트를 그대로
        # 통과시켰다. 실측(E_01): 회전 완료 0.9° → 정지 후 6.6° → 2.5 m 진입에서 횡방향
        # 29 cm 이탈 → 팔레트 바퀴 충돌.
        # 여기서 축 기준 오차가 허용치를 넘으면 미세 회전으로 재조정한 뒤 다시 이 단계로
        # 돌아와 정지·자세를 재검증한다(재조정 속도는 lift_align 과 동일해 코스트 0.03°).
        target_heading = self._docking_state.get("target_heading")
        if target_heading is not None:
            entry_yaw_error = self._normalize_angle(target_heading - current_pose[2])
            retries = self._docking_state.get("dock_entry_realign_count", 0)
            if abs(entry_yaw_error) > self.dock_entry_align_tolerance:
                if retries < self.dock_entry_align_max_retries:
                    self._docking_state["dock_entry_realign_count"] = retries + 1
                    self._docking_state["phase"] = "dock_entry_realign"
                    # 다음 settle 을 위해 안정성 상태를 비운다.
                    self._docking_state["start_settle_ref_pose"] = None
                    self._docking_state["start_settle_stable_since"] = None
                    self._docking_state["start_settle_last_reset_log_time"] = None
                    self._log_robot_info(
                        namespace,
                        "Pre-dock stop hold: stopped but MISALIGNED "
                        "(yaw_error=%.4f rad = %.2f° > tol=%.4f rad = %.2f°). "
                        "Re-aligning with the fine rotation speed (attempt %d/%d)."
                        % (
                            entry_yaw_error,
                            math.degrees(entry_yaw_error),
                            self.dock_entry_align_tolerance,
                            math.degrees(self.dock_entry_align_tolerance),
                            retries + 1,
                            self.dock_entry_align_max_retries,
                        ),
                    )
                    self._publish_stop(namespace)
                    return
                self._log_robot_warning(
                    namespace,
                    "Pre-dock stop hold: still misaligned (yaw_error=%.2f°) after %d "
                    "re-align attempts. Proceeding with docking anyway to avoid a stall — "
                    "expect a larger cross-track error during the approach."
                    % (math.degrees(entry_yaw_error), retries),
                )

        # 1초 안정 검증 완료 - dock 진입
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
        target_x = blocker.pose.x + (direction_x * self.dock_entry_offset)
        target_y = blocker.pose.y + (direction_y * self.dock_entry_offset)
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

    def _resolve_lift_align_target_heading(
        self, target_heading: float, current_yaw: float
    ) -> float:
        """포크 양방향 삽입을 허용할 때 target_heading 을 현재 yaw 에 가까운 축(±pi)으로 스냅.

        드롭 당시와 180° 반대로 진입해도 유효한 경우, 단일 heading 비교로는 yaw_error≈pi 가
        되어 **180° 제자리 회전을 시도**한다. 그 회전은 오래 걸리고(고정 순항속도에서 수십 초),
        정지마찰 돌파 부스트를 크게 물려 거칠게 돌며, 팔레트 바퀴와 충돌할 위험도 있다.
        flip 이 허용되면 target_heading 과 target_heading+pi 중 현재 yaw 에 가까운 쪽을
        목표로 삼아 그 회전을 없앤다.

        One_AMR 에서 가져왔다. **전역 파라미터와 docking_state 플래그가 모두 켜졌을 때만**
        적용된다 — 아직 v4_2 에서 allow_lift_flip 을 켜는 지점은 없으므로 현재는 항상
        target_heading 을 그대로 돌려준다(기존 동작 보존). 어느 도킹 케이스가 양방향 삽입이
        유효한지 확인한 뒤 해당 지점에서 켤 것.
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
            if (
                self._mission_state is not None
                and namespace == self._mission_state.get("amr1_namespace")
                and self._docking_state.get("post_reverse_stage") == "amr1_return_home"
            ):
                self._record_amr_phase(
                    "amr1",
                    "relocation_dock_complete",
                    "AMR1 finished lift_align at the empty target slot; lift-down begins.",
                )
            self._docking_state["phase"] = "settle"
            self._docking_state["settle_reference_pose"] = current_pose
            self._docking_state["settle_stable_since"] = self.get_clock().now()
            # per-tick yaw 무변화 검사 기준 시드 + 리셋 로그 스로틀 초기화.
            self._docking_state["settle_prev_pose"] = current_pose
            self._docking_state["settle_last_reset_log_time"] = None
            self._reset_lift_align_stall_state()
            return

        # ★ One_AMR 기준 통일(2026-07-30). lift_align 을 일정 각속도
        # (YAML lift_align_rotation_speed, 20°/6초 ≈ 0.0582 rad/s)로 구동한다.
        # 브레이크/floor/정지마찰 돌파 부스트가 얽힌 _run_forward_in_place_rotation_step
        # 을 우회하고 상수 속도를 직접 발행한다(적재·무적재 동일). 완료 판정은 위쪽의
        # lift_align_completion_tolerance 게이트가 담당하므로 별도 감속이 필요 없다.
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

        # === 절대 yaw 재검증 (틀어진 채 리프트 방지) — One_AMR 기준 통일(2026-07-30) ===
        # 아래 drift 검사는 'settle 기준점으로부터 얼마나 움직였나'만 보므로, lift_align 이
        # 노이즈 낀 단발 샘플로 completion_tolerance 를 우연히 통과하면 틀어진 pose 가 그대로
        # 기준점이 되어 그 상태로 리프트된다. 여기서 매 틱 최신 AMCL 로 target_heading 대비
        # '절대' 오차를 다시 재서, 허용치를 넘으면 lift_align 으로 되돌려 재정렬한다.
        # => settle 창 내내 target 대비 정렬을 유지해야만 리프트한다.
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

        # === yaw 정지 게이트 ===
        # 리프트 조건을 '위치가 안 움직임'이 아니라 'yaw 가 confirm_sec 동안 변함 없음'으로
        # 판정한다. AMCL 만 있으므로(속도 데이터 없음) 연속 AMCL yaw 샘플 차이로 무운동을
        # 추정한다. 창이 길어 AMCL 지연을 흡수한다 — 진입 시 아직 돌고 있으면 창 안에서
        # AMCL 이 반영해 타이머가 리셋되고, 진짜로 멈춘 로봇만 연속 안정 샘플을 만든다.
        settle_reference_pose = self._docking_state.get("settle_reference_pose")
        settle_stable_since = self._docking_state.get("settle_stable_since")
        if settle_reference_pose is None or settle_stable_since is None:
            self._docking_state["settle_reference_pose"] = current_pose
            self._docking_state["settle_stable_since"] = now
            self._docking_state["settle_prev_pose"] = current_pose
            return

        prev_pose = self._docking_state.get("settle_prev_pose") or current_pose
        # (1) per-tick yaw 무변화: 직전 틱 대비 yaw 변화 (yaw-rate ≈ 0 프록시)
        tick_dyaw = abs(self._normalize_angle(current_pose[2] - prev_pose[2]))
        self._docking_state["settle_prev_pose"] = current_pose
        # (2) 창 시작점 대비 yaw 누적 drift: per-tick 임계 밑으로 느리게 도는 creep 차단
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
        is_amr1_relocation_lowering = (
            not lifting_upward
            and self._mission_state is not None
            and namespace == self._mission_state.get("amr1_namespace")
            and self._docking_state.get("post_reverse_stage") == "amr1_return_home"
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
                # ★ 2026-08-03: 하강(내려놓기) **이중 게이트** — One_AMR 과 동일화.
                # 예전에는 current_lift <= threshold 하나만 봤다. 그런데 브리지의 하강은
                # 2구간 램프(접촉 3.5s + 분리 1.0s)라 지령값이 0 에 닿은 뒤에도 실제 조인트는
                # 계속 미세하게 내려온다. 그 사이에 로봇이 다음 동작으로 넘어가 버리면
                # 마찰 50 으로 물린 포크가 팔레트를 끌어 흔들린다.
                #   (1) 완전히 내려왔는가        : current_lift <= lower_completion_threshold
                #   (2) 그 상태로 멈춰 있는가    : 연속 샘플 변화 < epsilon 이 still_sec 지속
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
                if (
                    is_amr1_relocation_lowering
                ):
                    self._record_result_event(
                        "amr1_relocation_placed_time",
                        "AMR1 finished lowering the blocker pallet into the former target pallet slot.",
                    )
                    self._record_amr_phase(
                        "amr1",
                        "relocation_placed",
                        "AMR1 LOWERING complete; blocker re-placed in former target slot.",
                    )
                if lifting_upward and self._mission_state is not None:
                    amr1_ns = self._mission_state.get("amr1_namespace")
                    amr2_ns = self._mission_state.get("amr2_namespace")
                    if namespace == amr1_ns:
                        self._record_amr_phase(
                            "amr1",
                            "lift_up_complete",
                            "AMR1 finished lifting the blocker pallet.",
                        )
                    elif namespace == amr2_ns:
                        self._record_amr_phase(
                            "amr2",
                            "lift_up_complete",
                            "AMR2 finished lifting the target pallet.",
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
                            self._record_amr_phase(
                                "amr1",
                                "relocation_placed",
                                "AMR1 LOWERING complete (timeout-tolerant path); blocker re-placed.",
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
                self._log_robot_warning(
                    namespace,
                    "Lift verify failed but proceeding to reverse phase so the AMR can leave the slot.",
                )
                if (
                    not lifting_upward
                    and namespace == (None if self._mission_state is None else self._mission_state.get("amr1_namespace"))
                    and self._docking_state.get("post_reverse_stage") == "amr1_return_home"
                ):
                    self._record_result_event(
                        "amr1_relocation_placed_time",
                        "AMR1 lift lower verification failed; proceeding to reverse anyway to clear the slot.",
                    )
                    self._record_amr_phase(
                        "amr1",
                        "relocation_placed",
                        "AMR1 LOWERING verification failed but recorded as placed; reversing to clear the slot.",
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
                # If the next order is queued, hand straight to Nav2 — Nav2
                # will plan toward the next blocker pre_dock and the geometry
                # rarely requires a manual yaw flip first. For the final
                # "return to initial position" leg we rotate in place toward
                # home before releasing manual control: that prevents the
                # overshoot-into-wall failure when Nav2 receives a goal whose
                # yaw points into the pallet line.
                if self._has_next_order():
                    # Multi-order barrier: the SUPPORT AMR finished relocation.
                    # Mark it idle and wait for the MAIN AMR to finish packing
                    # before launching the next order (roles are re-assigned by
                    # idle order at the barrier). This guarantees the two orders
                    # never contend for the single _docking_state.
                    self.get_logger().info(
                        "AMR1 finished blocker re-placement (relocation reverse complete). "
                        "Marking it idle at the order barrier."
                    )
                    self._manual_control_namespaces.discard(namespace)
                    self._docking_state = None
                    self._mark_role_finished_and_dispatch(namespace, current_pose)
                    return
                amr1_robot = self._mission_state.get("amr1_robot")
                if amr1_robot is not None:
                    home_heading = math.atan2(
                        amr1_robot.pose.y - current_pose[1],
                        amr1_robot.pose.x - current_pose[0],
                    )
                    self.get_logger().info(
                        "AMR1 reached pre-dock after blocker re-placement. Rotating in place toward home heading %.3f rad before Nav2 hand-off."
                        % home_heading
                    )
                    self._docking_state["phase"] = "home_align"
                    self._docking_state["home_heading"] = home_heading
                    self._docking_state.pop("rotation_breakaway_phase", None)
                    self._docking_state.pop("rotation_breakaway_start_time", None)
                    self._docking_state.pop("rotation_breakaway_yaw", None)
                    self._set_robot_mission_state(
                        namespace,
                        "RETURNING",
                        "AMR1 is rotating at the shared pre_dock toward its initial position before Nav2 takes over.",
                    )
                    return
                # Fallback: no robot info available, dispatch immediately.
                self._manual_control_namespaces.discard(namespace)
                self._docking_state = None
                self._advance_amr1_to_next_order_or_home(current_pose)
                return
            if (
                self._mission_state is not None
                and namespace == self._mission_state.get("amr1_namespace")
                and not self._mission_state.get("amr1_retreat_sent")
                and self._mission_state.get("amr2_robot") is not None
            ):
                retreat_pose, retreat_yaw = self._compute_amr1_retreat_pose(current_pose)
                self._mission_state["amr1_retreat_sent"] = True
                self._mission_state["amr1_departed_pre_dock_with_load"] = True
                self.get_logger().info(
                    "AMR1 returned to pre-dock with blocker pallet. Starting reverse stay_zone phase toward (%.3f, %.3f), reverse_heading=%.3f while keeping lift raised."
                    % (
                        retreat_pose.x,
                        retreat_pose.y,
                        retreat_yaw,
                    )
                )
                self._set_robot_mission_state(
                    namespace,
                    "ALIGNING_TO_STAY",
                    "AMR1 returned to the shared pre_dock with the lifted blocker pallet and is rotating to face stay_zone.",
                )
                self._docking_state["phase"] = "stay_align"
                self._docking_state["stay_zone_pose"] = retreat_pose
                self._docking_state["stay_zone_heading"] = retreat_yaw
                self._docking_state["stay_zone_start_pose"] = current_pose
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
                self._record_amr_phase(
                    "amr2",
                    "transport_back_complete",
                    "AMR2 returned to shared pre_dock with the target pallet; Nav2 handoff to PackingStation next.",
                )
                packing_pose = self._compute_packing_station_pose()
                packing_heading = math.atan2(
                    packing_pose.y - current_pose[1],
                    packing_pose.x - current_pose[0],
                )
                self._mission_state["amr2_packing_sent"] = True
                # 배달 대상을 네임스페이스별로 못 박는다 — 공유 컨텍스트가 다음 주문으로
                # 먼저 교체돼도 _start_amr2_packing_post_sequence 가 이 값을 쓴다.
                self._mission_state.setdefault("delivered_target_by_namespace", {})[
                    namespace
                ] = blocker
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
                # Nav2 로 바로 넘기지 않는다. 후진으로 나온 직후 MAIN 은 팔레트 열을
                # 바라보고 있어, 그 자세에서 Nav2 가 목표를 받으면 첫 구간을 주행하며
                # 방향을 트느라 pre_dock 주변에서 크게 돈다. 먼저 제자리에서
                # PackingStation 쪽으로 정렬한 뒤 인계한다(AMR1 의 home_align 과 동일 패턴).
                self.get_logger().info(
                    "AMR2 returned to pre-dock with target pallet. Rotating in place toward "
                    "PackingStation heading %.3f rad before Nav2 hand-off (station=(%.3f, %.3f))."
                    % (
                        packing_heading,
                        packing_pose.x,
                        packing_pose.y,
                    )
                )
                self._docking_state["phase"] = "packing_align"
                self._docking_state["packing_heading"] = packing_heading
                self._docking_state["packing_context"] = context
                self._docking_state["packing_align_start_time"] = self.get_clock().now()
                # 회전 단계 진입 시 이전 페이즈의 정지마찰 돌파 상태를 반드시 비운다.
                # 남아 있으면 새 회전이 breakaway 램프 없이 시작돼 제자리에서 멈춘다.
                self._docking_state.pop("rotation_breakaway_phase", None)
                self._docking_state.pop("rotation_breakaway_start_time", None)
                self._docking_state.pop("rotation_breakaway_yaw", None)
                self._set_robot_mission_state(
                    namespace,
                    "ALIGNING_TO_PACKING",
                    "AMR2 returned to the shared pre_dock with the target pallet and is rotating "
                    "in place to face the PackingStation before Nav2 takes over.",
                )
                self._packing_align_step(current_pose)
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
        if along_signed < self.reverse_brake_distance:
            brake_progress = max(
                0.0,
                min(1.0, along_signed / max(self.reverse_brake_distance, 1e-6)),
            )
            speed_scale = brake_progress ** self.reverse_brake_exponent
            braked_target = self.reverse_creep_speed + (
                ramped_speed - self.reverse_creep_speed
            ) * speed_scale
            ramped_speed = max(self.reverse_creep_speed, min(ramped_speed, braked_target))
        ramped_speed = self._apply_terminal_linear_brake(ramped_speed, max(along_signed, 0.0))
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
                # 배달 대상 고정 — 위 packing 디스패치와 같은 이유(공유 컨텍스트 조기 교체 대비).
                self._mission_state.setdefault("delivered_target_by_namespace", {})[
                    namespace
                ] = blocker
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

    def _packing_align_step(self, current_pose: tuple[float, float, float]) -> None:
        """MAIN 을 pre_dock 에서 PackingStation 방향으로 제자리 회전시킨 뒤 Nav2 에 인계.

        타겟을 들고 후진해 나온 직후 MAIN 은 팔레트 열을 향하고 있다. 그 자세로 Nav2
        목표를 받으면 첫 구간에서 주행하며 방향을 트느라 pre_dock 주변을 크게 돈다.
        여기서 먼저 정렬하면 Nav2 는 처음부터 목표 쪽을 향한 상태로 출발한다.

        팔레트를 실은 상태이므로 `_run_forward_in_place_rotation_step` 이
        `carrying_load` 를 보고 자동으로 감속 프로파일을 적용한다.
        """
        namespace = self._docking_state["namespace"]
        target_heading = self._docking_state.get("packing_heading")
        context = self._docking_state.get("packing_context")
        if target_heading is None or context is None:
            # 정렬에 필요한 정보가 없으면 기존 동작(즉시 인계)으로 안전하게 되돌아간다.
            self._manual_control_namespaces.discard(namespace)
            self._docking_state = None
            if context is not None:
                self._send_nav_goal(context)
            return

        current_yaw = current_pose[2]
        yaw_error = self._normalize_angle(target_heading - current_yaw)

        start_time = self._docking_state.get("packing_align_start_time")
        elapsed = 0.0
        if start_time is not None:
            elapsed = (self.get_clock().now() - start_time).nanoseconds / 1e9
        timed_out = elapsed >= self.packing_heading_align_timeout_sec

        if abs(yaw_error) <= self.packing_heading_align_stop_tolerance or timed_out:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "PackingStation alignment %s at yaw=%.3f (target=%.3f, |error|=%.3f rad, "
                "elapsed=%.2fs). Handing off to Nav2 for the PackingStation leg."
                % (
                    "timed out" if timed_out else "finished",
                    current_yaw,
                    target_heading,
                    abs(yaw_error),
                    elapsed,
                ),
            )
            self._record_amr_phase(
                "amr2",
                "packing_align_complete",
                "AMR2 finished rotating toward the PackingStation at the shared pre_dock.",
            )
            self._manual_control_namespaces.discard(namespace)
            self._docking_state = None
            self._send_nav_goal(context)
            return

        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="packing_align",
            current_pose=current_pose,
            target_heading=target_heading,
            stop_tolerance=self.stay_align_brake_tolerance,
            gain=self.stay_align_heading_gain,
            max_speed=self.stay_align_max_angular_speed,
            reason="Align in place at pre_dock toward PackingStation before Nav2",
        )

    def _home_align_step(self, current_pose: tuple[float, float, float]) -> None:
        """Rotate AMR1 in place at the shared pre_dock toward its home heading.

        After the relocation reverse ends at the pre_dock, AMR1 is still
        facing the pallet line. Sending a Nav2 home goal from this orientation
        is unreliable (we have seen the robot overshoot pre_dock and bump the
        corridor wall). This phase rotates the robot to face the initial
        position first, then hands off to Nav2 for the actual drive home.
        """
        namespace = self._docking_state["namespace"]
        target_heading = self._docking_state.get("home_heading")
        if target_heading is None:
            self._manual_control_namespaces.discard(namespace)
            self._docking_state = None
            self._advance_amr1_to_next_order_or_home(current_pose)
            return
        current_yaw = current_pose[2]
        yaw_error = self._normalize_angle(target_heading - current_yaw)
        if abs(yaw_error) <= self.stay_align_stop_tolerance:
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Home alignment finished at yaw=%.3f (target=%.3f). Handing off to Nav2 for home leg."
                % (current_yaw, target_heading),
            )
            self._manual_control_namespaces.discard(namespace)
            self._docking_state = None
            self._advance_amr1_to_next_order_or_home(current_pose)
            return
        self._run_forward_in_place_rotation_step(
            namespace=namespace,
            phase="home_align",
            current_pose=current_pose,
            target_heading=target_heading,
            stop_tolerance=self.stay_align_brake_tolerance,
            gain=self.stay_align_heading_gain,
            max_speed=self.stay_align_max_angular_speed,
            reason="Align in place at pre_dock toward home before Nav2",
        )

    def _stay_align_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        current_yaw = current_pose[2]
        target_heading = self._docking_state["stay_zone_heading"]
        yaw_error = self._normalize_angle(target_heading - current_yaw)
        if abs(yaw_error) <= self.stay_align_stop_tolerance:
            self._publish_stop(namespace)
            self._docking_state["phase"] = "stay_reverse"
            self._docking_state["stay_zone_start_pose"] = current_pose
            self._log_robot_info(
                namespace,
                "Stay zone alignment finished at yaw=%.3f. Starting reverse to stay_zone."
                % current_yaw,
            )
            self._set_robot_mission_state(
                namespace,
                "MOVING_TO_STAY",
                "AMR1 finished aligning at the shared pre_dock and is reversing toward stay_zone.",
            )
            self._stay_reverse_step(current_pose)
            return
        self._run_reverse_in_place_rotation_step(
            namespace=namespace,
            phase="stay_align",
            current_pose=current_pose,
            target_heading=target_heading,
            stop_tolerance=self.stay_align_brake_tolerance,
            gain=self.stay_align_heading_gain,
            max_speed=self.stay_align_max_angular_speed,
            reason="Align in place toward stay_zone reverse heading",
        )

    def _stay_reverse_step(self, current_pose: tuple[float, float, float]) -> None:
        namespace = self._docking_state["namespace"]
        stay_zone_pose = self._docking_state["stay_zone_pose"]
        stay_zone_start_pose = self._docking_state.get("stay_zone_start_pose", current_pose)
        target_heading = self._docking_state["stay_zone_heading"]
        distance_to_stay_zone = math.hypot(
            current_pose[0] - stay_zone_pose.x,
            current_pose[1] - stay_zone_pose.y,
        )
        target_dx = stay_zone_pose.x - stay_zone_start_pose[0]
        target_dy = stay_zone_pose.y - stay_zone_start_pose[1]
        target_distance = math.hypot(target_dx, target_dy)
        progress_along_target = 0.0
        if target_distance > 1e-6:
            progress_along_target = (
                (current_pose[0] - stay_zone_start_pose[0]) * (target_dx / target_distance)
                + (current_pose[1] - stay_zone_start_pose[1]) * (target_dy / target_distance)
            )
        if (
            distance_to_stay_zone <= self.stay_zone_arrive_tolerance
            or progress_along_target >= (target_distance - self.stay_zone_arrive_tolerance)
        ):
            self._publish_stop(namespace)
            self._log_robot_info(
                namespace,
                "Reached stay_zone at distance %.3f m with %.3f m progress along the planned retreat. AMR2 may resume."
                % (distance_to_stay_zone, progress_along_target),
            )
            if self._mission_state is not None:
                self._mission_state["amr1_retreat_complete"] = True
            if (
                self._mission_state is not None
                and namespace == self._mission_state.get("amr1_namespace")
            ):
                self._record_amr_phase(
                    "amr1",
                    "stay_zone_arrival",
                    "AMR1 reached stay_zone with the blocker pallet.",
                )
            self._set_robot_mission_state(
                namespace,
                "WAIT",
                "AMR1 reached stay_zone and is waiting there for AMR2 to clear the shared pre_dock area.",
            )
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
        if distance_to_stay_zone < self.stay_reverse_brake_distance:
            brake_progress = max(
                0.0,
                min(1.0, distance_to_stay_zone / max(self.stay_reverse_brake_distance, 1e-6)),
            )
            braked_target = self.stay_reverse_creep_speed + (
                ramped_speed - self.stay_reverse_creep_speed
            ) * brake_progress
            ramped_speed = max(self.stay_reverse_creep_speed, min(ramped_speed, braked_target))
        ramped_speed = self._apply_terminal_linear_brake(ramped_speed, distance_to_stay_zone)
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
                handle.write("# DIGGING 시간: AMR1 DIGGING 시작 -> AMR2 target pallet lift 후 shared pre_dock 복귀\n")
                handle.write("# 전체 시간: AMR1 MOVE 시작 -> AMR1 blocker pallet 재배치 완료\n")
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

    def _peer_pose_for_guard(self, namespace: str):
        """상대 로봇의 신뢰 가능한 최신 pose. 없거나 오래됐으면 None."""
        for other in NAV2_NAMESPACE_BY_ROBOT.values():
            if other == namespace:
                continue
            pose = self._latest_amcl_pose_by_namespace.get(other)
            if pose is None:
                continue
            stamped = self._latest_amcl_pose_time_by_namespace.get(other)
            if stamped is not None:
                age = (self.get_clock().now() - stamped).nanoseconds / 1e9
                if age > self.peer_guard_pose_timeout_sec:
                    # pose 가 얼어붙은 상태 → 위치를 믿을 수 없다. 가드를 끄지 말고
                    # 마지막 위치로 보수적으로 판정한다(과거 회차에서 AMCL 이 실제로 멈춤).
                    return pose
            return pose
        return None

    def _apply_peer_proximity_guard(
        self, namespace: str, linear_x: float, angular_z: float
    ) -> tuple[float, float]:
        """상대 footprint 에 가까워지는 명령이면 전진 성분을 막는다.

        멀어지는 명령은 항상 통과시킨다 — 양쪽을 무조건 세우면 서로 빠져나가지 못해
        영구 정지한다. 회전은 완전히 막지 않고 상한만 건다(제자리 회전으로 탈출해야 하는
        국면이 있다).
        """
        if not self.peer_guard_enabled:
            return linear_x, angular_z
        own_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        peer_pose = self._peer_pose_for_guard(namespace)
        if own_pose is None or peer_pose is None:
            return linear_x, angular_z

        clearance = rect_clearance(own_pose, peer_pose, self.robot_footprint)
        was_active = self._peer_guard_active.get(namespace, False)
        # ★ 2026-08-10: 정지거리를 **명령 속도에 연동**한다.
        # 상수 0.35 m 는 저속 도킹용이라 stay_reverse(reverse_speed 1.2 m/s)의 제동거리
        # (실측 0.72 m)를 못 덮었고, 가드가 걸린 뒤에도 관성으로 0.72 m 더 나아가 0.18 m
        # 관통 → 양쪽 명령이 영구 차단되는 데드락으로 이어졌다(회차 20, 362 초).
        # 그렇다고 상수를 올리면 정상 최소 clearance(0.526 m)를 넘어 도킹마다 오발동한다.
        brake_clearance = (
            abs(linear_x) * self.peer_guard_brake_time_sec + self.peer_guard_brake_margin
        )
        stop_clearance = max(self.peer_guard_stop_clearance, brake_clearance)
        # 히스테리시스 간격(기본 0.15 m)은 유지한 채 같이 밀어올린다.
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
        predicted_yaw = self._normalize_angle(own_pose[2] + angular_z * dt)
        predicted = (
            own_pose[0] + linear_x * math.cos(own_pose[2]) * dt,
            own_pose[1] + linear_x * math.sin(own_pose[2]) * dt,
            predicted_yaw,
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
        # ★ 플래너가 내보내는 모든 수동 명령이 지나는 유일한 지점이다. 회차가 끊긴
        # 상태(abort/발산 가드)에서는 근접 가드보다 먼저, 무조건 0 으로 눌러야 한다 —
        # 상위에서 _publish_stop 을 걸어도 0.05 s 주기 도킹 타이머가 곧바로 덮어쓴다.
        if self._motion_inhibited or any(self._amcl_guard_tripped.values()):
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
        namespaces = set(NAV2_NAMESPACE_BY_ROBOT.values())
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
            return float(value)
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return None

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
        self.get_logger().info(
            "Docking state for %s: pos=(%.3f, %.3f) current_yaw=%.3f axis_heading=%.3f "
            "axis_error=%.3f target_yaw=%.3f yaw_error=%.3f along=%.3f cross=%.3f phase=%s lift_done=%s"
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
                self._docking_state["lift_publish_remaining"] <= 0,
            )
        )
        self._append_robot_log(
            namespace,
            "INFO",
            "Docking state: pos=(%.3f, %.3f) current_yaw=%.3f axis_heading=%.3f axis_error=%.3f target_yaw=%.3f yaw_error=%.3f along=%.3f cross=%.3f phase=%s lift_done=%s"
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
                self._docking_state["lift_publish_remaining"] <= 0,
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
            mission_state = self._get_robot_mission_state(namespace)
            # 임시 포인터(_docking_state)가 아니라 로봇별 슬롯을 본다 — 이 로그는
            # _coordination_step 에서도 불리므로 포인터가 다른 로봇에 묶여 있을 수 있다.
            phase = (
                "manual_docking"
                if namespace in self._docking_states
                else "nav2_pre_dock"
            )
            self.get_logger().info(
                "%s tracking for %s: state=%s phase=%s current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) distance=%.3f yaw_error=%.3f"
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
                )
            )
            self._append_robot_log(
                namespace,
                "INFO",
                "%s tracking: state=%s phase=%s current=(%.3f, %.3f, %.3f) target=(%.3f, %.3f, %.3f) distance=%.3f yaw_error=%.3f"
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

        self.get_logger().info(
            "Manual docking state for %s: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%s yaw_error=%s pre_dock_distance=%s blocker=(%.3f, %.3f)"
            % (
                namespace,
                self._docking_state.get("phase", "unknown"),
                current_pose[0],
                current_pose[1],
                current_pose[2],
                "N/A" if target_heading is None else f"{target_heading:.3f}",
                "N/A" if math.isnan(yaw_error) else f"{yaw_error:.3f}",
                "N/A" if math.isnan(pre_dock_distance) else f"{pre_dock_distance:.3f}",
                blocker_x,
                blocker_y,
            )
        )
        self._append_robot_log(
            namespace,
            "INFO",
            "Manual docking state: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%s yaw_error=%s pre_dock_distance=%s blocker=(%.3f, %.3f)"
            % (
                self._docking_state.get("phase", "unknown"),
                current_pose[0],
                current_pose[1],
                current_pose[2],
                "N/A" if target_heading is None else f"{target_heading:.3f}",
                "N/A" if math.isnan(yaw_error) else f"{yaw_error:.3f}",
                "N/A" if math.isnan(pre_dock_distance) else f"{pre_dock_distance:.3f}",
                blocker_x,
                blocker_y,
            ),
        )

    def _get_active_phase_target_heading(self, docking_state: dict | None = None) -> float | None:
        """docking_state 를 주면 그 로봇 기준, 안 주면 현재 바인딩된 임시 포인터 기준."""
        state = self._docking_state if docking_state is None else docking_state
        if state is None:
            return None
        phase = state.get("phase")
        if phase == "stay_align":
            return state.get("stay_zone_heading")
        return state.get("target_heading")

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
        blocker = self._docking_state.get("blocker")
        blocker_x = float("nan") if blocker is None else blocker.pose.x
        blocker_y = float("nan") if blocker is None else blocker.pose.y
        pre_dock_pose = self._docking_state.get("pre_dock_pose")
        pre_dock_x = float("nan") if pre_dock_pose is None else pre_dock_pose.x
        pre_dock_y = float("nan") if pre_dock_pose is None else pre_dock_pose.y
        self.get_logger().info(
            "Manual rotation for %s: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%.3f yaw_error=%.3f cmd_angular=%.3f blocker=(%.3f, %.3f) pre_dock=(%.3f, %.3f) reason=%s"
            % (
                namespace,
                phase,
                current_x,
                current_y,
                current_yaw,
                target_heading,
                yaw_error,
                angular_z,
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
            "Manual rotation: phase=%s current=(%.3f, %.3f, %.3f) target_heading=%.3f yaw_error=%.3f cmd_angular=%.3f blocker=(%.3f, %.3f) pre_dock=(%.3f, %.3f) reason=%s"
            % (
                phase,
                current_x,
                current_y,
                current_yaw,
                target_heading,
                yaw_error,
                angular_z,
                blocker_x,
                blocker_y,
                pre_dock_x,
                pre_dock_y,
                reason,
            ),
        )

    def _log_manual_cmd_publish(self, namespace: str, linear_x: float, angular_z: float) -> None:
        # 로봇별 슬롯에서 조회한다(임시 포인터는 다른 로봇에 묶여 있을 수 있음).
        docking_state = self._docking_states.get(namespace)
        if docking_state is None:
            return

        now = self.get_clock().now()
        current_pose = self._latest_amcl_pose_by_namespace.get(namespace)
        phase = docking_state.get("phase", "unknown")
        target_heading = self._get_active_phase_target_heading(docking_state)
        blocker = docking_state.get("blocker")
        blocker_x = float("nan") if blocker is None else blocker.pose.x
        blocker_y = float("nan") if blocker is None else blocker.pose.y

        last_log_time = docking_state.get("last_manual_cmd_log_time")
        if last_log_time is None or (now - last_log_time).nanoseconds / 1e9 >= 1.0:
            docking_state["last_manual_cmd_log_time"] = now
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

        last_diag_time = docking_state.get("last_motion_diag_time")
        last_diag_pose = docking_state.get("last_motion_diag_pose")
        last_diag_cmd = docking_state.get("last_motion_diag_cmd")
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
            docking_state["last_motion_diag_pose"] = current_pose
        docking_state["last_motion_diag_time"] = now
        docking_state["last_motion_diag_cmd"] = (linear_x, angular_z)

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
            # 사용자 요청: 1단계 감속 floor (0.3 plateau) 제거.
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
        if phase == "lift_align":
            # 사용자 요청: lift 올리기/내리기 직전 정렬 회전을 6초에 20도(=0.0582 rad/s)
            # 수준의 느린 cruise 로 통일. 위쪽 branch 들이 세팅한 일반 floor(0.14/0.10 등)와
            # loaded/unloaded max 를 cruise 로 눌러 덮어써서 실제 cmd 가 cruise 를 넘지 않게 한다.
            # (초기 stiction 돌파 boost 는 breakaway 단계에서 별도 유지된다.)
            cruise = self.lift_align_cruise_angular_speed
            effective_max_speed = cruise
            min_speed_override = min(min_speed_override, cruise)
            final_min_speed_override = min(final_min_speed_override, cruise)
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
            if phase == "stay_align":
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
        if phase == "stay_align" and abs(yaw_error) > stop_tolerance:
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
        # 사용자 요청: "이 이상의 부스터는 없을거야" — boost 일회성.
        # 다른 phase (stay_align 등)는 기존 stall 재발동 유지.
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
            # lift_align: stiction 돌파 후 cruise(6초/20도 = 0.0582 rad/s)로 캡.
            # (아래 boost_floor 는 line 5772 에서 boost_ceiling 으로 clamp 되므로 cruise 로 눌린다.)
            if phase == "lift_align":
                boost_ceiling = self.lift_align_cruise_angular_speed
            # pre_turn_forward: post-breakthrough 하드 cap 유지 (0.45/0.5). 더 강한 cmd 불허.
            elif phase == "pre_turn_forward":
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
