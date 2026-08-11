"""Phase 4: 반복 실험 coordinator (완전 자동, 같은 주문 N회).

두 독립 플래너 인스턴스가 각자 미션을 완료하면(각 result/<ns>/latest_result.json
status=completed) 회차 결과를 저장하고, 브리지에 reset_cmd(로봇 teleport + 팔레트
복원 + lift 0)를 보낸 뒤, 초기위치를 재발행(AMCL 재측위)하고, /experiment/trial_seq 를
올려 두 인스턴스를 재plan 시킨다. N회 반복 후 summary.json(평균/표준편차)을 쓴다.

상태머신:
  RUNNING      -- 두 result 가 모두 completed 될 때까지 대기
  WAIT_RESET   -- reset_cmd 발행 후 reset_state done 대기
  RELOCALIZE   -- initialpose 를 여러 번 발행 + settle 대기
  WAIT_RUNNING -- trial_seq 발행 후 result 가 다시 running 으로 바뀌면 RUNNING 복귀
  DONE         -- N회 완료, summary 기록
"""

import glob
import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import Bool, Int32

from amr_navigation.capstone_logic import (
    NAV2_NAMESPACE_BY_ROBOT,
    ROBOT_STRUCTURE_FILE,
    load_order_list,
    load_robot_specs,
)
from amr_navigation.experiment_labels import (
    existing_max_trial,
    label_from_orders,
    labeled_dir,
    next_session_dir,
)


class ExperimentRunner(Node):
    def __init__(self) -> None:
        super().__init__("experiment_runner")

        default_root = os.path.expanduser(
            os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
        )
        default_lift = os.path.expanduser(
            os.environ.get(
                "CAPSTONE_LIFT_DIR",
                os.path.join(default_root, "amr_navigation", "config"),
            )
        )
        self.declare_parameter("repeat_count", 3)
        self.declare_parameter("robot_structure_file", ROBOT_STRUCTURE_FILE)
        self.declare_parameter("result_dir", os.path.join(default_root, "result"))
        # ★ 2026-08-05: 조건별(주문 조합별) 결과 폴더.
        # 주문 소스는 플래너와 **같은 파일**을 쓴다. 러너는 기동 시 1회만 읽으므로
        # 플래너와 같은 시점의 내용을 보게 되어 서로 어긋나지 않는다.
        # (v4_2 는 결과 JSON 의 orders[] 에서 라벨을 뽑지만, One_AMR 의 결과 파일에는
        #  로봇이 **마지막에 처리한** 주문 하나만 남아 다중주문 라벨을 복원할 수 없다.)
        self.declare_parameter(
            "order_file",
            os.path.join(default_root, "amr_navigation", "config", "PalletBin_Order"),
        )
        # 비우면 order_file 에서 자동 판별. 수동 지정하면 그 이름을 그대로 쓴다.
        self.declare_parameter("experiment_label", "")
        self.declare_parameter("lift_dir", default_lift)
        self.declare_parameter("initial_yaw", math.pi)
        self.declare_parameter("relocalize_settle_sec", 8.0)
        self.declare_parameter("initialpose_repeat", 10)
        # trial_seq 발행 **이후** 추가로 쏘는 initialpose 횟수. 플래너가 그 시점에
        # AMCL 카운터를 비우므로, 이 발행이 없으면 정지한 로봇에서 amcl_pose 가
        # 영영 안 나온다. amcl_ready_min_messages(1) + amcl_ready_settle_sec(3.0)
        # 를 1 Hz tick 으로 채우려면 4회면 충분하고, 여유로 6회 둔다.
        self.declare_parameter("initialpose_post_seq_repeat", 6)
        # 회차 리셋 때 Nav2 costmap 을 비운다.
        # 전역 costmap 은 라이다 장애물 레이어를 포함하고 rolling_window 가 아니라,
        # 1회차에서 찍힌 마크(옮겨진 팔레트 자리·상대 로봇·로봇 자신의 궤적)가 맵 전체에
        # 남는다. raytrace_max_range(기본 3 m) 밖은 레이트레이스로도 안 지워진다.
        # 그러면 2회차에 NavFn 이 그 유령 장애물을 피해 경로를 짠다 — 실측:
        # 같은 로봇이 같은 pre_dock 까지 1회차 대각선 12.3초 vs 2회차 우회 30.3초(2.5배),
        # 그동안 cov 는 0.0012~0.0122 로 측위는 완벽했다.
        self.declare_parameter("clear_costmaps_on_reset", True)
        # 한 회차가 이 시간을 넘겨도 안 끝나면 실패로 기록하고 다음 회차로 넘어간다.
        # 없으면 RUNNING 이 무한 대기라, 30회 중 한 번만 멈춰도 나머지가 전부 날아간다
        # (실측 07-30: 측위가 끊긴 회차에서 런너가 그대로 멈춰 3회차를 못 받았다).
        # 0 이하면 비활성.
        #
        # ★ 2026-08-04: 900 → 2500 (v4_2 와 동일). 이 값은 **wall-clock** 이다(이 노드는
        # use_sim_time 을 받지 않는다). 반면 미션 진행은 sim time 이라, RTF 가 낮으면
        # 미션이 끝나기 한참 전에 타임아웃이 먼저 터진다.
        # v4_2 실측(주문 4개): RTF 약 27% 에서 900 s wall 이 sim 238.9 s 에 해당해 첫
        # 주문의 재배치 도중 회차가 잘렸고(trials_completed=0), 2500 으로 올린 뒤
        # 처음으로 완주했다(trials=[434.7, 461.5], 주문 4개가 sim 450 s 대).
        # 이 타임아웃으로 잘리면 experiment_marks 의 all_delivered 가 False 로 남아
        # _experiment_finish_step 의 0 속도 유지가 발동하지 않는다 → 텔레포트 후에도
        # 플래너가 옛 명령을 계속 내보내 로봇이 엉뚱한 경로로 움직인다.
        # (그 경로 자체는 /experiment/abort 신호로 따로 막는다.)
        self.declare_parameter("trial_timeout_sec", 2500.0)

        self.repeat_count = int(self.get_parameter("repeat_count").value)
        self.robot_structure_file = str(self.get_parameter("robot_structure_file").value)
        self.result_dir = str(self.get_parameter("result_dir").value)
        self.lift_dir = str(self.get_parameter("lift_dir").value)
        self.initial_yaw = float(self.get_parameter("initial_yaw").value)
        self.settle_sec = float(self.get_parameter("relocalize_settle_sec").value)
        self.initialpose_repeat = int(self.get_parameter("initialpose_repeat").value)
        self.initialpose_post_seq_repeat = int(
            self.get_parameter("initialpose_post_seq_repeat").value
        )
        self.trial_timeout_sec = float(self.get_parameter("trial_timeout_sec").value)
        self.clear_costmaps_on_reset = bool(
            self.get_parameter("clear_costmaps_on_reset").value
        )
        self.failed_trials = []
        # 회차 -> 실패 사유("timeout" / "<ns>(stuck)" / "<ns>(diverged)").
        # 사유를 안 남기면 실패가 전부 "AMCL 발산"으로 뭉뚱그려져 원인 분석이 어긋난다.
        self.failure_reasons = {}

        self.namespaces = list(NAV2_NAMESPACE_BY_ROBOT.values())
        self.reset_cmd_path = os.path.join(self.lift_dir, "reset_cmd.json")
        self.reset_state_path = os.path.join(self.lift_dir, "reset_state.json")
        # 회차마다 비워야 하는 플래너 공유 상태(fcntl 파일락 JSON).
        self.order_status_path = os.path.join(self.lift_dir, "order_status.json")
        self.experiment_marks_path = os.path.join(
            self.lift_dir, "experiment_marks.json"
        )

        # 초기위치(로봇별) 로드: robot_structure 좌표 + 파라미터 yaw.
        robots = load_robot_specs(self.robot_structure_file)
        self.initial_poses = {}
        for name, robot in robots.items():
            ns = NAV2_NAMESPACE_BY_ROBOT.get(name)
            if ns:
                self.initial_poses[ns] = (robot.pose.x, robot.pose.y, self.initial_yaw)

        self.trial_pub = self.create_publisher(Int32, "/experiment/trial_seq", 10)
        # 회차 중단 신호. teleport 를 걸기 **직전**에 올려 플래너가 주행을 멈추게 한다.
        # trial_seq 는 재측위 정착 이후에나 발행되므로, 그 사이에 플래너가 옛 phase 그대로
        # 명령을 계속 내보내 홈으로 순간이동한 로봇이 엉뚱한 경로로 움직이는 문제가 있었다.
        # 기존 _experiment_finish_step 의 0 속도 유지는 **전량 배달로 정상 종료**한
        # 경우에만 발동하므로(all_delivered 가 True 여야 함), 타임아웃·발산으로 끝나는
        # 비정상 종료는 이 신호가 담당한다.
        self.abort_pub = self.create_publisher(Bool, "/experiment/abort", 10)
        # costmap 초기화 서비스(로봇 2대 × global/local = 4개).
        self.costmap_clear_clients = []
        for ns in self.namespaces:
            for scope in ("global", "local"):
                srv = f"/{ns}/{scope}_costmap/clear_entirely_{scope}_costmap"
                self.costmap_clear_clients.append(
                    (srv, self.create_client(ClearEntireCostmap, srv))
                )
        self.pose_pubs = {
            ns: self.create_publisher(
                PoseWithCovarianceStamped, f"/{ns}/initialpose", 10
            )
            for ns in self.namespaces
        }

        self.trial = 1
        # seq 는 이 노드가 뜰 때마다 0 부터 다시 세는데, 브리지의 _last_reset_seq
        # (메모리)와 reset_state.json 의 done_seq(디스크)는 **플래너 재시작을 넘어
        # 살아남는다**. 그래서 플래너를 한 번이라도 재시작하면 다음 회차 리셋이 또
        # seq=1 이 되고,
        #   - 브리지: "seq=1 은 이미 처리함" → 아무것도 안 함(로그조차 안 남김)
        #   - 런너  : 예전 done_seq=1 을 읽고 "완료됨"으로 오판 → 그대로 진행
        # 이 되어 팔레트 복원·로봇 teleport·lift0 이 통째로 누락된다(v4_2 실측).
        # 디스크에 남은 done_seq 위에서 이어 세고, 상태 파일은 비워 오판을 막는다.
        self.reset_seq = self._stale_done_seq()
        self._clear_reset_state()
        # 직전 세션이 남긴 latest_result.json 을 "이미 집계함"으로 미리 표시한다.
        # 안 하면 실행 직후 첫 tick 이 그 결과를 1회차로 세어버린다.
        self._counted_mission_id = {}
        self._mark_counted()
        # 직전 세션의 summary/trial 파일을 .prev 로 밀어둔다. 안 그러면 이번 실행이
        # 중간에 끊길 때 옛 summary 가 현재 결과처럼 보인다.
        self._invalidate_stale_outputs()
        # 조건별 결과 폴더. _invalidate_stale_outputs **뒤에** 잡아야 한다 — 그쪽은
        # result/ 루트의 trial 만 .prev 로 미는데, 라벨 폴더는 세션을 넘어 누적되므로
        # 여기서 오프셋을 읽어 이번 세션의 회차 번호를 이어 붙인다.
        self._init_labeled_output()
        self._pose_pub_count = 0
        self._seq_published = False
        self._post_seq_pose_pubs = 0
        self._set_state("RUNNING")
        self.timer = self.create_timer(1.0, self._tick)
        self.get_logger().info(
            "Experiment runner started: repeat_count=%d, namespaces=%s, poses=%s"
            % (self.repeat_count, self.namespaces, self.initial_poses)
        )

    # --- 상태 helpers ---
    def _set_state(self, state: str) -> None:
        self.state = state
        self.state_entered = self.get_clock().now()

    def _elapsed(self) -> float:
        return (self.get_clock().now() - self.state_entered).nanoseconds / 1e9

    def _read_result(self, namespace: str):
        path = os.path.join(self.result_dir, namespace, "latest_result.json")
        try:
            with open(path, "r", encoding="utf-8") as handle:
                return json.load(handle)
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return None

    # 가드가 트립한 회차의 status. 둘 다 "그 회차는 이미 끝났다"는 뜻이라 즉시 실패
    # 처리하지만, 원인이 달라 집계에서는 구분한다.
    #   diverged — AMCL 이 실제로 발산(거부된 pose 가 있었다)
    #   stuck    — 로봇이 멈춰서 AMCL 이 침묵(거부 0건). 원인은 Nav2 포기나 lift 정지.
    GUARD_FAILURE_STATUSES = ("diverged", "stuck")

    def _failure_counts(self) -> dict:
        """사유별 실패 건수. 사유 문자열에 stuck/diverged/timeout 이 들어있는지로 센다.

        한 회차에 두 로봇이 각각 다른 사유로 트립하면("ros(stuck), ros_01(diverged)")
        양쪽 모두에 1 을 더한다. 합이 실패 건수보다 클 수 있다.
        """
        counts = {}
        for reason in self.failure_reasons.values():
            for kind in ("stuck", "diverged", "timeout"):
                if kind in reason:
                    counts[kind] = counts.get(kind, 0) + 1
        return counts

    def _diverged_namespaces(self) -> list:
        """status 가 "diverged" 또는 "stuck" 인 로봇 목록.

        플래너의 AMCL 발산 가드가 발동하면 그 로봇은 정지 상태로 남는다. 그대로 두면
        trial_timeout_sec(900초 벽시계)를 다 기다려야 다음 회차로 넘어가는데, 30회
        실험에서 실패 3건이면 45분을 그냥 버린다. 발산은 그 회차가 이미 끝났다는 뜻이니
        곧바로 실패 처리하고 리셋한다.

        ★ 2026-08-05: **직전 세션이 남긴 diverged 를 이번 회차의 발산으로 읽으면 안 된다.**
        latest_result.json 은 세션을 넘어 디스크에 남는데(_invalidate_stale_outputs 는
        summary/trial 만 민다), 이전 실행이 발산으로 끝났으면 그 파일이 diverged 인 채
        남는다. 그러면 새 실행의 **첫 tick 이 곧바로 1회차를 실패 처리**하고, 리셋 후
        플래너가 새 결과를 쓰기 전에 또 같은 파일을 읽어 2·3회차도 연쇄로 실패한다.
        실측(2026-08-05): repeat_count=10 이 16분 만에 10회 전부 실패로 끝났다
        (회차당 ~96초 = 리셋 사이클 한 바퀴, 실제 주행은 정상 진행 중이었다).
        _all_completed 는 mission id 로 이미 이 방어를 하고 있었는데 여기만 빠져 있었다.
        """
        out = []
        for ns in self.namespaces:
            d = self._read_result(ns)
            if d is None or d.get("status") not in self.GUARD_FAILURE_STATUSES:
                continue
            mid = self._mission_id(ns)
            if mid is not None and mid == self._counted_mission_id.get(ns):
                continue   # 이미 집계한(= 이전 회차/세션의) 결과다
            out.append("%s(%s)" % (ns, d.get("status")))
        return out

    def _result_status(self, namespace: str):
        data = self._read_result(namespace)
        return None if data is None else data.get("status")

    def _mission_id(self, namespace: str):
        """이 회차를 식별하는 값.

        latest_result.json 에 mission_start_time 이 없으므로 마지막 갱신 시각을 쓴다.
        회차가 다르면 이 값도 다르다.
        """
        data = self._read_result(namespace)
        return None if data is None else data.get("updated_ros_time_sec")

    def _all_completed(self) -> bool:
        """이번 회차가 **새로** 끝났는가.

        status 만 보면 안 된다. latest_result.json 은 세션을 넘어 남아 있어서,
        - 실행 직후 첫 tick 이 직전 세션의 'completed' 를 읽고 즉시 "Trial 1 완료"로
          기록하고,
        - 리셋 후 플래너가 status 를 'running' 으로 되돌리기 전에 WAIT_RUNNING 의 15 s
          안전장치가 발동하면 같은 결과를 한 번 더 집계한다.
        실측: trials 에 같은 값이 두 번 들어갔다
        (iw_hub_ros [387.848, 387.848, ...], 이번 실행 [389.599, 389.599]).
        그래서 회차 식별자로 이미 집계한 결과는 다시 세지 않는다.
        """
        for ns in self.namespaces:
            if self._result_status(ns) != "completed":
                return False
            mid = self._mission_id(ns)
            if mid is not None and mid == self._counted_mission_id.get(ns):
                return False
        return True

    def _mark_counted(self) -> None:
        for ns in self.namespaces:
            self._counted_mission_id[ns] = self._mission_id(ns)

    # --- 상태머신 ---
    def _tick(self) -> None:
        if self.state == "RUNNING":
            diverged = self._diverged_namespaces()
            if diverged:
                self.get_logger().warning(
                    "Trial %d: guard tripped on %s. Recording it as FAILED and "
                    "resetting immediately (not waiting for the %.0f s timeout). "
                    "stuck = the robot stopped moving (check Nav2 aborts / lift_state), "
                    "diverged = AMCL really diverged."
                    % (self.trial, ", ".join(diverged), self.trial_timeout_sec)
                )
                self.failed_trials.append(self.trial)
                self.failure_reasons[self.trial] = ", ".join(diverged)
                self._mark_counted()
                self._write_summary(partial=self.trial < self.repeat_count)
                if self.trial >= self.repeat_count:
                    self._set_state("DONE")
                    return
                self._send_reset()
                self._set_state("WAIT_RESET")
                return
            if (self.trial_timeout_sec > 0.0
                    and not self._all_completed()
                    and self._elapsed() > self.trial_timeout_sec):
                self.get_logger().warning(
                    "Trial %d exceeded %.0f s without completing. Recording it as FAILED "
                    "and moving on to the next trial."
                    % (self.trial, self.trial_timeout_sec)
                )
                self.failed_trials.append(self.trial)
                self.failure_reasons[self.trial] = "timeout"
                self._mark_counted()
                self._write_summary(partial=self.trial < self.repeat_count)
                if self.trial >= self.repeat_count:
                    self._set_state("DONE")
                    return
                self._send_reset()
                self._set_state("WAIT_RESET")
                return
            if self._all_completed():
                self._mark_counted()
                self.get_logger().info("Trial %d completed." % self.trial)
                self._save_trial(self.trial)
                # 회차마다 중간 저장 — 실행이 도중에 끊겨도 그때까지의 결과가 남는다.
                self._write_summary(partial=self.trial < self.repeat_count)
                if self.trial >= self.repeat_count:
                    self.get_logger().info(
                        "All %d trials done. Experiment finished." % self.repeat_count
                    )
                    self._set_state("DONE")
                    return
                self._send_reset()
                self._set_state("WAIT_RESET")
        elif self.state == "WAIT_RESET":
            # ★ 2026-07-31: 텔레포트가 진행되는 **이 구간에서도** initialpose 를 계속
            # 쏜다. 브리지는 로봇을 15 m 순간이동시키는데 오도메트리는 초기화되지
            # 않으므로, AMCL 은 "순식간에 15 m 이동"이라는 가짜 증분을 모션 모델에
            # 넣어 파티클을 크게 흩뿌린다. 예전에는 _reset_done() 을 1 Hz 로 폴링해
            # RELOCALIZE 로 넘어간 뒤에야 initialpose 를 쐈고, 그 1초 남짓 동안
            # 라이다 스캔이 10~20회 처리되며 필터가 이미 망가졌다.
            # initialpose 는 매번 필터를 재초기화하므로 여기서 미리 쏴 두면 그
            # 창이 사라진다. 여분 발행은 무해하다(같은 좌표를 반복 지정할 뿐).
            self._publish_initial_poses()
            if self._reset_done() or self._elapsed() > 10.0:
                # 텔레포트 완료 직후 · trial_seq 발행 전에 비운다.
                self._clear_costmaps()
                self._pose_pub_count = 0
                self._seq_published = False
                self._post_seq_pose_pubs = 0
                self._set_state("RELOCALIZE")
        elif self.state == "RELOCALIZE":
            # 플래너는 trial_seq 를 받으면 AMCL 수신 카운터를 0 으로 비우고 **새** pose 를
            # 기다린다(_on_trial_seq). 그런데 그 시점 로봇은 teleport 직후 정지 상태이고,
            # nav2 AMCL 은 update_min_d/update_min_a 를 넘는 이동이 있거나 initialpose
            # 직후의 강제 발행일 때만 amcl_pose 를 낸다. 그래서 이 순서면 initialpose 로
            # 만들어진 발행분이 전부 초기화에 지워지고, 이후로는 아무도 amcl_pose 를
            # 만들지 않아 플래너가 "Still waiting for AMCL readiness (msgs=0/1)" 에서
            # 멈춘다. 실측(07-30): trial 1 은 두 로봇 모두 722.0 에 동시 출발했으나,
            # 리셋을 거친 trial 2 는 1468.833 / 1494.833 로 **26 s 어긋났다**.
            # 우발적 물리 진동이 amcl 갱신을 유발해야만 풀리므로 지연이 비결정적이다.
            #
            # 해결: 재측위 → 정착 → trial_seq 라는 순서는 지키되, **trial_seq 이후에도
            # initialpose 를 몇 번 더** 쏴서 카운터가 비워진 뒤의 강제 발행을 보장한다.
            if self._pose_pub_count < self.initialpose_repeat:
                self._publish_initial_poses()
                self._pose_pub_count += 1
            elif not self._seq_published:
                if self._elapsed() > self.settle_sec:
                    self.trial += 1
                    self._publish_trial_seq(self.trial)
                    self._seq_published = True
                    self._post_seq_pose_pubs = 0
            elif self._post_seq_pose_pubs < self.initialpose_post_seq_repeat:
                self._publish_initial_poses()
                self._post_seq_pose_pubs += 1
            else:
                self._set_state("WAIT_RUNNING")
        elif self.state == "WAIT_RUNNING":
            # 재plan 후 result 가 running 으로 바뀌면 다음 회차 감지 시작.
            if not self._all_completed():
                self._set_state("RUNNING")
            elif self._elapsed() > 15.0:
                # 안전장치: 오래 completed 로 남으면 그냥 RUNNING 진입.
                self._set_state("RUNNING")
        # DONE: no-op

    # --- 액션 ---
    def _clear_planner_shared_state(self) -> None:
        """회차 전환 시 플래너들이 공유하는 주문 큐/회차 마크를 지운다.

        지우지 않으면 order_status.json 이 전부 done 인 채로 남아, 2회차부터 주문 큐
        전체가 아니라 직전 target_pallet 1건만 반복된다. experiment_marks.json 도 같이
        지워야 새 회차의 first_move_start/last_delivery 가 새로 잡힌다.

        이 시점에 두 플래너는 모두 회차를 끝낸 상태이고 러너는 단일 프로세스라
        레이스가 없다. 다음 회차의 파일은 플래너가 _on_trial_seq 에서 재생성한다.
        """
        for path in (self.order_status_path, self.experiment_marks_path):
            try:
                os.remove(path)
            except FileNotFoundError:
                pass
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning("Failed to clear %s: %s" % (path, exc))

    def _clear_costmaps(self) -> None:
        """Nav2 costmap 을 비운다(비동기). 실패해도 실험은 계속한다.

        호출 시점이 중요하다: 브리지 텔레포트가 **끝난 뒤**, trial_seq 발행 **전**.
        먼저 지우면 텔레포트 중의 스캔이 다시 찍히고, 나중에 지우면 이미 그 마크로
        경로를 짠 뒤가 된다.
        """
        if not self.clear_costmaps_on_reset:
            return
        ok, missing = 0, []
        for name, client in self.costmap_clear_clients:
            if not client.wait_for_service(timeout_sec=0.5):
                missing.append(name)
                continue
            client.call_async(ClearEntireCostmap.Request())
            ok += 1
        if missing:
            self.get_logger().warning(
                "Costmap clear: %d/%d requested; unavailable: %s"
                % (ok, len(self.costmap_clear_clients), ", ".join(missing))
            )
        else:
            self.get_logger().info("Costmap clear requested on %d costmap(s)." % ok)

    def _publish_abort(self) -> None:
        """플래너에 "이 회차는 끝났으니 손 떼라"를 알린다 — teleport 보다 먼저.

        플래너 쪽 구독이 늦게 붙는 경우를 대비해 몇 번 반복 발행한다(latched 아님).
        """
        msg = Bool()
        msg.data = True
        for _ in range(5):
            self.abort_pub.publish(msg)

    def _send_reset(self) -> None:
        # ★ 순서가 중요하다: 정지 신호 → teleport. 반대로 하면 순간이동한 로봇이
        # 직전 회차의 phase 그대로 홈에서 주행한다.
        self._publish_abort()
        self._clear_planner_shared_state()
        self.reset_seq += 1
        payload = {
            "seq": self.reset_seq,
            "poses": {ns: list(pose) for ns, pose in self.initial_poses.items()},
        }
        try:
            with open(self.reset_cmd_path, "w", encoding="utf-8") as handle:
                json.dump(payload, handle)
            self.get_logger().info("Reset cmd seq=%d sent." % self.reset_seq)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to write reset cmd: %s" % exc)

    def _reset_done(self) -> bool:
        try:
            with open(self.reset_state_path, "r", encoding="utf-8") as handle:
                return json.load(handle).get("done_seq") == self.reset_seq
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return False

    def _stale_done_seq(self) -> int:
        """이전 세션이 남긴 done_seq. 여기서부터 이어 세야 seq 가 겹치지 않는다."""
        try:
            with open(self.reset_state_path, "r", encoding="utf-8") as handle:
                value = json.load(handle).get("done_seq")
            return int(value) if isinstance(value, (int, float)) else 0
        except (FileNotFoundError, json.JSONDecodeError, ValueError, TypeError):
            return 0

    def _clear_reset_state(self) -> None:
        """오래된 done_seq 를 지운다.

        안 지우면 _reset_done() 이 첫 조회부터 True 를 돌려줘, 브리지가 아무 일도
        하지 않았는데 리셋이 끝난 것으로 처리된다.
        """
        try:
            with open(self.reset_state_path, "w", encoding="utf-8") as handle:
                json.dump({"done_seq": None}, handle)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to clear reset state: %s" % exc)

    def _publish_initial_poses(self) -> None:
        for ns, (x, y, yaw) in self.initial_poses.items():
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = "map"
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(x)
            msg.pose.pose.position.y = float(y)
            half = float(yaw) * 0.5
            msg.pose.pose.orientation.z = math.sin(half)
            msg.pose.pose.orientation.w = math.cos(half)
            # ★ 2026-07-31: 0.25/0.25/0.0685 → 0.01/0.01/0.005.
            # 이 값은 AMCL 에게 "이 위치를 이만큼 못 믿는다"고 알려주는 초기
            # 공분산이다. 0.25 는 사람이 RViz 로 대충 찍어줄 때의 값이고,
            # 여기서는 브리지가 로봇을 **정확히 이 좌표로 텔레포트한 직후**라
            # 불확실성이 사실상 없다. 크게 주면 파티클이 0.5 m 로 퍼진 채
            # 시작하고, 그 상태의 평균 pose 로 Nav2 가 경로를 짜서 벽 쪽으로
            # 붙어 달리다 16.9초 뒤에야 수렴했다(실측). 게다가 공분산은 로봇이
            # 움직여야 줄어들어, 출발 전에는 스스로 좋아지지 않는다.
            cov = [0.0] * 36
            cov[0] = 0.01
            cov[7] = 0.01
            cov[35] = 0.005
            msg.pose.covariance = cov
            pub = self.pose_pubs.get(ns)
            if pub is not None:
                pub.publish(msg)

    def _publish_trial_seq(self, seq: int) -> None:
        msg = Int32()
        msg.data = int(seq)
        self.trial_pub.publish(msg)
        self.get_logger().info("Trial seq %d triggered (re-plan)." % seq)

    def _stale_trial_files(self) -> list[str]:
        """직전 세션이 남긴 trial_*.json 전부(네임스페이스별).

        예전에는 trial_1 부터 세다가 **첫 결번에서 멈췄다**. 실패 회차로 중간 번호가
        비면 그 뒤 파일이 .prev 로 안 밀려 다음 실험에 옛 데이터가 섞인다.
        """
        found = []
        for ns in self.namespaces:
            found.extend(sorted(glob.glob(
                os.path.join(self.result_dir, ns, "trial_*.json"))))
        return found

    def _invalidate_stale_outputs(self) -> None:
        """직전 세션의 summary/trial 산출물을 이번 실행 것과 섞이지 않게 치운다.

        _write_summary 는 **모든 회차가 끝난 뒤에만** 호출된다. 그래서 실행이 중간에
        죽거나 멈추면 summary.json 이 직전 세션 파일 그대로 남아, 지금 실험 결과처럼
        보인다(v4_2 실측: repeat_count=3 으로 돌렸는데 2일 전 파일이 그대로 있었다).
        trial_N.json 도 날짜·시계(sim/wall)가 섞여 summary 가 뒤죽박죽이 된다.
        그래서 시작할 때 .prev 로 밀어두고, 없는 상태에서 새로 쓴다.
        """
        targets = [os.path.join(self.result_dir, "summary.json")]
        targets += self._stale_trial_files()
        # ★ 2026-08-05: latest_result.json 도 함께 민다. 이 파일이 이전 실행의
        # status("diverged"/"completed")를 물고 있으면 새 실행의 첫 tick 이 그걸 이번
        # 회차의 결과로 읽는다(_diverged_namespaces 의 mission-id 가드와 이중 방어).
        # 플래너는 미션을 시작하면 곧바로 새로 쓰므로 지워도 잃는 정보가 없다.
        for ns in self.namespaces:
            targets.append(os.path.join(self.result_dir, ns, "latest_result.json"))
        for path in targets:
            try:
                os.replace(path, path + ".prev")
            except OSError:
                pass

    # === 조건별(주문 조합별) 결과 폴더 ===

    def _init_labeled_output(self) -> None:
        """result/<주문라벨>_Result 를 잡고 이번 세션의 회차 오프셋을 정한다."""
        self._labeled_dir = ""
        self._trial_offset = 0
        self._session_dir = ""
        label = str(self.get_parameter("experiment_label").value or "").strip()
        source = "parameter"
        if not label:
            order_file = str(self.get_parameter("order_file").value or "")
            try:
                orders = load_order_list(order_file)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "Could not read the order file for labeling (%s): %s"
                    % (order_file, exc)
                )
                orders = []
            label = label_from_orders(orders)
            source = "order file %s -> %s" % (order_file, orders)
        if not label:
            self.get_logger().warning(
                "No experiment label could be determined; per-condition results are "
                "disabled for this run (result/ root output is unaffected)."
            )
            return
        self._labeled_dir = labeled_dir(self.result_dir, label)
        # 같은 조건을 여러 세션에 걸쳐 돌리면 회차 번호를 이어 붙인다(10+10 → 1..20).
        # render_kpi 는 폴더 하나의 trial 전체를 한 번에 집계하므로 그대로 누적된다.
        self._trial_offset = existing_max_trial(self._labeled_dir)
        self._session_dir = next_session_dir(self._labeled_dir)
        try:
            os.makedirs(self._session_dir, exist_ok=True)
        except OSError as exc:
            self.get_logger().warning(
                "Could not create the session directory %s: %s"
                % (self._session_dir, exc)
            )
        self.get_logger().info(
            "Per-condition results: label=%s (%s), dir=%s, session=%s, trial offset=%d"
            % (
                label,
                source,
                self._labeled_dir,
                os.path.basename(self._session_dir),
                self._trial_offset,
            )
        )

    def _mirror_trial(self, trial: int, ns: str, data: str) -> None:
        """회차 결과를 라벨 폴더에도 남긴다. 실패해도 본 저장에는 영향 없음.

        레이아웃은 result/ 루트와 동일한 <ns>/trial_N.json 이다 — render_kpi
        ._load_results 가 그 구조를 전제하므로 그대로 재사용할 수 있다.
        """
        if not self._labeled_dir:
            return
        numbered = self._trial_offset + trial
        dst_dir = os.path.join(self._labeled_dir, ns)
        dst = os.path.join(dst_dir, f"trial_{numbered}.json")
        try:
            os.makedirs(dst_dir, exist_ok=True)
            if os.path.exists(dst):
                # 오프셋 계산이 어긋난 경우다. 남아 있는 데이터를 덮지 않는다.
                self.get_logger().warning(
                    "Not overwriting an existing per-condition trial file: %s" % dst
                )
                return
            with open(dst, "w", encoding="utf-8") as handle:
                handle.write(data)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to mirror trial %d for %s: %s" % (numbered, ns, exc)
            )

    def _mirror_session_files(self) -> None:
        """이번 세션의 summary/latest 를 session_N/ 에 보관한다(회차마다 갱신)."""
        if not self._session_dir:
            return
        pairs = [(os.path.join(self.result_dir, "summary.json"), "summary.json")]
        for ns in self.namespaces:
            for name in ("latest_result.json", "latest_result.md"):
                pairs.append(
                    (os.path.join(self.result_dir, ns, name), f"{ns}_{name}")
                )
        for src, dst_name in pairs:
            try:
                if not os.path.exists(src):
                    continue
                with open(src, "r", encoding="utf-8") as handle:
                    payload = handle.read()
                with open(
                    os.path.join(self._session_dir, dst_name), "w", encoding="utf-8"
                ) as handle:
                    handle.write(payload)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "Failed to copy %s into the session directory: %s" % (src, exc)
                )

    def _save_trial(self, trial: int) -> None:
        for ns in self.namespaces:
            src = os.path.join(self.result_dir, ns, "latest_result.json")
            dst = os.path.join(self.result_dir, ns, f"trial_{trial}.json")
            try:
                with open(src, "r", encoding="utf-8") as handle:
                    data = handle.read()
                with open(dst, "w", encoding="utf-8") as handle:
                    handle.write(data)
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "Failed to save trial %d for %s: %s" % (trial, ns, exc)
                )
                continue
            self._mirror_trial(trial, ns, data)

    def _write_summary(self, partial: bool = False) -> None:
        """회차별 시간 집계 + KPI 리포트 생성.

        partial=True 는 매 회차 종료 직후의 중간 저장이다. 예전에는 마지막 회차에서만
        써서, 실행이 도중에 끊기면 완료된 회차 결과가 summary 에 전혀 남지 않았다.
        """
        # 시계 종류는 **데이터로** 판정한다. 이 값을 만든 건 runner 가 아니라 플래너이고,
        # 둘의 use_sim_time 설정이 다르다(runner=False, 플래너=True). 플래너가 sim time
        # 이면 타임스탬프가 수백 초대이고, 벽시계면 epoch(1.7e9)다.
        clock = "unknown"
        for ns in self.namespaces:
            probe = self._read_result(ns)
            stamp = None if probe is None else probe.get("updated_ros_time_sec")
            if isinstance(stamp, (int, float)):
                clock = "wall_clock" if stamp > 1e6 else "sim_time"
                break
        summary = {
            "repeat_count": self.repeat_count,
            "partial": bool(partial),
            "clock": clock,
            "namespaces": {},
            "failed_trials": list(self.failed_trials),
            # 회차별 사유와 사유별 건수. "stuck 이 몇 건이냐"를 로그를 안 뒤져도 알 수 있게.
            "failure_reasons": {str(k): v for k, v in self.failure_reasons.items()},
            "failure_counts": self._failure_counts(),
        }
        for ns in self.namespaces:
            totals = []
            for i in range(1, self.repeat_count + 1):
                path = os.path.join(self.result_dir, ns, f"trial_{i}.json")
                try:
                    with open(path, "r", encoding="utf-8") as handle:
                        d = json.load(handle)
                    t = d.get("durations", {}).get("total_time_sec")
                    if t is not None:
                        totals.append(float(t))
                except Exception:  # noqa: BLE001
                    pass
            if totals:
                mean = sum(totals) / len(totals)
                var = sum((t - mean) ** 2 for t in totals) / len(totals)
                summary["namespaces"][ns] = {
                    "trials_completed": len(totals),
                    "trials": totals,
                    "mean_total_sec": mean,
                    "std_total_sec": math.sqrt(var),
                }
        try:
            with open(
                os.path.join(self.result_dir, "summary.json"), "w", encoding="utf-8"
            ) as handle:
                json.dump(summary, handle, indent=2)
            self.get_logger().info(
                "Summary written (%s): %s"
                % ("partial" if partial else "final", summary)
            )
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to write summary: %s" % exc)
        # 세션 사본을 먼저 갱신하고(리포트가 이 summary 를 참조한다) 리포트를 만든다.
        self._mirror_session_files()
        # KPI + 간트차트 HTML 리포트. result/ 루트는 "이번 실행"만, 라벨 폴더는 그
        # 조건의 **누적 전체**를 집계한다. render_kpi 는 trial 이 2개 이상이면
        # 자동으로 반복 모드(주문별 평균·표준편차·95%CI + 평균 간트)로 전환한다.
        for target in (self.result_dir, self._labeled_dir):
            if not target:
                continue
            try:
                from amr_navigation import render_kpi

                render_kpi.main([target])
            except Exception as exc:  # noqa: BLE001
                self.get_logger().warning(
                    "KPI 리포트 생성 실패 (%s): %s" % (target, exc)
                )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ExperimentRunner()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
