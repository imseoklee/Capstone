"""반복 실험 coordinator (완전 자동, 같은 주문 N회) — v4_2 협업 버전.

협업 플래너(단일 인스턴스, 2대 협업)가 미션을 완료하면(result/latest_result.json
status=completed = 두 AMR 모두 idle 진입) 회차 결과를 저장하고, 브리지에 reset_cmd
(로봇 teleport + 팔레트 위치·가시성 복원 + lift 0)를 보낸 뒤, 초기위치를 재발행(AMCL
재측위)하고, /experiment/trial_seq 를 올려 플래너를 재plan 시킨다. N회 반복 후
summary.json(평균/표준편차)을 쓴다.

One_AMR 반복 실험 coordinator 와 방식 동일. 차이점:
  - result 가 result/latest_result.json 단일 파일(One_AMR 은 result/<ns>/ 로봇별).
  - 완료 판정 = status=="completed"(협업 = 두 AMR 모두 idle).
  - 총시간 필드 = top-level total_processing_time_sec(One_AMR 은 durations.total_time_sec).
  - reset/initialpose 는 여전히 두 네임스페이스 모두 대상.

상태머신:
  RUNNING      -- result 가 completed 될 때까지 대기
  WAIT_RESET   -- reset_cmd 발행 후 reset_state done 대기
  RELOCALIZE   -- initialpose 를 여러 번 발행 + settle 대기
  WAIT_RUNNING -- trial_seq 발행 후 result 가 다시 running 으로 바뀌면 RUNNING 복귀
  DONE         -- N회 완료, summary 기록
"""

import glob
import json
import math
import os
import shutil

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from nav2_msgs.srv import ClearEntireCostmap
from std_msgs.msg import Bool, Int32

from amr_navigation import experiment_labels
from amr_navigation.capstone_logic import (
    NAV2_NAMESPACE_BY_ROBOT,
    ROBOT_STRUCTURE_FILE,
    load_robot_specs,
)


class ExperimentRunner(Node):
    def __init__(self) -> None:
        super().__init__("experiment_runner")

        default_root = os.path.expanduser(
            os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
        )
        default_lift = os.path.expanduser(
            os.environ.get(
                "CAPSTONE_LIFT_DIR",
                os.path.join(default_root, "amr_navigation", "config"),
            )
        )
        self.declare_parameter("repeat_count", 3)
        # 조건별 결과 폴더 라벨. 빈 문자열이면 첫 회차 결과의 주문 시퀀스에서 자동 판별한다
        # (B_02 / E_K_B_H_02 …). 결과는 result/<라벨>_Result/ 에 세션을 넘어 누적된다.
        self.declare_parameter("experiment_label", "")
        self.declare_parameter("robot_structure_file", ROBOT_STRUCTURE_FILE)
        self.declare_parameter("result_dir", os.path.join(default_root, "result"))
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
        # 그러면 2회차에 NavFn 이 그 유령 장애물을 피해 경로를 짠다 — 실측(One_AMR):
        # 같은 로봇이 같은 pre_dock 까지 1회차 대각선 12.3초 vs 2회차 우회 30.3초(2.5배),
        # 그동안 cov 는 0.0012~0.0122 로 측위는 완벽했다.
        self.declare_parameter("clear_costmaps_on_reset", True)
        # 한 회차가 이 시간을 넘겨도 안 끝나면 실패로 기록하고 다음 회차로 넘어간다.
        # 없으면 RUNNING 이 무한 대기라, 30회 중 한 번만 멈춰도 나머지가 전부 날아간다
        # (실측 07-30: 측위가 끊긴 회차에서 런너가 그대로 멈춰 3회차를 못 받았다).
        # 0 이하면 비활성.
        #
        # ★ 2026-08-03: 900 → 2500. 이 값은 **wall-clock** 이다(이 노드는 use_sim_time 을
        # 받지 않는다 — amr_navigation.launch.py 주석 참고). 반면 미션 진행은 sim time 이라,
        # RTF 가 낮으면 미션이 끝나기 한참 전에 타임아웃이 먼저 터진다.
        # 실측(2026-08-03, 주문 3개 B/E/H): RTF 약 27% 에서 900 s wall 이 sim 238.9 s 에
        # 해당해, 첫 주문의 재배치(LOWERING→RETURNING) 도중에 회차가 잘렸다
        # (trials_completed=0, failed_trials=[1], 발산 가드는 0건).
        # 2500 s wall ≈ sim 675 s @RTF27% 로, 주문 3개 미션에 여유가 생긴다.
        # 근본 해결은 이 노드에도 sim time 을 쓰거나 RTF 를 올리는 것이다.
        self.declare_parameter("trial_timeout_sec", 2500.0)

        self.repeat_count = int(self.get_parameter("repeat_count").value)
        self.experiment_label = str(self.get_parameter("experiment_label").value).strip()
        # 조건별 폴더는 첫 회차가 끝난 뒤 지연 결정한다(_ensure_labeled_dir).
        # None=미결정 / ""=판별 실패로 비활성 / 그 외=경로.
        self._labeled_dir = None
        self._label_offset = 0
        self._session_dir = None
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

        self.namespaces = list(NAV2_NAMESPACE_BY_ROBOT.values())
        self.reset_cmd_path = os.path.join(self.lift_dir, "reset_cmd.json")
        self.reset_state_path = os.path.join(self.lift_dir, "reset_state.json")
        # v4_2 협업: 단일 result 파일.
        self.result_path = os.path.join(self.result_dir, "latest_result.json")

        # 초기위치(로봇별) 로드: robot_structure 좌표 + 파라미터 yaw.
        robots = load_robot_specs(self.robot_structure_file)
        self.initial_poses = {}
        for name, robot in robots.items():
            ns = NAV2_NAMESPACE_BY_ROBOT.get(name)
            if ns:
                self.initial_poses[ns] = (robot.pose.x, robot.pose.y, self.initial_yaw)

        self.trial_pub = self.create_publisher(Int32, "/experiment/trial_seq", 10)
        # 회차 중단 신호. teleport 를 걸기 **직전**에 올려 플래너가 주행을 멈추게 한다.
        # trial_seq 는 재측위 정착 이후에나 발행되므로(실측 4초 늦음) 그 사이에 플래너가
        # 옛 phase 그대로 명령을 계속 내보내 홈에서 로봇이 주행하는 문제가 있었다.
        self.abort_pub = self.create_publisher(Bool, "/experiment/abort", 10)
        # costmap 초기화 서비스(로봇 2대 × global/local = 4개).
        self.costmap_clear_clients = []
        for ns in self.namespaces:
            for scope in ("global", "local"):
                self.costmap_clear_clients.append((
                    f"/{ns}/{scope}_costmap/clear_entirely_{scope}_costmap",
                    self.create_client(
                        ClearEntireCostmap,
                        f"/{ns}/{scope}_costmap/clear_entirely_{scope}_costmap",
                    ),
                ))
        self.pose_pubs = {
            ns: self.create_publisher(
                PoseWithCovarianceStamped, f"/{ns}/initialpose", 10
            )
            for ns in self.namespaces
        }

        self.trial = 1
        # seq 는 이 노드가 뜰 때마다 0 부터 다시 세는데, 브리지의 _last_reset_seq(메모리)와
        # reset_state.json 의 done_seq(디스크)는 **플래너 재시작을 넘어 살아남는다**.
        # 그래서 플래너를 한 번이라도 재시작하면 다음 회차 리셋이 또 seq=1 이 되고,
        #   - 브리지: "seq=1 은 이미 처리함" → 아무것도 안 함(로그조차 안 남김)
        #   - 런너  : 예전 done_seq=1 을 읽고 "완료됨"으로 오판 → 그대로 다음 회차 진행
        # 이 되어 **팔레트 복원·로봇 teleport·lift0 이 통째로 누락**된다(실측:
        # reset_cmd 15:53 요청 / reset_state 15:19 그대로, 브리지 로그에 해당 리셋 흔적 0건).
        # 디스크에 남은 done_seq 위에서 이어 세고, 상태 파일은 비워 오판을 막는다.
        self.reset_seq = self._stale_done_seq()
        self._clear_reset_state()
        self._pose_pub_count = 0
        self._seq_published = False
        self._post_seq_pose_pubs = 0
        # 직전 세션이 남긴 latest_result.json 을 "이미 집계함"으로 미리 표시해 둔다.
        # 이렇게 안 하면 실행 직후 첫 tick 이 그 결과를 1회차로 세어버린다.
        self._counted_mission_id = None
        self._mark_counted()
        # 직전 세션의 summary/trial 파일을 .prev 로 밀어둔다. 안 그러면 이번 실행이
        # 중간에 끊길 때 옛 summary 가 현재 결과처럼 보인다(실측: 2일 전 파일이 남음).
        self._invalidate_stale_outputs()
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

    def _read_result(self):
        try:
            with open(self.result_path, "r", encoding="utf-8") as handle:
                return json.load(handle)
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return None

    def _is_diverged(self) -> bool:
        """플래너의 AMCL 발산 가드가 발동했는가.

        발동하면 두 로봇이 정지 상태로 남는다. 그대로 두면 trial_timeout_sec(900초)을
        다 기다려야 다음 회차로 넘어가므로, 곧바로 실패 처리하고 리셋한다.

        ★ _mission_completed 와 같은 이유로 **회차 식별**이 필요하다. latest_result.json
        은 리셋을 넘어 살아남고, 플래너는 다음 미션이 시작돼야 status 를 다시 쓴다.
        중복 제거가 없으면 한 회차가 diverged 로 끝난 뒤 이후 모든 회차가 RUNNING 첫
        tick 에 같은 값을 읽고 즉시 실패한다(실측: 회차 전환 간격이 약 6초로 5회 연속
        실패, trials_completed=0 / failed_trials=[1,2,3,4,5]).
        회차 2가 **진짜로** 발산하면 미션 2가 시작된 뒤이므로(_check_amcl_pose_guard 는
        _mission_state 를 요구) mission_start_time 이 새 값이라 정상적으로 검출된다.
        """
        d = self._read_result()
        if d is None or d.get("status") != "diverged":
            return False
        mission_id = d.get("mission_start_time")
        if mission_id is not None and mission_id == self._counted_mission_id:
            return False
        return True

    def _result_status(self):
        data = self._read_result()
        return None if data is None else data.get("status")

    def _mission_completed(self) -> bool:
        """이번 회차가 **새로** 끝났는가.

        status 만 보면 안 된다. latest_result.json 은 세션을 넘어 남아 있어서,
        - 실행 직후 첫 tick 에 직전 세션의 'completed' 를 읽고 1초 만에 "Trial 1 완료"로
          기록하고,
        - 리셋 후 플래너가 status 를 'running' 으로 되돌리기 전에 WAIT_RUNNING 의 15 s
          안전장치가 발동하면 같은 결과를 한 번 더 집계한다.
        실제로 repeat_count=3 실행에서 trials=[577.833(직전 세션), 708.428, 708.428(중복)]
        이 나왔고 실제 주행은 1회뿐이었다.

        그래서 mission_start_time 으로 **회차를 식별**해, 이미 집계한 미션은 다시 세지 않는다.
        """
        data = self._read_result()
        if data is None or data.get("status") != "completed":
            return False
        mission_id = data.get("mission_start_time")
        if mission_id is not None and mission_id == self._counted_mission_id:
            return False
        return True

    def _mark_counted(self) -> None:
        data = self._read_result()
        if data is not None:
            self._counted_mission_id = data.get("mission_start_time")

    # --- 상태머신 ---
    def _tick(self) -> None:
        if self.state == "RUNNING":
            if self._is_diverged():
                self.get_logger().warning(
                    "Trial %d: AMCL diverged. Recording it as FAILED and resetting "
                    "immediately (not waiting for the %.0f s timeout)."
                    % (self.trial, self.trial_timeout_sec)
                )
                self.failed_trials.append(self.trial)
                self._mark_counted()
                self._write_summary(partial=self.trial < self.repeat_count)
                if self.trial >= self.repeat_count:
                    self._set_state("DONE")
                    return
                self._send_reset()
                self._set_state("WAIT_RESET")
                return
            if (self.trial_timeout_sec > 0.0
                    and not self._mission_completed()
                    and self._elapsed() > self.trial_timeout_sec):
                self.get_logger().warning(
                    "Trial %d exceeded %.0f s without completing. Recording it as FAILED "
                    "and moving on to the next trial."
                    % (self.trial, self.trial_timeout_sec)
                )
                self.failed_trials.append(self.trial)
                self._mark_counted()
                self._write_summary(partial=self.trial < self.repeat_count)
                if self.trial >= self.repeat_count:
                    self._set_state("DONE")
                    return
                self._send_reset()
                self._set_state("WAIT_RESET")
                return
            if self._mission_completed():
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
            # 직후의 강제 발행일 때만 amcl_pose 를 낸다. 그래서 "initialpose 를 다 뿌린 뒤
            # trial_seq" 순서면 그 발행분이 전부 초기화에 지워지고, 이후로는 아무도
            # amcl_pose 를 만들지 않아 플래너가 "Still waiting for AMCL readiness
            # (msgs=0/1)" 에서 멈춘다. (One_AMR 실측: 회차마다 0~26 s 씩 제각각 지연,
            # 두 로봇 출발이 26 s 어긋남.)
            #
            # 해결: 재측위 → 정착 → trial_seq 라는 원래 순서를 지키되, **trial_seq 이후에도
            # initialpose 를 몇 번 더** 쏴서 카운터가 비워진 뒤의 강제 발행을 보장한다.
            # 이전 v4_2 구현은 trial_seq 를 initialpose 앞으로 옮겨 해결했으나, 그러면
            # 재측위가 정착하기 전에 플래너가 출발할 수 있어 이 방식으로 바꿨다.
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
            if not self._mission_completed():
                self._set_state("RUNNING")
            elif self._elapsed() > 15.0:
                # 안전장치: 오래 completed 로 남으면 그냥 RUNNING 진입.
                self._set_state("RUNNING")
        # DONE: no-op

    # --- 액션 ---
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
        # 직전 회차의 phase(예: reverse) 그대로 홈에서 주행한다.
        self._publish_abort()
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
            # stamp=0 = tf2 의 "가장 최근 데이터 사용". 이 노드는 벽시계로 도는데
            # Nav2/AMCL 은 sim time 이라, get_clock().now() 를 찍으면 스탬프가 sim time
            # 보다 17억 초 미래가 된다. 그러면 AMCL 이 "extrapolation into the future" 로
            # 거부하고, 그 여파로 local costmap 이 관측을 변환하지 못해 **전 셀 0 인 빈
            # costmap**이 된다(라이다·peer 장애물이 하나도 안 찍혀 회피가 전혀 안 됨).
            # initial_pose_publisher 가 이미 쓰는 방식과 동일하게 맞춘다.
            msg.header.stamp.sec = 0
            msg.header.stamp.nanosec = 0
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

    def _save_trial(self, trial: int) -> None:
        dst = os.path.join(self.result_dir, f"trial_{trial}.json")
        try:
            with open(self.result_path, "r", encoding="utf-8") as handle:
                data = handle.read()
            with open(dst, "w", encoding="utf-8") as handle:
                handle.write(data)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning(
                "Failed to save trial %d: %s" % (trial, exc)
            )
            return
        self._mirror_trial(trial, data)

    # --- 조건별 결과 폴더(result/<라벨>_Result) ------------------------------
    def _ensure_labeled_dir(self, data_text: str):
        """이번 실행의 조건별 폴더를 (한 번만) 결정한다.

        라벨은 결과 JSON 의 주문 시퀀스에서 뽑는다 — 주문 파일은 플래너 기동 시 1회만
        읽히므로 실행 중 편집돼 있으면 실제 실행과 어긋난다. 그래서 **첫 회차가 끝난
        뒤**(= 실제로 무엇을 처리했는지 확정된 뒤) 지연 결정한다.

        회차 오프셋도 이때 한 번만 고정한다. 회차마다 다시 세면 방금 넣은 파일까지
        세어 번호가 계속 밀린다.
        """
        if self._labeled_dir is not None:
            return self._labeled_dir
        label = self.experiment_label
        if not label:
            try:
                label = experiment_labels.label_from_result(json.loads(data_text))
            except (ValueError, TypeError):
                label = ""
        if not label:
            self.get_logger().warning(
                "실험 라벨을 판별하지 못해 조건별 폴더 저장을 건너뜁니다."
            )
            self._labeled_dir = ""
            return ""
        target = experiment_labels.labeled_dir(self.result_dir, label)
        self._label_offset = experiment_labels.existing_max_trial(target)
        self._session_dir = experiment_labels.next_session_dir(target)
        os.makedirs(self._session_dir, exist_ok=True)
        self._labeled_dir = target
        self.get_logger().info(
            "조건별 결과 폴더: %s (기존 %d 회차 뒤에 이어 씁니다)"
            % (target, self._label_offset)
        )
        return target

    def _mirror_trial(self, trial: int, data_text: str) -> None:
        target = self._ensure_labeled_dir(data_text)
        if not target:
            return
        dst = os.path.join(target, f"trial_{self._label_offset + trial}.json")
        if os.path.exists(dst):
            # 같은 라벨 폴더에 이미 그 번호가 있으면 덮어쓰지 않는다. 오프셋 계산이
            # 어긋난 상황이므로 조용히 망가뜨리는 것보다 남기고 알리는 편이 낫다.
            self.get_logger().warning("이미 존재해 건너뜀: %s" % dst)
            return
        try:
            with open(dst, "w", encoding="utf-8") as handle:
                handle.write(data_text)
        except OSError as exc:
            self.get_logger().warning("조건별 폴더 저장 실패(%s): %s" % (dst, exc))

    def _mirror_side_files(self) -> None:
        """세션 부속 파일을 <라벨>_Result/session_N/ 으로 복사."""
        if not self._labeled_dir or not self._session_dir:
            return
        for name in ("summary.json", "latest_result.json", "latest_result.md"):
            src = os.path.join(self.result_dir, name)
            if not os.path.exists(src):
                continue
            try:
                shutil.copy2(src, os.path.join(self._session_dir, name))
            except OSError as exc:
                self.get_logger().warning("부속 파일 복사 실패(%s): %s" % (name, exc))

    def _stale_trial_files(self) -> list[str]:
        """직전 세션이 남긴 trial_*.json 전부.

        예전에는 trial_1 부터 세다가 **첫 결번에서 멈췄다**. 실패 회차가 생겨 중간
        번호가 비면 그 뒤 파일들이 .prev 로 안 밀리고 남아, 다음 실험 결과에 옛
        데이터가 섞인다(30회에서는 실패 회차가 생길 확률이 높다).
        """
        return sorted(glob.glob(os.path.join(self.result_dir, "trial_*.json")))

    def _invalidate_stale_outputs(self) -> None:
        """직전 세션의 summary/trial 산출물을 이번 실행 것과 섞이지 않게 치운다.

        _write_summary 는 **모든 회차가 끝난 뒤에만** 호출된다. 그래서 실행이 중간에
        죽거나 멈추면 summary.json 이 직전 세션 파일 그대로 남아, 지금 실험 결과처럼
        보인다(실측: repeat_count=3 으로 돌렸는데 2일 전 `repeat_count: 1,
        trials: [532.439]` 가 그대로 있었다). trial_N.json 도 회차 수가 줄면
        옛 파일이 살아남아 summary 에 섞인다.
        그래서 시작할 때 .prev 로 밀어두고, 없는 상태에서 새로 쓴다.
        """
        for path in [os.path.join(self.result_dir, "summary.json")] + self._stale_trial_files():
            try:
                os.replace(path, path + ".prev")
            except OSError:
                pass

    def _write_summary(self, partial: bool = False) -> None:
        """회차별 시간 집계 + KPI 리포트 생성.

        partial=True 는 매 회차 종료 직후 호출되는 중간 저장이다. 예전에는 마지막
        회차에서만 써서, 실행이 도중에 끊기면 완료된 회차 결과가 summary 에 전혀
        남지 않았다. 이제 회차마다 갱신하므로 중단돼도 그때까지의 결과가 남는다.
        """
        # 회차별 전체 처리시간(total_processing_time_sec) 시계열.
        # **주의**: use_sim_time 이 켜져 있으므로 이 값은 시뮬레이션 시간이다.
        totals = []
        for i in range(1, self.repeat_count + 1):
            path = os.path.join(self.result_dir, f"trial_{i}.json")
            try:
                with open(path, "r", encoding="utf-8") as handle:
                    d = json.load(handle)
                t = d.get("total_processing_time_sec")
                if t is not None:
                    totals.append(float(t))
            except Exception:  # noqa: BLE001
                pass
        # 시계 종류는 **데이터로** 판정한다. 이 값을 만든 건 runner 가 아니라 플래너이고,
        # 둘의 use_sim_time 설정이 다르다(runner=False, 플래너=True). 플래너가 sim time
        # 이면 타임스탬프가 수백 초대이고, 벽시계면 epoch(1.7e9)다.
        clock = "unknown"
        probe = self._read_result()
        stamp = None if probe is None else probe.get("updated_ros_time_sec")
        if isinstance(stamp, (int, float)):
            clock = "wall_clock" if stamp > 1e6 else "sim_time"
        summary = {
            "repeat_count": self.repeat_count,
            "trials_completed": len(totals),
            "partial": bool(partial),
            "clock": clock,
            "trials": totals,
            "failed_trials": list(self.failed_trials),
        }
        if totals:
            mean = sum(totals) / len(totals)
            var = sum((t - mean) ** 2 for t in totals) / len(totals)
            summary["mean_total_sec"] = mean
            summary["std_total_sec"] = math.sqrt(var)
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
        # KPI + 간트차트 HTML 리포트 생성(result/kpi_report.html).
        # 조건별 폴더가 잡혀 있으면 그쪽에도 만든다 — 그쪽은 세션을 넘어 누적된
        # 회차 전부(1..30)를 대상으로 하므로 이 실행분만 담은 result/ 것과 값이 다르다.
        self._mirror_side_files()
        try:
            from amr_navigation import render_kpi

            render_kpi.main([self.result_dir])
            if self._labeled_dir:
                render_kpi.main([self._labeled_dir])
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("KPI 리포트 생성 실패: %s" % exc)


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
