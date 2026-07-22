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

import json
import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from std_msgs.msg import Int32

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
        self.declare_parameter("robot_structure_file", ROBOT_STRUCTURE_FILE)
        self.declare_parameter("result_dir", os.path.join(default_root, "result"))
        self.declare_parameter("lift_dir", default_lift)
        self.declare_parameter("initial_yaw", math.pi)
        self.declare_parameter("relocalize_settle_sec", 8.0)
        self.declare_parameter("initialpose_repeat", 10)

        self.repeat_count = int(self.get_parameter("repeat_count").value)
        self.robot_structure_file = str(self.get_parameter("robot_structure_file").value)
        self.result_dir = str(self.get_parameter("result_dir").value)
        self.lift_dir = str(self.get_parameter("lift_dir").value)
        self.initial_yaw = float(self.get_parameter("initial_yaw").value)
        self.settle_sec = float(self.get_parameter("relocalize_settle_sec").value)
        self.initialpose_repeat = int(self.get_parameter("initialpose_repeat").value)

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
        self.pose_pubs = {
            ns: self.create_publisher(
                PoseWithCovarianceStamped, f"/{ns}/initialpose", 10
            )
            for ns in self.namespaces
        }

        self.trial = 1
        self.reset_seq = 0
        self._pose_pub_count = 0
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

    def _result_status(self):
        try:
            with open(self.result_path, "r", encoding="utf-8") as handle:
                return json.load(handle).get("status")
        except (FileNotFoundError, json.JSONDecodeError, ValueError):
            return None

    def _mission_completed(self) -> bool:
        return self._result_status() == "completed"

    # --- 상태머신 ---
    def _tick(self) -> None:
        if self.state == "RUNNING":
            if self._mission_completed():
                self.get_logger().info("Trial %d completed." % self.trial)
                self._save_trial(self.trial)
                if self.trial >= self.repeat_count:
                    self._write_summary()
                    self.get_logger().info(
                        "All %d trials done. Experiment finished." % self.repeat_count
                    )
                    self._set_state("DONE")
                    return
                self._send_reset()
                self._set_state("WAIT_RESET")
        elif self.state == "WAIT_RESET":
            if self._reset_done() or self._elapsed() > 10.0:
                self._pose_pub_count = 0
                self._set_state("RELOCALIZE")
        elif self.state == "RELOCALIZE":
            if self._pose_pub_count < self.initialpose_repeat:
                self._publish_initial_poses()
                self._pose_pub_count += 1
            elif self._elapsed() > self.settle_sec:
                self.trial += 1
                self._publish_trial_seq(self.trial)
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
    def _send_reset(self) -> None:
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
            cov = [0.0] * 36
            cov[0] = 0.25
            cov[7] = 0.25
            cov[35] = 0.0685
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

    def _write_summary(self) -> None:
        # v4_2 협업: 회차별 전체 처리시간(total_processing_time_sec) 시계열.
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
        summary = {"repeat_count": self.repeat_count, "trials": totals}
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
            self.get_logger().info("Summary written: %s" % summary)
        except Exception as exc:  # noqa: BLE001
            self.get_logger().warning("Failed to write summary: %s" % exc)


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
