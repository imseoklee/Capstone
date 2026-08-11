"""AMCL 측위 진단 기록기.

07-30 실행에서 3회차 도중 두 AMR 의 AMCL 추정 위치가 **물리적으로 불가능한 속도**로
튀었다(실측: 4.5 m 를 0.05 s 에 = 90 m/s, 로봇 최고속도는 1.0 m/s). 한 번 튄 뒤로는
회복하지 못하고 맵 밖까지 갔다. 그런데 플래너 로그에는 AMCL 이 내놓은 **최종 pose 만**
남아 있어, 튀기 직전에 필터가 이미 흔들리고 있었는지를 알 수 없었다.

이 노드는 그 판단 재료를 남긴다. rosbag 대신 **파생 지표만 CSV 로** 적는다 — 30회
실험(수 시간)이면 bag 은 수십 GB 가 되지만 이 파일은 수십 MB 다.

기록 항목 (amcl_pose 메시지마다 한 줄)
  t_sim, ns, trial, x, y, yaw
  dt, jump_m, speed_mps        직전 샘플 대비. speed 가 max_vel_x 를 넘으면 텔레포트.
  cov_xx, cov_yy, cov_yaw      공분산 대각. 필터가 자신 없어지면 먼저 커진다.
  n_particles                  AMCL 이 적응적으로 늘린 파티클 수(불확실할수록 증가)
  spread_x, spread_y           가중 파티클 표준편차 = 실제 분산 정도
  ess_ratio                    유효표본비 = 1/(N·Σw²). **실측 결과 항상 1.0 이라 무용**
                               — nav2 AMCL 은 리샘플링으로 균등화된 가중치를 발행하므로
                               published weights 에는 쏠림이 남지 않는다. 열은 남겨두되
                               판단은 spread_x/y 로 한다.
  flag                         TELEPORT / COV_SPIKE / SPREAD_WIDE / (빈칸)

07-31 실측 기준선(정상 주행, 시작 40초 제외):
  cov        중앙 0.008 / 95% 0.021 / 최대 0.035   (시작 직후엔 0.255 까지 정상)
  particles  중앙 501   / 95% 1545  / 최대 2000    (상한을 정상적으로 자주 친다)
  spread     중앙 0.07  / 90% 0.12  / 최대 0.50 m
  speed      중앙 0.27  / 95% 0.94  / 최대 1.51 m/s
어제 발산 시 speed 는 3.27 / 8.62 / 9.09 / 90.4 m/s 였다. 임계는 이 사이에 둔다.

플래그가 걸린 줄은 로그로도 즉시 경고를 낸다. 사후에 CSV 를 열면 "튀기 몇 초 전부터
cov / particles / spread 가 움직였는가"를 볼 수 있다.

launch 인자 `amcl_diag:=false` 로 끌 수 있다.
"""

import math
import os

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Int32

import tf2_ros
from rclpy.qos import QoSDurabilityPolicy, QoSProfile, QoSReliabilityPolicy
from tf2_msgs.msg import TFMessage

try:  # nav2_msgs 가 없거나 버전이 다르면 파티클 지표만 건너뛴다.
    from nav2_msgs.msg import ParticleCloud
except ImportError:  # pragma: no cover
    ParticleCloud = None


def _yaw_from_quat(q) -> float:
    return math.atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z),
    )


class AmclDiagnostics(Node):
    HEADER = (
        "t_sim,ns,trial,x,y,yaw,dt,jump_m,speed_mps,"
        "cov_xx,cov_yy,cov_yaw,n_particles,spread_x,spread_y,ess_ratio,"
        "map_odom_x,map_odom_y,map_odom_yaw,flag\n"
    )

    def __init__(self) -> None:
        super().__init__("amcl_diagnostics")

        default_root = os.path.expanduser(
            os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
        )
        self.declare_parameter("namespaces", ["iw_hub_ros", "iw_hub_ros_01"])
        self.declare_parameter(
            "output_path", os.path.join(default_root, "result", "amcl_diagnostics.csv")
        )
        # 07-31 실측 재교정: 정상 주행에서도 AMCL pose 델타가 **1.51 m/s** 까지 나온다
        # (실제 주행속도 + 필터 보정량이 합쳐지기 때문. max_vel_x=1.0 보다 큼).
        # 1.5 로 두면 정상 주행이 TELEPORT 로 오탐된다. 어제 실제 발산은 3.27/8.62/9.09/
        # 90.4 m/s 였으므로 2.5 면 오탐 없이 잡힌다.
        self.declare_parameter("teleport_speed_mps", 2.5)
        # 공분산 대각이 이 값을 넘으면 필터가 위치를 확신하지 못하는 상태.
        self.declare_parameter("cov_warn", 0.5)
        # 유효표본비: **실측 결과 항상 정확히 1.0** 이었다. nav2 AMCL 은 리샘플링 뒤의
        # 균등화된 가중치를 발행하므로 published weights 로는 쏠림을 볼 수 없다.
        # 지표로서 무용하므로 기본 0.0(=플래그 비활성)으로 둔다. 열은 계속 기록해
        # 혹시 다른 상황에서 값이 변하는지 확인할 수 있게 남긴다.
        self.declare_parameter("ess_warn", 0.0)
        # 파티클의 실제 공간 분산(m). 정상 주행 중앙 0.07, 90% 0.12, 최대 0.50.
        # 쏠림/분산 판단은 ess 대신 이 값으로 한다.
        self.declare_parameter("spread_warn", 0.40)
        self.declare_parameter("warn_throttle_sec", 2.0)

        self.namespaces = [str(n) for n in self.get_parameter("namespaces").value]
        self.output_path = str(self.get_parameter("output_path").value)
        self.teleport_speed = float(self.get_parameter("teleport_speed_mps").value)
        self.cov_warn = float(self.get_parameter("cov_warn").value)
        self.ess_warn = float(self.get_parameter("ess_warn").value)
        self.spread_warn = float(self.get_parameter("spread_warn").value)
        self.warn_throttle = float(self.get_parameter("warn_throttle_sec").value)

        directory = os.path.dirname(self.output_path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        # 이어붙이지 않고 새로 쓴다. 직전 실행분은 .prev 로 밀어 둔다.
        try:
            if os.path.exists(self.output_path):
                os.replace(self.output_path, self.output_path + ".prev")
        except OSError:
            pass
        self._handle = open(self.output_path, "w", encoding="utf-8")
        self._handle.write(self.HEADER)
        self._handle.flush()

        # map→odom 변환. AMCL 이 오도메트리를 지도에 맞추려고 만든 '보정량'이다.
        # 소프트 리셋은 로봇을 15 m 순간이동시키지만 오도메트리는 초기화하지 않으므로,
        # 리셋 직후 이 값이 비정상적으로 커질 수 있다. 겉보기 cov 는 작은데 기준 자체가
        # 틀어진 상태를 잡아내는 유일한 지표다(cov 는 '얼마나 흩어졌나'만 말한다).
        # ★ 네임스페이스별 버퍼. TransformListener 는 기본 /tf 를 구독하는데, Nav2
        # 멀티로봇 런치는 /tf 를 <ns>/tf 로 리매핑한다. 한 노드가 두 네임스페이스를
        # 모두 다루므로 토픽 리매핑을 쓸 수 없어, <ns>/tf 를 직접 구독해 버퍼를 채운다.
        # (이전 구현은 리스너 하나로 lookup 해 항상 identity=0.000 이 기록됐고,
        #  그게 '정상값'처럼 보여 오독을 유발했다.)
        self._tf_buffers = {ns: tf2_ros.Buffer() for ns in self.namespaces}
        self._trial = 0
        self._last_pose = {}       # ns -> (t, x, y)
        self._cloud = {}           # ns -> (n, spread_x, spread_y, ess_ratio)
        self._last_warn = {}       # ns -> t

        self.create_subscription(Int32, "/experiment/trial_seq", self._on_trial, 10)
        for ns in self.namespaces:
            self.create_subscription(
                PoseWithCovarianceStamped,
                f"/{ns}/amcl_pose",
                lambda msg, n=ns: self._on_pose(n, msg),
                10,
            )
            self.create_subscription(
                TFMessage, f"/{ns}/tf",
                lambda msg, n=ns: self._on_tf(n, msg, False), 100,
            )
            self.create_subscription(
                TFMessage, f"/{ns}/tf_static",
                lambda msg, n=ns: self._on_tf(n, msg, True),
                QoSProfile(
                    depth=100,
                    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
                    reliability=QoSReliabilityPolicy.RELIABLE,
                ),
            )
            if ParticleCloud is not None:
                # AMCL 은 particle_cloud 를 SensorDataQoS(best effort)로 낸다.
                # 기본 reliable 구독으로는 매칭되지 않아 한 건도 못 받는다.
                self.create_subscription(
                    ParticleCloud,
                    f"/{ns}/particle_cloud",
                    lambda msg, n=ns: self._on_cloud(n, msg),
                    qos_profile_sensor_data,
                )

        self.get_logger().info(
            "AMCL diagnostics recording to %s (namespaces=%s, teleport>%.1f m/s, "
            "particle_cloud=%s)"
            % (
                self.output_path,
                self.namespaces,
                self.teleport_speed,
                "on" if ParticleCloud is not None else "unavailable",
            )
        )

    # ------------------------------------------------------------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds / 1e9

    def _on_tf(self, ns: str, msg, static: bool) -> None:
        buf = self._tf_buffers.get(ns)
        if buf is None:
            return
        for tr in msg.transforms:
            try:
                if static:
                    buf.set_transform_static(tr, "amcl_diagnostics")
                else:
                    buf.set_transform(tr, "amcl_diagnostics")
            except Exception:  # noqa: BLE001
                continue

    def _map_odom(self, ns: str):
        """(x, y, yaw) of map→odom for this namespace, or None.

        AMCL 이 오도메트리를 지도에 맞추려고 만든 보정량. cov 가 작아도 이 값이 크면
        "확신하지만 기준이 틀어진" 상태다 — cov 만으로는 구분할 수 없다.
        """
        buf = self._tf_buffers.get(ns)
        if buf is None:
            return None
        try:
            tr = buf.lookup_transform("map", "odom", rclpy.time.Time())
        except Exception:  # noqa: BLE001
            return None
        t = tr.transform.translation
        return (t.x, t.y, _yaw_from_quat(tr.transform.rotation))

    def _on_trial(self, msg) -> None:
        self._trial = int(msg.data)
        # 회차가 바뀌면 텔레포트 판정 기준을 리셋한다. 리셋 시 로봇이 실제로 순간이동
        # 하므로, 그걸 발산으로 오기록하면 안 된다.
        self._last_pose.clear()
        self.get_logger().info("AMCL diagnostics: trial_seq=%d" % self._trial)

    def _on_cloud(self, ns: str, msg) -> None:
        particles = msg.particles
        n = len(particles)
        if n == 0:
            return
        wsum = 0.0
        for p in particles:
            wsum += p.weight
        if wsum <= 0.0:
            # 가중치가 없으면 균등 가중으로 분산만 계산한다.
            weights = [1.0 / n] * n
        else:
            weights = [p.weight / wsum for p in particles]
        mx = my = 0.0
        for p, w in zip(particles, weights):
            mx += w * p.pose.position.x
            my += w * p.pose.position.y
        vx = vy = 0.0
        w2 = 0.0
        for p, w in zip(particles, weights):
            dx = p.pose.position.x - mx
            dy = p.pose.position.y - my
            vx += w * dx * dx
            vy += w * dy * dy
            w2 += w * w
        # 유효표본비: 모든 파티클 가중치가 같으면 1.0, 하나에 몰리면 1/n 에 수렴.
        ess_ratio = (1.0 / w2) / n if w2 > 0 else 0.0
        self._cloud[ns] = (n, math.sqrt(vx), math.sqrt(vy), ess_ratio)

    def _on_pose(self, ns: str, msg) -> None:
        t = self._now()
        p = msg.pose.pose.position
        yaw = _yaw_from_quat(msg.pose.pose.orientation)
        cov = msg.pose.covariance
        cov_xx, cov_yy, cov_yaw = cov[0], cov[7], cov[35]

        dt = jump = speed = None
        prev = self._last_pose.get(ns)
        if prev is not None:
            dt = t - prev[0]
            jump = math.hypot(p.x - prev[1], p.y - prev[2])
            speed = (jump / dt) if dt > 1e-6 else None
        self._last_pose[ns] = (t, p.x, p.y)

        n, sx, sy, ess = self._cloud.get(ns, (None, None, None, None))

        flags = []
        if speed is not None and speed > self.teleport_speed:
            flags.append("TELEPORT")
        if max(cov_xx, cov_yy) > self.cov_warn:
            flags.append("COV_SPIKE")
        if self.ess_warn > 0.0 and ess is not None and ess < self.ess_warn:
            flags.append("ESS_LOW")
        if sx is not None and max(sx, sy) > self.spread_warn:
            flags.append("SPREAD_WIDE")
        flag = "|".join(flags)

        def fmt(v, nd=4):
            return "" if v is None else f"{v:.{nd}f}"

        mo = self._map_odom(ns)
        mo_s = ",," if mo is None else f"{mo[0]:.4f},{mo[1]:.4f},{mo[2]:.4f}"
        if mo is None:
            mo_s = ",,"
        self._handle.write(
            f"{t:.3f},{ns},{self._trial},{p.x:.4f},{p.y:.4f},{yaw:.4f},"
            f"{fmt(dt,3)},{fmt(jump)},{fmt(speed,3)},"
            f"{cov_xx:.5f},{cov_yy:.5f},{cov_yaw:.5f},"
            f"{'' if n is None else n},{fmt(sx)},{fmt(sy)},{fmt(ess)},"
            f"{mo_s},{flag}\n"
        )
        self._handle.flush()

        if flag:
            last = self._last_warn.get(ns)
            if last is None or (t - last) >= self.warn_throttle:
                self._last_warn[ns] = t
                self.get_logger().warning(
                    "[%s] %s at t=%.2f: pos=(%.3f, %.3f) jump=%s m speed=%s m/s "
                    "cov=(%.4f, %.4f) particles=%s ess=%s"
                    % (
                        ns, flag, t, p.x, p.y, fmt(jump, 3), fmt(speed, 2),
                        cov_xx, cov_yy,
                        "-" if n is None else n,
                        fmt(ess, 3),
                    )
                )

    def destroy_node(self) -> bool:
        try:
            self._handle.close()
        except Exception:  # noqa: BLE001
            pass
        return super().destroy_node()


def main(args=None) -> None:
    rclpy.init(args=args)
    node = AmclDiagnostics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
