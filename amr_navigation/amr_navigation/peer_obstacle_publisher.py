"""상대 로봇을 Nav2 costmap 에 장애물로 주입(상호 인식).

RTX 라이다가 상대 로봇 메시를 못 잡아 서로를 costmap 장애물로 인식하지 못하는 문제를
우회한다. 각 로봇의 실시간 위치를 알고 있으므로, 이 노드가 상대 로봇의 footprint 를
PointCloud2 로 만들어 각 로봇의 costmap(peer_obstacle_layer)에 넣어준다.

위치 소스: **TF map→base_link(연속·실시간)** 를 우선 사용한다. amcl_pose 는 AMCL 업데이트
시에만(sparse) 발행돼 상대가 초기위치에 고정돼 보이는 문제가 있어, 연속으로 갱신되는
TF 를 쓴다(TF 실패 시 amcl_pose fallback). 네임스페이스별 /tf 를 각각의 tf2 Buffer 로
받아(프레임명은 unprefixed 라 로봇마다 버퍼 분리) map→base_link 를 조회한다.

핵심: 상대 로봇 점들을 '관찰 로봇의 base_link 프레임 상대좌표'로 계산해 frame_id=base_link
로 발행한다. 그러면 costmap ObstacleLayer 가 sensor origin=로봇(base_link 원점)에서
상대까지 raytrace-clear + 상대 위치 mark 하므로, 상대가 움직여도 잔상(stale trail)이 없다.
(peer_obstacle_layer 는 별도 레이어라 실제 라이다 장애물 레이어엔 영향 없음.)
"""

import math
import struct

import rclpy
import tf2_ros
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSDurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header, Int32
from tf2_msgs.msg import TFMessage

from amr_navigation.capstone_logic import NAV2_NAMESPACE_BY_ROBOT


def _yaw_from_quat(z: float, w: float) -> float:
    return math.atan2(2.0 * w * z, 1.0 - 2.0 * z * z)


class PeerObstaclePublisher(Node):
    def __init__(self) -> None:
        super().__init__("peer_obstacle_publisher")
        self.declare_parameter("publish_rate_hz", 10.0)
        self.declare_parameter("obstacle_frame", "base_link")
        self.declare_parameter("map_frame", "map")
        self.declare_parameter("base_frame", "base_link")
        # 상대 로봇 footprint 직사각형(base_link 기준, nav2 footprint 와 동일 범위).
        self.declare_parameter("footprint_x_min", -1.25)
        self.declare_parameter("footprint_x_max", 0.40)
        self.declare_parameter("footprint_y_min", -0.40)
        self.declare_parameter("footprint_y_max", 0.40)
        self.declare_parameter("point_spacing", 0.12)
        self.declare_parameter("point_z", 0.20)
        # 회차 전환에서 sim time 이 이만큼보다 더 뒤로 가면 시간 역행으로 판정한다.
        self.declare_parameter("time_jump_tolerance_sec", 1.0)

        rate = float(self.get_parameter("publish_rate_hz").value)
        self.obstacle_frame = str(self.get_parameter("obstacle_frame").value)
        self.map_frame = str(self.get_parameter("map_frame").value)
        self.base_frame = str(self.get_parameter("base_frame").value)
        self.fx0 = float(self.get_parameter("footprint_x_min").value)
        self.fx1 = float(self.get_parameter("footprint_x_max").value)
        self.fy0 = float(self.get_parameter("footprint_y_min").value)
        self.fy1 = float(self.get_parameter("footprint_y_max").value)
        self.spacing = float(self.get_parameter("point_spacing").value)
        self.point_z = float(self.get_parameter("point_z").value)
        self._time_jump_tolerance_ns = int(
            float(self.get_parameter("time_jump_tolerance_sec").value) * 1e9
        )

        self._local_pts = self._make_footprint_grid()
        self.namespaces = list(NAV2_NAMESPACE_BY_ROBOT.values())

        # 네임스페이스별 tf2 Buffer(프레임명 unprefixed 라 충돌 방지 위해 로봇마다 분리).
        self._tf_buffers: dict = {}
        self._amcl_pose: dict = {}  # fallback: ns -> (x, y, yaw)
        # 반복 실험 회차 전환에서 sim time 이 0 으로 되돌아가면, 버퍼에 남은 직전 회차
        # 데이터가 "최신"으로 잡혀 새 TF 가 전부 TF_OLD_DATA 로 거부된다. 그러면 경고가
        # 폭주할 뿐 아니라 lookup 이 직전 회차 위치를 계속 돌려줘 costmap 에 유령 장애물을
        # 심는다. 시간 역행을 감지하면 버퍼를 비운다.
        self._last_tf_stamp: dict = {}  # ns -> rclpy Time (마지막 동적 TF 스탬프)
        self._last_tick_time = None
        # tf_static 은 TRANSIENT_LOCAL 이라 버퍼를 비워도 재전달되지 않는다 → 캐시해 두고
        # clear 직후 되살린다.
        self._static_cache: dict = {}  # ns -> {child_frame_id: TransformStamped}
        self._trial_seq = 0
        static_qos = QoSProfile(depth=100)
        static_qos.durability = QoSDurabilityPolicy.TRANSIENT_LOCAL

        self._subs = []
        self._pubs = {}
        for ns in self.namespaces:
            buf = tf2_ros.Buffer(cache_time=Duration(seconds=10.0))
            self._tf_buffers[ns] = buf
            self._subs.append(
                self.create_subscription(
                    TFMessage, f"/{ns}/tf",
                    lambda msg, b=buf, n=ns: self._on_tf(msg, b, n, False), 100,
                )
            )
            self._subs.append(
                self.create_subscription(
                    TFMessage, f"/{ns}/tf_static",
                    lambda msg, b=buf, n=ns: self._on_tf(msg, b, n, True), static_qos,
                )
            )
            self._subs.append(
                self.create_subscription(
                    PoseWithCovarianceStamped, f"/{ns}/amcl_pose",
                    lambda msg, n=ns: self._on_amcl(msg, n), 10,
                )
            )
            self._pubs[ns] = self.create_publisher(
                PointCloud2, f"/{ns}/peer_obstacles", 10
            )

        # 반복 실험 coordinator 가 회차를 올리면 확실하게 한 번 더 비운다(스탬프 감지가
        # 놓치는 경우 대비).
        self._subs.append(
            self.create_subscription(
                Int32, "/experiment/trial_seq", self._on_trial_seq, 10
            )
        )

        self.create_timer(1.0 / max(rate, 1.0), self._tick)
        self.get_logger().info(
            "Peer obstacle publisher started for %s (footprint pts=%d, source=TF map->%s + amcl fallback)."
            % (self.namespaces, len(self._local_pts), self.base_frame)
        )

    def _make_footprint_grid(self):
        pts = []
        x = self.fx0
        while x <= self.fx1 + 1e-6:
            y = self.fy0
            while y <= self.fy1 + 1e-6:
                pts.append((x, y))
                y += self.spacing
            x += self.spacing
        return pts

    def _clear_buffers(self, reason: str) -> None:
        """모든 tf 버퍼를 비우고, 캐시해 둔 static 변환만 즉시 되살린다."""
        for ns, buf in self._tf_buffers.items():
            try:
                buf.clear()
            except Exception:  # noqa: BLE001
                continue
            for transform in self._static_cache.get(ns, {}).values():
                try:
                    buf.set_transform_static(transform, "peer_obstacle_publisher")
                except Exception:  # noqa: BLE001
                    continue
        self._amcl_pose.clear()
        self._last_tf_stamp.clear()
        self._last_tick_time = None
        self.get_logger().warn("Cleared peer TF buffers: %s" % reason)

    def _on_trial_seq(self, msg: Int32) -> None:
        seq = int(msg.data)
        if seq == self._trial_seq:
            return
        self._trial_seq = seq
        self._clear_buffers("experiment trial %d started" % seq)

    def _on_tf(self, msg: TFMessage, buf, ns: str, static: bool) -> None:
        if not static and msg.transforms:
            stamp = rclpy.time.Time.from_msg(msg.transforms[0].header.stamp)
            last = self._last_tf_stamp.get(ns)
            if (
                last is not None
                and stamp.nanoseconds + self._time_jump_tolerance_ns < last.nanoseconds
            ):
                self._clear_buffers(
                    "sim time went backwards on /%s/tf (%.3f s -> %.3f s)"
                    % (ns, last.nanoseconds / 1e9, stamp.nanoseconds / 1e9)
                )
            self._last_tf_stamp[ns] = stamp
        for t in msg.transforms:
            try:
                if static:
                    buf.set_transform_static(t, "peer_obstacle_publisher")
                    self._static_cache.setdefault(ns, {})[t.child_frame_id] = t
                else:
                    buf.set_transform(t, "peer_obstacle_publisher")
            except Exception:  # noqa: BLE001
                continue

    def _on_amcl(self, msg: PoseWithCovarianceStamped, ns: str) -> None:
        self._amcl_pose[ns] = (
            msg.pose.pose.position.x,
            msg.pose.pose.position.y,
            _yaw_from_quat(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w),
        )

    def _robot_pose(self, ns):
        """로봇의 map 프레임 실시간 (x, y, yaw). TF map->base_link 우선, 실패 시 amcl_pose."""
        buf = self._tf_buffers.get(ns)
        if buf is not None:
            try:
                tr = buf.lookup_transform(
                    self.map_frame, self.base_frame, rclpy.time.Time()
                )
                q = tr.transform.rotation
                return (
                    tr.transform.translation.x,
                    tr.transform.translation.y,
                    _yaw_from_quat(q.z, q.w),
                )
            except Exception:  # noqa: BLE001
                pass
        return self._amcl_pose.get(ns)

    def _tick(self) -> None:
        now = self.get_clock().now()
        # 노드 클럭(sim time)이 뒤로 갔는데 /tf 가 아직 안 들어온 경우까지 커버.
        if (
            self._last_tick_time is not None
            and now.nanoseconds + self._time_jump_tolerance_ns
            < self._last_tick_time.nanoseconds
        ):
            self._clear_buffers(
                "node clock went backwards (%.3f s -> %.3f s)"
                % (self._last_tick_time.nanoseconds / 1e9, now.nanoseconds / 1e9)
            )
        self._last_tick_time = now
        for ns in self.namespaces:
            obs = self._robot_pose(ns)
            points = []
            if obs is not None:
                ox, oy, oyaw = obs
                cos_o, sin_o = math.cos(oyaw), math.sin(oyaw)
                for other in self.namespaces:
                    if other == ns:
                        continue
                    peer = self._robot_pose(other)
                    if peer is None:
                        continue
                    px, py, pyaw = peer
                    # 상대 로봇 원점을 관찰 로봇 base_link 상대좌표로.
                    dx, dy = px - ox, py - oy
                    rel_x = cos_o * dx + sin_o * dy
                    rel_y = -sin_o * dx + cos_o * dy
                    rel_yaw = pyaw - oyaw
                    cos_r, sin_r = math.cos(rel_yaw), math.sin(rel_yaw)
                    for (lx, ly) in self._local_pts:
                        wx = rel_x + cos_r * lx - sin_r * ly
                        wy = rel_y + sin_r * lx + cos_r * ly
                        points.append((wx, wy, self.point_z))
            # 상대가 없으면 빈 클라우드 → 레이어가 mark 를 지운다.
            self._pubs[ns].publish(self._make_cloud(points, now))

    def _make_cloud(self, points, stamp) -> PointCloud2:
        header = Header()
        header.stamp = stamp.to_msg()
        header.frame_id = self.obstacle_frame
        msg = PointCloud2()
        msg.header = header
        msg.height = 1
        msg.width = len(points)
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = 12
        msg.row_step = 12 * len(points)
        msg.is_dense = True
        buf = bytearray()
        for (x, y, z) in points:
            buf += struct.pack("<fff", float(x), float(y), float(z))
        msg.data = bytes(buf)
        return msg


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PeerObstaclePublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
