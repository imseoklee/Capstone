import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class Pose3D:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class RobotSpec:
    name: str
    prim_path: str
    pose: Pose3D


@dataclass(frozen=True)
class PalletSpec:
    name: str
    prim_path: str
    pose: Pose3D


@dataclass(frozen=True)
class PreDockProcessResult:
    blocker_name: str
    target_name: str
    approach_axis: str
    approach_sign: int
    pre_dock_pose: Pose3D
    pre_dock_yaw: float


def _default_capstone_root() -> Path:
    """Resolve the Capstone repo root without hardcoding a per-machine path.

    Priority: $CAPSTONE_ROOT env var -> nearest ancestor directory that
    contains ``occupancy_map/maps`` (works when run from the source tree,
    e.g. loaded by file path inside Isaac Sim) -> ``~/Capstone-Capston_Workspace_One_AMR``.
    """
    env_root = os.environ.get("CAPSTONE_ROOT")
    if env_root:
        return Path(env_root).expanduser()
    here = Path(__file__).resolve()
    for parent in here.parents:
        if (parent / "occupancy_map" / "maps").is_dir():
            return parent
    return Path("~/Capstone-Capston_Workspace_One_AMR").expanduser()


_CAPSTONE_ROOT = _default_capstone_root()
PRIM_STRUCTURE_FILE = str(_CAPSTONE_ROOT / "occupancy_map" / "maps" / "Map01_prim_structure.txt")
ROBOT_STRUCTURE_FILE = str(_CAPSTONE_ROOT / "occupancy_map" / "maps" / "Map01_robot_structure.txt")

ROBOT_PRIM_PATHS = (
    "/iw_hub_ROS",
    "/iw_hub_ROS_01",
)

NAV2_NAMESPACE_BY_ROBOT = {
    "iw_hub_ROS": "iw_hub_ros",
    "iw_hub_ROS_01": "iw_hub_ros_01",
}


def parse_position(raw_value: str) -> Pose3D:
    values = raw_value.strip().removeprefix("(").removesuffix(")")
    x_str, y_str, z_str = [item.strip() for item in values.split(",")]
    return Pose3D(float(x_str), float(y_str), float(z_str))


def load_top_level_pallets(structure_file: str) -> Dict[str, PalletSpec]:
    pallets: Dict[str, PalletSpec] = {}
    path = Path(structure_file)
    if not path.exists():
        return pallets

    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        prim_path, _, position_text = line.partition("| position=")
        prim_path = prim_path.strip()
        pallet_name = Path(prim_path).name
        if not pallet_name.startswith("PalletBin_"):
            continue
        if not position_text:
            continue
        pallets[pallet_name] = PalletSpec(
            name=pallet_name,
            prim_path=prim_path,
            pose=parse_position(position_text.strip()),
        )
    return pallets


def load_robot_specs(structure_file: str) -> Dict[str, RobotSpec]:
    robots: Dict[str, RobotSpec] = {}
    path = Path(structure_file)
    if not path.exists():
        return robots

    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        prim_path, _, position_text = line.partition("| position=")
        prim_path = prim_path.strip()
        robot_name = Path(prim_path).name
        if not position_text:
            continue
        robots[robot_name] = RobotSpec(
            name=robot_name,
            prim_path=prim_path,
            pose=parse_position(position_text.strip()),
        )
    return robots


def load_named_prim_pose(structure_file: str, prim_path_query: str) -> Optional[Pose3D]:
    path = Path(structure_file)
    if not path.exists():
        return None

    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        prim_path, _, position_text = line.partition("| position=")
        prim_path = prim_path.strip()
        if prim_path != prim_path_query:
            continue
        if not position_text:
            return None
        return parse_position(position_text.strip())

    return None


def load_named_prims_by_prefix(structure_file: str, prefix: str) -> Dict[str, Pose3D]:
    """prim_path 가 prefix 로 시작하는 항목을 전부 읽어 {prim_path: Pose3D} 로 준다.

    load_named_prim_pose 는 완전일치라 "/Root/PackingStation" 으로 조회하면
    "/Root/PackingStation_01" 이 절대 안 잡힌다. 배달지처럼 같은 접두어로
    여러 개가 놓이는 prim 을 목록으로 받으려면 이쪽을 쓴다.
    """
    prims: Dict[str, Pose3D] = {}
    path = Path(structure_file)
    if not path.exists():
        return prims

    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.strip()
        if not line:
            continue
        prim_path, _, position_text = line.partition("| position=")
        prim_path = prim_path.strip()
        if not prim_path.startswith(prefix):
            continue
        if not position_text:
            continue
        prims[prim_path] = parse_position(position_text.strip())
    return prims


def blocker_name_from_target(target_name: str) -> Optional[str]:
    if not target_name.endswith("_02"):
        return None
    return target_name[:-2] + "01"


def load_order_list(order_file: str) -> List[str]:
    """PalletBin_Order 파일에서 주문(target 팔레트) 목록을 순서대로 읽는다.

    `#` 주석(인라인 포함)·빈 줄 무시, 줄바꿈/콤마 모두 구분자로 허용. 파일이 없거나
    비면 빈 리스트. 순서는 파일에 적힌 그대로 보존한다(중복도 그대로).
    """
    path = Path(order_file)
    if not path.exists():
        return []
    orders: List[str] = []
    for line in path.read_text(encoding="utf-8").splitlines():
        line = line.split("#", 1)[0].strip()  # 인라인 주석 제거
        if not line:
            continue
        for token in line.split(","):
            token = token.strip()
            if token:
                orders.append(token)
    return orders


def planar_distance(pose_a: Pose3D, pose_b: Pose3D) -> float:
    return math.hypot(pose_a.x - pose_b.x, pose_a.y - pose_b.y)


# ─── footprint 기하 (근접 가드용) ────────────────────────────────────────────
# ★ 2026-08-13: v4_2 에서 이식. AMR 은 후미가 긴 비대칭 형상(-1.25 ~ +0.40)이라
# 중심간 거리로는 실제 간격을 알 수 없다. 실측(One_AMR 7주문): 중심간 1.88 m 일 때
# 몸통 사이는 0.23 m 뿐이었고, 그 상태로 두 로봇이 교착에 빠졌다.


def footprint_corners(
    x: float, y: float, yaw: float, footprint: Tuple[float, float, float, float]
) -> List[Tuple[float, float]]:
    """(x_min, x_max, y_min, y_max) 직사각형을 pose 로 회전·평행이동한 4 꼭짓점(반시계)."""
    x_min, x_max, y_min, y_max = footprint
    cos_yaw, sin_yaw = math.cos(yaw), math.sin(yaw)
    return [
        (x + cos_yaw * lx - sin_yaw * ly, y + sin_yaw * lx + cos_yaw * ly)
        for lx, ly in ((x_min, y_min), (x_max, y_min), (x_max, y_max), (x_min, y_max))
    ]


def _point_segment_distance(point, seg_a, seg_b) -> float:
    dx, dy = seg_b[0] - seg_a[0], seg_b[1] - seg_a[1]
    length_sq = dx * dx + dy * dy
    if length_sq <= 1e-12:
        return math.hypot(point[0] - seg_a[0], point[1] - seg_a[1])
    t = ((point[0] - seg_a[0]) * dx + (point[1] - seg_a[1]) * dy) / length_sq
    t = max(0.0, min(1.0, t))
    return math.hypot(point[0] - (seg_a[0] + t * dx), point[1] - (seg_a[1] + t * dy))


def _segment_distance(a1, a2, b1, b2) -> float:
    def ccw(p, q, r) -> bool:
        return (r[1] - p[1]) * (q[0] - p[0]) > (q[1] - p[1]) * (r[0] - p[0])

    if ccw(a1, b1, b2) != ccw(a2, b1, b2) and ccw(a1, a2, b1) != ccw(a1, a2, b2):
        return 0.0  # 교차
    return min(
        _point_segment_distance(a1, b1, b2),
        _point_segment_distance(a2, b1, b2),
        _point_segment_distance(b1, a1, a2),
        _point_segment_distance(b2, a1, a2),
    )


def _penetration_depth(corners_a, corners_b) -> Optional[float]:
    """SAT: 겹치면 관통 깊이(양수), 떨어져 있으면 None.

    분리축 정리 — 두 볼록 다각형은 어느 변의 법선 축에서든 투영이 안 겹치면 분리돼 있다.
    모든 축에서 겹치면 그중 **가장 얕은 겹침**이 빼내야 할 최소 거리(관통 깊이)다.
    """
    best = float("inf")
    for polygon in (corners_a, corners_b):
        count = len(polygon)
        for i in range(count):
            a, b = polygon[i], polygon[(i + 1) % count]
            axis_x, axis_y = -(b[1] - a[1]), b[0] - a[0]
            norm = math.hypot(axis_x, axis_y)
            if norm <= 1e-12:
                continue
            axis_x, axis_y = axis_x / norm, axis_y / norm
            proj_a = [p[0] * axis_x + p[1] * axis_y for p in corners_a]
            proj_b = [p[0] * axis_x + p[1] * axis_y for p in corners_b]
            overlap = min(max(proj_a), max(proj_b)) - max(min(proj_a), min(proj_b))
            if overlap <= 0.0:
                return None  # 분리축 발견
            best = min(best, overlap)
    return best


def rect_clearance(
    pose_a: Tuple[float, float, float],
    pose_b: Tuple[float, float, float],
    footprint: Tuple[float, float, float, float],
) -> float:
    """두 로봇 footprint 직사각형 사이의 **부호 있는** 간격.

    떨어져 있으면 최단거리(양수), 겹치면 관통 깊이의 음수.
    pose 는 (x, y, yaw), footprint 는 base_link 기준 (x_min, x_max, y_min, y_max).

    겹침을 0.0 으로 뭉개면 안 된다 — 근접 가드가 "이 명령이 더 가까워지는가"를 비교할 때
    이미 겹친 상태에서 현재도 0, 예측도 0 이 되어 **가장 위험한 순간에 모든 명령을
    통과시켜 버린다**. 그래서 겹칠 때는 음수로 깊이를 돌려 비교가 계속 유효하게 한다.
    """
    corners_a = footprint_corners(pose_a[0], pose_a[1], pose_a[2], footprint)
    corners_b = footprint_corners(pose_b[0], pose_b[1], pose_b[2], footprint)
    penetration = _penetration_depth(corners_a, corners_b)
    if penetration is not None:
        return -penetration
    return min(
        _segment_distance(
            corners_a[i], corners_a[(i + 1) % 4], corners_b[j], corners_b[(j + 1) % 4]
        )
        for i in range(4)
        for j in range(4)
    )


def select_closest_robot(
    robots: Dict[str, RobotSpec], target_pose: Pose3D
) -> Tuple[RobotSpec, float]:
    ranked = [
        (robot, planar_distance(robot.pose, target_pose))
        for robot in robots.values()
    ]
    ranked.sort(key=lambda item: item[1])
    return ranked[0]


def pre_dock_process_from_pair(
    blocker: PalletSpec,
    target: PalletSpec,
    pre_dock_distance: float,
    axis_tolerance: float,
) -> Optional[PreDockProcessResult]:
    same_y = abs(blocker.pose.y - target.pose.y) <= axis_tolerance
    same_x = abs(blocker.pose.x - target.pose.x) <= axis_tolerance

    if same_y and not same_x:
        if blocker.pose.x < target.pose.x:
            pre_dock_pose = Pose3D(
                blocker.pose.x - pre_dock_distance,
                blocker.pose.y,
                blocker.pose.z,
            )
            approach_sign = -1
        else:
            pre_dock_pose = Pose3D(
                blocker.pose.x + pre_dock_distance,
                blocker.pose.y,
                blocker.pose.z,
            )
            approach_sign = 1
        pre_dock_yaw = math.atan2(
            blocker.pose.y - pre_dock_pose.y,
            blocker.pose.x - pre_dock_pose.x,
        )
        return PreDockProcessResult(
            blocker_name=blocker.name,
            target_name=target.name,
            approach_axis="x",
            approach_sign=approach_sign,
            pre_dock_pose=pre_dock_pose,
            pre_dock_yaw=pre_dock_yaw,
        )

    if same_x and not same_y:
        if blocker.pose.y < target.pose.y:
            pre_dock_pose = Pose3D(
                blocker.pose.x,
                blocker.pose.y - pre_dock_distance,
                blocker.pose.z,
            )
            approach_sign = -1
        else:
            pre_dock_pose = Pose3D(
                blocker.pose.x,
                blocker.pose.y + pre_dock_distance,
                blocker.pose.z,
            )
            approach_sign = 1
        pre_dock_yaw = math.atan2(
            blocker.pose.y - pre_dock_pose.y,
            blocker.pose.x - pre_dock_pose.x,
        )
        return PreDockProcessResult(
            blocker_name=blocker.name,
            target_name=target.name,
            approach_axis="y",
            approach_sign=approach_sign,
            pre_dock_pose=pre_dock_pose,
            pre_dock_yaw=pre_dock_yaw,
        )

    return None
