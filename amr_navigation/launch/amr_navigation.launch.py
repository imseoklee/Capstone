from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def _capstone_root() -> str:
    """Repo root. Override with $CAPSTONE_ROOT; defaults to the one-AMR folder."""
    return os.path.expanduser(
        os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
    )


def _lift_config_dir() -> str:
    """Dir of the lift IPC json files shared with isaac_lift_bridge.py.

    Override with $CAPSTONE_LIFT_DIR; defaults to the package config dir
    inside $CAPSTONE_ROOT (self-contained, no shared-workspace dependency).
    """
    default = os.path.join(_capstone_root(), "amr_navigation", "config")
    return os.path.expanduser(os.environ.get("CAPSTONE_LIFT_DIR", default))


# 옵션 B(2인스턴스 독립): 로봇마다 플래너를 1개씩 띄운다. 각 인스턴스는 robot_namespace
# 로 자기 로봇 1대만 담당하고, 자기 target 주문을 독립 처리한다. 순서 = launch arg
# target_1/target_2 와 매칭. 주문 1개면 target_2:="" 로 두면 인스턴스2는 graceful idle.
_ROBOT_NAMESPACES = ("iw_hub_ros", "iw_hub_ros_01")


def generate_launch_description() -> LaunchDescription:
    capstone_root = _capstone_root()
    lift_dir = _lift_config_dir()
    maps_dir = os.path.join(capstone_root, "occupancy_map", "maps")

    config_path = os.path.normpath(
        os.path.join(os.path.dirname(__file__), "..", "config", "pallet_rules.yaml")
    )

    # 두 인스턴스가 공유하는 경로 오버라이드(YAML 이후 주입).
    #   - lift_state: 브리지가 유일 writer 라 단일 파일 유지.
    #   - pallet_delete / target_visual: 단일 배달만 있는 Phase 1 에선 충돌 없음(다중주문
    #     Phase 2 에서 로봇별/리스트로 확장 예정). 지금은 단일 유지.
    #   - robot_log_dir 공유: 로그 파일명이 <ns>_log 라 자동 분리.
    #   - lift_cmd_file / result_dir 은 로봇별이므로 여기에 넣지 않는다.
    shared_overrides = {
        "prim_structure_file": os.path.join(maps_dir, "Map01_prim_structure.txt"),
        "robot_structure_file": os.path.join(maps_dir, "Map01_robot_structure.txt"),
        "lift_state_file": os.path.join(lift_dir, "lift_state.json"),
        "pallet_delete_cmd_file": os.path.join(lift_dir, "pallet_delete.json"),
        "robot_log_dir": capstone_root,
        # 멀티오더: 두 인스턴스가 공유하는 주문 소스 = PalletBin_Order 파일. 파일이 비었거나
        # 없으면 비활성(단일 target_pallet). 소스 경로를 주입해 재빌드 없이 편집 반영.
        "order_file": os.path.join(
            capstone_root, "amr_navigation", "config", "PalletBin_Order"
        ),
    }

    declare_repeat = DeclareLaunchArgument(
        "repeat_count", default_value="1",
        description="반복 실험 횟수(experiment_runner). 1이면 1회=반복 안 함, N이면 N회 자동 반복.",
    )
    # 옵션 B: 로봇마다 전용 PackingStation 을 배정해 배달지 충돌을 원천 제거한다.
    # AMR1 → PackingStation_01, AMR2 → PackingStation_02. Isaac GUI 로 두 prim 을
    # 만들고 main.py 로 prim_structure.txt 를 갱신해야 _compute_packing_station_pose 가
    # 좌표를 읽는다(없으면 packing_station_x/y 단일값으로 fallback → 충돌 재발).
    packing_by_namespace = {
        "iw_hub_ros": "/Root/PackingStation_01",
        "iw_hub_ros_01": "/Root/PackingStation_02",
    }

    nodes = [
        # 초기위치 발행은 1개로 두 네임스페이스 모두 발행(NAV2_NAMESPACE_BY_ROBOT 순회).
        Node(
            package="amr_navigation",
            executable="initial_pose_publisher",
            name="initial_pose_publisher",
            output="screen",
            parameters=[config_path, shared_overrides],
        ),
    ]

    for namespace in _ROBOT_NAMESPACES:
        robot_overrides = {
            "robot_namespace": namespace,
            # 주문 소스는 PalletBin_Order 파일(shared_overrides.order_file) 하나 →
            # 두 인스턴스가 order_status.json work-stealing. 파일이 비면 planner 의
            # target_pallet 기본값으로 단일 동작.
            # 로봇별 전용 PackingStation(배달지 충돌 방지).
            "packing_station_prim": packing_by_namespace[namespace],
            # target_visual 로봇별: 브리지가 모든 파일 target 을 union 으로 highlight
            # → 다중주문 시 여러 팔레트가 동시에 노란색.
            "target_visual_cmd_file": os.path.join(lift_dir, f"target_visual_{namespace}.json"),
            # lift_cmd 는 로봇별 파일(브리지 LIFT_CMD_PATHS 와 파일명 규칙 동일).
            "lift_cmd_file": os.path.join(lift_dir, f"lift_cmd_{namespace}.json"),
            # result 는 로봇별 디렉토리로 분리(두 인스턴스가 같은 파일에 안 씀).
            "result_dir": os.path.join(capstone_root, "result", namespace),
        }
        nodes.append(
            Node(
                package="amr_navigation",
                executable="capstone_task_planner",
                name=f"capstone_task_planner_{namespace}",
                output="screen",
                parameters=[config_path, shared_overrides, robot_overrides],
            )
        )

    # Phase 4 반복 실험 coordinator. repeat_count 회 자동 반복(1이면 1회=반복 안 함).
    nodes.append(
        Node(
            package="amr_navigation",
            executable="experiment_runner",
            name="experiment_runner",
            output="screen",
            parameters=[{
                "repeat_count": ParameterValue(
                    LaunchConfiguration("repeat_count"), value_type=int
                ),
                "result_dir": os.path.join(capstone_root, "result"),
                "lift_dir": lift_dir,
                "robot_structure_file": os.path.join(
                    maps_dir, "Map01_robot_structure.txt"
                ),
            }],
        )
    )

    def _clear_order_status(context, *args, **kwargs):
        # 매 실행 이전 order_status.json 을 삭제 → 첫 플래너가 PalletBin_Order 로 fresh
        # 재생성(all idle). 이전 실행의 done 상태 잔재를 무시하고 매 실행 새로 시작.
        path = os.path.join(lift_dir, "order_status.json")
        try:
            if os.path.exists(path):
                os.remove(path)
        except OSError:
            pass
        return []

    return LaunchDescription(
        [
            declare_repeat,
            OpaqueFunction(function=_clear_order_status),
            *nodes,
        ]
    )
