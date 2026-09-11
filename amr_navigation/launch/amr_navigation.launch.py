from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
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
        # 주문 큐/회차 마크는 experiment_runner 도 회차 전환 때 지워야 하므로, 러너의
        # lift_dir 과 같은 경로를 명시 주입해 둘이 어긋나지 않게 한다.
        "order_status_file": os.path.join(lift_dir, "order_status.json"),
        "experiment_marks_file": os.path.join(lift_dir, "experiment_marks.json"),
        # 배달지는 이 접두어로 시작하는 prim 을 전부 후보로 모아 **선착순 안쪽 우선**
        # 으로 선점한다(_claim_packing_station). 두 로봇 공통 값이다.
        "packing_station_prim_prefix": "/Root/PackingStation",
    }

    declare_repeat = DeclareLaunchArgument(
        "repeat_count", default_value="1",
        description="반복 실험 횟수(experiment_runner). 1이면 1회=반복 안 함, N이면 N회 자동 반복.",
    )
    declare_amcl_diag = DeclareLaunchArgument(
        "amcl_diag", default_value="true",
        description="AMCL 측위 진단 CSV 기록(result/amcl_diagnostics.csv). false 로 끔.",
    )
    declare_experiment_label = DeclareLaunchArgument(
        "experiment_label", default_value="",
        description=(
            "조건별 결과 폴더 이름(result/<label>_Result). 비우면 PalletBin_Order 에서 "
            "자동 판별한다(예: 주문 1건 PalletBin_B_02 → B_02, 4건 → E_K_B_H_02)."
        ),
    )
    # 회차 타임아웃(**벽시계**. experiment_runner 는 use_sim_time 을 켜지 않는다).
    # 기본 2500 s 는 RTF 27% 에서 sim 675 s ≈ 주문 3개 분량이라, 주문이 4개 이상이면
    # 정상 진행 중인 회차가 타임아웃으로 FAILED 처리된다. 주문 수에 맞춰 올려서 쓸 것.
    declare_trial_timeout = DeclareLaunchArgument(
        "trial_timeout_sec", default_value="2500.0",
        description=("회차 타임아웃(초, 벽시계). 주문 수에 비례해 늘려야 한다 — "
                     "주문 3개에 약 2500 s 가 기준선이다."),
    )
    # 배달지 배정은 **선착순 안쪽 우선 동적 선점**이다(shared_overrides 의
    # packing_station_prim_prefix + 플래너의 _claim_packing_station).
    # 예전에는 여기서 로봇마다 PackingStation 을 정적 고정했는데, 도착 순서를 무시해
    # 교착이 났다 — 두 스테이션은 x 가 같고 모든 팔레트 라인이 그보다 북쪽이라,
    # 남쪽 _01 로 가려면 북쪽 _02 앞을 반드시 지나야 하기 때문이다.
    # Isaac GUI 로 PackingStation_01/_02 prim 을 만들고 main.py 로
    # prim_structure.txt 를 갱신해야 후보 목록이 잡힌다(없으면 packing_station_x/y
    # 단일값으로 fallback → 두 로봇이 같은 곳으로 몰린다).

    nodes = [
        # 초기위치 발행은 1개로 두 네임스페이스 모두 발행(NAV2_NAMESPACE_BY_ROBOT 순회).
        Node(
            package="amr_navigation",
            executable="initial_pose_publisher",
            name="initial_pose_publisher",
            output="screen",
            parameters=[config_path, shared_overrides],
        ),
        # 상호 인식: 각 로봇의 costmap(peer_obstacle_layer)에 상대 로봇을 PointCloud2
        # 장애물로 주입해 Nav2 가 서로 피하게 한다(라이다 상호 미검출 우회). 단일 노드가
        # 모든 네임스페이스 처리. use_sim_time 필수(클라우드 stamp=sim time → costmap 변환).
        Node(
            package="amr_navigation",
            executable="peer_obstacle_publisher",
            name="peer_obstacle_publisher",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
    ]

    for namespace in _ROBOT_NAMESPACES:
        robot_overrides = {
            "robot_namespace": namespace,
            # 주문 소스는 PalletBin_Order 파일(shared_overrides.order_file) 하나 →
            # 두 인스턴스가 order_status.json work-stealing. 파일이 비면 planner 의
            # target_pallet 기본값으로 단일 동작.
            # target_visual 로봇별: 브리지가 모든 파일 target 을 union 으로 highlight
            # → 다중주문 시 여러 팔레트가 동시에 노란색.
            "target_visual_cmd_file": os.path.join(lift_dir, f"target_visual_{namespace}.json"),
            # lift_cmd 는 로봇별 파일(브리지 LIFT_CMD_PATHS 와 파일명 규칙 동일).
            "lift_cmd_file": os.path.join(lift_dir, f"lift_cmd_{namespace}.json"),
            # result 는 로봇별 디렉토리로 분리(두 인스턴스가 같은 파일에 안 씀).
            "result_dir": os.path.join(capstone_root, "result", namespace),
        }
        nodes.append(
            # use_sim_time 필수 — KPI/간트가 **시뮬레이션 시간**으로 기록되어야 한다.
            # 벽시계로 재면 RTF 가 바뀔 때마다 같은 미션이 다른 숫자로 나와(실측 RTF 는
            # 0.24~0.52 로 요동하고 외부 부하에도 좌우된다) 회차·프로젝트 간 비교가
            # 불가능하다. 로봇이 빨라진 게 아니라 컴퓨터가 빨라진 것이 개선처럼 보인다.
            # 부수 효과: 플래너의 타임아웃(lift_verify_timeout_sec 등)도 sim time 기준이
            # 된다 — 이는 로봇 거동을 재는 값이므로 오히려 이쪽이 옳다. 다만 실패 감지에
            # 걸리는 **벽시계** 시간은 1/RTF 배로 늘어난다.
            Node(
                package="amr_navigation",
                executable="capstone_task_planner",
                name=f"capstone_task_planner_{namespace}",
                output="screen",
                parameters=[
                    config_path,
                    shared_overrides,
                    robot_overrides,
                    {"use_sim_time": True},
                ],
            )
        )

    # AMCL 측위 진단. 07-30 실행 3회차에서 두 로봇의 AMCL 추정 위치가 물리적으로 불가능한
    # 속도(최대 90 m/s, 로봇 최고속도 1.0 m/s)로 튀어 맵 밖까지 갔다. 플래너 로그에는 최종
    # pose 만 남아 튀기 직전 필터 상태를 알 수 없었다. 공분산·파티클 분산·유효표본비를
    # CSV 로 남겨 선행 신호를 잡는다. use_sim_time 필수(플래너 로그와 시각 대조).
    nodes.append(
        Node(
            package="amr_navigation",
            executable="amcl_diagnostics",
            name="amcl_diagnostics",
            output="screen",
            condition=IfCondition(LaunchConfiguration("amcl_diag")),
            parameters=[{
                "use_sim_time": True,
                "output_path": os.path.join(
                    capstone_root, "result", "amcl_diagnostics.csv"
                ),
            }],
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
                # 조건별 결과 폴더(result/<주문라벨>_Result)용. 플래너와 **같은**
                # 주문 파일을 넘겨 라벨을 자동 판별한다.
                "order_file": shared_overrides["order_file"],
                "experiment_label": ParameterValue(
                    LaunchConfiguration("experiment_label"), value_type=str
                ),
                "trial_timeout_sec": ParameterValue(
                    LaunchConfiguration("trial_timeout_sec"), value_type=float
                ),
            }],
        )
    )

    def _clear_order_status(context, *args, **kwargs):
        # 매 실행 이전 order_status.json / experiment_marks.json 을 삭제 → 첫 플래너가
        # PalletBin_Order 로 fresh 재생성(all idle). 이전 실행의 done 상태·회차 마크
        # 잔재를 무시하고 매 실행 새로 시작. 회차 단위 삭제는 experiment_runner 담당.
        for name in ("order_status.json", "experiment_marks.json"):
            path = os.path.join(lift_dir, name)
            try:
                if os.path.exists(path):
                    os.remove(path)
            except OSError:
                pass
        return []

    return LaunchDescription(
        [
            declare_repeat,
            declare_amcl_diag,
            declare_experiment_label,
            declare_trial_timeout,
            OpaqueFunction(function=_clear_order_status),
            *nodes,
        ]
    )
