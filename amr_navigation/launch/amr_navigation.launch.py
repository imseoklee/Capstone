from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
import os


def _capstone_root() -> str:
    """Repo root. Override with $CAPSTONE_ROOT; defaults to the v4_2 folder."""
    return os.path.expanduser(
        os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capstone_version4_2")
    )


def _lift_config_dir() -> str:
    """Dir of the lift IPC json files shared with isaac_lift_bridge.py.

    Override with $CAPSTONE_LIFT_DIR; defaults to the package config dir
    inside the Jazzy Isaac Sim workspace.
    """
    return os.path.expanduser(
        os.environ.get(
            "CAPSTONE_LIFT_DIR",
            "~/IsaacSim-ros_workspaces/jazzy_ws/src/capstone/amr_navigation/config",
        )
    )


def generate_launch_description() -> LaunchDescription:
    capstone_root = _capstone_root()
    lift_dir = _lift_config_dir()
    maps_dir = os.path.join(capstone_root, "occupancy_map", "maps")

    params_file = os.path.join(
        capstone_root, "amr_navigation", "config", "pallet_rules.yaml"
    )

    # Path parameters are computed here (portable) and injected AFTER the YAML so
    # they override any stale value, without hardcoding a per-machine path in YAML.
    path_overrides = {
        "prim_structure_file": os.path.join(maps_dir, "Map01_prim_structure.txt"),
        "robot_structure_file": os.path.join(maps_dir, "Map01_robot_structure.txt"),
        "lift_cmd_file": os.path.join(lift_dir, "lift_cmd.json"),
        "lift_state_file": os.path.join(lift_dir, "lift_state.json"),
        "target_visual_cmd_file": os.path.join(lift_dir, "target_visual.json"),
        "pallet_delete_cmd_file": os.path.join(lift_dir, "pallet_delete.json"),
        "robot_log_dir": capstone_root,
        "result_dir": os.path.join(capstone_root, "result"),
        # 주문 소스 = PalletBin_Order 파일(소스 경로 → 재빌드 없이 편집 반영). 비면 단일 fallback.
        "order_file": os.path.join(
            capstone_root, "amr_navigation", "config", "PalletBin_Order"
        ),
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
        description=("조건별 결과 폴더 라벨. 비우면 첫 회차의 주문 시퀀스에서 자동 판별"
                     "(B_02 / E_K_B_H_02 …) → result/<라벨>_Result/ 에 누적 저장."),
    )
    # 회차 타임아웃(**벽시계**. experiment_runner 는 use_sim_time 을 켜지 않는다).
    # 기본 2500 s 는 RTF 27% 에서 sim 675 s ≈ 주문 3개 분량이라, 주문이 4개 이상이면
    # 정상 진행 중인 회차가 타임아웃으로 FAILED 처리된다. 주문 수에 맞춰 올려서 쓸 것.
    declare_trial_timeout = DeclareLaunchArgument(
        "trial_timeout_sec", default_value="2500.0",
        description=("회차 타임아웃(초, 벽시계). 주문 수에 비례해 늘려야 한다 — "
                     "주문 3개에 약 2500 s 가 기준선이다."),
    )

    return LaunchDescription(
        [
            declare_repeat,
            declare_amcl_diag,
            declare_experiment_label,
            declare_trial_timeout,
            # 이 노드는 /initialpose 를 header.stamp=0(=tf2 "최신 사용")으로 발행하므로
            # 벽시계로 돌아도 시간 불일치가 없다. use_sim_time 을 켜면 publish_delay_sec 등
            # 자체 타이밍만 RTF 만큼 늘어나므로 켜지 않는다.
            Node(
                package="amr_navigation",
                executable="initial_pose_publisher",
                name="initial_pose_publisher",
                output="screen",
                parameters=[params_file, path_overrides],
            ),
            # 상호 인식: 각 로봇의 local costmap(peer_obstacle_layer)에 상대 로봇을
            # PointCloud2 장애물로 주입해 Nav2 가 서로 피하게 한다(RTX 라이다가 상대
            # 로봇 메시를 못 잡는 문제 우회). 단일 노드가 두 네임스페이스 모두 처리.
            # use_sim_time 필수 — 클라우드 stamp 가 sim time 이어야 costmap 이 TF 변환 가능.
            Node(
                package="amr_navigation",
                executable="peer_obstacle_publisher",
                name="peer_obstacle_publisher",
                output="screen",
                parameters=[{"use_sim_time": True}],
            ),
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
                name="capstone_task_planner",
                output="screen",
                parameters=[params_file, path_overrides, {"use_sim_time": True}],
            ),
            # AMCL 측위 진단. 07-30 실행에서 3회차 도중 AMCL 추정 위치가 90 m/s 로 튀어
            # (로봇 최고속도 1.0 m/s) 두 로봇이 맵 밖까지 갔는데, 플래너 로그에는 최종
            # pose 만 남아 **튀기 직전 필터 상태**를 알 수 없었다. 공분산·파티클 분산·
            # 유효표본비를 CSV 로 남겨 그 선행 신호를 잡는다. rosbag 대신 파생 지표만
            # 적으므로 30회 실험에도 파일이 수십 MB 수준이다.
            # use_sim_time 필수 — 타임스탬프가 플래너 로그(sim time)와 맞아야 대조된다.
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
            ),
            # 반복 실험 coordinator. repeat_count 회 자동 반복(1이면 1회=반복 안 함).
            # use_sim_time 은 켜지 않는다 — /initialpose 스탬프는 코드에서 0(=최신 사용)으로
            # 찍어 시간 불일치를 없앴고, 이 노드의 상태머신 타이밍(리셋 대기·재측위 8초 등)은
            # 벽시계 기준으로 두는 편이 낫다(RTF 27% 에서 sim time 이면 3.7배로 늘어남).
            Node(
                package="amr_navigation",
                executable="experiment_runner",
                name="experiment_runner",
                output="screen",
                parameters=[{
                    "repeat_count": ParameterValue(
                        LaunchConfiguration("repeat_count"), value_type=int
                    ),
                    "experiment_label": ParameterValue(
                        LaunchConfiguration("experiment_label"), value_type=str
                    ),
                    "trial_timeout_sec": ParameterValue(
                        LaunchConfiguration("trial_timeout_sec"), value_type=float
                    ),
                    "result_dir": os.path.join(capstone_root, "result"),
                    "lift_dir": lift_dir,
                    "robot_structure_file": os.path.join(
                        maps_dir, "Map01_robot_structure.txt"
                    ),
                }],
            ),
        ]
    )
