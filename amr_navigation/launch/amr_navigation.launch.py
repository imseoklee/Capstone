from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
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

    return LaunchDescription(
        [
            declare_repeat,
            Node(
                package="amr_navigation",
                executable="initial_pose_publisher",
                name="initial_pose_publisher",
                output="screen",
                parameters=[params_file, path_overrides],
            ),
            Node(
                package="amr_navigation",
                executable="capstone_task_planner",
                name="capstone_task_planner",
                output="screen",
                parameters=[params_file, path_overrides],
            ),
            # 반복 실험 coordinator. repeat_count 회 자동 반복(1이면 1회=반복 안 함).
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
            ),
        ]
    )
