from launch import LaunchDescription
from launch_ros.actions import Node
import os


def generate_launch_description() -> LaunchDescription:
    config_path = os.path.normpath(
        os.path.join(os.path.dirname(__file__), "..", "config", "pallet_rules.yaml")
    )
    return LaunchDescription(
        [
            Node(
                package="amr_navigation",
                executable="initial_pose_publisher",
                name="initial_pose_publisher",
                output="screen",
                parameters=[config_path],
            ),
            Node(
                package="amr_navigation",
                executable="capstone_task_planner",
                name="capstone_task_planner",
                output="screen",
                parameters=[config_path],
            )
        ]
    )
