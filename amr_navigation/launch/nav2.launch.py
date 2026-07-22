"""One-AMR Nav2 + RViz launch (single command wrapper).

Unifies the One-AMR execution style: Nav2 launches with the SAME short form as
the planner (`ros2 launch amr_navigation amr_navigation.launch.py`) —

    ros2 launch amr_navigation nav2.launch.py

instead of the long `iw_hub_navigation_individual.launch.py ...` invocation.

Single robot only (namespace `iw_hub_ros`). It just includes iw_hub_navigation's
individual launch with the One-AMR defaults baked in (namespace, use_namespace,
params_file = one_amr_nav2_params.yaml, map). Do NOT switch to the multi-robot
launch: that spawns a second robot (iw_hub_ros_01) with no robot behind it.

All paths resolve from $CAPSTONE_ROOT so nothing is hardcoded. map / params_file
/ use_rviz can still be overridden on the command line.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _capstone_root() -> str:
    """Repo root. Override with $CAPSTONE_ROOT; defaults to the one-AMR folder."""
    return os.path.expanduser(
        os.environ.get("CAPSTONE_ROOT", "~/Capstone-Capston_Workspace_One_AMR")
    )


def generate_launch_description() -> LaunchDescription:
    root = _capstone_root()
    default_params = os.path.join(root, "nav2_params", "one_amr_nav2_params.yaml")
    default_map = os.path.join(root, "occupancy_map", "maps", "Map01.yaml")

    iw_hub_nav_dir = get_package_share_directory("iw_hub_navigation")
    individual_launch = os.path.join(
        iw_hub_nav_dir, "launch", "iw_hub_navigation_individual.launch.py"
    )

    declare_map = DeclareLaunchArgument("map", default_value=default_map)
    declare_params = DeclareLaunchArgument("params_file", default_value=default_params)
    declare_rviz = DeclareLaunchArgument("use_rviz", default_value="True")

    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(individual_launch),
        launch_arguments={
            "namespace": "iw_hub_ros",
            "use_namespace": "True",
            "params_file": LaunchConfiguration("params_file"),
            "map": LaunchConfiguration("map"),
            "use_rviz": LaunchConfiguration("use_rviz"),
        }.items(),
    )

    return LaunchDescription([declare_map, declare_params, declare_rviz, nav2])
