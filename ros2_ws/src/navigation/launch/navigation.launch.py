"""Nav2 bringup 골격.

실제 파라미터·지도는 랩 장비에서 확정한다. 둘 다 인자로 넘겨야 한다.

사용 예:
    ros2 launch navigation navigation.launch.py \
        params_file:=/path/to/nav2_params.yaml \
        map:=/path/to/common_map_v1.yaml
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _require_file(label: str, path: str) -> None:
    if not path:
        raise RuntimeError(
            f"{label} is required. See navigation/config/README.md. "
            "Set it as a launch argument."
        )
    if not os.path.exists(path):
        raise RuntimeError(f"{label} does not exist: {path}")


def _include_nav2(context) -> list:
    params_file = LaunchConfiguration("params_file").perform(context)
    map_yaml = LaunchConfiguration("map").perform(context)
    _require_file("params_file", params_file)
    _require_file("map", map_yaml)

    nav2_launch = os.path.join(
        get_package_share_directory("nav2_bringup"), "launch", "bringup_launch.py"
    )
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav2_launch),
            launch_arguments={
                "map": map_yaml,
                "params_file": params_file,
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "autostart": "true",
            }.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "params_file",
                default_value="",
                description="Nav2 파라미터 YAML (랩에서 확정)",
            ),
            DeclareLaunchArgument(
                "map",
                default_value="",
                description="공통 맵 YAML (추첨된 맵 버전)",
            ),
            DeclareLaunchArgument(
                "use_sim_time",
                default_value="false",
            ),
            OpaqueFunction(function=_include_nav2),
        ]
    )
