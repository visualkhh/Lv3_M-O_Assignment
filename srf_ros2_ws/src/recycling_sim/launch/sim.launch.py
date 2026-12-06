"""Hardware-in-the-loop simulator for the native recycling mission."""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    share = get_package_share_directory("recycling_sim")
    urdf_path = os.path.join(share, "urdf", "turtlebot3_manipulation.urdf")
    with open(urdf_path, encoding="utf-8") as handle:
        robot_description = handle.read()

    return LaunchDescription(
        [
            DeclareLaunchArgument("detect_url", default_value="http://127.0.0.1:8768/detect"),
            DeclareLaunchArgument("vla_url", default_value="http://127.0.0.1:8765/act"),
            # 실제 detect_server.py / vla_server.py 를 쓸 때는 false 로 두고 URL 을 넘긴다.
            DeclareLaunchArgument("start_sim_ai", default_value="true"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--x", "0", "--y", "0", "--z", "0",
                           "--roll", "0", "--pitch", "0", "--yaw", "0",
                           "--frame-id", "map", "--child-frame-id", "odom"],
                output="screen",
            ),
            Node(package="recycling_sim", executable="sim_robot",
                 name="sim_robot", output="screen"),
            Node(package="recycling_sim", executable="sim_camera",
                 name="sim_camera", output="screen"),
            Node(package="recycling_sim", executable="sim_detector",
                 name="sim_detector", output="screen",
                 condition=IfCondition(LaunchConfiguration("start_sim_ai"))),
            Node(package="recycling_sim", executable="sim_vla",
                 name="sim_vla", output="screen",
                 condition=IfCondition(LaunchConfiguration("start_sim_ai"))),
            Node(package="recycling_sim", executable="sim_actions",
                 name="sim_actions", output="screen"),
            Node(
                package="recycling_mission",
                executable="recycling_mission_node",
                name="recycler",
                output="screen",
                parameters=[
                    {
                        "detect_url": LaunchConfiguration("detect_url"),
                        "vla_url": LaunchConfiguration("vla_url"),
                        # 합성 검출기는 실제 기하로 bbox 를 만들므로 실기 보정을 끈다.
                        "pi_range_gain": 1.0,
                        "pi_range_offset": 0.0,
                    }
                ],
            ),
        ]
    )
