"""Native ROS 2 recycling mission.

하드웨어/Nav2/MoveIt은 표준 ROS 2 스택이 담당한다. 이 launch는 미션 노드와
필요한 파라미터만 띄운다.

  ros2 launch recycling_bringup recycling.launch.py
  ros2 launch recycling_bringup recycling.launch.py detect_url:=http://127.0.0.1:8768/detect
"""

from __future__ import annotations

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description() -> LaunchDescription:
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "detect_url", default_value="http://127.0.0.1:8768/detect"
            ),
            DeclareLaunchArgument(
                "vla_url", default_value="http://127.0.0.1:8765/act"
            ),
            DeclareLaunchArgument(
                "color_topic", default_value="camera/color/image_raw"
            ),
            DeclareLaunchArgument(
                "depth_topic", default_value="camera/depth/image_rect_raw"
            ),
            DeclareLaunchArgument(
                "camera_frame", default_value="camera_color_optical_frame"
            ),
            DeclareLaunchArgument(
                "pi_topic", default_value="pi_camera/image_raw"
            ),
            DeclareLaunchArgument(
                "pi_frame", default_value="pi_camera_optical_frame"
            ),
            DeclareLaunchArgument(
                "moveit_action", default_value="/moveit/move_action"
            ),
            DeclareLaunchArgument(
                "gripper_action",
                default_value="/gripper_controller/gripper_cmd",
            ),
            Node(
                package="recycling_move_group",
                executable="recycling_move_group_node",
                name="recycling_move_group",
                output="screen",
                parameters=[
                    {
                        "moveit_action": LaunchConfiguration("moveit_action"),
                        "gripper_action": LaunchConfiguration("gripper_action"),
                    }
                ],
            ),
            Node(
                package="recycling_mission",
                executable="recycling_mission_node",
                name="recycler",
                output="screen",
                parameters=[
                    {
                        "detect_url": LaunchConfiguration("detect_url"),
                        "vla_url": LaunchConfiguration("vla_url"),
                        "color_topic": LaunchConfiguration("color_topic"),
                        "depth_topic": LaunchConfiguration("depth_topic"),
                        "camera_frame": LaunchConfiguration("camera_frame"),
                        "pi_topic": LaunchConfiguration("pi_topic"),
                        "pi_frame": LaunchConfiguration("pi_frame"),
                    }
                ],
            ),
        ]
    )
