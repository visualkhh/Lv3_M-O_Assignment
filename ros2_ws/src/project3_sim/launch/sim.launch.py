"""Docker 분리수거 통합 테스트 launch.

실제 하드웨어 패키지 없이 다음을 띄운다.
    - robot_state_publisher (테스트용 최소 URDF)
    - mission_manager
    - dummy_robot (odom, joint_states, scan, arm/gripper action)
    - dummy_camera (wrist RealSense 640×360 / depth 424×240)
    - dummy_detector (손목 카메라 트래킹 프록시)
    - vla_command_filter
    - approach_controller (LiDAR + visual servo, Nav2 미사용)
    - sim_manipulation (PICK/PLACE → FollowJointTrajectory)
    - sim_inspection (pick 후 검수)
    - sim_scenario (선택·3D 트리거·검증)

실제 로봇 스택(turtlebot3_manipulation_*)과는 별개다.
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _static_tf(frame_id: str, child_frame_id: str, xyz: str) -> Node:
    x, y, z = xyz.split()
    return Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        arguments=[
            "--x",
            x,
            "--y",
            y,
            "--z",
            z,
            "--roll",
            "0",
            "--pitch",
            "0",
            "--yaw",
            "0",
            "--frame-id",
            frame_id,
            "--child-frame-id",
            child_frame_id,
        ],
    )


def generate_launch_description() -> LaunchDescription:
    scene = LaunchConfiguration("scene")
    item = LaunchConfiguration("item")
    auto_start = LaunchConfiguration("auto_start")
    publish_vla = LaunchConfiguration("publish_vla")

    urdf_path = os.path.join(
        get_package_share_directory("project3_sim"),
        "urdf",
        "dummy_waffle.urdf",
    )
    with open(urdf_path, encoding="utf-8") as handle:
        robot_description = handle.read()

    return LaunchDescription(
        [
            DeclareLaunchArgument("scene", default_value="normal"),
            DeclareLaunchArgument("item", default_value="can"),
            DeclareLaunchArgument("auto_start", default_value="true"),
            DeclareLaunchArgument("publish_vla", default_value="true"),
            _static_tf("map", "odom", "0 0 0"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="mission_manager",
                executable="mission_manager",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="dummy_robot",
                output="screen",
                parameters=[
                    {
                        "publish_rate_hz": 20.0,
                        "obstacle_distance_m": 0.0,
                    }
                ],
            ),
            Node(
                package="project3_sim",
                executable="dummy_camera",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="dummy_detector",
                output="screen",
            ),
            Node(
                package="vla_bridge",
                executable="vla_command_filter",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="approach_controller",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="sim_manipulation",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="sim_inspection",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="sim_scenario",
                output="screen",
                parameters=[
                    {
                        "scene": ParameterValue(scene, value_type=str),
                        "item": ParameterValue(item, value_type=str),
                        "auto_start": ParameterValue(
                            auto_start, value_type=bool
                        ),
                        "publish_vla": ParameterValue(
                            publish_vla, value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
