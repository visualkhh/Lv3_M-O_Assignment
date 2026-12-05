"""Docker 분리수거 통합 테스트 launch.

기본(use_real_ai=false): 더미 카메라/검출기로 빠르게 전체 상태 전이 시험.
실제 AI(use_real_ai=true): r4 검출 HTTP + VLA HTTP를 사용한다.

    - robot_state_publisher (테스트용 최소 URDF)
    - mission_manager
    - dummy_robot (odom, joint_states, scan, arm/gripper action)
    - camera_replay (r4 샘플 color + 거리 기반 depth) [실제 AI]
    - perception/detector_client (r4 HTTP) [실제 AI]
    - dummy_camera / dummy_detector [기본]
    - vla_client (VLA HTTP → 7축) [실제 AI]
    - vla_command_filter (7축 검사)
    - approach_controller (LiDAR + visual servo, Nav2 미사용)
    - sim_manipulation (PICK/PLACE → FollowJointTrajectory)
    - sim_inspection (pick 후 검수)
    - sim_scenario (선택·3D 트리거·검증)
"""

from __future__ import annotations

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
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
    items = LaunchConfiguration("items")
    place_from_vla = LaunchConfiguration("place_from_vla")
    use_real_ai = LaunchConfiguration("use_real_ai")
    camera_image = LaunchConfiguration("camera_image")
    camera_image_dir = LaunchConfiguration("camera_image_dir")
    detector_url = LaunchConfiguration("detector_url")
    vla_url = LaunchConfiguration("vla_url")
    vla_instruction = LaunchConfiguration("vla_instruction")
    viewer = LaunchConfiguration("viewer")
    viewer_port = LaunchConfiguration("viewer_port")
    start_delay = LaunchConfiguration("start_delay_s")

    share = get_package_share_directory("project3_sim")
    urdf_path = os.path.join(share, "urdf", "dummy_waffle.urdf")
    with open(urdf_path, encoding="utf-8") as handle:
        robot_description = handle.read()
    default_image_dir = os.path.join(share, "images")

    return LaunchDescription(
        [
            DeclareLaunchArgument("scene", default_value="normal"),
            DeclareLaunchArgument("item", default_value="can"),
            DeclareLaunchArgument("auto_start", default_value="true"),
            DeclareLaunchArgument("publish_vla", default_value="true"),
            DeclareLaunchArgument("items", default_value=""),
            DeclareLaunchArgument("place_from_vla", default_value="false"),
            DeclareLaunchArgument("use_real_ai", default_value="false"),
            DeclareLaunchArgument("camera_image", default_value=""),
            DeclareLaunchArgument(
                "camera_image_dir", default_value=default_image_dir
            ),
            DeclareLaunchArgument(
                "detector_url", default_value="http://127.0.0.1:8768/detect"
            ),
            DeclareLaunchArgument(
                "vla_url", default_value="http://127.0.0.1:8765/act"
            ),
            DeclareLaunchArgument("vla_instruction", default_value=""),
            DeclareLaunchArgument("viewer", default_value="true"),
            DeclareLaunchArgument("viewer_port", default_value="8080"),
            DeclareLaunchArgument("start_delay_s", default_value="0"),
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
            # 기본: 더미 카메라/검출기
            Node(
                package="project3_sim",
                executable="dummy_camera",
                output="screen",
                condition=UnlessCondition(use_real_ai),
            ),
            Node(
                package="project3_sim",
                executable="dummy_detector",
                output="screen",
                condition=UnlessCondition(use_real_ai),
            ),
            # 실제 AI: r4 검출 + VLA
            Node(
                package="project3_sim",
                executable="camera_replay",
                output="screen",
                condition=IfCondition(use_real_ai),
                parameters=[
                    {"image_path": ParameterValue(camera_image, value_type=str)},
                    {
                        "image_dir": ParameterValue(
                            camera_image_dir, value_type=str
                        )
                    },
                ],
            ),
            Node(
                package="perception",
                executable="detector_client",
                output="screen",
                condition=IfCondition(use_real_ai),
                parameters=[
                    {
                        "detector_url": ParameterValue(
                            detector_url, value_type=str
                        )
                    }
                ],
            ),
            Node(
                package="vla_bridge",
                executable="vla_client",
                output="screen",
                condition=IfCondition(use_real_ai),
                parameters=[
                    {
                        "vla_url": ParameterValue(vla_url, value_type=str),
                        "instruction": ParameterValue(
                            vla_instruction, value_type=str
                        ),
                    }
                ],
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
                parameters=[
                    {
                        "place_from_vla": ParameterValue(
                            place_from_vla, value_type=bool
                        )
                    }
                ],
            ),
            Node(
                package="project3_sim",
                executable="sim_inspection",
                output="screen",
            ),
            Node(
                package="project3_sim",
                executable="mission_viewer",
                output="screen",
                condition=IfCondition(viewer),
                parameters=[
                    {
                        "port": ParameterValue(
                            viewer_port, value_type=int
                        ),
                        "use_real_ai": ParameterValue(
                            use_real_ai, value_type=bool
                        ),
                    }
                ],
            ),
            Node(
                package="project3_sim",
                executable="sim_scenario",
                output="screen",
                parameters=[
                    {
                        "scene": ParameterValue(scene, value_type=str),
                        "item": ParameterValue(item, value_type=str),
                        "items": ParameterValue(items, value_type=str),
                        "auto_start": ParameterValue(
                            auto_start, value_type=bool
                        ),
                        "start_delay_s": ParameterValue(
                            start_delay, value_type=float
                        ),
                        "publish_vla": ParameterValue(
                            publish_vla, value_type=bool
                        ),
                    }
                ],
            ),
        ]
    )
