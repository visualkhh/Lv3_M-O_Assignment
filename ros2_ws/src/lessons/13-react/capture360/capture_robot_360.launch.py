"""CAPTURE-360 (12-09, user: D435 colour 640x360@30, depth 424x240@30 fixed). Copy of overlay v2t
capture_robot.launch.py (d121beb2) with ONLY two changes: (1) capture_urdf is imported from the INSTALLED v2t
share/p3_capture_bringup/launch (this file lives in the runtime folder), (2) RealSense profiles colour 640,360,30 /
depth 424,240,30 / infra 424,240,30 (infra streams stay disabled). Everything else is byte-for-byte the original.

Capture-only bringup (isolated overlay). Same nodes/args as overlay v3 robot.launch.py hardware mode, but the
robot_description is passed through capture_urdf.transform (LIM_CAPTURE raw limits + p3_capture_hardware plugin).

Refuses to start when: offsets are not the 4 explicit saved values; frame profile / RSP topic contract missing;
the OpenCR device is held by another process (unfold must have exited). The plugin itself refuses activation when
the present arm position is outside LIM_CAPTURE raw (require_arm_inside_limits=true), without arm torque OFF.
Normal stop (Ctrl+C): wheels OFF, arm torque kept ON (keep_arm_torque_on_deactivate=true) -> then fold.
"""
import hashlib, math, os, sys, tempfile
from pathlib import Path

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

sys.path.insert(0, str(Path(share('p3_capture_bringup')) / 'launch'))   # CAPTURE-360: installed v2t capture_urdf
import capture_urdf as CU  # noqa: E402


def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    if arg('capture_frame_profile') != 'r6-logical-v2' or arg('rsp_joint_states_topic') != '/joint_states_urdf':
        raise ValueError('capture bringup requires r6-logical-v2 frame contract and /joint_states_urdf')
    raw = [arg('arm_offset_j%d' % i) for i in range(1, 5)]
    if any(v == 'UNSET' for v in raw):
        raise ValueError('explicit saved offsets required')
    offsets = [float(v) for v in raw]
    hardware = mode == 'hardware'
    if hardware:
        busy = CU.holders(arg('opencr_port'))
        if busy:
            raise RuntimeError('OpenCR port %s held by PID %s: finish r6_capture_move first' % (arg('opencr_port'), busy))
    description = Path(share('turtlebot3_manipulation_description'))
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_sim': 'false', 'use_fake_hardware': str(not hardware).lower(), 'opencr_port': arg('opencr_port'),
        'project3_cameras': 'true', **{'arm_offset_j%d' % (i + 1): repr(v) for i, v in enumerate(offsets)},
        'camera_mount_xyz': arg('camera_mount_xyz'), 'camera_mount_rpy': arg('camera_mount_rpy')}).toxml()
    model = CU.transform(model, offsets, hardware=hardware)
    eff = CU.describe(model)
    msg = 'CAPTURE_BRINGUP envelope=%s sha=%s urdf_sha256=%s effective_raw=%s' % (
        CU.ENVELOPE_ID, CU.LIMITS_SHA256, hashlib.sha256(model.encode()).hexdigest(),
        {k: [round(a, 5), round(b, 5)] for k, (a, b) in eff.items()})
    clock = {'use_sim_time': False}
    base = Path(share('turtlebot3_manipulation_bringup')) / 'config/hardware_controller_manager.yaml'
    text = base.read_text()
    enforce = arg('enforce_command_limits').lower()
    if enforce not in ('true', 'false') or text.count('enforce_command_limits: false') != 1:
        raise ValueError('installed controller yaml must contain exactly one enforce_command_limits: false')
    text = text.replace('enforce_command_limits: false', 'enforce_command_limits: %s' % enforce)
    fd, config = tempfile.mkstemp(prefix='p3_capture_cm_', suffix='.yaml'); os.write(fd, text.encode()); os.close(fd)
    msg += ' controller_yaml=%s base_sha256=%s enforce_command_limits=%s' % (
        config, hashlib.sha256(base.read_bytes()).hexdigest(), enforce)
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller']
    nodes = [
        LogInfo(msg=msg),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             remappings=[('/joint_states', '/joint_states_urdf')],
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, config], output='screen'),
    ]
    if hardware:
        controllers.append('imu_broadcaster')
    if arg('sensors').lower() == 'true':
        nodes.extend([
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                             {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')), launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera', 'align_depth.enable': 'true', 'enable_sync': 'true',
                    'config_file': "''", 'enable_infra1': 'false', 'enable_infra2': 'false',
                    'depth_module.infra_profile': '424,240,30',   # CAPTURE-360 (infra disabled; same sensor size)
                    'depth_module.depth_profile': '424,240,30', 'rgb_camera.color_profile': '640,360,30',   # CAPTURE-360
                }.items()),
        ])
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, '--param-file', config, '--activate-as-group', '--switch-timeout', '120',
                                 '--controller-ros-args',
                                 '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom -r /imu_broadcaster/imu:=/imu']))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('capture_frame_profile', default_value='UNSET'),
        DeclareLaunchArgument('rsp_joint_states_topic', default_value='UNSET'),
        *[DeclareLaunchArgument('arm_offset_j%d' % i, default_value='UNSET') for i in range(1, 5)],
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock']),
        DeclareLaunchArgument('sensors', default_value='true'),
        DeclareLaunchArgument('enforce_command_limits', default_value='true'),  # installed Pi yaml has false

        DeclareLaunchArgument('opencr_port', default_value='/dev/opencr'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/lidar'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        OpaqueFunction(function=start),
    ])
