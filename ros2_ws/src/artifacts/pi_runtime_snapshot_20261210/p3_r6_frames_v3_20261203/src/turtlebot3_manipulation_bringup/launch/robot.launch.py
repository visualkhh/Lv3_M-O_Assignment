"""Start the Waffle MPX controllers and the hardware for the selected backend."""
from pathlib import Path
import math

import xacro
from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue



def frame_setup(mode,r6,frame,raw_offsets,rsp_topic):
    if not r6:return [0.]*4,'/joint_states'
    if mode=='hardware':
        if frame!='r6-logical-v2' or rsp_topic!='/joint_states_urdf':raise ValueError('hardware R6 frame contract missing')
        if any(v=='UNSET' for v in raw_offsets):raise ValueError('explicit saved hardware offsets required')
    elif frame!='nominal':raise ValueError('explicit nominal frame required for mock/Isaac')
    offsets=[float(v) if v!='UNSET' else 0. for v in raw_offsets]
    if len(offsets)!=4 or not all(math.isfinite(v) for v in offsets):raise ValueError('four finite offsets required')
    if mode!='hardware' and any(v!=0 for v in offsets):raise ValueError('nominal mock offsets must be explicit zero')
    limits=[(-.9*math.pi,.9*math.pi),(-.57*math.pi,1.12),(-.3*math.pi,.25),(-1.30,.35)]
    if any(max(lo+o,-math.pi)>=min(hi+o,math.pi) for (lo,hi),o in zip(limits,offsets)):raise ValueError('empty raw command intersection')
    return offsets,rsp_topic if mode=='hardware' else '/joint_states'

def start(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    mode = arg('mode')
    simulated = mode == 'isaac'
    offsets,rsp_topic=frame_setup(mode,arg('project3_cameras').lower()=='true',arg('capture_frame_profile'),[arg('arm_offset_j'+str(i)) for i in range(1,5)],arg('rsp_joint_states_topic'))
    description = Path(share('turtlebot3_manipulation_description'))
    model = xacro.process_file(str(description / 'urdf/turtlebot3_manipulation.urdf.xacro'), mappings={
        'use_sim': str(simulated).lower(),
        'use_fake_hardware': str(mode == 'mock').lower(),
        'opencr_port': arg('opencr_port'),
        'project3_cameras': arg('project3_cameras'),
        **{'arm_offset_j'+str(i+1):str(value) for i,value in enumerate(offsets)},
        'camera_mount_xyz': arg('camera_mount_xyz'),
        'camera_mount_rpy': arg('camera_mount_rpy'),
    }).toxml()
    clock = {'use_sim_time': simulated}
    config = str(Path(share('turtlebot3_manipulation_bringup')) / 'config/hardware_controller_manager.yaml')
    controllers = ['joint_state_broadcaster', 'diff_drive_controller', 'arm_controller', 'gripper_controller']
    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             remappings=[('/joint_states',rsp_topic)],
             parameters=[clock, {'robot_description': ParameterValue(model, value_type=str)}]),
        Node(package='controller_manager', executable='ros2_control_node', parameters=[clock, config]),
    ]
    if mode == 'hardware':
        controllers.append('imu_broadcaster')
        nodes.extend([
            Node(package='coin_d4_driver', executable='single_coin_d4_node',
                 parameters=[str(Path(share('coin_d4_driver')) / 'params/single_lidar_node.yaml'),
                             {'port': arg('lidar_port'), 'frame_id': 'base_scan'}]),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(
                str(Path(share('realsense2_camera')) / 'launch/rs_launch.py')), launch_arguments={
                    'camera_namespace': '', 'camera_name': 'camera', 'align_depth.enable': 'true', 'enable_sync': 'true',
                    'config_file': str(Path(share('turtlebot3_manipulation_bringup'))/'config/d435_stereo.yaml') if arg('stereo').lower()=='true' else "''",
                    'enable_infra1': arg('stereo'), 'enable_infra2': arg('stereo'),
                    'depth_module.infra_profile': '640,480,30',
                    'depth_module.depth_profile': '640,480,30', 'rgb_camera.color_profile': '640,480,30',
                }.items()),
        ])
    nodes.append(Node(package='controller_manager', executable='spawner',
                      arguments=[*controllers, '--param-file', config, '--activate-as-group', '--switch-timeout', '120',
                                 '--controller-ros-args',
                                 '-r /diff_drive_controller/cmd_vel:=/cmd_vel -r /diff_drive_controller/odom:=/odom -r /imu_broadcaster/imu:=/imu']))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('capture_frame_profile',default_value='UNSET'),
        DeclareLaunchArgument('rsp_joint_states_topic',default_value='UNSET'),
        DeclareLaunchArgument('arm_offset_j1',default_value='UNSET'),
        DeclareLaunchArgument('arm_offset_j2',default_value='UNSET'),
        DeclareLaunchArgument('arm_offset_j3',default_value='UNSET'),
        DeclareLaunchArgument('arm_offset_j4',default_value='UNSET'),
        DeclareLaunchArgument('mode', default_value='hardware', choices=['hardware', 'mock', 'isaac']),
        DeclareLaunchArgument('stereo', default_value='false'),
        DeclareLaunchArgument('opencr_port', default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('project3_cameras', default_value='false'),
        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),
        DeclareLaunchArgument('camera_mount_rpy', default_value='0 0 0'),
        OpaqueFunction(function=start),
    ])
