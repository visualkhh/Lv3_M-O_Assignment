"""PICK-360 (12-10): pi_pick_demo.launch.py 사본, bringup = capture_robot_360, camera_fps 전달."""
"""Pi capture-only launch (isolated overlay). Same nodes as pi_all.launch.py EXCEPT:
  - bringup = p3_capture_bringup/capture_robot.launch.py (LIM_CAPTURE raw limits, enforce_command_limits=true,
    p3_capture_hardware: arm torque kept ON at stop, activation refused outside LIM_CAPTURE, port-free check);
  - no pi_pick_ik (pick path is not part of capture). pi_arm_exec capture_gate needs arm_motion_enabled:=true and
    calibration_confirmed:=true (same switches as pi_all, default false); at the capture pose its pick
    movement_gate still rejects (pose B is outside LIM_R6), so only v5-contract (side_v2) orbit commands pass.
Order (ORBIT_CAPTURE_PLAN §3): r6_capture_move unfold -> exits -> THIS launch -> orbit -> Ctrl+C once
(arm stays ON, wheels OFF) -> r6_capture_move fold. Requires orbit_profile_file/sha256 (v5 contract, overlay v2 ~/p3_capture_overlay_v2).
NOT deployed: Lv3 approval scope is local design/build/mock only.
"""
import os
import sys
from pathlib import Path
# ros2 launch loads this file by path without adding its folder to sys.path.
sys.path.insert(0, "/home/pa23/p3_capture_runtime_v13l")
from r6_launch_guard import checked_setup
from arm_frames import PROFILE

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, TimerAction, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as C
from ament_index_python.packages import get_package_share_directory

HOME = str(Path.home())
SCRIPT_DIR = "/home/pa23/p3_capture_runtime_v13l"


def script(name, *params):
    cmd = ['python3', os.path.join(SCRIPT_DIR, name)]
    if params:
        cmd += ['--ros-args'] + [x for p in params for x in ('-p', p)]
    return ExecuteProcess(cmd=cmd, cwd=HOME, output='screen', name=name.replace('.py', ''), emulate_tty=True)


def generate_launch_description():
    v3_launch = Path(get_package_share_directory('turtlebot3_manipulation_bringup')) / 'launch/robot.launch.py'
    offsets, digest = checked_setup(Path(HOME) / 'arm_poses.json', v3_launch)
    bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource('/home/pa23/p3_demo_search/demo_bringup/capture_robot_360.launch.py'),
        launch_arguments={'mode': 'hardware', 'opencr_port': C('opencr_port'), 'lidar_port': C('lidar_port'),
                          'rsp_joint_states_topic': '/joint_states_urdf', 'capture_frame_profile': PROFILE,
                          'enforce_command_limits': 'false',  # DEMO PICK
                          'camera_fps': C('camera_fps'),   # PICK-360
                          **{f'arm_offset_j{i+1}': str(value) for i, value in enumerate(offsets)}}.items())
    nodes = [
        script('joint_frames_relay.py', 'profile_sha256:="' + digest + '"'),
        script('pi_exec_cont.py', 'lin_speed:=0.08', 'ang_speed:=0.20'),
        script('pi_arm_exec.py', 'auto_home:=false', ['motion_enabled:=', C('arm_motion_enabled')], ['calibration_confirmed:=', C('calibration_confirmed')],
               ['orbit_profile_file:="', C('orbit_profile_file'), '"'], ['orbit_profile_sha256:="', C('orbit_profile_sha256'), '"']),
        # script('pi_cam_relay.py', ['width:=', C('cam_width')]),  # DEMO PICK 12-10: Pi 카메라 안 씀(사용자)
    ]
    return LaunchDescription([
        DeclareLaunchArgument('opencr_port', default_value='/dev/opencr'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/lidar'),
        DeclareLaunchArgument('orbit_profile_file'),
        DeclareLaunchArgument('orbit_profile_sha256'),
        DeclareLaunchArgument('arm_motion_enabled', default_value='false'),
        DeclareLaunchArgument('calibration_confirmed', default_value='false'),
        DeclareLaunchArgument('cam_width', default_value='320'),
        DeclareLaunchArgument('camera_fps', default_value='30', choices=['15', '30']),   # PICK-360
        DeclareLaunchArgument('delay', default_value='12.0'),
        bringup,
        TimerAction(period=C('delay'), actions=[LogInfo(msg='== capture: wheel/arm executors + camera relay ==')] + nodes),
    ])
