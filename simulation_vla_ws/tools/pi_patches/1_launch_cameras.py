from pathlib import Path
import shutil
p = Path.home()/'waffle_mpx/src/turtlebot3_manipulation_bringup/launch/robot.launch.py'
shutil.copy(Path.home()/'robot.launch.py.before-picam', p)
s = p.read_text()
old = """                    'depth_module.infra_profile': '640,480,30',
                    'depth_module.depth_profile': '640,480,30', 'rgb_camera.color_profile': '640,480,30',"""
new = """                    # 2026-12-09 team I/O: colour and depth 640x360 @ 30 (aligned depth follows the colour stream)
                    'depth_module.infra_profile': arg('camera_profile'),
                    'depth_module.depth_profile': arg('camera_profile'), 'rgb_camera.color_profile': arg('camera_profile'),"""
assert s.count(old) == 1, 'profile lines'
s = s.replace(old, new)
old = "    spawner = Node(package='controller_manager', executable='spawner',"
new = """    if mode == 'hardware' and arg('pi_camera').lower() == 'true':
        # Front Pi Camera v2 straight from V4L2 (camera_ros / libcamera 0.8 cannot run the Pi 4 IPA): 400x300 @ 30 fps on
        # /pi_camera/image_raw/compressed + camera_info (scripts/pi_camera_node.py, from simulation_vla_ws/tools).
        nodes.append(ExecuteProcess(cmd=['python3', str(Path(__file__).resolve().parents[1]/'scripts/pi_camera_node.py'),
                                         '--width', arg('pi_camera_width'), '--height', arg('pi_camera_height'),
                                         '--fps', arg('pi_camera_fps')], output='screen', name='pi_camera'))
""" + old
assert s.count(old) == 1, 'spawner'
s = s.replace(old, new)
old = "        OpaqueFunction(function=start),"
new = """        DeclareLaunchArgument('camera_profile', default_value='640,360,30'),
        DeclareLaunchArgument('pi_camera', default_value='true'),
        DeclareLaunchArgument('pi_camera_width', default_value='400'),
        DeclareLaunchArgument('pi_camera_height', default_value='300'),
        DeclareLaunchArgument('pi_camera_fps', default_value='30'),
""" + old
assert s.count(old) == 1, 'opaque'
s = s.replace(old, new)
p.write_text(s)
print('ok')
