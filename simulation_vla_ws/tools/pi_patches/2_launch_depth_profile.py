import pathlib, shutil, sys
p = pathlib.Path.home()/'waffle_mpx/src/turtlebot3_manipulation_bringup/launch/robot.launch.py'
s = p.read_text()
shutil.copy(p, pathlib.Path.home()/'robot.launch.py.before-depth424')
old_c = "# 2026-12-09 team I/O: colour and depth 640x360 @ 30 (aligned depth follows the colour stream)"
new_c = "# 2026-12-09 team I/O: colour 640x360 @ 30, depth/infra 424x240 @ 30; aligned depth comes out at the colour size"
old_i = "'depth_module.infra_profile': arg('camera_profile'),"
new_i = "'depth_module.infra_profile': arg('depth_profile'),"
old_d = "'depth_module.depth_profile': arg('camera_profile'),"
new_d = "'depth_module.depth_profile': arg('depth_profile'),"
old_a = "DeclareLaunchArgument('camera_profile', default_value='640,360,30'),"
new_a = old_a + "\n        DeclareLaunchArgument('depth_profile', default_value='424,240,30'),"
for o, n in ((old_c, new_c), (old_i, new_i), (old_d, new_d), (old_a, new_a)):
    assert s.count(o) == 1, o
    s = s.replace(o, n)
compile(s, str(p), 'exec')
p.write_text(s)
print('patched')
