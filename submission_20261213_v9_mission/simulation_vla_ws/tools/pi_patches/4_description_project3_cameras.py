import os, pathlib, shutil
home = pathlib.Path.home()
src = home/'waffle_mpx/src/turtlebot3_manipulation_description'
inst = home/'waffle_mpx/install/turtlebot3_manipulation_description/share/turtlebot3_manipulation_description'
x = src/'urdf/turtlebot3_manipulation.urdf.xacro'
shutil.copy(x, home/'turtlebot3_manipulation.urdf.xacro.before-project3-cameras')
for name, sub in (('project3_cameras.xacro', 'urdf'), ('project3_wrist.stl', 'meshes/mount'), ('project3_hardware.stl', 'meshes/mount')):
    shutil.copy(f'/tmp/{name}', src/sub/name)
    link = inst/sub/name
    if not (link.exists() or link.is_symlink()):
        if (inst/sub).is_symlink():
            pass                                   # the whole directory is linked: nothing to add
        else:
            os.symlink(src/sub/name, link)
s = x.read_text()
start = '  <xacro:include filename="d435.urdf.xacro"/>\n'
old_from = '  <xacro:sensor_d435 parent="$(arg prefix)base_link" name="$(arg prefix)camera"'
old_to = '  </link>\n\n  <xacro:include filename="$(find turtlebot3_manipulation_description)/gazebo/materials.xacro" />'
assert s.count(start) == 1 and s.count(old_from) == 1 and s.count(old_to) == 1
i, j = s.index(old_from), s.index(old_to) + len('  </link>\n')
block = s[i:j]
new = ('  <!-- project3_cameras (2026-12-09): D435 on the wrist bracket (link5) + front Pi Camera v2, fitted to the real views\n'
       '       (Lv2_M-O_Assignment simulation_vla_ws/robot-overlay). false: the old base-mounted D435. -->\n'
       '  <xacro:arg name="project3_cameras" default="false"/>\n'
       '  <xacro:unless value="$(arg project3_cameras)">\n' + block +
       '  </xacro:unless>\n'
       '  <xacro:if value="$(arg project3_cameras)">\n'
       '    <xacro:include filename="project3_cameras.xacro"/>\n'
       '    <xacro:project3_cameras prefix="$(arg prefix)" nominal="${\'$(arg use_sim)\' == \'true\' or \'$(arg use_fake_hardware)\' == \'true\'}"/>\n'
       '  </xacro:if>\n')
s = s[:i] + new + s[j:]
x.write_text(s)
l = src.parent/'turtlebot3_manipulation_bringup/launch/robot.launch.py'
shutil.copy(l, home/'robot.launch.py.before-project3-cameras')
t = l.read_text()
a = "        'camera_mount_xyz': arg('camera_mount_xyz'),\n"
assert t.count(a) == 1
t = t.replace(a, "        'project3_cameras': arg('project3_cameras'),\n" + a)
d = "        DeclareLaunchArgument('camera_mount_xyz', default_value='0.1061547 0 0.065'),\n"
assert t.count(d) == 1
t = t.replace(d, "        DeclareLaunchArgument('project3_cameras', default_value='true',\n"
                 "                              description='D435 on the wrist + front Pi camera (2026-12-09); false: old base D435'),\n" + d)
compile(t, str(l), 'exec')
l.write_text(t)
print('patched')
