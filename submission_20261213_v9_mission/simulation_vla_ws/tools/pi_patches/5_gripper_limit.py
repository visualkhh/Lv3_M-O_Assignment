import pathlib, shutil
home = pathlib.Path.home(); d = home/'waffle_mpx/src/turtlebot3_manipulation_description'
arm, ctl = d/'urdf/open_manipulator_x.urdf.xacro', d/'ros2_control/turtlebot3_manipulation_system.ros2_control.xacro'
for f in (arm, ctl): shutil.copy(f, home/(f.name + '.before-grip30'))
s = arm.read_text()
old = '<limit velocity="0.1" effort="1" lower="-0.003" upper="0.020"/>'
assert s.count(old) == 2
s = s.replace(old, '<limit velocity="0.1" effort="1" lower="-0.0055" upper="0.020"/>')
c = 'range -0.003 .. 0.020 m (team'
assert s.count(c) == 1
s = s.replace(c, 'range -0.0055 .. 0.020 m (2026-12-09: measured gap 34 mm at -0.003, 70 mm at 0.019, i.e. gap = 38.9 mm + 1.636 x q;\n  -0.0055 = 30 mm for 35 mm paper packs; the mechanical stop is near -0.0134) (was -0.003 .. 0.020; team')
arm.write_text(s)
t = ctl.read_text()
old = '        <param name="min">-0.003</param>'
assert t.count(old) == 1
ctl.write_text(t.replace(old, '        <param name="min">-0.0055</param>'))
print('ok')
