import os, pathlib, shutil
home = pathlib.Path.home()
src = home/'waffle_mpx/src/turtlebot3_manipulation_bringup'
inst = home/'waffle_mpx/install/turtlebot3_manipulation_bringup/share/turtlebot3_manipulation_bringup/config'
lines = ("# 2026-12-09 team I/O over Wi-Fi: colour JPEG q95 was 113 KB/frame and reached the PC at ~2.5 Hz; q80 = 51 KB, 30 Hz.\n"
         "# 16-bit depth cannot be JPEG (the jpeg default publishes empty messages): PNG level 1 = 28 KB, 30 Hz.\n"
         "camera.color.image_raw.compressed.jpeg_quality: 80\n"
         "camera.aligned_depth_to_color.image_raw.compressed.format: png\n"
         "camera.aligned_depth_to_color.image_raw.compressed.png_level: 1\n"
         "camera.depth.image_rect_raw.compressed.format: png\n"
         "camera.depth.image_rect_raw.compressed.png_level: 1\n")
team = src/'config/d435_team.yaml'
team.write_text(lines)
stereo = src/'config/d435_stereo.yaml'
shutil.copy(stereo, home/'d435_stereo.yaml.before-transport')
if 'jpeg_quality' not in stereo.read_text():
    stereo.write_text(stereo.read_text().rstrip('\n') + '\n' + lines)
link = inst/'d435_team.yaml'
if not link.exists():
    os.symlink(team, link)
p = src/'launch/robot.launch.py'
shutil.copy(p, home/'robot.launch.py.before-transport')
s = p.read_text()
old = """if arg('stereo').lower()=='true' else "''","""
new = """if arg('stereo').lower()=='true' else str(Path(share('turtlebot3_manipulation_bringup'))/'config/d435_team.yaml'),"""
assert s.count(old) == 1
s = s.replace(old, new)
compile(s, str(p), 'exec')
p.write_text(s)
print('ok')
