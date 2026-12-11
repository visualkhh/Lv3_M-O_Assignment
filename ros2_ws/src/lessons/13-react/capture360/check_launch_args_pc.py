#!/usr/bin/env python3
"""CAPTURE-360 PC check: run start() of the original v2t capture_robot.launch.py and of capture_robot_360.launch.py in mock
mode (nothing is launched) and print every RealSense launch argument that differs. Expected: only the three profiles.
The PC install lacks project3_cameras.xacro and has another controller yaml, so the URDF (runtime r6.urdf) and the
bringup share (a yaml with exactly one 'enforce_command_limits: false', as on the Pi) are stubbed - same stubs for both files.
    source tools/lyrical_env.bash; source artifacts/r6_capture_overlay_v2t/install/local_setup.bash
    python3 lessons/13-react/capture360/check_launch_args_pc.py
"""
import importlib.util, os, sys, tempfile
from pathlib import Path
from launch import LaunchContext
from launch.actions import IncludeLaunchDescription

R = Path(__file__).resolve().parents[3]
FAKE = Path(tempfile.mkdtemp(prefix='cap360_'))
(FAKE / 'config').mkdir()
(FAKE / 'config/hardware_controller_manager.yaml').write_text('controller_manager:\n  ros__parameters:\n    enforce_command_limits: false\n')


class D:
    def toxml(self):
        return (R / 'artifacts/pi_capture_runtime_v13l/r6.urdf').read_text()


def P(x, ctx):
    return x if isinstance(x, str) else x.perform(ctx) if hasattr(x, 'perform') else ''.join(P(y, ctx) for y in x)


res, kinds = {}, {}
for name, f in (('orig', R / 'artifacts/r6_capture_overlay_v2t/src/p3_capture_bringup/launch/capture_robot.launch.py'),
                ('360', R / 'lessons/13-react/capture360/capture_robot_360.launch.py')):
    sys.modules.pop('capture_urdf', None)
    spec = importlib.util.spec_from_file_location('m_' + name, f)
    m = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(m)
    m.xacro.process_file = lambda p, mappings=None: D()
    m.share = lambda pkg, real=m.share: str(FAKE) if pkg == 'turtlebot3_manipulation_bringup' else real(pkg)
    ctx = LaunchContext()
    ctx.launch_configurations.update(dict(
        capture_frame_profile='r6-logical-v2', rsp_joint_states_topic='/joint_states_urdf', mode='mock', sensors='true',
        enforce_command_limits='true', opencr_port='/dev/null_x', lidar_port='/dev/null_y', camera_mount_xyz='0.1061547 0 0.065',
        camera_mount_rpy='0 0 0', arm_offset_j1='0.7563', arm_offset_j2='0.0245', arm_offset_j3='0.6243', arm_offset_j4='0.0276'))
    nodes = m.start(ctx)
    kinds[name] = [type(n).__name__ for n in nodes]
    res[name] = next({P(a, ctx): P(b, ctx) for a, b in n.launch_arguments} for n in nodes if isinstance(n, IncludeLaunchDescription))
    print(name, kinds[name], 'capture_urdf =', m.CU.__file__)
diff = {k: (res['orig'].get(k), res['360'].get(k)) for k in sorted(set(res['orig']) | set(res['360'])) if res['orig'].get(k) != res['360'].get(k)}
print('same node types:', kinds['orig'] == kinds['360'])
print('differing RealSense args:', diff)
ok = kinds['orig'] == kinds['360'] and diff == {'depth_module.depth_profile': ('640,480,30', '424,240,30'),
                                                'depth_module.infra_profile': ('640,480,30', '424,240,30'),
                                                'rgb_camera.color_profile': ('640,480,30', '640,360,30')}
print('RESULT', 'PASS' if ok else 'FAIL')
sys.exit(0 if ok else 1)
