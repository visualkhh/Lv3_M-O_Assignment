#!/usr/bin/env python3
"""CAPTURE-360 tests (PC, no ROS needed):  python3 lessons/13-react/capture360/test_capture360.py
1-3  each new launch/start file = its reviewed original with ONLY the stated lines changed (diff whitelist)
4    the RealSense arguments of capture_robot_360 are exactly colour 640,360,30 / depth 424,240,30 / infra 424,240,30
5-8  check_cam_360.judge: fixed settings pass; 640x480 colour, 640x480 depth, missing stream, K off by > .5 px fail; low rate warns only
9    SHA256SUMS lists the 8 shipped files and matches them
10   camera_scale accepts the factory 640x360 K (s .75) and refuses 424x240 as a colour size
11   orbit_auto_roi.grip_box moves the 640x480 gripper box to 640x360 by x' = .75x + 80 (+ principal point shift)
"""
import ast
import difflib
import hashlib
import sys
sys.dont_write_bytecode = True
from pathlib import Path

H = Path(__file__).resolve().parent
L = H.parent
R = L.parents[1]
sys.path.insert(0, str(H))
sys.path.insert(0, str(L))
import check_cam_360 as CC          # noqa: E402
import camera_scale as CS           # noqa: E402
import orbit_auto_roi as AR         # noqa: E402

ORIG = {
    'capture_robot_360.launch.py': (R / 'artifacts/r6_capture_overlay_v2t/src/p3_capture_bringup/launch/capture_robot.launch.py', 'd121beb2'),
    'pi_capture_360.launch.py': (R / 'artifacts/pi_capture_runtime_v13l/pi_capture.launch.py', '6366a5ed'),
    'start_capture_360.sh': (R / 'artifacts/r6_capture_overlay_v2t/pi/start_capture_v2t.sh', 'c5551dff'),
}
K360 = [454.388061523438, 0, 323.274353027344, 0, 454.259918212891, 183.854370117188, 0, 0, 1]
KD = [212.559173583984, 0, 212.474578857422, 0, 212.559173583984, 119.960258483887, 0, 0, 1]
K480 = [605.850769042969, 0, 324.365814208984, 0, 605.679870605469, 245.139175415039, 0, 0, 1]


def sha8(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:8]


def changed(name):
    o, _ = ORIG[name]
    a, b = o.read_text().splitlines(), (H / name).read_text().splitlines()
    return [l for l in difflib.unified_diff(a, b, lineterm='', n=0) if l[:1] in '+-' and not l.startswith(('+++', '---'))]


def t1_capture_robot_diff():
    assert sha8(ORIG['capture_robot_360.launch.py'][0]) == 'd121beb2'
    ch = changed('capture_robot_360.launch.py')
    rem = [l for l in ch if l.startswith('-')]
    assert rem == ['-"""Capture-only bringup (isolated overlay). Same nodes/args as overlay v3 robot.launch.py hardware mode, but the',
                   '-sys.path.insert(0, str(Path(__file__).resolve().parent))',
                   "-                    'depth_module.infra_profile': '640,480,30',",
                   "-                    'depth_module.depth_profile': '640,480,30', 'rgb_camera.color_profile': '640,480,30',"], rem
    add = [l for l in ch if l.startswith('+')]
    code_add = [l for l in add if 'CAPTURE-360' in l and ('sys.path' in l or 'profile' in l)]
    assert len(code_add) == 3, code_add


def t2_pi_capture_diff():
    assert sha8(ORIG['pi_capture_360.launch.py'][0]) == '6366a5ed'
    ch = changed('pi_capture_360.launch.py')
    rem = [l for l in ch if l.startswith('-')]
    assert rem == ['-"""Pi capture-only launch (isolated overlay). Same nodes as pi_all.launch.py EXCEPT:',
                   '-        PythonLaunchDescriptionSource(os.path.join(',
                   "-            get_package_share_directory('p3_capture_bringup'), 'launch', 'capture_robot.launch.py')),"], rem
    assert [l for l in ch if l.startswith('+') and 'SCRIPT_DIR' in l] == [
        "+        PythonLaunchDescriptionSource(os.path.join(SCRIPT_DIR, 'capture_robot_360.launch.py')),   # CAPTURE-360"]


def t3_start_diff():
    assert sha8(ORIG['start_capture_360.sh'][0]) == 'c5551dff'
    ch = changed('start_capture_360.sh')
    assert [l for l in ch if l.startswith('-')] == ['-exec ros2 launch "$CAPTURE_RUNTIME_DIR/pi_capture.launch.py" orbit_profile_file:="$CAPTURE_RUNTIME_DIR/capture_profile.json" orbit_profile_sha256:="$PROFILE_SHA" arm_motion_enabled:=true calibration_confirmed:=true']
    assert len([l for l in ch if l.startswith('+')]) == 2


def t4_realsense_args():
    tree = ast.parse((H / 'capture_robot_360.launch.py').read_text())
    got = {}
    for n in ast.walk(tree):
        if isinstance(n, ast.Dict):
            for k, v in zip(n.keys, n.values):
                if isinstance(k, ast.Constant) and isinstance(k.value, str) and k.value.endswith('_profile') and isinstance(v, ast.Constant):
                    got[k.value] = v.value
    assert got == {'depth_module.infra_profile': '424,240,30', 'depth_module.depth_profile': '424,240,30',
                   'rgb_camera.color_profile': '640,360,30'}, got
    s = (H / 'capture_robot_360.launch.py').read_text()
    assert "'align_depth.enable': 'true'" in s and "'enable_infra1': 'false', 'enable_infra2': 'false'" in s


def t5_judge_pass():
    ok, lines = CC.judge({'color': (640, 360, K360), 'depth': (424, 240, KD), 'aligned': (640, 360, K360)},
                         {'color': 29.8, 'aligned': 29.5})
    assert ok and not any(l.startswith(('FAIL', 'WARN')) for l in lines), lines


def t6_judge_wrong_size():
    ok, _ = CC.judge({'color': (640, 480, K480), 'depth': (424, 240, KD), 'aligned': (640, 480, K480)}, {'color': 30, 'aligned': 30})
    assert not ok
    ok, _ = CC.judge({'color': (640, 360, K360), 'depth': (640, 480, KD), 'aligned': (640, 360, K360)}, {'color': 30, 'aligned': 30})
    assert not ok


def t7_judge_missing_and_k():
    ok, lines = CC.judge({'color': (640, 360, K360), 'aligned': (640, 360, K360)}, {'color': 30, 'aligned': 30})
    assert not ok and any('depth' in l and l.startswith('FAIL') for l in lines)
    k = list(K360)
    k[2] += 0.6
    ok, _ = CC.judge({'color': (640, 360, k), 'depth': (424, 240, KD), 'aligned': (640, 360, k)}, {'color': 30, 'aligned': 30})
    assert not ok
    ok, _ = CC.judge({'color': (640, 360, K360), 'depth': (424, 240, KD), 'aligned': (640, 360, K360)}, {'color': 30, 'aligned': 0})
    assert not ok


def t8_judge_low_rate_warns():
    ok, lines = CC.judge({'color': (640, 360, K360), 'depth': (424, 240, KD), 'aligned': (640, 360, K360)}, {'color': 18.0, 'aligned': 14.0})
    assert ok and sum(l.startswith('WARN') for l in lines) == 2


def t9_manifest():
    want = {'orbit_multi_v1.py': L, 'orbit_auto_roi.py': L, 'camera_scale.py': L, 'orbit_simple_v2.py': L,
            'capture_robot_360.launch.py': H, 'pi_capture_360.launch.py': H, 'start_capture_360.sh': H, 'check_cam_360.py': H}
    rows = dict(reversed(l.split()) for l in (H / 'SHA256SUMS').read_text().splitlines() if l.strip())
    assert set(rows) == set(want), set(rows) ^ set(want)
    for n, d in want.items():
        assert hashlib.sha256((d / n).read_bytes()).hexdigest() == rows[n], n
    c2 = {'orbit_multi_v1.py': 'd46e53f6', 'orbit_auto_roi.py': '1d2875a6', 'camera_scale.py': '230a8bdd', 'orbit_simple_v2.py': '36ac1b27'}
    assert {n: rows[n][:8] for n in c2} == c2, 'C2-reviewed Pi bundle files changed'


def t10_camera_scale():
    assert abs(CS.scale(K360, 640, 360) - 0.75) < 0.002
    try:
        CS.scale(KD, 424, 240)
        raise AssertionError('424x240 must be refused as a colour size')
    except CS.CameraScaleError:
        pass


def t11_grip_box():
    b480 = AR.GRIP_BOX
    b = AR.grip_box(K360, 640, 360)
    s = K360[0] / CS.REF_FX
    exp = [(b480[0] - CS.REF_CX) * s + K360[2], (b480[1] - CS.REF_CY) * s + K360[5]]
    assert abs(b[0] - exp[0]) <= 1 and abs(b[1] - exp[1]) <= 1, (b, exp)
    assert abs(b[0] - (.75 * b480[0] + 80)) < 3 and b[2] <= 640 and b[3] <= 360, b


if __name__ == '__main__':
    tests = [(n, f) for n, f in sorted(globals().items()) if n[:1] == 't' and n[1:].split('_')[0].isdigit()]
    tests.sort(key=lambda x: int(x[0][1:].split('_')[0]))
    bad = 0
    for n, f in tests:
        try:
            f()
            print('PASS', n)
        except Exception as e:   # noqa: BLE001
            bad += 1
            print('FAIL', n, type(e).__name__, e)
    print(f'{len(tests) - bad}/{len(tests)} passed')
    sys.exit(1 if bad else 0)
