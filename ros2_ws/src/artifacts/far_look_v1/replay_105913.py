import json, math, sys, os
from pathlib import Path
HERE = Path('/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207')
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE / 'pi'))
import numpy as np, cv2, importlib, importlib.util
sys.argv = ['x']
spec = importlib.util.spec_from_file_location('ssf', os.environ.get('SS_FILE', str(HERE / 'pi' / 'search_spin.py')))
SS = importlib.util.module_from_spec(spec); spec.loader.exec_module(SS)
import capture_pose_v2_search as CPS
OAR = SS.OAR
R = Path('/home/pa4/waffle-mpx-lyrical/artifacts/mission_run_v2/run_20261211T105913')
poses = json.load(open(HERE.parents[2] / 'arm_poses.json'))
OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
lo, hi = SS.item_top_lim('coke250', 'standing', 0.035, 0.062)
OAR.TOP_MIN, OAR.TOP_MAX = lo, hi
print('TOP', lo, hi, 'R', OAR.R_MIN, OAR.R_MAX)
for name in sys.argv[1:] or ['cokenotfound_2612111059', 'cokesuspect_2612111100']:
    m = json.load(open(R / f'{name}.json'))
    dep = cv2.imread(str(R / f'{name}_depth.png'), cv2.IMREAD_UNCHANGED)
    K = np.array(m['K']); j = m['joints']
    q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist())
    f = SS.find_roi_split(SS.cut_range_edges(dep, K, T), K, T, (x, y))
    print('==', name, 'odom', m['odom_xyyaw'])
    for cc in f.get('candidates') or []:
        print('  후보', cc['roi'], 'xy', [round(v, 3) for v in cc['xy']], 'dist', round(cc['dist'], 3), 'top', round(cc['top'], 3), 'w', round(cc['width'], 3))
    for cc in f.get('rejected') or []:
        print('  빠짐', cc.get('why'), cc['roi'], 'xy', None if cc.get('xy') is None else [round(v, 3) for v in cc['xy']], 'dist', round(cc.get('dist', -1), 3), 'top', round(cc.get('top', -1), 3), 'w', round(cc.get('width', -1), 3))
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react/yolo_near')
import yolo_near_extract as Y
for name in ['cokenotfound_2612111059']:
    m = json.load(open(R / f'{name}.json')); K = np.array(m['K']); j = m['joints']
    q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = np.array(SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist()))
    b, cut = Y.cylinder_box(T, K.ravel(), 640, 360, -0.594, 0.695, 0.0, 0.133, 0.02625)
    print('콜라 투영', name, b, 'cut', cut)
    dep = cv2.imread(str(R / f'{name}_depth.png'), cv2.IMREAD_UNCHANGED)
    if b:
        x0, y0, w0, h0 = b; sub = dep[y0:y0 + h0, x0:x0 + w0]
        print('  상자 안 깊이 유효', round(float((sub > 0).mean()), 3), '중앙값 mm', int(np.median(sub[sub > 0])) if (sub > 0).any() else None)
