import ast, sys, json, math, glob, importlib.util, numpy as np, cv2
from PIL import Image
sp = importlib.util.spec_from_file_location('OAR', '/home/pa4/waffle-mpx-lyrical/artifacts/camera_c2/before_src/orbit_auto_roi.py')
OAR = importlib.util.module_from_spec(sp); sp.loader.exec_module(OAR)
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react')
import capture_pose_v2_search as CPS
src = open('/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py').read()
want = {'cut_range_edges', 'tag_bins', 'drop_near_bins', '_fit_floor_low'}
ns = {'np': np, 'math': math, 'cv2': cv2, 'BIN_CUT_JUMP': 0.06, 'BIN_TAG_IDS': (30, 31, 32), 'BIN_EXCL_R': 0.25, '_TAG_DET': [None], 'FLOOR_ZMAX': 0.03, '_fit_floor0': OAR.fit_floor}
exec(compile(ast.Module([n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name in want], []), 'ss', 'exec'), ns)
OAR.fit_floor = ns['_fit_floor_low']
def Rx(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return np.array([[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1.]])
for k, v in dict(TOP_MIN=0.098, TOP_MAX=0.168).items(): setattr(OAR, k, v)
SC = '/tmp/claude-1000/s/587435592703/scratchpad/'
files = ['run144026/binsuspect_2612101440', 'run143012/binsuspect_2612101430', 'binlook_1337/binbinlook_2612101337', 'run144026/cokeremeasure_2612101441', 'run144026/cokefound_2612101440', 'run143557/cokeremeasure_2612101436']
for nm in files:
    nm = SC + nm
    m = json.load(open(nm + '.json')); dep = np.asarray(Image.open(nm + '_depth.png')).astype(np.uint16); rgb = np.asarray(Image.open(nm + '.jpg').convert('RGB'))
    j = m['joints']; q = [j['joint1'] - .7563, j['joint2'] - .0245, j['joint3'] - .6243, j['joint4'] - .0276]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    W = np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]])
    out = []
    for dg in (0.0, 4.35, -4.35):
        T = W @ Tb @ Rx(dg)
        tags = ns['tag_bins'](rgb, dep, m['K'], T, (x, y))
        f = OAR.find_roi(ns['cut_range_edges'](dep, m['K'], T), m['K'], T, (x, y))
        cs = list(f['candidates']) + [r for r in f['rejected'] if set(r['why']) <= {'그리퍼 자리', '거리'}]
        fwd = lambda p: (p[0] - x) * c + (p[1] - y) * s
        out.append(f"{dg:+.2f}: floor {f.get('floor')} tag z {[t['tag_z'] for t in tags]} tag fwd {[round(fwd(t['tag_xy']),3) for t in tags]} items {[(round(fwd(cc['xy']),3), cc['top'], cc['width']) for cc in cs]}")
    print(nm.split('/')[-1]); [print('   ', o) for o in out]
