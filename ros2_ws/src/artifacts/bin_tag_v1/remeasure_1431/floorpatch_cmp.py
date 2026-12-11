import ast, sys, json, math, glob, importlib.util, numpy as np, cv2
from PIL import Image
sp = importlib.util.spec_from_file_location('OAR', '/home/pa4/waffle-mpx-lyrical/artifacts/camera_c2/before_src/orbit_auto_roi.py')
OAR = importlib.util.module_from_spec(sp); sp.loader.exec_module(OAR)
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react')
import capture_pose_v2_search as CPS
src = open('/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py').read()
want = {'cut_range_edges'}
ns = {'np': np, 'math': math, 'BIN_CUT_JUMP': 0.06}
exec(compile(ast.Module([n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name in want], []), 'ss', 'exec'), ns)
orig = OAR.fit_floor
def low(P, rng, *a, **k):
    P2 = P[P[:, 2] < 0.03]
    return orig(P2 if len(P2) > 500 else P, rng, *a, **k)
LIMS = dict(item=dict(TOP_MIN=0.098, TOP_MAX=0.168), bin=dict(H_MAX=0.30, TOP_MIN=0.10, TOP_MAX=0.26, WIDTH_MIN=0.15, WIDTH_MAX=0.45, R_MIN=0.50, R_MAX=1.35))
base = {k: getattr(OAR, k) for k in set(LIMS['item']) | set(LIMS['bin'])}
diff = same = 0
for f in sorted(glob.glob('/tmp/claude-1000/s/587435592703/scratchpad/*/*.json')):
    if f.endswith('meta.json') or 'prereg' in f or 'pick_' in f: continue
    m = json.load(open(f)); nm = f[:-5]
    try: dep = np.asarray(Image.open(nm + '_depth.png')).astype(np.uint16)
    except Exception: continue
    if 'joints' not in m: continue
    j = m['joints']; q = [j['joint1'] - .7563, j['joint2'] - .0245, j['joint3'] - .6243, j['joint4'] - .0276]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb
    kind = 'bin' if m.get('kind') == 'bin' and 'look' in nm else 'item'
    for k, v in base.items(): setattr(OAR, k, v)
    for k, v in LIMS[kind].items(): setattr(OAR, k, v)
    d2 = ns['cut_range_edges'](dep, m['K'], T)
    res = []
    for ff in (orig, low):
        OAR.fit_floor = ff
        r = OAR.find_roi(d2, m['K'], T, (x, y))
        res.append((r.get('reason'), [(cc['roi'], cc['width'], cc['top']) for cc in r['candidates']], r.get('floor')))
    OAR.fit_floor = orig
    sm = res[0][:2] == res[1][:2]
    same += sm; diff += (not sm)
    if not sm or 'remeasure' in nm:
        print(nm.split('/')[-1], kind, '\n   orig', res[0], '\n   low ', res[1])
print('same', same, 'diff', diff)
