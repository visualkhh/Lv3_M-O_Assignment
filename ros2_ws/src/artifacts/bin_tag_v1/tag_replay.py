import ast, sys, json, math, glob, importlib.util
import numpy as np, cv2
from PIL import Image
sp = importlib.util.spec_from_file_location('OAR', '/home/pa4/waffle-mpx-lyrical/artifacts/camera_c2/before_src/orbit_auto_roi.py')
OAR = importlib.util.module_from_spec(sp); sp.loader.exec_module(OAR)
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react')
import capture_pose_v2_search as CPS
src = open('/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py').read()
want = {'cut_range_edges', 'tag_bins', 'drop_near_bins'}
nodes = [n for n in ast.parse(src).body if isinstance(n, ast.FunctionDef) and n.name in want]
ns = {'np': np, 'math': math, 'cv2': cv2, 'BIN_CUT_JUMP': 0.06, 'BIN_TAG_IDS': (30, 31, 32), 'BIN_EXCL_R': 0.25, '_TAG_DET': [None]}
exec(compile(ast.Module(nodes, []), 'ss', 'exec'), ns)
assert set(ns) >= want
ITEM = dict(TOP_MIN=0.098, TOP_MAX=0.168)
for k, v in ITEM.items(): setattr(OAR, k, v)
for f in sorted(glob.glob('/tmp/claude-1000/s/587435592703/scratchpad/*/*.json')):
    if f.endswith('meta.json') or 'prereg' in f: continue
    m = json.load(open(f)); nm = f[:-5]
    try:
        rgb = np.asarray(Image.open(nm + '.jpg').convert('RGB')); dep = np.asarray(Image.open(nm + '_depth.png')).astype(np.uint16)
    except Exception: continue
    j = m['joints']; q = [j['joint1'] - .7563, j['joint2'] - .0245, j['joint3'] - .6243, j['joint4'] - .0276]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb
    tags = ns['tag_bins'](rgb, dep, m['K'], T, (x, y))
    fi = ns['drop_near_bins'](OAR.find_roi(ns['cut_range_edges'](dep, m['K'], T), m['K'], T, (x, y)), tags)
    name = nm.split('/')[-1]
    print([(c["roi"], [round(v,3) for v in c["xy"]], round(min([math.dist(c["xy"], t["xy"]) for t in tags] or [9]),3)) for c in fi["candidates"]]) if fi["candidates"] else None; print(f"{name[:28]:28s} odom({x:.2f},{y:.2f}) tags {[(t['tag_id'], [round(v,3) for v in t['xy']], t['side_px'], t['depth'], t['tag_z']) for t in tags]} | items {[(c['roi'], c['width'], c['top'], c['dist']) for c in fi['candidates']]} | excl {sum(1 for r in fi['rejected'] if r['why']==['수거함 태그 근처'])}")
