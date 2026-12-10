import sys, json, math, glob, importlib.util, numpy as np
from PIL import Image
sp = importlib.util.spec_from_file_location('OAR', '/home/pa4/waffle-mpx-lyrical/artifacts/camera_c2/before_src/orbit_auto_roi.py')
OAR = importlib.util.module_from_spec(sp); sp.loader.exec_module(OAR)
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react')
import capture_pose_v2_search as CPS
rows = []
seen = set()
for f in sorted(glob.glob('/tmp/claude-1000/s/587435592703/scratchpad/*/*.json')):
    nm = f[:-5]; b = nm.split('/')[-1]
    if b in seen or 'pick_' in b: continue
    try: m = json.load(open(f)); dep = np.asarray(Image.open(nm + '_depth.png')).astype(float) / 1000
    except Exception: continue
    if 'joints' not in m: continue
    seen.add(b)
    j = m['joints']; q = [j['joint1'] - .7563, j['joint2'] - .0245, j['joint3'] - .6243, j['joint4'] - .0276]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)   # camera in base_footprint
    K = m['K']; H, W = dep.shape; v, u = np.mgrid[0:H:4, 0:W:4]; D = dep[::4, ::4]
    ok = (D > .2) & (D < 1.5)
    Pc = np.stack([(u - K[2]) * D / K[0], (v - K[5]) * D / K[4], D], -1)[ok]
    Pb = Pc @ Tb[:3, :3].T + Tb[:3, 3]
    sel = Pb[:, 2] < 0.03
    if sel.sum() < 500: continue
    fl = OAR.fit_floor(Pb[sel], np.random.default_rng(0))
    if fl is None or fl[2] < .5: continue
    n = fl[0]                       # floor normal in base
    nc = Tb[:3, :3].T @ n           # in camera optical frame (x right, y down, z fwd); ideal = -Rcb^T z_b
    ideal = Tb[:3, :3].T @ np.array([0, 0, 1.])
    # rotation about camera x (pitch) and camera z (roll) taking ideal -> measured
    pitch = math.degrees(math.atan2(nc[2], -nc[1]) - math.atan2(ideal[2], -ideal[1]))
    roll = math.degrees(math.atan2(nc[0], -nc[1]) - math.atan2(ideal[0], -ideal[1]))
    pose = 'look' if abs(q[3] + 1.008) < .05 else ('front' if abs(q[3] + .808) < .05 else 'other')
    rows.append((b, pose, round(fl[2], 2), round(math.degrees(math.acos(n[2])), 2), round(pitch, 2), round(roll, 2), round(-fl[1], 3)))
for r in rows: print(r)
for p in ('look', 'front', 'other'):
    a = np.array([[r[4], r[5]] for r in rows if r[1] == p])
    if len(a): print(p, len(a), 'pitch mean %.2f sd %.2f' % (a[:, 0].mean(), a[:, 0].std()), 'roll mean %.2f sd %.2f' % (a[:, 1].mean(), a[:, 1].std()))
