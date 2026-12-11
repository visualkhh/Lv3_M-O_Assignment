"""13시 미션(launch_261211131718) 수거함 보기 사진(보기 자세 한 장)에 물품 기준 덩어리가 잡히는지 — 품목별 기준으로 item_like."""
import json, math, sys, os, glob
from pathlib import Path
exec(open('artifacts/roam_v1/replay_hints.py').read().split('out = []')[0])
D = Path('artifacts/demo_photos/launch_261211131718')
for jf in sorted(glob.glob(str(D / os.environ.get('PAT', 'bin*.json')))):
    m = json.load(open(jf)); name = Path(jf).stem
    dp = D / f'{name}_depth.png'
    if not dp.exists(): continue
    dep = cv2.imread(str(dp), cv2.IMREAD_UNCHANGED); K = [float(v) for v in np.asarray(m['K']).ravel()]
    j = m['joints']; q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
    Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    x, y, yaw = m['odom_xyyaw']; c, s = math.cos(yaw), math.sin(yaw)
    T = SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist())
    col = cv2.imread(str(D / f'{name}.jpg'))
    for item, ori in (('coke250', 'standing'), ('chocoemong190_choco', 'standing'), ('pokeball_soda220_label', 'standing')):
        lo, hi = SS.item_top_lim(item, ori, 0.035, SS.STANDING_TOP_MIN); OAR.TOP_MIN, OAR.TOP_MAX = lo, hi; OAR.R_MAX = RM.HINT_MAX
        f = SS.find_roi_split(SS.cut_range_edges(dep, K, T), K, T, (x, y))
        if item in SS.ITEM_COLOR and col is not None:
            f = SS.drop_wrong_color(f, cv2.cvtColor(col, cv2.COLOR_BGR2RGB), item)
        got = RM.item_like(f, 0.50, RM.HINT_MAX, dep.shape[1], dep.shape[0], OAR.TOP_MAX, (OAR.WIDTH_MIN, OAR.WIDTH_MAX))
        print(name, 'j4', round(q[3], 2), item, [(round(g['xy'][0], 2), round(g['xy'][1], 2), round(g['dist'], 2), round(g['top'], 3), round(g['width'], 3)) for g in got])
