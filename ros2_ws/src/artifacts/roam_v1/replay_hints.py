"""ROAM-SEARCH-01 (a) 재생: 지난 실물 --bin 실행(auto_teach_data run_1210·run_1211)의 bin_search 구간(보기 자세) 깊이 장에
물품 기준(세운 콜라 꼭대기 범위·폭)·거리 .35~HINT_MAX로 덩어리를 찾아 '힌트'(같은 자리 ±.08에 2장 이상)를 만들고,
실제 물품 자리(target_odom 첫 값)와 비교한다. 동작 코드 아님(기록 계산)."""
import json, math, sys, os, glob, collections
from pathlib import Path
HERE = Path('/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207')
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE / 'pi'))
import numpy as np, cv2, importlib.util
sys.argv = ['x']
spec = importlib.util.spec_from_file_location('ssf', os.environ.get('SS_FILE', str(HERE / 'pi' / 'search_spin.py')))
SS = importlib.util.module_from_spec(spec); spec.loader.exec_module(SS)
import capture_pose_v2_search as CPS
sys.path.insert(0, str(Path(__file__).resolve().parent)); import roam_mem as RM
OAR = SS.OAR
poses = json.load(open(HERE.parents[2] / 'arm_poses.json'))
OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
HINT_MAX = float(os.environ.get('HINT_MAX', RM.HINT_MAX))
out = []
for ep in sorted(glob.glob('/home/pa4/waffle-mpx-lyrical/artifacts/auto_teach_data/run_121*/ep_*/approach')):
    e = json.load(open(f'{ep}/episode.json'))
    if not e.get('bin') or not any(p['phase'] == 'bin_search' for p in e.get('phases', [])):
        continue
    L = [json.loads(l) for l in open(f'{ep}/frames.jsonl')]
    tgt = next((l['target_odom'] for l in L if l.get('target_odom')), None)
    item, ori = e['item'], e['orientation']
    lo, hi = SS.item_top_lim(item, ori, 0.035, SS.STANDING_TOP_MIN)
    OAR.TOP_MIN, OAR.TOP_MAX = lo, hi
    r_saved = OAR.R_MAX; OAR.R_MAX = HINT_MAX
    mem = RM.Mem()
    used = 0
    for l in L:
        if l.get('phase') != 'bin_search':
            continue
        j = l['joints']
        q = [j['joint1'] - OFF[0], j['joint2'] - OFF[1], j['joint3'] - OFF[2], j['joint4'] - OFF[3]]
        if abs(q[3] - (SS.FRONT_Q[3] + SS.BIN_LOOK_DJ4)) > 0.10:
            continue   # 보기 자세에서만(팔 이동 중 장 제외)
        dp = f'{ep}/frames/{l["i"]:06d}_depth.png'
        if not os.path.exists(dp):
            continue
        dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED)
        K = np.array(e['camera']['K'] if isinstance(e.get('camera'), dict) and 'K' in e['camera'] else [454.388, 0, 323.274, 0, 454.26, 183.854, 0, 0, 1.0])
        K = [float(v) for v in K]
        Hh, Ww = dep.shape[:2]
        Tb = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
        x, y, yaw = l['odom']; c, s = math.cos(yaw), math.sin(yaw)
        T = SS.cam_fix((np.array([[c, -s, 0, x], [s, c, 0, y], [0, 0, 1, 0], [0, 0, 0, 1.]]) @ Tb).tolist())
        f = SS.find_roi_split(SS.cut_range_edges(dep, K, T), K, T, (x, y))
        col = cv2.imread(f'{ep}/frames/{l["i"]:06d}.jpg')
        if item in SS.ITEM_COLOR and col is not None:
            f = SS.drop_wrong_color(f, cv2.cvtColor(col, cv2.COLOR_BGR2RGB), item)
        used += 1
        for cc in RM.item_like(f, OAR.R_MIN, HINT_MAX, W=Ww, H=Hh, top_max=OAR.TOP_MAX, w_lim=(OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
            mem.add_blob(cc['xy'], dist=cc['dist'], width=cc['width'], top=cc['top'], src='bin_look', t=l['t'])
    OAR.R_MAX = r_saved
    hints = mem.hints()
    d_t = [round(math.dist(h['xy'], tgt), 3) for h in hints] if tgt else []
    rec = dict(res=f'{Ww}x{Hh}' if used else None, ep=ep.split('auto_teach_data/')[1], item=item, ori=ori, frames=used, blobs=len(mem.items), hints=len(hints),
               target=tgt, hint_to_target=d_t, true_hint=any(d < 0.10 for d in d_t), false_hints=sum(d >= 0.10 for d in d_t),
               hint_dist_from_cam=[h['dist'] for h in hints])
    out.append(rec); print(json.dumps(rec, ensure_ascii=False))
json.dump(out, open(Path(__file__).with_name('replay_hints.json'), 'w'), indent=1, ensure_ascii=False)
