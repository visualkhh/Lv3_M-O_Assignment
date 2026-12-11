#!/usr/bin/env python3
"""원주 회차를 '세움 찾기'로 판정할 때 세움 하한(lo)별 대상 자리 후보 통과율. 누운 회차도 세움 찾기로 돌려 '누운 정상 물품이 세움 후보로 잡히나'를 봄.
search_spin 모듈 함수 그대로(cut_range_edges → find_roi_split → [drop_wrong_color]), 상한 = 세움 기대+.035. 사용: orbit_lowtop.py <SS 파일> <회차>..."""
import sys, os, json, math, importlib.util
import numpy as np, cv2
R = os.path.expanduser('~/waffle-mpx-lyrical')
sys.path.insert(0, R + '/lessons/13-react/demo_nav_pick_test_20261207/pi'); sys.path.insert(0, R + '/lessons/13-react')
spec = importlib.util.spec_from_file_location('ss_c', sys.argv[1]); SS = importlib.util.module_from_spec(spec); spec.loader.exec_module(SS)
OAR = SS.OAR
LOS = [0.098, 0.083, 0.065, 0.062, 0.02]


def base_item(name):
    return next((k for k in SS.ITEM_TOP if name.startswith(k)), None)


def run(folder, step=3, near=0.05):
    name = os.path.basename(folder.rstrip('/')); item = base_item(name)
    K = json.load(open(os.path.join(folder, 'camera_info.json')))['k']
    hi = SS.ITEM_TOP[item]['standing'] + 0.035
    rows = [json.loads(l) for l in open(os.path.join(folder, 'frames.jsonl'))]
    rows = [r for r in rows if r.get('phase') == 'orbit' and r.get('target_odom')][::step]
    ok = {lo: 0 for lo in LOS}; n = 0; tops = []
    saved = (OAR.TOP_MIN, OAR.TOP_MAX)
    try:
        for r in rows:
            dp = os.path.join(folder, 'depth', f"{r['i']:06d}.png"); cp = os.path.join(folder, 'rgb', f"{r['i']:06d}.png")
            if not os.path.exists(dp):
                continue
            dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED); col = cv2.imread(cp)[:, :, ::-1] if os.path.exists(cp) else None
            T = SS.cam_fix(r['cam_to_odom']); base = r['odom'][:2]; tg = r['target_odom']; n += 1
            cut = SS.cut_range_edges(dep, K, T) if SS.ITEM_CUT else dep
            for lo in LOS:
                OAR.TOP_MIN, OAR.TOP_MAX = lo, hi
                f = SS.find_roi_split(cut, K, T, base)
                if item in SS.ITEM_COLOR and col is not None:
                    f = SS.drop_wrong_color(f, col, item)
                hit = [c for c in (f.get('candidates') or []) if math.dist(c['xy'], tg) < near]
                ok[lo] += bool(hit)
                if lo == 0.02 and hit and hit[0].get('top') is not None:
                    tops.append(hit[0]['top'])
    finally:
        OAR.TOP_MIN, OAR.TOP_MAX = saved
    return dict(lap=name, item=item, frames=n, standing_hi=round(hi, 3), pass_by_lo={str(lo): round(ok[lo] / n, 3) if n else None for lo in LOS},
                top_p5_50_95=[round(float(np.percentile(tops, p)), 3) for p in (5, 50, 95)] if tops else None)


if __name__ == '__main__':
    for d in sys.argv[2:]:
        try:
            print(json.dumps(run(d), ensure_ascii=False), flush=True)
        except Exception as e:   # noqa: BLE001
            print(json.dumps(dict(lap=d, err=repr(e))), flush=True)
