#!/usr/bin/env python3
"""찌그러진·누운 물품이 search_spin 찾기의 깊이 후보 단계(끊기·WALL-SPLIT·높이 = ITEM_TOP[물품][자세]±top_tol·너비·색)를 통과하는지.
원주 촬영 장(cam_to_odom·depth·rgb)을 search_spin과 같은 함수로 판정 → 장마다 대상 자리(target_odom .05 m 안) 후보 있음/없음과 빠진 이유.
사용: python3 cand_check.py <회차 폴더>... → 줄마다 JSON"""
import sys, os, json, math, glob, collections
import numpy as np, cv2
R = os.path.expanduser('~/waffle-mpx-lyrical')
sys.path.insert(0, R + '/lessons/13-react/demo_nav_pick_test_20261207/pi'); sys.path.insert(0, R + '/lessons/13-react')
import search_spin as SS   # noqa: E402
OAR = SS.OAR


def base_item(name):
    for k in SS.ITEM_TOP:
        if name.startswith(k):
            return k
    return None


def run(folder, step=3, tol=0.035, near=0.05):
    name = os.path.basename(folder.rstrip('/'))
    orient = 'lying' if '_lying_' in name else 'standing'
    item = base_item(name)
    ci = json.load(open(os.path.join(folder, 'camera_info.json')))
    K = ci['k']
    exp = SS.ITEM_TOP[item][orient]
    saved = (OAR.TOP_MIN, OAR.TOP_MAX)
    OAR.TOP_MIN, OAR.TOP_MAX = max(0.02, exp - tol), exp + tol
    rows = [json.loads(l) for l in open(os.path.join(folder, 'frames.jsonl'))]
    rows = [r for r in rows if r.get('phase') == 'orbit' and r.get('target_odom')][::step]
    n = ok = 0; why = collections.Counter(); tops = []; wids = []
    try:
        for r in rows:
            dp = os.path.join(folder, 'depth', f"{r['i']:06d}.png"); cp = os.path.join(folder, 'rgb', f"{r['i']:06d}.png")
            if not os.path.exists(dp):
                continue
            dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED)
            col = cv2.imread(cp)[:, :, ::-1] if os.path.exists(cp) else None
            T = SS.cam_fix(r['cam_to_odom'])
            base = r['odom'][:2]
            f = SS.find_roi_split(SS.cut_range_edges(dep, K, T) if SS.ITEM_CUT else dep, K, T, base)
            if item in SS.ITEM_COLOR and col is not None:
                f = SS.drop_wrong_color(f, col, item)
            tg = r['target_odom']; n += 1
            hit = [c for c in (f.get('candidates') or []) if math.dist(c['xy'], tg) < near]
            if hit:
                ok += 1; c = hit[0]
            else:
                rj = [c for c in (f.get('rejected') or []) if c.get('xy') is not None and math.dist(c['xy'], tg) < near]
                why['+'.join(sorted(rj[0]['why'])) if rj and rj[0].get('why') else '대상 자리 덩어리 없음'] += 1
                c = rj[0] if rj else None
            if c is not None:
                if c.get('top') is not None: tops.append(c['top'])
                if c.get('width') is not None: wids.append(c['width'])
    finally:
        OAR.TOP_MIN, OAR.TOP_MAX = saved
    q = lambda v: [round(float(np.percentile(v, p)), 3) for p in (5, 50, 95)] if v else None
    return dict(lap=name, item=item, orient=orient, exp_top=exp, lim=[round(max(0.02, exp - tol), 3), round(exp + tol, 3)], frames=n,
                pass_rate=round(ok / n, 3) if n else None, why=dict(why.most_common(4)), top_p5_50_95=q(tops), width_p5_50_95=q(wids))


if __name__ == '__main__':
    for d in sys.argv[1:]:
        try:
            print(json.dumps(run(d), ensure_ascii=False), flush=True)
        except Exception as e:   # noqa: BLE001
            print(json.dumps(dict(lap=d, err=repr(e))), flush=True)
