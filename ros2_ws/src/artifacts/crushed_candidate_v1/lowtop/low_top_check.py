#!/usr/bin/env python3
"""세운 물품 높이 하한(TOP_MIN)을 바꾸면 실제 기록 장면(auto_teach_data 찾기·접근 장)에서 후보가 어떻게 바뀌나.
search_spin과 같은 함수(cut_range_edges → find_roi_split → drop_near_bins(태그) → [drop_wrong_color]). 대상 자리 = 그 회차 target_odom.
사용: low_top_check.py <SS 파일> <회차 approach 폴더>... → 줄마다 JSON(하한별 장 수·대상 후보 장·대상 밖 후보 장·대상 밖 후보 꼭대기 높이)"""
import sys, os, json, math, importlib.util
import numpy as np, cv2
R = os.path.expanduser('~/waffle-mpx-lyrical')
sys.path.insert(0, R + '/lessons/13-react/demo_nav_pick_test_20261207/pi'); sys.path.insert(0, R + '/lessons/13-react')
sys.path.insert(0, R + '/artifacts/approach_lowobs_v1')
import replay_corridor as RC   # noqa: E402

spec = importlib.util.spec_from_file_location('ss_c', sys.argv[1]); SS = importlib.util.module_from_spec(spec); spec.loader.exec_module(SS)
OAR = SS.OAR
EXP = 0.133; TOL = 0.035
LOWS = {'지금(기대-.035=.098)': EXP - TOL, '.062': 0.062, '하한 없음(.02)': 0.02}


def run(ep, step=1):
    rows = [json.loads(l) for l in open(os.path.join(ep, 'frames.jsonl'))]
    K = json.load(open(os.path.join(ep, 'episode.json')))['camera']['K']
    tg = next((r['target_odom'] for r in rows if r.get('target_odom')), None)
    use = [r for r in rows if r.get('phase') in ('search', 'bin_search', 'approach')][::step]
    out = {k: dict(color=dict(frames=0, tgt=0, other=0, other_tops=[]), nocolor=dict(frames=0, tgt=0, other=0, other_tops=[])) for k in LOWS}
    saved = (OAR.TOP_MIN, OAR.TOP_MAX)
    try:
        for r in use:
            dp = os.path.join(ep, 'frames', f"{r['i']:06d}_depth.png"); cp = os.path.join(ep, 'frames', f"{r['i']:06d}.jpg")
            if not (os.path.exists(dp) and os.path.exists(cp)):
                continue
            dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED); rgb = cv2.imread(cp)[:, :, ::-1].copy()
            T = RC.T_odom_cam(r).tolist(); base = r['odom'][:2]
            try:
                tags = SS.tag_bins(rgb, dep, K, T, base)
            except Exception:
                tags = []
            cut = SS.cut_range_edges(dep, K, T) if SS.ITEM_CUT else dep
            for name, lo in LOWS.items():
                OAR.TOP_MIN, OAR.TOP_MAX = max(0.02, lo), EXP + TOL
                f0 = SS.drop_near_bins(SS.find_roi_split(cut, K, T, base), tags)
                for mode, f in (('nocolor', f0), ('color', SS.drop_wrong_color(json.loads(json.dumps(f0, default=lambda o: None)) if False else dict(f0, candidates=list(f0.get('candidates') or []), rejected=list(f0.get('rejected') or [])), rgb, 'coke250'))):
                    d = out[name][mode]; d['frames'] += 1
                    cs = f.get('candidates') or []
                    near = [c for c in cs if tg is not None and math.dist(c['xy'], tg) < 0.10]
                    far = [c for c in cs if tg is None or math.dist(c['xy'], tg) >= 0.10]
                    d['tgt'] += bool(near); d['other'] += bool(far)
                    d['other_tops'] += [round(float(c['top']), 3) for c in far if c.get('top') is not None]
    finally:
        OAR.TOP_MIN, OAR.TOP_MAX = saved
    for k in out:
        for m in out[k].values():
            t = m.pop('other_tops'); m['other_top_p5_50_95'] = [round(float(np.percentile(t, p)), 3) for p in (5, 50, 95)] if t else None
            m['n_other_cands'] = len(t)
    return dict(ep=ep, target=tg, frames=len(use), res=out)


if __name__ == '__main__':
    for ep in sys.argv[2:]:
        print(json.dumps(run(ep), ensure_ascii=False), flush=True)
