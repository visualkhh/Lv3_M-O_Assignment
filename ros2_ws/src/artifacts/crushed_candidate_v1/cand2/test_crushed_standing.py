#!/usr/bin/env python3
"""CRUSHED-CAND-02 시험. [SS_FILE=<후보 search_spin>] python3 test_crushed_standing.py (lyrical env, SS_FILE 없으면 ../pi/search_spin.py).
S: 소스 검사 / C: item_top_lim 값 / R: 실제 원주 회차 재생(세운 찌그러짐 통과·누운 정상 물품이 세움 후보로 안 잡힘)."""
import os, sys, json, math, importlib.util
import numpy as np, cv2
R = os.path.expanduser('~/waffle-mpx-lyrical')
sys.path.insert(0, R + '/lessons/13-react/demo_nav_pick_test_20261207/pi'); sys.path.insert(0, R + '/lessons/13-react')
F = os.environ.get('SS_FILE') or os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'pi', 'search_spin.py')   # 설치 뒤 tests/ 안: 인자 없으면 ../pi/search_spin.py
src = open(F, encoding='utf-8').read()
spec = importlib.util.spec_from_file_location('ss_t', F); SS = importlib.util.module_from_spec(spec); spec.loader.exec_module(SS)
fails = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info if not ok or info else '', flush=True)
    if not ok:
        fails.append(name)


check('S1 --standing-top-min 인자(기본 STANDING_TOP_MIN)', "'--standing-top-min', type=float, default=STANDING_TOP_MIN" in src)
check('S2 상수 .062', SS.STANDING_TOP_MIN == 0.062)
check('S3 옛 한계 식(exp − a.top_tol) 남지 않음', 'exp - a.top_tol' not in src and 'abs(top - exp) > a.top_tol' not in src)
check('S4 look·with_limits 둘 다 item_top_lim(…, a.standing_top_min)', src.count('item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)') >= 3)
check('S5 찌그러짐 기록 RUNLOG crushed_standing', 'RUNLOG.append(dict(crushed_standing=' in src)
L = SS.item_top_lim
r4 = lambda v: None if v is None else tuple(round(x, 4) for x in v)
check('C1 콜라 세움 (.062, .168)', r4(L('coke250', 'standing', .035)) == (0.062, 0.168), r4(L('coke250', 'standing', .035)))
check('C2 콜라 누움 그대로 (.02, .0875)', r4(L('coke250', 'lying', .035)) == (0.02, 0.0875))
check('C3 초코 누움 그대로 (.02, .08)', r4(L('chocoemong190_choco', 'lying', .035)) == (0.02, 0.08))
check('C4 포켓볼 세움 (.062, .205)·초코 세움 (.062, .153)', r4(L('pokeball_soda220_label', 'standing', .035)) == (0.062, 0.205)
      and r4(L('chocoemong190_choco', 'standing', .035)) == (0.062, 0.153))
check('C5 하한 없음(.02) 선택 가능', r4(L('coke250', 'standing', .035, 0.02)) == (0.02, 0.168))
check('C6 하한을 기대−tol보다 높게 줘도 기대−tol 아래로만(올리지 않음)', r4(L('coke250', 'standing', .035, 0.12)) == (0.098, 0.168))
check('C7 물품 없음 → None', L(None, 'standing', .035) is None and L('xx', 'standing', .035) is None)

# R: 실제 원주 회차 — search_spin 모듈 함수 그대로, 한계 = item_top_lim(물품, 'standing')
LAPS = {
    'crushed_coke_standing': ('artifacts/orbit_multi_360/run_1210_1028/coke250_crushed2_standing_multi_20261210-102500', 'min', 0.95),
    'crushed_choco_standing': ('artifacts/orbit_multi_360/run_1210_1120/chocoemong190_choco_crushed2_standing_multi_20261210-111613', 'min', 0.95),
    'normal_coke_standing': ('artifacts/orbit_real_v1/run_1207_1729/coke250_standing_20261207-172741', 'min', 0.95),
    'lying_coke_as_standing': ('artifacts/orbit_real_v1/run_1207_1736/coke250_lying_20261207-173430', 'max', 0.02),
    'lying_pokeball_as_standing': ('artifacts/orbit_real_v1/run_1207_1654/pokeball_soda220_nolabel_lying_20261207-165306', 'max', 0.03),
    'crushed_coke_lying_as_standing': ('artifacts/orbit_multi_360/run_1210_1040/coke250_crushed2_lying_multi_20261210-103606', 'max', 0.02),
}


def lap_rate(folder, step=6, near=0.05):
    name = os.path.basename(folder); item = next(k for k in SS.ITEM_TOP if name.startswith(k))
    K = json.load(open(os.path.join(folder, 'camera_info.json')))['k']
    lo, hi = SS.item_top_lim(item, 'standing', 0.035)
    rows = [json.loads(l) for l in open(os.path.join(folder, 'frames.jsonl'))]
    rows = [r for r in rows if r.get('phase') == 'orbit' and r.get('target_odom')][::step]
    saved = (SS.OAR.TOP_MIN, SS.OAR.TOP_MAX); n = ok = 0
    try:
        SS.OAR.TOP_MIN, SS.OAR.TOP_MAX = lo, hi
        for r in rows:
            dp = os.path.join(folder, 'depth', f"{r['i']:06d}.png"); cp = os.path.join(folder, 'rgb', f"{r['i']:06d}.png")
            if not os.path.exists(dp):
                continue
            dep = cv2.imread(dp, cv2.IMREAD_UNCHANGED); col = cv2.imread(cp)[:, :, ::-1] if os.path.exists(cp) else None
            T = SS.cam_fix(r['cam_to_odom']); n += 1
            f = SS.find_roi_split(SS.cut_range_edges(dep, K, T) if SS.ITEM_CUT else dep, K, T, r['odom'][:2])
            if item in SS.ITEM_COLOR and col is not None:
                f = SS.drop_wrong_color(f, col, item)
            ok += any(math.dist(c['xy'], r['target_odom']) < near for c in (f.get('candidates') or []))
    finally:
        SS.OAR.TOP_MIN, SS.OAR.TOP_MAX = saved
    return ok / n if n else None, n


for i, (k, (rel, how, thr)) in enumerate(LAPS.items(), 1):
    rate, n = lap_rate(os.path.join(R, rel))
    good = rate is not None and n >= 10 and (rate >= thr if how == 'min' else rate <= thr)
    check(f'R{i} {k} 세움 찾기 대상 후보 비율 {"≥" if how == "min" else "≤"} {thr}', good, f'{rate if rate is None else round(rate, 3)} ({n}장)')

print('ALL PASS' if not fails else f'FAIL {fails}')
sys.exit(1 if fails else 0)
