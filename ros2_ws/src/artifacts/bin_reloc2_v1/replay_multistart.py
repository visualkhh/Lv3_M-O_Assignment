"""BIN-RELOC-02 재생: 정렬점 재고정 ICP가 시작값에 따라 같은 답으로 가는지(여러 시작점) — 105913·112820 binref/binreloc 기록."""
import json, math, sys
import numpy as np
sys.path.insert(0, '/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/pi')
import nav_seen as NS

RUNS = {'105913': '/home/pa4/waffle-mpx-lyrical/artifacts/mission_run_v2/run_20261211T105913',
        '112820': '/home/pa4/waffle-mpx-lyrical/artifacts/mission_run_v2/run_20261211T112820'}
for rid, d in RUNS.items():
    ref = json.load(open(f'{d}/binref_20261211T{rid}.json'))
    cur = json.load(open(f'{d}/binreloc_20261211T{rid}.json'))
    A, B = np.asarray(ref['pts'], float), np.asarray(cur['pts'], float)
    D = NS.se2_inv(np.asarray(cur['ref_P'])) @ np.asarray(cur['P'])
    x0, y0, t0 = NS.se2_xyth(D)
    Tlog = np.asarray(cur['T']); xl, yl, tl = NS.se2_xyth(Tlog)
    print(f'== {rid}: 기록 T ({xl:+.3f},{yl:+.3f},{math.degrees(tl):+.1f}°), odom D ({x0:+.3f},{y0:+.3f},{math.degrees(t0):+.1f}°)')
    rows = []
    for dth in (-20, -10, -5, 0, 5, 10, 20, 30):
        for dx, dy in ((0, 0), (0.15, 0), (-0.15, 0), (0, 0.15), (0, -0.15)):
            T, rms, frac = NS.icp2d(A, B, init=(x0 + dx, y0 + dy, t0 + math.radians(dth)))
            x, y, t = NS.se2_xyth(T)
            ok, why = NS.icp_ok(T, rms, frac, D, check_odom=False)
            dl = math.hypot(x - xl, y - yl); da = math.degrees(abs(math.remainder(t - tl, 2 * math.pi)))
            rows.append((dth, dx, dy, round(rms, 4), round(frac, 3), ok, round(dl, 3), round(da, 2)))
    same = [r for r in rows if r[6] < 0.03 and r[7] < 1.0]
    other_ok = [r for r in rows if r[5] and not (r[6] < 0.03 and r[7] < 1.0)]
    print(f'  시작점 {len(rows)}개: 기록 T와 같은 곳(3 cm·1° 안) {len(same)}개, 품질 통과인데 다른 곳 {len(other_ok)}개')
    for r in other_ok[:10]:
        print('   다른 답(품질 통과):', r)
    near = [r for r in rows if r[1] == 0 and r[2] == 0]
    for r in near:
        print(f'   시작 회전 {r[0]:+d}°: rms {r[3]} 짝 {r[4]} 통과 {r[5]} 기록 T와 {r[6]*100:.1f} cm·{r[7]}°')
