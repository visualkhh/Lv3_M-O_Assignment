#!/usr/bin/env python3
"""12-10 SEEN-FLOOR-V1 Q3·Q5: 실물 기록(/scan·/odom) 재생으로 LoTracker(search_spin과 같은 코드) 확인.
- --turn 360(15:27): odom 359.2°, 정지 scan 직접 정합 343.2° → 키프레임 보정 합이 약 16°여야 함.
- 정합 실패 주입(한 키프레임 scan을 엉뚱한 점으로) → 그 구간은 안 고침(실패 1, 보정 합이 줄어듦).
- 15:19 기록(54°에서 끊김): odom 52.4° vs 정지 49.5°.
"""
import math
import sys
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
import nav_seen as N  # noqa: E402

ROOT = HERE.parents[3]
REC = ROOT / 'artifacts' / 'seen_floor_v1'
LIDAR = (-0.024, 0.0, 0.0)   # turtlebot3_waffle_pi.urdf.xacro scan_joint
FAILS = []


LO_PTS = 250   # 12-10 16시: search_spin LO_PTS와 같게(Pi 부하 — 400점 ≈ 1 s)

def check(name, cond):
    print(('PASS ' if cond else 'FAIL ') + name)
    if not cond:
        FAILS.append(name)


def replay(path, t_from=None, t_to=None, corrupt=()):
    d = np.load(path)
    od, st, R, nb, am, ai = d['odom'], d['scan_t'], d['ranges'], d['nbeam'], d['amin'], d['ainc']
    t, y = od[:, 0], np.unwrap(od[:, 3])
    LT = N.LoTracker()
    k_job = 0
    t0 = st[0]
    for k in range(len(st)):
        ts = st[k]
        if (t_from is not None and ts - t0 < t_from) or (t_to is not None and ts - t0 > t_to):
            continue
        if ts < t[0] or ts > t[-1]:
            continue
        P = N.se2(np.interp(ts, t, od[:, 1]), np.interp(ts, t, od[:, 2]), np.interp(ts, t, y))
        if not LT.due(P):
            continue
        pts = N.subsample(N.scan_points(R[k, :nb[k]], am[k], ai[k], LIDAR), LO_PTS)
        job = LT.make_job(pts, P, ts)
        if job is None:
            continue
        k_job += 1
        if k_job in corrupt:
            job['B'] = np.random.default_rng(0).uniform(-3, 3, (LO_PTS, 2))
        LT.take(N.LoTracker.solve(job))
    return LT


p1 = REC / 'turn360_152740' / 'lo_rec_152542.npz'
L1 = replay(p1)
ex1 = math.degrees(L1.rot)
check(f'--turn 360 재생: 키프레임 {L1.n_ok}번(실패 {L1.n_bad}), odom 과대 합 {ex1:.2f}°(정지 직접 15.98°), 정합 최대 {max(L1.dts):.2f} s',
      L1.n_bad == 0 and 14.5 <= ex1 <= 17.5)
L2 = replay(p1, corrupt={5})
ex2 = math.degrees(L2.rot)
check(f'정합 실패 1번 주입 → 실패 {L2.n_bad}번·그 결과 G 안 씀, 키프레임 유지 → 다음 scan이 그 구간까지 덮음: 보정 합 {ex2:.2f}°',
      L2.n_bad == 1 and L2.n_reset == 0 and abs(ex2 - ex1) < 1.5)
L3 = replay(p1, corrupt={5, 6, 7})
ex3 = math.degrees(L3.rot)
check(f'잇달아 3번 실패 → 키프레임 새로(그 구간 odom 그대로): 실패 {L3.n_bad}·새로 {L3.n_reset}, 보정 합 {ex3:.2f}° < {ex1:.2f}°',
      L3.n_bad == 3 and L3.n_reset == 1 and ex3 < ex1 - 0.1)   # 400점 .63° 줄었음, 250점 .23° — 잃는 구간 크기는 자료에 따름(12-10 16시)
LT4 = N.LoTracker()
LT4.reset(np.zeros((50, 2)), N.se2(0, 0, 0), 0.0)
j4 = dict(Pk=LT4.kf['P'], Pn=N.se2(0, 0, 0.3), tn=1.0, B=np.zeros((50, 2)), D=N.se2(0, 0, 0.3), T=None, ok=False, rms=float('inf'), frac=0.0, why='x', dt=0.0)
check('정합 실패 결과 → take()가 G를 안 돌려줌(고치지 않음)', LT4.take(j4) is None and LT4.rot == 0.0)
p0 = REC / 'lo_rec_151403.npz'
L0 = replay(p0, t_from=328.5)
check(f'15:19 기록(54° 끊김) 재생: 보정 합 {math.degrees(L0.rot):.2f}°(정지 직접 2.9°), 실패 {L0.n_bad}', L0.n_bad == 0 and 2.0 <= math.degrees(L0.rot) <= 3.8)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
