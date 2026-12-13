"""sim/approach_v10.py without Isaac: the carpet base and the drive-in controllers from wide v10 starts.

  python3 sim/test_approach_v10.py
"""
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import approach_v10 as A   # noqa: E402

DT = 1/60


def starts(rng, n, lying):
    """Docking pose of an item at the origin (grasp point), then a v10 start behind it: 10-25 cm back, lateral std
    6 cm, heading std 20 deg (max 45). Upright: any docking heading; lying: along the axis (+X)."""
    out = []
    for _ in range(n):
        h0 = 0. if lying else rng.uniform(-math.pi, math.pi)
        reach = .272 if lying else .300
        u0, n0 = np.array([math.cos(h0), math.sin(h0)]), np.array([-math.sin(h0), math.cos(h0)])
        dock = np.zeros(2) - (reach + A.F.JOINT1_X)*u0          # base_link so that joint1 is `reach` behind
        back = rng.uniform(.10, .25)
        dl = float(np.clip(rng.normal(0, .06), -.15, .15))
        dh = math.radians(float(np.clip(rng.normal(0, 20), -45, 45)))
        xy = dock - back*u0 + dl*n0
        # Keep starts with the grasp point within the camera's +-25 deg (the visibility filter of the teacher).
        _, bearing, _ = A.errors(xy, h0 + dh, np.zeros(2), reach)
        if abs(bearing) > math.radians(25):
            continue
        out.append((xy, h0 + dh, reach))
    return out


def main():
    ok = True

    def check(name, cond, detail=''):
        nonlocal ok
        ok &= bool(cond)
        print(('PASS ' if cond else 'FAIL ') + name + (f'  ({detail})' if detail else ''))

    rng = np.random.default_rng(0)
    # Carpet base: a slow command alone never moves it, BaseDeadband pushes it along.
    base = A.CarpetBase(rng, DT, deadband=False)
    v = [base.step([.002, .005]) for _ in range(120)]
    check('carpet: 2 mm/s from rest does not move without the code', np.abs(v).max() == 0)
    base = A.CarpetBase(rng, DT)
    moved = sum(base.step([.003, 0.])[0]*DT for _ in range(600))
    check('carpet + BaseDeadband: 3 mm/s for 10 s moves about 30 mm', .015 < moved < .045, f'{moved*1000:.0f} mm')
    base = A.CarpetBase(np.random.default_rng(1), DT, gain=0, delay=0, base_delay=None)
    v = np.array([base.step([.05, 0.])[0] for _ in range(60)])
    t63 = np.argmax(v > .05*(1 - math.exp(-1)))*DT
    check('carpet: first-order lag', abs(t63 - base.tau) < .05, f'63 % at {t63:.2f} s, tau {base.tau:.2f}')

    for lying in (False, True):
        res = []
        for xy, h, reach in starts(np.random.default_rng(7 + lying), 200, lying):
            base = A.CarpetBase(rng, DT)
            r = A.drive(xy, h, np.zeros(2), reach, base, axis=np.array([1., 0.]) if lying else None)
            res.append(r)
        conv = np.mean([r['converged'] for r in res])
        reach_err = np.abs([r['reach_error_m'] for r in res])
        bear = np.abs([r['bearing_deg'] for r in res])
        rev = max(r['reversed_m'] for r in res)
        secs = np.percentile([r['seconds'] for r in res], [50, 95])
        name = 'lying (along the axis)' if lying else 'upright'
        print(f'  {name}: {len(res)} starts, converged {conv:.0%}, reach err p95 {np.percentile(reach_err, 95)*1000:.1f} mm, '
              f'bearing p95 {np.percentile(bear, 95):.1f} deg, time p50/p95 {secs[0]:.1f}/{secs[1]:.1f} s, max reverse {rev*1000:.1f} mm')
        check(f'{name}: converges', conv > .95)
        check(f'{name}: arrives within 15 mm / 6 deg (the arm takes up the rest)',
              np.percentile(reach_err, 95) < .015 and np.percentile(bear, 95) < 6)
        check(f'{name}: no reversing beyond 1 cm', rev < .01, f'{rev*1000:.1f} mm')
        if lying:
            mis = np.array([r['misalign_deg'] for r in res])
            check('lying: arm along the item axis (p95 < 8 deg)', np.percentile(mis, 95) < 8, f'p95 {np.percentile(mis, 95):.1f} deg')
            # The v9 controller (face the grasp point) from the same starts, for comparison.
            mis9 = []
            for xy, h, reach in starts(np.random.default_rng(8), 200, True):
                r = A.drive(xy, h, np.zeros(2), reach, A.CarpetBase(rng, DT), axis=None)
                mis9.append(A.errors(r['xy'], r['h'], np.zeros(2), reach, np.array([1., 0.]))[2])
            print(f'  v9 controller from the same lying starts: misalignment p50 {np.degrees(np.median(mis9)):.1f}, '
                  f'p95 {np.degrees(np.percentile(mis9, 95)):.1f} deg')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
