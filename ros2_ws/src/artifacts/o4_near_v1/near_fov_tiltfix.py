#!/usr/bin/env python3
"""O4-NEAR 시야 재확인(12-11, 「VLA 261210 1」 cam_pose 부호 알림 뒤). near_fov_calc.py(±4.5, 대칭)와 같은 판정·물품·각을
실보정 위 4.35° ± 2sd(.8) — 위 3.55·4.35·5.15° — 에서 다시 본다. bin_look_v1_calc.cam_pose(q, t)는 t가 +면 아래라 위 a°는 t = −a.
near_fov.json은 그대로 두고 near_fov_tiltfix.json에 쓴다."""
import json, math, sys
from pathlib import Path
import numpy as np
HERE = Path('/home/pa4/waffle-mpx-lyrical/lessons/13-react')
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207' / 'pi'))
import bin_look_v1_calc as B  # noqa: E402
K = B.K360
MARGIN = 8
ITEMS = dict(coke250=(0.133, 0.0525, 0.0525), chocoemong190=(0.118, 0.050, 0.037), pokeball=(0.170, 0.0528, 0.0528))
UP = [3.55, 4.35, 5.15]
DS = [round(0.30 + 0.025 * i, 3) for i in range(27)]


def visible(T, pts):
    Ti = np.linalg.inv(T)
    P = (Ti[:3, :3] @ pts.T).T + Ti[:3, 3]
    if np.any(P[:, 2] <= 0.05):
        return False
    u = K['fx'] * P[:, 0] / P[:, 2] + K['cx']; v = K['fy'] * P[:, 1] / P[:, 2] + K['cy']
    return bool(u.min() >= MARGIN and u.max() <= K['W'] - MARGIN and v.min() >= MARGIN and v.max() <= K['H'] - MARGIN)


def box(d, bear, ax, L, W, H):
    cx, cy = d * math.cos(bear), d * math.sin(bear)
    return np.array([(cx + sl * L / 2 * math.cos(ax) - sw * W / 2 * math.sin(ax), cy + sl * L / 2 * math.sin(ax) + sw * W / 2 * math.cos(ax), z)
                     for sl in (-1, 1) for sw in (-1, 1) for z in (0.0, H)])


T0 = B.cam_pose(B.FRONT, 0.0); Tu = B.cam_pose(B.FRONT, -4.35)
print('부호 확인: cam_pose(FRONT, 0) 아래', round(B.pitch_down_deg(T0), 2), '°, cam_pose(FRONT, −4.35) 아래', round(B.pitch_down_deg(Tu), 2), '° (위로 4.35)')
res = {}
for name, (L, W, H) in ITEMS.items():
    res[name] = {}
    for up in UP + ['all']:
        ups = UP if up == 'all' else [up]
        ok = [d for d in DS if all(visible(B.cam_pose(B.FRONT, -u), box(d, math.radians(b), math.radians(a), L, W, H))
                                   for u in ups for b in (-10, -5, 0, 5, 10) for a in range(0, 180, 10))]
        res[name][str(up)] = [min(ok), max(ok)] if ok else None
    print(name, res[name])
json.dump(dict(up_deg=UP, margin_px=MARGIN, rows=res, note='위 a° = cam_pose 인자 −a'), open(Path(__file__).parent / 'near_fov_tiltfix.json', 'w'), indent=1)
