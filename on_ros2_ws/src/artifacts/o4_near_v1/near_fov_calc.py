#!/usr/bin/env python3
"""O4-NEAR-01 시야 검증(메모리 규칙: 거리 상수마다 FK + 공장 K로 대상 전체가 화면 안인지).
정면 자세 FRONT, 640×360 공장 K, 카메라 기울기 −4.5~+4.5°(모형−실물 4.1° 차 포함).
누운 물품(콜라 L .133·지름 .0525, 초코 L .118·폭 .050·두께 .037, 포켓볼 L .170·지름 .0528)을
base에서 중심 거리 d·좌우 각 ±10°·축 방향 0~170°로 두고 상자 8꼭짓점이 가장자리 여유 안에 드는지 본다."""
import json, math, sys
from pathlib import Path
import numpy as np
HERE = Path('/home/pa4/waffle-mpx-lyrical/lessons/13-react')
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207' / 'pi'))
import bin_look_v1_calc as B  # noqa: E402
K = B.K360
MARGIN = 8   # px(가장자리 잘림 판정과 같은 크기의 보수 여유, Claude 제안)
ITEMS = dict(coke250=(0.133, 0.0525, 0.0525), chocoemong190=(0.118, 0.050, 0.037), pokeball=(0.170, 0.0528, 0.0528))
TILTS = [-4.5, -3.0, -1.5, 0.0, 1.5, 3.0, 4.5]
DS = [round(0.30 + 0.025 * i, 3) for i in range(27)]


def visible(T, pts):
    Ti = np.linalg.inv(T)
    P = (Ti[:3, :3] @ pts.T).T + Ti[:3, 3]
    if np.any(P[:, 2] <= 0.05):
        return False, None
    u = K['fx'] * P[:, 0] / P[:, 2] + K['cx']; v = K['fy'] * P[:, 1] / P[:, 2] + K['cy']
    ok = (u.min() >= MARGIN and u.max() <= K['W'] - MARGIN and v.min() >= MARGIN and v.max() <= K['H'] - MARGIN)
    return bool(ok), (float(u.min()), float(u.max()), float(v.min()), float(v.max()))


def box(d, bear, ax, L, W, H):
    cx, cy = d * math.cos(bear), d * math.sin(bear)
    out = []
    for sl in (-1, 1):
        for sw in (-1, 1):
            for z in (0.0, H):
                x = cx + sl * L / 2 * math.cos(ax) - sw * W / 2 * math.sin(ax)
                y = cy + sl * L / 2 * math.sin(ax) + sw * W / 2 * math.cos(ax)
                out.append((x, y, z))
    return np.array(out)


res = {}
for name, (L, W, H) in ITEMS.items():
    rows = []
    for d in DS:
        worst = True; bad = []
        for tilt in TILTS:
            T = B.cam_pose(B.FRONT, tilt)
            for bear in (-10, -5, 0, 5, 10):
                for axd in range(0, 180, 10):
                    ok, uv = visible(T, box(d, math.radians(bear), math.radians(axd), L, W, H))
                    if not ok:
                        worst = False; bad.append((tilt, bear, axd))
        rows.append(dict(d=d, all_ok=worst, n_bad=len(bad), bad_tilts=sorted({b[0] for b in bad})))
    res[name] = rows
T0 = B.cam_pose(B.FRONT, 0.0)
print('카메라(base) 위치', [round(v, 3) for v in T0[:3, 3]], '아래로', round(B.pitch_down_deg(T0), 1), '°')
for name, rows in res.items():
    ok = [r['d'] for r in rows if r['all_ok']]
    print(name, '모든 기울기·좌우·축에서 전체 보임 d:', (min(ok), max(ok)) if ok else None)
    print('   ', ' '.join(f"{r['d']:.3f}:{'O' if r['all_ok'] else r['n_bad']}" for r in rows))
json.dump(dict(margin_px=MARGIN, tilts=TILTS, K=K, front=B.FRONT, rows=res), open(Path(__file__).parent / 'near_fov.json', 'w'), indent=1)
