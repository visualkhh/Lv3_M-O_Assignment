#!/usr/bin/env python3
"""MEASURE-1212: 센서 SLAM 지도(p3_A/B/C) 대 줄자 거리 비교(PC만, 로봇 0).

지도에서 바깥 벽 네 면과 칸막이 두 개(I2 위쪽 · I1 아래쪽)를 찾아 아래 거리를 계산하고,
사용자가 줄자로 잰 값과 차이를 표로 만든다. 지도 칸 0.05 m라 지도 쪽 분해능은 약 ±2.5 cm다.
  W  : 왼쪽 바깥 벽 안쪽 면 ↔ 오른쪽 바깥 벽 안쪽 면 (경기장 안쪽 가로)
  H  : 아래 바깥 벽 안쪽 면 ↔ 위 바깥 벽 안쪽 면 (경기장 안쪽 세로)
  L2 : 왼쪽 바깥 벽 안쪽 면 ↔ 위쪽 칸막이 I2 두께 가운데
  L1 : 왼쪽 바깥 벽 안쪽 면 ↔ 아래쪽 칸막이 I1 두께 가운데
라이다는 바깥 벽의 안쪽 면을 보므로 지도 벽 칸 = 안쪽 면, 칸막이는 양면을 봐서 두께 가운데로 본다.
줄자도 같은 기준(바깥 벽은 안쪽 면, 칸막이는 두께 가운데)으로 잰다.
쓰는 법:
  python3 slam_compare.py                       # 지도 값만
  python3 slam_compare.py --tape W=2.20,H=1.86,L2=0.74,L1=1.49   # 줄자 값(m) 넣어 비교 → CSV
"""
import argparse
import csv
import os
import sys

import numpy as np

MAPS = {m: os.path.expanduser(f'~/p3_{m}') for m in 'ABC'}
OUT = os.path.expanduser('~/waffle-mpx-lyrical/artifacts/measure_20261212')


def load(base):
    import yaml
    from PIL import Image
    y = yaml.safe_load(open(base + '.yaml'))
    im = np.array(Image.open(os.path.join(os.path.dirname(base), y['image'])))
    occ = np.argwhere(im < 100)
    res = float(y['resolution']); ox, oy = y['origin'][:2]; H = im.shape[0]
    return np.c_[ox + (occ[:, 1] + .5) * res, oy + (H - occ[:, 0] - .5) * res], res


def _kde_peaks(v, sigma=0.03, k=2):
    g = np.arange(v.min() - .1, v.max() + .1, .005)
    d = np.exp(-0.5 * ((g[:, None] - v[None, :]) / sigma) ** 2).sum(1)
    return g, d


def align(P):
    """벽이 축에 나란해지는 각. 칸(5 cm) 양자화 때문에 뾰족한 히스토그램은 0°를 편애하므로,
    σ 3 cm로 부드럽게 한 분포에서 양쪽 끝 벽 봉우리 높이 합이 가장 큰 각을 고른다."""
    best = None
    for a in np.radians(np.arange(-8, 8.001, 0.25)):
        c, s = np.cos(a), np.sin(a)
        Q = P @ np.array([[c, -s], [s, c]]).T
        sc = 0.0
        for ax in (0, 1):
            g, d = _kde_peaks(Q[:, ax])
            n = len(g) // 4
            sc += d[:n].max() + d[-n:].max()
        if best is None or sc > best[0]:
            best = (sc, a, Q)
    return best[1], best[2]


def _peak(v, lo, hi):
    m = (v >= lo) & (v <= hi)
    if m.sum() < 3:
        return None, int(m.sum())
    g, d = _kde_peaks(v[m], sigma=0.02)
    return float(g[np.argmax(d)]), int(m.sum())


def walls(Q):
    """바깥 벽: 양끝 15 cm 띠 안 봉우리. 칸막이: 위 · 아래 절반 안쪽 점의 x 봉우리(라이다가 양면을 보면 두께 중심)."""
    x, y = Q[:, 0], Q[:, 1]
    x0, x1, y0, y1 = np.percentile(x, 2), np.percentile(x, 98), np.percentile(y, 2), np.percentile(y, 98)
    left, _ = _peak(x, x0 - .05, x0 + .15); right, _ = _peak(x, x1 - .15, x1 + .05)
    bot, _ = _peak(y, y0 - .05, y0 + .15); top, _ = _peak(y, y1 - .15, y1 + .05)
    inner = (x > left + 0.20) & (x < right - 0.20) & (y > bot + 0.08) & (y < top - 0.08)
    mid_y = (bot + top) / 2
    i2, n_up = _peak(x[inner & (y > mid_y)], left + .2, right - .2)
    i1, n_dn = _peak(x[inner & (y < mid_y)], left + .2, right - .2)
    return dict(left=left, right=right, bot=bot, top=top, i2=i2, i1=i1, n_up=n_up, n_dn=n_dn)


def dists(w):
    d = dict(W=w['right'] - w['left'], H=w['top'] - w['bot'])
    d['L2'] = None if w['i2'] is None else w['i2'] - w['left']
    d['L1'] = None if w['i1'] is None else w['i1'] - w['left']
    return d


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--tape', default='', help='줄자 값 m, 예: W=2.20,H=1.86,L2=0.74,L1=1.49')
    a = ap.parse_args(argv)
    tape = {}
    for kv in filter(None, a.tape.split(',')):
        k, v = kv.split('='); tape[k.strip()] = float(v)
    rows = []
    for m, base in MAPS.items():
        P, res = load(base)
        ang, Q = align(P)
        w = walls(Q)
        d = dists(w)
        print(f'지도 {m}: 회전 {np.degrees(ang):+.1f}°, 칸 {res:.2f} m, 칸막이 점 위 {w["n_up"]} · 아래 {w["n_dn"]}')
        for k in ('W', 'H', 'L2', 'L1'):
            v = d[k]
            t = tape.get(k)
            diff = None if (v is None or t is None) else round((v - t) * 100, 1)
            if t is None:
                tail = ''
            elif diff is None:
                tail = f' · 줄자 {t:.3f} m · 차이 계산 불가(지도에서 안 보임)'
            else:
                tail = f' · 줄자 {t:.3f} m · 차이 {diff:+.1f} cm'
            print(f'  {k:2s} 지도 {"미관측" if v is None else f"{v:.3f} m"}' + tail)
            rows.append(dict(map=m, name=k, map_m=None if v is None else round(v, 3), tape_m=t, diff_cm=diff))
    if tape:
        os.makedirs(OUT, exist_ok=True)
        p = os.path.join(OUT, 'slam_compare.csv')
        with open(p, 'w', newline='') as fh:
            wr = csv.DictWriter(fh, fieldnames=['map', 'name', 'map_m', 'tape_m', 'diff_cm'])
            wr.writeheader(); wr.writerows(rows)
        print(f'기록: {p}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
