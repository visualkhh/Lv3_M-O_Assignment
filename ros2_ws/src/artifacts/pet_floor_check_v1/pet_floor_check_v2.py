#!/usr/bin/env python3
"""PET_TRANSPARENT_DESIGN §3-2 v2(1c0734f5): 자동 상자(box_auto) vs 사용자 검토 상자(box_rev) 아래 끝 → 바닥 방식 거리 차이."""
import json, math
from collections import defaultdict
from pathlib import Path
import numpy as np, cv2
R = Path('/home/pa4/waffle-mpx-lyrical/artifacts')
RAD = {'pokeball_soda220_nolabel': 0.0264, 'pokeball_soda220_label': 0.0264, 'coke250': 0.02625,
       'chocoemong190_choco': 0.0185, 'chocoemong190_matcha': 0.0185}
rng = np.random.default_rng(0)
rows = [json.loads(l) for l in open(R / 'orbit_train_v1/index_v1c.jsonl')]
rows = [r for r in rows if r['orientation'] == 'standing' and r.get('review') in ('ok', None) and not r.get('occluded') and r.get('box_rev')]
by = defaultdict(list)
for r in rows:
    by[r['lap']].append(r)


def plane_fit(P):
    best, bn = None, 0
    for _ in range(150):
        s = P[rng.choice(len(P), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0]); nn = np.linalg.norm(n)
        if nn < 1e-9: continue
        n = n / nn; d0 = -n @ s[0]
        k = int((np.abs(P @ n + d0) < 0.01).sum())
        if k > bn: bn, best = k, (n, d0)
    if best is None or bn < 200: return None
    n, d0 = best; m = np.abs(P @ n + d0) < 0.01
    c = P[m].mean(0); n = np.linalg.svd(P[m] - c)[2][2]; d0 = -n @ c
    if d0 < 0: n, d0 = -n, -d0
    return (n, d0) if 0.15 < d0 < 0.45 else None


def floor_dist(box, Ki, n, d0, R_):
    x, y, w, h = box
    rb = Ki @ np.array([x + w / 2, y + h - 0.5, 1.0])
    den = n @ rb
    if den >= 0: return None, None
    Pf = (-d0 / den) * rb; F = -d0 * n; v = Pf - F
    return float(np.linalg.norm(v)) + R_, v / np.linalg.norm(v)


out = defaultdict(lambda: dict(diff=[], bdiff=[], no_auto=0, no_plane=0, n=0))
for lap, rs in by.items():
    run = rs[0]['rgb'].split('/')[0]; ld = R / 'orbit_real_v1' / run / lap
    K = np.array(json.load(open(ld / 'camera_info.json'))['k']).reshape(3, 3); Ki = np.linalg.inv(K)
    item = rs[0]['item']; e = out[item]
    for r in sorted(rs, key=lambda r: r['i'])[::2]:
        e['n'] += 1
        if not r.get('box_auto'):
            e['no_auto'] += 1; continue
        dep = cv2.imread(str(ld / 'depth' / Path(r['depth']).name), cv2.IMREAD_UNCHANGED)
        Hh, Ww = dep.shape
        x, y, w, h = r['box_rev']; xa, ya, wa, ha = r['box_auto']
        vv, uu = np.mgrid[int(y + 0.6 * h):Hh:2, max(0, int(x - 1.5 * w)):min(Ww, int(x + 2.5 * w)):2]
        ex = lambda X, Y, W_, H_: (uu >= X - 10) & (uu <= X + W_ + 10) & (vv >= Y - 10) & (vv <= Y + H_ + 10)  # noqa: E731
        keep = ~(ex(x, y, w, h) | ex(xa, ya, wa, ha))
        uu2, vv2 = uu[keep], vv[keep]; z = dep[vv2, uu2].astype(float) / 1000.0; ok = (z > 0.15) & (z < 1.5)
        P = (np.stack([uu2[ok], vv2[ok], np.ones(ok.sum())], 1) @ Ki.T) * z[ok, None]
        pf = plane_fit(P) if len(P) > 300 else None
        if pf is None:
            e['no_plane'] += 1; continue
        n, d0 = pf
        Dr, ur = floor_dist(r['box_rev'], Ki, n, d0, RAD[item]); Da, ua = floor_dist(r['box_auto'], Ki, n, d0, RAD[item])
        if Dr is None or Da is None:
            e['no_plane'] += 1; continue
        e['diff'].append(Da - Dr); e['bdiff'].append(math.degrees(math.acos(max(-1.0, min(1.0, float(ur @ ua))))))
summ = {}
for item, e in out.items():
    d = np.array(e['diff']); b = np.array(e['bdiff'])
    s = dict(n=e['n'], used=len(d), no_auto=e['no_auto'], no_plane=e['no_plane'], no_auto_frac=round(e['no_auto'] / e['n'], 3),
             absdiff_p50=round(float(np.percentile(np.abs(d), 50)), 4), absdiff_p90=round(float(np.percentile(np.abs(d), 90)), 4),
             signed_p10_50_90=np.round(np.percentile(d, [10, 50, 90]), 4).tolist(), bear_diff_p90=round(float(np.percentile(b, 90)), 3))
    s['pass'] = bool(s['absdiff_p90'] <= 0.010 and s['no_auto_frac'] <= 0.30)
    summ[item] = s; print(item, json.dumps(s, ensure_ascii=False))
json.dump(dict(prereg='PET_TRANSPARENT_DESIGN_20261210.md §3-2 1c0734f5', summary=summ), open(R / 'pet_floor_check_v1/result_v2.json', 'w'), ensure_ascii=False, indent=1)
