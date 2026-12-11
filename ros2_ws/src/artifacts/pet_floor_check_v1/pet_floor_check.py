#!/usr/bin/env python3
"""PET_TRANSPARENT_DESIGN_20261210.md §3-1(e9c019cb) 고정 방법대로 1회 계산. 깊이로 거리 안 재는 '바닥 닿는 줄 + 바닥 평면' 방법의 오차."""
import json, math, sys
from collections import defaultdict
from pathlib import Path
import numpy as np, cv2
R = Path('/home/pa4/waffle-mpx-lyrical/artifacts')
OUT = R / 'pet_floor_check_v1'
GEO = {  # (몸 반지름(카메라 쪽 앞면→중심), 높이, 꼭대기 앞 끝 반지름)
    'pokeball_soda220_nolabel': (0.0264, 0.170, 0.0115), 'pokeball_soda220_label': (0.0264, 0.170, 0.0115),
    'coke250': (0.02625, 0.133, 0.026), 'chocoemong190_choco': (0.0185, 0.118, 0.0185), 'chocoemong190_matcha': (0.0185, 0.118, 0.0185)}
WIN, SPREAD, CHECK = 40, 60.0, 0.02
rng = np.random.default_rng(0)
rows = [json.loads(l) for l in open(R / 'orbit_train_v1/index_v1c.jsonl')]
rows = [r for r in rows if r['orientation'] == 'standing' and r.get('review') in ('ok', None) and not r.get('occluded') and r.get('box_rev')]
laps = defaultdict(list)
for r in rows:
    laps[r['lap']].append(r)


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
    n, d0 = best
    m = np.abs(P @ n + d0) < 0.01
    c = P[m].mean(0); u, s_, vt = np.linalg.svd(P[m] - c); n = vt[2]; d0 = -n @ c
    if d0 < 0: n, d0 = -n, -d0          # 카메라가 + 쪽(up = n)
    if not 0.15 < d0 < 0.45: return None
    return n, d0, bn


def solve_height(K, n, d0, F, uh, R_, H_, rt, vtop):
    def v_of(D):
        C = F + (D + R_) * uh
        T = C - rt * uh + H_ * n
        return K[1, 1] * T[1] / T[2] + K[1, 2]
    lo, hi = 0.12, 1.6
    flo, fhi = v_of(lo) - vtop, v_of(hi) - vtop
    if flo * fhi > 0: return None
    for _ in range(50):
        mid = 0.5 * (lo + hi); fm = v_of(mid) - vtop
        if flo * fm <= 0: hi, fhi = mid, fm
        else: lo, flo = mid, fm
    return 0.5 * (lo + hi) + R_     # 앞 끝 거리 → 중심 거리


res = defaultdict(list)
for lap, rs in laps.items():
    run = rs[0]['rgb'].split('/')[0]
    ld = R / 'orbit_real_v1' / run / lap
    fr = {json.loads(l)['i']: json.loads(l) for l in open(ld / 'frames.jsonl')}
    ci = json.load(open(ld / 'camera_info.json')); K = np.array(ci['k']).reshape(3, 3); Ki = np.linalg.inv(K)
    item = rs[0]['item']; R_, H_, rt = GEO[item]
    rs = sorted([r for r in rs if r['i'] in fr], key=lambda r: r['i'])
    ray = {}
    for r in rs:
        f = fr[r['i']]; T = np.array(f['cam_to_odom'])
        x, y, w, h = r['box_rev']
        d = T[:3, :3] @ (Ki @ np.array([x + w / 2, y + h / 2, 1.0]))
        dh = d[:2] / np.linalg.norm(d[:2])
        ray[r['i']] = (T[:2, 3], dh, math.atan2(dh[1], dh[0]))
    ids = sorted(ray)
    for r in rs[::2]:
        i = r['i']; f = fr[i]; T = np.array(f['cam_to_odom'])
        nb = [j for j in ids if abs(j - i) <= WIN]
        az = np.unwrap([ray[j][2] for j in nb])
        if np.degrees(az.max() - az.min()) < SPREAD:
            res[(item, 'no_truth')].append(1); continue
        A = np.zeros((2, 2)); b = np.zeros(2)
        for j in nb:
            p, dh, _ = ray[j]; M = np.eye(2) - np.outer(dh, dh); A += M; b += M @ p
        Ct = np.linalg.solve(A, b)
        cam = T[:2, 3]; Dt = float(np.linalg.norm(Ct - cam))
        fwd = T[:2, 2] / np.linalg.norm(T[:2, 2])           # 광축의 수평 성분(기울기 오차 영향 작음)
        bt = math.degrees(math.atan2(np.cross(fwd, Ct - cam), fwd @ (Ct - cam)))
        dep = cv2.imread(str(R / 'orbit_real_v1' / run / lap / 'depth' / Path(r['depth']).name), cv2.IMREAD_UNCHANGED)
        if dep is None:
            continue
        Hh, Ww = dep.shape; x, y, w, h = r['box_rev']
        vv, uu = np.mgrid[int(y + 0.6 * h):Hh:2, max(0, int(x - 1.5 * w)):min(Ww, int(x + 2.5 * w)):2]
        keep = ~((uu >= x - 10) & (uu <= x + w + 10) & (vv >= y - 10) & (vv <= y + h + 10))
        uu, vv = uu[keep], vv[keep]; z = dep[vv, uu].astype(float) / 1000.0
        ok = (z > 0.15) & (z < 1.5)
        P = (np.stack([uu[ok], vv[ok], np.ones(ok.sum())], 1) @ Ki.T) * z[ok, None]
        pf = plane_fit(P) if len(P) > 300 else None
        if pf is None:
            res[(item, 'reject')].append(dict(i=i, why='plane')); continue
        n, d0, ninl = pf
        F = -d0 * n
        rb = Ki @ np.array([x + w / 2, y + h - 0.5, 1.0])
        t = -d0 / (n @ rb); Pf = t * rb
        v = Pf - F; uh = v / np.linalg.norm(v)
        Dm = float(np.linalg.norm(v)) + R_
        fwdp = np.array([0, 0, 1.0]) - (np.array([0, 0, 1.0]) @ n) * n; fwdp /= np.linalg.norm(fwdp)
        bm = math.degrees(math.atan2(np.cross(fwdp, uh) @ n, fwdp @ uh))
        Dh = solve_height(K, n, d0, F, uh, R_, H_, rt, y + 0.5)
        # 참고: 깊이 앞면(상자 가운데 50 % 열, 유효 중앙값) → 평면 위 거리 + 반지름
        bx = dep[y:y + h, int(x + 0.25 * w):int(x + 0.75 * w)].astype(float) / 1000.0
        vz = bx[(bx > 0.15) & (bx < 1.5)]
        Dd = None
        if len(vz) > 30:
            vy, vx = np.nonzero((bx > 0.15) & (bx < 1.5))
            Q = (np.stack([vx + int(x + 0.25 * w), vy + y, np.ones(len(vx))], 1) @ Ki.T) * bx[vy, vx][:, None]
            q = np.median(Q, 0); qh = q - (q @ n + d0) * n
            Dd = float(np.linalg.norm(qh - F)) + R_
        rec = dict(i=i, lap=lap, Dt=round(Dt, 4), Dm=round(Dm, 4), Dh=None if Dh is None else round(Dh, 4), Dd=None if Dd is None else round(Dd, 4),
                   err=round(Dm - Dt, 4), berr=round(bm - bt, 3), cam_h=round(d0, 4), inl=ninl, depth_err=None if Dd is None else round(Dd - Dt, 4))
        if Dh is None or abs(Dh - Dm) > CHECK:
            rec['why'] = 'height_check'; res[(item, 'reject')].append(rec); continue
        res[(item, 'ok')].append(rec)

summ = {}
for item in GEO:
    ok, rj = res[(item, 'ok')], res[(item, 'reject')]
    nt = len(res[(item, 'no_truth')])
    n_all = len(ok) + len(rj)
    if not n_all:
        continue
    e = np.abs([r['err'] for r in ok]); be = np.abs([r['berr'] for r in ok])
    de = np.abs([r['depth_err'] for r in ok + rj if isinstance(r, dict) and r.get('depth_err') is not None])
    s = dict(n=n_all, no_truth=nt, ok=len(ok), reject=len(rj), reject_frac=round(len(rj) / n_all, 3),
             reject_why={w: sum(1 for r in rj if r.get('why') == w) for w in ('plane', 'height_check')},
             dist_err_p50=round(float(np.percentile(e, 50)), 4) if len(e) else None, dist_err_p90=round(float(np.percentile(e, 90)), 4) if len(e) else None,
             dist_err_mean_signed=round(float(np.mean([r['err'] for r in ok])), 4) if ok else None,
             bear_err_p90=round(float(np.percentile(be, 90)), 3) if len(be) else None,
             depth_ref_err_p50=round(float(np.percentile(de, 50)), 4) if len(de) else None, depth_ref_err_p90=round(float(np.percentile(de, 90)), 4) if len(de) else None,
             cam_h_median=round(float(np.median([r['cam_h'] for r in ok])), 4) if ok else None)
    s['pass'] = bool(s['dist_err_p90'] is not None and s['dist_err_p90'] <= 0.010 and s['bear_err_p90'] <= 1.5 and s['reject_frac'] <= 0.30)
    summ[item] = s
    print(item, json.dumps(s, ensure_ascii=False))
json.dump(dict(prereg='PET_TRANSPARENT_DESIGN_20261210.md §3-1 e9c019cb', summary=summ,
               rows={f'{k[0]}|{k[1]}': v for k, v in res.items() if k[1] != 'no_truth'}), open(OUT / 'result_v1.json', 'w'), ensure_ascii=False, indent=1)
