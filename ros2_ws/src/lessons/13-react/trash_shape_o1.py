#!/usr/bin/env python3
"""TRASH-GRASP O1 (12-10 밤 늦게, Lv3 TRASH-GRASP-01 O1~O4 범위 승인) — 원주 자료로 물품 모양 재기. 로봇 0·GPU 0, 입력은 읽기만.

설계 TRASH_GRASP_DESIGN_20261210.md(3e1c882f) §7 O1: 깊이로 H(꼭대기 높이)·바닥 사각형(L, S, θ)·잡는 높이 띠 폭 W(방향별)를 잰다.
- 자료: 12-07 원주 5품목 세움·눕힘(index_v1c_360, 사용자 검토 상자 box_rev)과 12-10 찌그러짐(index_crushed_v3_360, box_rev).
  둘 다 640×360(12-07은 480에서 변환한 것). 카메라 자세는 원본 frames.jsonl의 cam_to_odom.
- 한 장: 상자 안 깊이 → odom 점, 그 장 전체로 바닥 평면 맞춤(orbit_auto_roi.fit_floor) → 바닥 위 높이 h.
  물품 점 = 상자 안·H_OBJ_MIN < h < H_OBJ_MAX·원주 대상 중심(target_odom)에서 R_OBJ 안.
- 닫는 방향 = 카메라→물품 수평 방향에 수직(손목 카메라는 팔 방향을 봄, 손목 roll 없음 — 설계 §2).
  A(옆 잡기) 띠: 꼭대기 −.012부터 5 mm씩 내려가며 그 띠와 바로 아래 띠의 폭 차 ≤ 5 mm인 첫 띠의 폭 W_A.
  B(위에서 잡기) 띠: 높이 절반 ±2.5 mm의 폭 W_B.
- 한 회차 합침: 모든 장의 물품 점을 odom에서 합친 H만 기준으로 쓴다. 합친 L·S·θ는 원주 중 odom 어긋남(12-07 11 %)으로
  점이 번져 실제보다 크게 나온다(1차 실행 artifacts/trash_shape_o1: 누운 초코 .328×.206 vs 실제 .118×.050) → 참고로만 남김.
  축 각(보는 방향 ↔ 물품 긴 축)은 그 장 한 장으로 잰 바닥 사각형 방향 θ1을 쓴다(2차 실행부터).
- 결과는 '깊이로 잰 값'이다. 실물 정답(그리퍼로 잡힌 간격)이 아니다(설계 §8).

    python3 lessons/13-react/trash_shape_o1.py run     # artifacts/trash_shape_o1/(새 폴더, 있으면 거부)
"""
import json, math, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
sys.path.insert(0, str(HERE))
import orbit_auto_roi as OAR   # noqa: E402  fit_floor만 씀(읽기)

OUT = REPO / 'artifacts/trash_shape_o1_v2'   # 1차 artifacts/trash_shape_o1은 합친 축 각을 써서 기록으로만 둠
ORBIT_INDEX = REPO / 'artifacts/orbit_train_v1_360/index_v1c_360.jsonl'
ORBIT_360, ORBIT_SRC = REPO / 'artifacts/orbit_real_v1_360', REPO / 'artifacts/orbit_real_v1'
CRUSH_INDEX = REPO / 'artifacts/crushed_index_v3_360/index_crushed_v3_360.jsonl'
CRUSH_360 = REPO / 'artifacts/orbit_multi_360'

H_OBJ_MIN, H_OBJ_MAX = .012, .25    # 바닥 위 물품 점 높이(m). 바닥 맞춤 허용 .008보다 위
R_OBJ = .13                         # 대상 중심에서 물품 점 수평 반경(가장 긴 물품 .170의 절반 + 위치 오차)
TOP_DROP, BAND, BAND_STEP, BAND_AGREE = .012, .005, .005, .005
BAND_MIN_PTS = 20
MID_HALF = .0025
PCT = (2, 98)                       # 폭·길이 = 2~98 % 범위(가장자리 날림 화소 버림)
W_LIMITS = (.060, .070)             # 설계 초안 W_MAX .060(옆 여유 ±5)과 손끝 최대 .070
FUSE_PER_FRAME = 400
TRUTH = {   # (H, L, S) m — AGENTS·TRACK_ITEMS_MEASURED. 세움은 L=S=지름(원통) 또는 50×37(팩)
    ('coke250', 'standing'): (.133, .0525, .0525), ('coke250', 'lying'): (.0525, .133, .0525),
    ('pokeball_soda220_label', 'standing'): (.170, .0528, .0528), ('pokeball_soda220_label', 'lying'): (.0528, .170, .0528),
    ('pokeball_soda220_nolabel', 'standing'): (.170, .0528, .0528), ('pokeball_soda220_nolabel', 'lying'): (.0528, .170, .0528),
    ('chocoemong190_choco', 'standing'): (.118, .050, .037), ('chocoemong190_matcha', 'standing'): (.118, .050, .037),
    ('chocoemong190_choco', 'lying_wide'): (.037, .118, .050), ('chocoemong190_matcha', 'lying_wide'): (.037, .118, .050),
    ('chocoemong190_choco', 'lying_narrow'): (.050, .118, .037), ('chocoemong190_matcha', 'lying_narrow'): (.050, .118, .037),
}


# ---------------------------------------------------------------- 순수 계산(가짜 시험)
def cloud(depth_mm, K, T):
    """깊이(mm) → odom 점 (H, W, 3)과 유효 표시. K는 9칸(행 우선)."""
    D = np.asarray(depth_mm, np.float64) / 1000.
    H, W = D.shape
    v, u = np.mgrid[0:H, 0:W]
    pc = np.stack([(u - K[2]) * D / K[0], (v - K[5]) * D / K[4], D], -1)
    T = np.asarray(T, float)
    return pc @ T[:3, :3].T + T[:3, 3], (D > .15) & (D < 1.5)


def floor_height(P, ok, base_xy, seed=0):
    """그 장 전체로 바닥 평면(orbit_auto_roi.fit_floor) → 바닥 위 높이 h(H, W) 또는 None."""
    r = np.hypot(P[..., 0] - base_xy[0], P[..., 1] - base_xy[1])
    m = ok & (r > .25) & (P[..., 2] < .10)
    if m.sum() < 500:
        return None
    fl = OAR.fit_floor(P[m], np.random.default_rng(seed))
    if fl is None or fl[2] < .5:
        return None
    n, d, _ = fl
    return P @ n + d


def object_points(P, ok, h, box, target_xy, r_obj=R_OBJ, D=None):
    """상자(x, y, w, h 화소) 안·높이·대상 반경 조건 → (점 N×3, 높이 N[, 깊이 N]). D(깊이 m)를 주면 깊이도 돌려줌."""
    x, y, w, hh = (int(round(v)) for v in box)
    m = np.zeros(ok.shape, bool)
    m[max(0, y):y + hh, max(0, x):x + w] = True
    m &= ok & (h > H_OBJ_MIN) & (h < H_OBJ_MAX)
    m &= np.hypot(P[..., 0] - target_xy[0], P[..., 1] - target_xy[1]) < r_obj
    return (P[m], h[m]) if D is None else (P[m], h[m], np.asarray(D)[m])


def extent(v):
    lo, hi = np.percentile(v, PCT)
    return float(hi - lo)


def band_extent(v, px_m):
    """띠 폭(닫는 방향). 한 장에서 보이는 면의 점은 화면 가로로 고르게 놓이므로 2~98 % 범위는 전체의 96 % → ÷.96,
    그리고 화소 중심이 맞은 것만 점이 되어 양 끝 반 화소씩 빠짐 → + 한 화소(깊이/fx). 둘 다 기하에서 나온 보정(시험: 합성 원통)."""
    return extent(v) / (1 - (PCT[0] + 100 - PCT[1]) / 100) + px_m


def min_rect(xy, step_deg=1.):
    """바닥 투영 점 → (L 긴 변, S 짧은 변, θ 긴 변 방향 rad [0, π)). 각도마다 2~98 % 폭, 넓이 최소."""
    xy = np.asarray(xy, float)
    best = None
    for a in np.arange(0., 180., step_deg):
        t = math.radians(a)
        e1, e2 = np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])
        w1, w2 = extent(xy @ e1), extent(xy @ e2)
        if best is None or w1 * w2 < best[0]:
            best = (w1 * w2, w1, w2, t)
    _, w1, w2, t = best
    return (w1, w2, t) if w1 >= w2 else (w2, w1, (t + math.pi / 2) % math.pi)


def close_axis(cam_xy, centre_xy):
    """닫는 방향(수평, 카메라→물품에 수직) 단위 벡터와 보는 방향 각(rad)."""
    u = np.asarray(centre_xy, float) - np.asarray(cam_xy, float)
    u /= np.linalg.norm(u)
    return np.array([-u[1], u[0]]), math.atan2(u[1], u[0])


def band_widths(Q, h, e, top, px_m=0.):
    """꼭대기 −.012부터 5 mm 띠마다 닫는 방향 폭 [(띠 가운데 높이, 폭 또는 None)]."""
    out = []
    hi = top - TOP_DROP
    while hi - BAND >= H_OBJ_MIN:
        m = (h >= hi - BAND) & (h < hi)
        out.append((round(hi - BAND / 2, 4), band_extent(Q[m, :2] @ e, px_m) if m.sum() >= BAND_MIN_PTS else None))
        hi -= BAND_STEP
    return out


def pick_band(bands):
    """설계 §3-A: 폭 차 ≤ 5 mm인 첫 띠(위에서부터) → (높이, 폭) 또는 None."""
    for (h0, w0), (_, w1) in zip(bands, bands[1:]):
        if w0 is not None and w1 is not None and abs(w0 - w1) <= BAND_AGREE:
            return h0, w0
    return None


def measure(Q, h, cam_xy, px_m=0.):
    """한 장의 물품 점 → 잰 모양. px_m = 물품 거리에서 화소 한 칸 크기(m, 깊이 중앙값/fx). 점이 모자라면 None."""
    if len(Q) < 3 * BAND_MIN_PTS:
        return None
    top = float(np.percentile(h, 98))
    c = np.median(Q[:, :2], 0)
    e, view = close_axis(cam_xy, c)
    bands = band_widths(Q, h, e, top, px_m)
    A = pick_band(bands)
    mid = (h >= top / 2 - MID_HALF) & (h < top / 2 + MID_HALF)
    L, S, th = min_rect(Q[:, :2])
    return dict(H=round(top, 4), centre=[round(float(v), 4) for v in c], view=round(view, 4),
                W_A=None if A is None else round(A[1], 4), h_A=None if A is None else A[0],
                W_B=round(band_extent(Q[mid, :2] @ e, px_m), 4) if mid.sum() >= BAND_MIN_PTS else None,
                L1=round(L, 4), S1=round(S, 4), th1=round(th, 4), n=int(len(Q)))


def fold_angle(view, axis):
    """보는 방향과 물품 긴 축 사이 각을 [0°, 90°]로 접음(0 = 긴 축을 따라 봄 → 닫는 방향이 짧은 변)."""
    a = abs(math.degrees(math.remainder(view - axis, math.pi)))
    return min(a, 180. - a) if a > 90 else a


def summarise(rows, fused, truth):
    """회차 요약: 합친 모양 vs 실측 치수, 한 장 W_A·W_B 분포와 W ≤ 한계 비율, 축 각 묶음별 W_B 중앙값."""
    def dist(v):
        v = np.array([x for x in v if x is not None], float)
        return None if not v.size else dict(n=int(v.size), med=round(float(np.median(v)), 4),
                                            p10=round(float(np.percentile(v, 10)), 4), p90=round(float(np.percentile(v, 90)), 4),
                                            **{f'le_{int(l * 1000)}': round(float((v <= l).mean()), 3) for l in W_LIMITS})
    out = dict(n_frames=len(rows), fused=fused, truth=None if truth is None else dict(zip(('H', 'L', 'S'), truth)),
               H1=dist(r['H'] for r in rows), W_A=dist(r['W_A'] for r in rows), W_B=dist(r['W_B'] for r in rows),
               S1=dist(r['S1'] for r in rows), L1=dist(r['L1'] for r in rows))
    bins = {}
    for r in rows:
        if r['W_B'] is not None and r['L1'] > r['S1'] * 1.3:      # 긴 축이 분명한 장만(정사각에 가까우면 θ1이 뜻 없음)
            k = int(fold_angle(r['view'], r['th1']) // 15) * 15
            bins.setdefault(min(k, 75), []).append(r['W_B'])
    out['W_B_by_axis_deg'] = {f'{k}-{k + 15}': dict(n=len(v), med=round(float(np.median(v)), 4),
                                                     **{f'le_{int(l * 1000)}': round(float((np.array(v) <= l).mean()), 3) for l in W_LIMITS})
                              for k, v in sorted(bins.items())}
    return out


def bias(rows, key, truth_w, max_axis_deg=None):
    """폭 치우침(잰 − 실측): 원통처럼 보는 방향과 상관없이 폭이 같은 경우(세운 콜라 W_A), 또는 긴 축을 따라 본 장(누운 콜라 W_B, 축 각 ≤ max)만."""
    e = [r[key] - truth_w for r in rows if r.get(key) is not None and
         (max_axis_deg is None or (r['L1'] > r['S1'] * 1.3 and fold_angle(r['view'], r['th1']) <= max_axis_deg))]
    if not e:
        return None
    e = np.array(e)
    return dict(n=int(e.size), med=round(float(np.median(e)), 4), p10=round(float(np.percentile(e, 10)), 4),
                p90=round(float(np.percentile(e, 90)), 4), p90_abs=round(float(np.percentile(np.abs(e), 90)), 4))


# ---------------------------------------------------------------- 자료
def _jsonl(p):
    return [json.loads(x) for x in Path(p).read_text().splitlines() if x.strip()]


def laps():
    """[(종류, 회차키, item, orientation, shape, 장 목록[(색인 행, 원본 frame)], K, 깊이 폴더)]."""
    out = []
    groups = {}
    for r in _jsonl(ORBIT_INDEX):
        if r.get('review') == 'ok' and r.get('box_rev') and not r.get('occluded') and r.get('split') != 'excluded':
            groups.setdefault(('orbit', r['rgb'].split('/')[0], r['lap']), []).append(r)
    for r in _jsonl(CRUSH_INDEX):
        if r.get('review') == 'ok' and r.get('box_rev') and not r.get('occluded'):
            groups.setdefault(('crushed', r['run'], r['lap']), []).append(r)
    for (kind, run, lap), R in sorted(groups.items()):
        root = ORBIT_360 if kind == 'orbit' else CRUSH_360
        base360 = root / run / lap
        src = (ORBIT_SRC if kind == 'orbit' else CRUSH_360) / run / lap
        F = {f['i']: f for f in _jsonl(src / 'frames.jsonl')}
        K = json.loads((base360 / 'camera_info.json').read_text())['k']
        R0 = R[0]
        out.append(dict(kind=kind, key=f'{run}/{lap}', item=R0['item'], orientation=R0['orientation'],
                        shape=R0.get('shape_id', R0['item']), base_item=R0.get('base_item', R0['item']),
                        frames=[(r, F[r['i']]) for r in sorted(R, key=lambda r: r['i']) if r['i'] in F], K=K, root=root))
    return out


def run():
    from PIL import Image
    if OUT.exists():
        sys.exit(f'stop: {OUT} exists')
    OUT.mkdir(parents=True)
    t0 = time.monotonic()
    res, per_frame = {}, []
    for L in laps():
        rows, fusedQ, fusedh = [], [], []
        rng = np.random.default_rng(0)
        for r, f in L['frames']:
            d = np.asarray(Image.open(L['root'] / r['depth']))
            P, ok = cloud(d, L['K'], f['cam_to_odom'])
            h = floor_height(P, ok, f['odom'][:2])
            if h is None:
                rows.append(dict(i=r['i'], fail='바닥 평면 못 찾음'))
                continue
            Q, hq, Dq = object_points(P, ok, h, r['box_rev'], f['target_odom'], D=d / 1000.)
            cam = np.asarray(f['cam_to_odom'])[:2, 3]
            m = measure(Q, hq, cam, float(np.median(Dq)) / L['K'][0] if len(Dq) else 0.)
            if m is None:
                rows.append(dict(i=r['i'], fail=f'물품 점 {len(Q)}개'))
                continue
            rows.append(dict(i=r['i'], **m))
            k = rng.choice(len(Q), min(len(Q), FUSE_PER_FRAME), replace=False)
            fusedQ.append(Q[k]); fusedh.append(hq[k])
        good = [x for x in rows if 'fail' not in x]
        fused = None
        if fusedQ:
            Qa, ha = np.vstack(fusedQ), np.concatenate(fusedh)
            Lf, Sf, th = min_rect(Qa[:, :2])
            fused = dict(H=round(float(np.percentile(ha, 98)), 4), L_smeared=round(Lf, 4), S_smeared=round(Sf, 4), n=int(len(Qa)),
                         note='L·S는 odom 어긋남으로 번진 값(참고만)')
        truth = TRUTH.get((L['item'], L['orientation']))
        s = summarise(good, fused, truth)
        if L['kind'] == 'orbit' and L['item'] == 'coke250' and L['orientation'] == 'standing':
            s['bias_W_A_vs_52_5'] = bias(good, 'W_A', .0525)
        if L['kind'] == 'orbit' and L['item'] == 'coke250' and L['orientation'] == 'lying':
            s['bias_W_B_axis_le15_vs_52_5'] = bias(good, 'W_B', .0525, 15)
        s.update(kind=L['kind'], item=L['item'], orientation=L['orientation'], shape=L['shape'],
                 n_fail=len(rows) - len(good), fails=sorted({x['fail'] for x in rows if 'fail' in x})[:3])
        res[L['key']] = s
        per_frame += [dict(lap=L['key'], **x) for x in rows]
        print(f"{L['key']}: {len(good)}/{len(rows)}  fused {fused}", flush=True)
    (OUT / 'per_frame.jsonl').write_text(''.join(json.dumps(x, ensure_ascii=False) + '\n' for x in per_frame))
    meta = dict(created=time.strftime('%Y-%m-%d %H:%M:%S'), seconds=round(time.monotonic() - t0),
                code_sha256=__import__('hashlib').sha256(Path(__file__).read_bytes()).hexdigest(),
                constants=dict(H_OBJ_MIN=H_OBJ_MIN, H_OBJ_MAX=H_OBJ_MAX, R_OBJ=R_OBJ, TOP_DROP=TOP_DROP, BAND=BAND,
                               BAND_AGREE=BAND_AGREE, MID_HALF=MID_HALF, PCT=PCT, W_LIMITS=W_LIMITS),
                inputs=dict(orbit_index=str(ORBIT_INDEX.relative_to(REPO)), crushed_index=str(CRUSH_INDEX.relative_to(REPO))),
                wording='깊이로 잰 값(실물 정답 아님). 닫는 방향 = 카메라→물품 수평 방향에 수직으로 근사.')
    (OUT / 'results.json').write_text(json.dumps(dict(meta=meta, laps=res), indent=1, ensure_ascii=False))
    print('done', meta['seconds'], 's')


if __name__ == '__main__':
    {'run': run}[sys.argv[1]]()
