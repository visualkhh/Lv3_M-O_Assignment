"""누운 물품 잡기 규칙 — TRASH-GRASP O3 (2026-12-10 밤 늦게, 「VLA 261210 3」). ROS 없음, numpy만(Pi에서도 그대로 씀).

근거(바꾸지 않음):
  - O1 보고 Lv3 승인 Q2·Q3·Q4 (`lessons/13-react/TRASH_GRASP_O1_REPORT_20261210.md` 3a4187a1)
    Q2: 위에서 잡기(B)의 폭은 가운데 띠 하나가 아니라 **띠 폭 최댓값**으로 판정, W_MAX .060.
    Q3: 찌그러진 눕힘(짧은 변 > 그리퍼 최대 벌림 .0725)은 C → 건너뜀.
    Q4: 한 장 축으로 바로 내려가지 않음 → **끝 쪽 자리로 옮겨 다시 재기** → 폭 ≤ W_MAX면 B,
        아니면 그 자리에서 ±15° 돌려 한 번 더 보고, 그래도 아니면 건너뜀.
  - O2 결과 `artifacts/trash_grasp_o2_v1/results.json` 1a7dbf3a(prereg 5bf4377c) + Lv3 판정(12-10 밤 늦게):
    Q1 결과를 본 뒤 운영 기준을 .25 kg → 빈 물품 창으로 바꿈. Q2 견딤 < 인식 오차는 **기록만**(시도를 막지 않음).
    Q3 O3는 순수 함수·가짜 시험, '견딤 < 인식 오차'는 기록 필드.
  - 유지하는 안전 장치(Lv3 Q2): IK LIM_R6, 손가락–바닥 ≥ 2 mm, 하강 중 물품 위면 접촉 0, 팔–차체 FCL ≥ 10 mm, 900 mA 정지.
    Pi에서는 FCL·그리퍼 모형을 못 돌리므로 앞의 넷은 **O2가 계산해 통과한 창(link1에서 물품 중심까지 거리)** 안에서만 성립한다
    → 창 밖 거리에서는 내리지 않음(grasp_params가 None). 900 mA 정지는 search_spin 그대로.
"""
import math

import numpy as np

# ---- O1(trash_shape_o1 e2840a7a)과 같은 띠 재기 상수 ----
H_OBJ_MIN = .012
TOP_DROP, BAND, BAND_STEP = .012, .005, .005
BAND_MIN_PTS = 20
PCT = (2, 98)

W_MAX = .060                 # O1 Q2(완화 안 함)
GRIP_MAX_OPEN = .0725        # 그리퍼 최대 벌림(사용자 12-07 실측). 짧은 변이 이보다 크면 C(O1 Q3)
AXIS_TOL_DEG = 15.           # O1 Q4: 끝 쪽에서 보는 방향과 긴 축 차이 허용(기록·끝 자리 계산용)
TURN_RETRY_DEG = 15.         # O1 Q4: 다시 재기 실패 시 그 자리에서 돌 각
PERCEPTION_ASSUMED = .010    # 인식 옆 오차 가정(합성 시험 상한, 실물 미측정) — 기록만(Lv3 Q2·Q3)

O2_RESULTS_SHA = '1a7dbf3a2d7e4010'   # 아래 표의 출처(앞 16자)
O2_PREREG_SHA = '5bf4377c5fbdfc01'
O2B_RESULTS_SHA = 'bac2b1fd3026bad1'  # O2B-RECALC-01(12-11, Lv3 R1·R2): dz 0~.030 전부 시험 — src='o2b' 줄의 출처
O2B_PREREG_SHA = 'db90a774d87d555b'
WEDGE_NOTE = '경사면 마찰로 잡음 — 근거 약함'   # Lv3 O2B R2 (ii): wedge 줄은 화면·RUNLOG(grasp.note)에 남김

# ---- O2 결과에서 고른 잡기(φ .9, vertical = 위 +.06에서 관절 보간으로 내림). 창 = link1에서 물품 중심까지 수평 거리(m) ----
#   window_basis: 'empty_item' = 빈 물품 전류까지 통과한 창(Lv3 Q1 운영 기준), 'geom_only' = 기하만 통과(빈 물품 전류 창 없음).
#   dz: 패드 가운데 높이 = 바닥 + H/2 + dz (손가락–바닥 ≥ 2 mm인 가장 작은 dz, O2 격자 .0025).
#   inside: 수거함 안 놓기 깊이(m). O2 S3 놓기 창 안. 포켓볼은 창 [.095, .101]이라 지금 .08이 밖 → 창 가운데 .098(Lv3 Q2).
#   tol_*: 창 가운데에서 견딘 옆(m)·yaw(°) 오차(O2 S2) — 기록만.
LYING = {
    'coke250_lying': dict(H=.0525, across=.0525, L=.133, phi=.9, window=(.275, .305), basis='empty_item',
                          dz={.275: 0., .28: 0., .285: 0., .29: 0., .295: 0., .30: 0., .305: 0.},
                          x_target=.29, inside=.08, drop_window=(.0765, .1195), tol_lat=0., tol_yaw=0.,
                          pad_covers_half=True, lift_ma_empty=(807., 897.)),
    'choco_lying_narrow': dict(H=.050, across=.037, L=.118, phi=.9, window=(.275, .305), basis='empty_item',
                               dz={.275: 0., .28: 0., .285: 0., .29: 0., .295: 0., .30: 0., .305: 0.},
                               x_target=.29, inside=.08, drop_window=(.069, .127), tol_lat=.0, tol_yaw=0.,
                               pad_covers_half=True, lift_ma_empty=(808., 897.)),
    # O2B-RECALC-01(Lv3 R1): 초코 넓은 면 — 패드 .023~.052가 높이 .037 상자 수직 옆면에 약 14 mm(쐐기 없음). O2 v1 한 점 .315 대신
    'choco_lying_wide': dict(H=.037, across=.050, L=.118, phi=.9, window=(.275, .305), basis='empty_item', src='o2b',
                             dz={.275: .02, .28: .0125, .285: .0125, .29: .0125, .295: .0125, .30: .0125, .305: .0125},
                             x_target=.29, inside=.08, drop_window=(.069, .127), tol_lat=0., tol_yaw=0.,
                             pad_covers_half=False, lift_ma_empty=(800., 895.)),
    'pokeball_lying': dict(H=.0584, across=.0584, L=.170, phi=.9, window=(.32, .32), basis='geom_only',
                           dz={.32: .0125}, x_target=.32, inside=.098, drop_window=(.095, .101), tol_lat=0., tol_yaw=0., grip_w=.0528,
                           pad_covers_half=False, lift_ma_empty=(938., 938.)),
}
# 초코 좁은 면 φ.9 vertical 창 가운데(x .30) 옆 견딤은 −.0025~0(비대칭) → 대칭 견딤 0으로 적음(O2 tol).
# grip_w: 닫기 목표·잡음 판정 폭(search_spin grip_close_g3). 없으면 across. 포켓볼 across .0584는 O2의 외접 원통(보수적), 몸통 실제 .0528.

ITEM_VARIANTS = {
    'coke250': ['coke250_lying'],
    'pokeball_soda220_label': ['pokeball_lying'], 'pokeball_soda220_nolabel': ['pokeball_lying'],
    'chocoemong190_choco': ['choco_lying_narrow', 'choco_lying_wide'],
    'chocoemong190_matcha': ['choco_lying_narrow', 'choco_lying_wide'],
}


# ---------------------------------------------------------------- 재기
def _extent(v):
    lo, hi = np.percentile(v, PCT)
    return float(hi - lo)


def band_extent(v, px_m=0.):
    """O1 band_extent와 같음: 2~98 % 범위 ÷ .96 + 한 화소."""
    return _extent(v) / (1 - (PCT[0] + 100 - PCT[1]) / 100) + px_m


def close_axis(cam_xy, centre_xy):
    """닫는 방향(수평, 카메라→물품에 수직) 단위 벡터와 보는 방향 각(rad). O1과 같음."""
    u = np.asarray(centre_xy, float) - np.asarray(cam_xy, float)
    u = u / max(1e-9, float(np.linalg.norm(u)))
    return np.array([-u[1], u[0]]), math.atan2(u[1], u[0])


def band_widths(Q, h, e, top, px_m=0.):
    """O1과 같음: 꼭대기 −.012부터 5 mm 띠마다 닫는 방향 폭 [(띠 가운데 높이, 폭 또는 None)]."""
    out = []
    hi = top - TOP_DROP
    while hi - BAND >= H_OBJ_MIN:
        m = (h >= hi - BAND) & (h < hi)
        out.append((round(hi - BAND / 2, 4), band_extent(Q[m, :2] @ e, px_m) if m.sum() >= BAND_MIN_PTS else None))
        hi -= BAND_STEP
    return out


def footprint(xy, step_deg=1.):
    """바닥 투영 점 → (L 긴 변, S 짧은 변, θ 긴 변 방향 rad [0, π)). O1 min_rect와 같음."""
    xy = np.asarray(xy, float)
    best = None
    for a in np.arange(0., 180., step_deg):
        t = math.radians(a)
        e1, e2 = np.array([math.cos(t), math.sin(t)]), np.array([-math.sin(t), math.cos(t)])
        w1, w2 = _extent(xy @ e1), _extent(xy @ e2)
        if best is None or w1 * w2 < best[0]:
            best = (w1 * w2, w1, w2, t)
    _, w1, w2, t = best
    return (w1, w2, t) if w1 >= w2 else (w2, w1, (t + math.pi / 2) % math.pi)


def measure_lying(Q, h, cam_xy, px_m=0.):
    """한 장의 물품 점(Q: N×2 이상 바닥 xy, h: 바닥 위 높이) → 잰 값. 점이 모자라면 None.
    width_max = 띠 폭 최댓값(Q2 판정값), width_mid = 가운데 높이 띠(기록 — 작게 잴 수 있음), S1·L1·th1 = 바닥 투영."""
    Q = np.asarray(Q, float); h = np.asarray(h, float)
    if len(Q) < 3 * BAND_MIN_PTS:
        return None
    top = float(np.percentile(h, 98))
    c = np.median(Q[:, :2], 0)
    e, view = close_axis(cam_xy, c)
    bands = band_widths(Q, h, e, top, px_m)
    ws = [w for _, w in bands if w is not None]
    mid = [w for z, w in bands if w is not None and abs(z - top / 2) <= BAND]
    L1, S1, th1 = footprint(Q[:, :2])
    return dict(H=round(top, 4), centre=[round(float(v), 4) for v in c], view=round(view, 4),
                width_max=round(max(ws), 4) if ws else None, width_mid=round(mid[0], 4) if mid else None,
                n_bands=len(ws), L1=round(L1, 4), S1=round(S1, 4), th1=round(th1, 4), n=int(len(Q)))


def fold_angle_deg(view, axis):
    """보는 방향과 긴 축 사이 각 [0°, 90°] (0 = 긴 축을 따라 봄). O1 fold_angle과 같음."""
    a = abs(math.degrees(math.remainder(view - axis, math.pi)))
    return min(a, 180. - a) if a > 90 else a


# ---------------------------------------------------------------- 판단
def variant_of(item, H_meas):
    """--item과 잰 높이 → LYING 키. 초코에몽은 잰 높이에 가까운 쪽(좁은 면 H .050 / 넓은 면 H .037). 모르는 물품은 None."""
    vs = ITEM_VARIANTS.get(item)
    if not vs:
        return None
    if len(vs) == 1 or H_meas is None:
        return vs[0]
    return min(vs, key=lambda k: abs(LYING[k]['H'] - H_meas))


def end_spots(centre, th1, robot_xy, standoff):
    """끝 쪽 자리(O1 Q4) 두 곳: 물품 중심에서 긴 축 방향 ±standoff. 로봇에서 가까운 것 먼저.
    → [(x, y, 물품을 보는 heading rad), …]. standoff는 다시 재기 자리의 '물품 중심까지 거리'(호출하는 쪽이 정함)."""
    c = np.asarray(centre, float)
    u = np.array([math.cos(th1), math.sin(th1)])
    out = []
    for s in (+1., -1.):
        p = c + s * standoff * u
        out.append((float(p[0]), float(p[1]), math.atan2(c[1] - p[1], c[0] - p[0])))
    out.sort(key=lambda q: math.hypot(q[0] - robot_xy[0], q[1] - robot_xy[1]))
    return out


def turn_sign(view, th1):
    """다시 재기 실패 뒤 ±15° 중 어느 쪽으로 돌지: 잰 긴 축 쪽으로(보는 방향과 축의 부호 있는 차이)."""
    d = math.remainder(th1 - view, math.pi)
    return 1. if d >= 0 else -1.


def records(variant):
    """시도를 막지 않는 기록 필드(Lv3 Q2·Q3)."""
    v = LYING[variant]
    return dict(window_basis=v['basis'], tol_lat_m=v['tol_lat'], tol_yaw_deg=v['tol_yaw'],
                perception_assumed_m=PERCEPTION_ASSUMED, tol_lt_perception=bool(v['tol_lat'] < PERCEPTION_ASSUMED),
                pad_covers_half_height=v['pad_covers_half'], lift_ma_empty_model=v['lift_ma_empty'],
                o2_results=O2B_RESULTS_SHA if v.get('src') == 'o2b' else O2_RESULTS_SHA,
                o2_prereg=O2B_PREREG_SHA if v.get('src') == 'o2b' else O2_PREREG_SHA, table_src=v.get('src', 'o2'),
                wedge=v.get('wedge'))


def next_step(stage, meas, item, robot_xy=None, standoff=None):
    """O1 Q4 흐름 한 걸음. stage: 'first'(찾은 직후) → 'end'(끝 쪽 자리에서 다시 잼) → 'turned'(±15° 돌려 한 번 더).
    → dict(action=…, why=…, …). action ∈ move_end / turn / grasp / skip. 이유와 기록은 항상 담음."""
    rec = dict(stage=stage, meas=meas)
    if meas is None:
        if stage == 'end':
            return dict(rec, action='turn', sign=1., deg=TURN_RETRY_DEG, why='끝 쪽 자리에서 물품 점 모자람(투명·반짝임 등) → ±15° 돌려 한 번 더')
        return dict(rec, action='skip', why=f'{stage}: 물품 점 모자람 → 건너뜀')
    if meas['S1'] > GRIP_MAX_OPEN:
        return dict(rec, action='skip', klass='C', why=f'짧은 변 {meas["S1"]:.3f} > 그리퍼 최대 벌림 {GRIP_MAX_OPEN} → C(O1 Q3)')
    var = variant_of(item, meas['H'])
    if var is None:
        return dict(rec, action='skip', why=f'누운 물품 표에 없는 물품 {item}')
    rec.update(variant=var, records=records(var), fold_deg=round(fold_angle_deg(meas['view'], meas['th1']), 1))
    if stage == 'first':
        if robot_xy is None or standoff is None:
            raise ValueError('first 단계는 robot_xy·standoff 필요')
        return dict(rec, action='move_end', spots=end_spots(meas['centre'], meas['th1'], robot_xy, standoff),
                    why='한 장 축으로 바로 내리지 않음 → 끝 쪽 자리에서 다시 재기(O1 Q4)')
    w = meas['width_max']
    if w is not None and w <= W_MAX:
        return dict(rec, action='grasp', why=f'띠 폭 최댓값 {w:.4f} ≤ {W_MAX} → 위에서 잡기(B)')
    why = f'띠 폭 최댓값 {"없음" if w is None else f"{w:.4f}"} > {W_MAX}'
    if stage == 'end':
        return dict(rec, action='turn', sign=turn_sign(meas['view'], meas['th1']), deg=TURN_RETRY_DEG, why=why + ' → ±15° 돌려 한 번 더(O1 Q4)')
    return dict(rec, action='skip', why=why + ' → 건너뜀(O1 Q4)')


def grasp_params(variant, gx, gy, floor_z, tol=0.):
    """잡기 자세 목표(link1 좌표). 물품 중심까지 수평 거리 r이 O2 창 [a − tol, b + tol] 안일 때만(창 밖은 손가락–바닥·물품 접촉·FCL을 계산 안 한 자리).
    tol은 O4 호출 쪽이 정함(기본 0 = 계산한 격자 창 그대로). → (dict(gx, gy, gz, phi, dz, r, …) 또는 None, 이유). dz는 가장 가까운 격자 값."""
    v = LYING[variant]
    r = math.hypot(gx, gy)
    a, b = v['window']
    if not (a - tol - 1e-9 <= r <= b + tol + 1e-9):
        return None, f'물품까지 {r:.3f} m가 {variant} 창 [{a}, {b}](±{tol}) 밖 → 내리지 않음(O2가 통과시킨 거리만)'
    xk = min(v['dz'], key=lambda k: abs(k - r))
    dz = v['dz'][xk]
    gz = floor_z + v['H'] / 2 + dz
    g = dict(gx=gx, gy=gy, gz=gz, phi=v['phi'], dz=dz, r=round(r, 4), x_grid=xk, inside=v['inside'], win_tol=tol,
             grip_w=v.get('grip_w', v['across']), **records(variant))
    if v.get('wedge'):   # search_spin이 화면에 '기록만: {note}'로 찍고 RUNLOG lying.grasp에 남김
        g['note'] = f"{WEDGE_NOTE}({v['wedge']})"
    return g, 'ok'
