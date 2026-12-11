"""세운 물품 잡는 면 맞추기 — STANDING-FACE-01 (2026-12-10 밤 늦게, 「VLA 261210 4」). ROS 없음, numpy만.

설계 `lessons/13-react/STANDING_FACE_DESIGN_20261210.md`(213bc8cc), Lv3 판정(12-10 밤 늦게) Q1~Q4 승인:
  - Q1 (b): 잡음 판정 폭 = 잰 옆 폭 W_A − 2 mm(O1 세운 콜라 치우침)가 표 폭(search_spin ITEM_GRIP_W) ±6 mm 안이면 표 폭(지금 동작),
           밖이면 W_A − 2 mm. 콜라·포켓볼은 지금 동작 그대로, 팩·찌그러진 캔만 바뀐다. 잡음 판정은 참고이고 들기 확인(깊이)이 함께 본다.
  - Q2: W_A > .060이면 물품 둘레 같은 거리에서 +45° → −45° → +90° → −90° 자리. 옮길 때는 본 바닥·라이다·게이트 검사 그대로,
        바퀴는 Pi /robot_task로만(이 파일은 자리만 계산, 움직임은 search_spin의 go_spot).
  - Q3: 잡는 높이는 지금 값(꼭대기 −.012) 유지 → 이 파일은 높이를 정하지 않는다(h_A는 기록만).
  - Q4: 먼저 이 모듈과 가짜 시험만. search_spin 연결은 O4 설치·첫 실물 결과 뒤, ALIGN-TRY와 O4를 합친 최종 판 위에.
재기 식은 TRASH-GRASP O1(trash_shape_o1 e2840a7a)의 A 띠와 같다: 꼭대기 −.012부터 5 mm 띠마다 닫는 방향 폭,
위아래 띠 폭 차 ≤ 5 mm인 첫 띠의 폭 = W_A. 닫는 방향 기준점은 차체 중심(O4 F1과 같음, 다가가는 방향에 수직).
search_spin이 ctx(콜백)를 넘긴다 → 가짜 ctx로 시험(tests/test_standing_face.py).
"""
import math

import numpy as np

import lying_grasp as LG
import lying_pick as LP

W_MAX = LG.W_MAX                 # .060, O1 Q2(완화 안 함)
GRIP_MAX_OPEN = LG.GRIP_MAX_OPEN  # .0725 그리퍼 최대 벌림(사용자 12-07 실측). 모든 자리에서 이보다 넓으면 C로 기록
BAND_AGREE = .005                # O1 A 띠: 위아래 폭 차 허용
BIAS_W = .002                    # O1: 세운 콜라 W_A − 52.5 mm 중앙값 +2.0 mm(p90 +3.6)
TABLE_TOL = .006                 # Q1 (b): 잡음 창 [폭 −6, 폭 +2] mm의 아래쪽 폭
MOVES_DEG = (45., -45., 90., -90.)   # Q2 자리 순서(+ = 물품 둘레 반시계)
SKIP_CODE = LP.SKIP_CODE         # 14: 팔 안 움직이고 끝
# O2 결과 §1 S1 H_SIDE(손가락–바닥 ≥ 2 mm인 최소 물품 높이) — (link1 앞 x 상한, y ±.04 열 값). y 0 열보다 크거나 같은 쪽을 씀.
H_SIDE_TABLE = ((.27, .030), (.30, .0325), (.31, .0425), (.32, .0525), (.33, .0625), (.34, .075), (.35, .09), (.36, .105))


def h_side(x):
    """집는 x(link1 앞, m)의 H_SIDE. 표 밖(> .36)이면 None(판단 못 함 → 건너뜀)."""
    for xk, hv in H_SIDE_TABLE:
        if x <= xk + 1e-9:
            return hv
    return None


# ---------------------------------------------------------------- 재기
def pick_band(bands):
    """O1 pick_band와 같음: 위에서부터 폭 차 ≤ 5 mm인 첫 띠 → (띠 가운데 높이, 폭) 또는 None."""
    for (h0, w0), (_, w1) in zip(bands, bands[1:]):
        if w0 is not None and w1 is not None and abs(w0 - w1) <= BAND_AGREE:
            return h0, w0
    return None


def measure_standing(Q, h, from_xy, px_m=0.):
    """한 장의 물품 점(Q: N×2 이상 바닥 xy, h: 바닥 위 높이) → 잰 값 또는 None(점 모자람).
    from_xy = 닫는 방향 기준점(차체 중심). W_A None = 폭 차 ≤ 5 mm인 띠 쌍이 없음(모양이 불규칙)."""
    Q = np.asarray(Q, float); h = np.asarray(h, float)
    if len(Q) < 3 * LG.BAND_MIN_PTS:
        return None
    top = float(np.percentile(h, 98))
    c = np.median(Q[:, :2], 0)
    e, view = LG.close_axis(from_xy, c)
    A = pick_band(LG.band_widths(Q, h, e, top, px_m))
    L1, S1, th1 = LG.footprint(Q[:, :2])
    return dict(H=round(top, 4), centre=[round(float(v), 4) for v in c], centre_rect=LP.rect_centre(Q[:, :2], th1),
                view=round(view, 4), W_A=None if A is None else round(A[1], 4), h_A=None if A is None else A[0],
                L1=round(L1, 4), S1=round(S1, 4), th1=round(th1, 4), n=int(len(Q)))


def frame_measure(dep_mm, K, T, target_xy, base_xy, fit_floor, seed=0):
    """깊이 한 장 → (잰 값 또는 None, 이유). 바닥·물품 점 고르기는 O4 lying_pick.frame_measure와 같음(재기만 A 띠)."""
    P, ok, D = LP.cloud(dep_mm, K, T)
    r = np.hypot(P[..., 0] - base_xy[0], P[..., 1] - base_xy[1])
    m = ok & (r > .25) & (P[..., 2] < .10)
    if m.sum() < 500:
        return None, f'바닥 점 {int(m.sum())} < 500'
    fl = fit_floor(P[m], np.random.default_rng(seed))
    if fl is None or fl[2] < LP.FLOOR_FRAC_MIN:
        return None, '바닥 평면 못 찾음'
    n, d, _ = fl
    h = P @ np.asarray(n, float) + d
    sel = ok & (h > LG.H_OBJ_MIN) & (h < LP.H_OBJ_MAX) & (np.hypot(P[..., 0] - target_xy[0], P[..., 1] - target_xy[1]) < LP.R_OBJ)
    if sel.sum() < 3 * LG.BAND_MIN_PTS:
        return None, f'물품 점 {int(sel.sum())}개 모자람'
    px_m = float(np.median(D[sel])) / float(K[0])
    meas = measure_standing(P[sel][:, :2], h[sel], base_xy, px_m)
    if meas is None:
        return None, '물품 점 모자람'
    meas['cam_xy'] = [round(float(T[0][3]), 4), round(float(T[1][3]), 4)]
    meas['from_xy'] = [round(float(base_xy[0]), 4), round(float(base_xy[1]), 4)]
    return meas, 'ok'


def combine(ms):
    """여러 장(정지 상태) → 장마다 값의 가운데값. W_A는 W_A가 있는 장만. 유효 장이 없으면 None. 장마다 값은 기록."""
    ms = [m for m in ms if m is not None]
    if not ms:
        return None

    def med(k):
        v = [m[k] for m in ms if m.get(k) is not None]
        return round(float(np.median(v)), 4) if v else None
    c = [round(float(np.median([m['centre_rect'][i] for m in ms])), 4) for i in (0, 1)]
    fr = [float(np.median([m['from_xy'][i] for m in ms])) for i in (0, 1)]
    return dict(H=med('H'), W_A=med('W_A'), h_A=med('h_A'), S1=med('S1'), L1=med('L1'), centre_rect=c,
                view=round(math.atan2(c[1] - fr[1], c[0] - fr[0]), 4), n=len(ms),
                n_wa=sum(m.get('W_A') is not None for m in ms),
                per_frame=[dict(W_A=m['W_A'], h_A=m['h_A'], H=m['H']) for m in ms])


def measure_frames(frames, target_xy, base_xy, fit_floor):
    """[(깊이 mm, K, T)] → (합친 잰 값 또는 None, 장마다 이유)."""
    out, why = [], []
    for i, (dep, K, T) in enumerate(frames):
        m, w = frame_measure(dep, K, T, target_xy, base_xy, fit_floor, seed=i)
        out.append(m); why.append(w)
    return combine(out), why


# ---------------------------------------------------------------- 판단
def grip_width(W_A, table_w):
    """Q1 (b) → (잡음 판정 폭 m, 'table'|'measured'). 표 폭이 없으면 잰 폭 −2 mm."""
    w = W_A - BIAS_W
    if table_w is not None and abs(w - table_w) <= TABLE_TOL + 1e-9:
        return table_w, 'table'
    return round(w, 4), 'measured'


def spots_around(centre, robot_xy, radius, moves=MOVES_DEG):
    """물품 둘레 같은 거리(radius = 차체 중심 → 물품 중심) 자리들 → [(x, y, 물품을 보는 heading rad, 옮긴 각°)].
    기준은 지금 차체 자리의 방위(물품 → 차체). 순서는 moves 그대로(Q2: +45, −45, +90, −90)."""
    c = np.asarray(centre, float)
    b = math.atan2(robot_xy[1] - c[1], robot_xy[0] - c[0])
    out = []
    for dg in moves:
        a = b + math.radians(dg)
        p = c + radius * np.array([math.cos(a), math.sin(a)])
        out.append((float(p[0]), float(p[1]), math.atan2(c[1] - p[1], c[0] - p[0]), float(dg)))
    return out


def next_step(stage, meas, x_grasp, table_w):
    """한 걸음 판단. stage: 'first'(다시 재기 자리) 또는 'spot'(옮긴 자리).
    → dict(action ∈ grasp / move / next / skip, why, …). move = 첫 자리에서 둘레로 옮기기 시작, next = 다음 자리로."""
    rec = dict(stage=stage, meas=meas)
    if meas is None:
        if stage == 'first':
            return dict(rec, action='skip', why='다시 재기 자리에서 물품 점 모자람 → 건너뜀')
        return dict(rec, action='next', why='이 자리에서 물품 점 모자람 → 다음 자리')
    hs = h_side(x_grasp)
    if hs is None:
        return dict(rec, action='skip', why=f'집는 x {x_grasp:.3f}가 H_SIDE 표(≤ .36) 밖 → 건너뜀')
    if meas['H'] is None or meas['H'] < hs:
        return dict(rec, action='skip', why=f'높이 {meas["H"]} < H_SIDE {hs}(x {x_grasp:.2f}) → 옆 잡기 손가락이 바닥에 닿음, 건너뜀')
    w = meas['W_A']
    if w is not None and w <= W_MAX:
        gw, src = grip_width(w, table_w)
        return dict(rec, action='grasp', grip_w=gw, grip_src=src,
                    why=f'옆 폭 {w:.4f} ≤ {W_MAX} → 잡음(판정 폭 {gw:.4f}, {"표" if src == "table" else "잰 폭 −2 mm"})')
    ws = '못 잼(폭이 맞는 띠 쌍 없음)' if w is None else f'{w:.4f} > {W_MAX}'
    if stage == 'first':
        return dict(rec, action='move', why=f'옆 폭 {ws} → 물품 둘레 ±45°·±90° 자리에서 다시 재기(Q2)')
    return dict(rec, action='next', why=f'옆 폭 {ws} → 다음 자리')


# ---------------------------------------------------------------- 흐름
def _slim(st):
    return {k: v for k, v in st.items() if k != 'meas'}


def _brief(m):
    if m is None:
        return '없음'
    return f'높이 {m["H"]} 옆 폭 {m["W_A"]} (띠 높이 {m["h_A"]}, {m["n_wa"]}/{m["n"]}장)'


def run_flow(ctx, t):
    """다시 재기 자리에서 잰 세운 물품 → (폭이 넓으면 둘레 자리로 옮겨 다시 재기) → 잡을지.
    ctx: item, table_w(표 폭 또는 None), x_grasp(집는 x), standoff_base(차체 중심 → 물품 중심), fit_floor, pose()→(x,y,yaw),
         frames()→[(dep,K,T)](방금 정지 확인 장), go_spot((x,y,heading))→(ok, 이유), look(centre)→([(dep,K,T)], ok, 이유),
         log(msg), photo(tag, extra).
    → dict(code=None|14, t, meas, grip_w, grip_src, moved_deg, rec, why). code가 있으면 팔을 안 움직이고 끝."""
    rec = dict(steps=[])
    base = ctx.pose()[:2]
    m, w = measure_frames(ctx.frames(), t, base, ctx.fit_floor)
    st = next_step('first', m, ctx.x_grasp, ctx.table_w)
    rec['steps'].append(dict(_slim(st), frame_why=w, meas=m))
    ctx.log(f'[세운 물품] 다시 재기 자리: {_brief(m)} → {st["why"]}')
    if st['action'] == 'grasp':
        return dict(code=None, t=tuple(m['centre_rect']), meas=m, grip_w=st['grip_w'], grip_src=st['grip_src'],
                    moved_deg=0., rec=rec, why=st['why'])
    if st['action'] == 'skip':
        ctx.photo('standskip', dict(stage='first', why=st['why']))
        return dict(code=SKIP_CODE, rec=rec, why=st['why'])
    ctx.photo('standwide', dict(stage='first', why=st['why'], W_A=m['W_A']))
    centre = m['centre_rect']
    widths = [m['W_A']]
    for sp in spots_around(centre, base, ctx.standoff_base):
        ok, why = ctx.go_spot(sp[:3])
        rec['steps'].append(dict(go_spot=sp[3], spot=[round(sp[0], 3), round(sp[1], 3), round(sp[2], 3)], ok=bool(ok), why=why))
        ctx.log(f'[세운 물품] 둘레 {sp[3]:+.0f}° 자리 ({sp[0]:.2f},{sp[1]:.2f}): {"도착" if ok else "못 감 — " + str(why)}')
        if not ok:
            continue
        frames, cok, cwhy = ctx.look(centre)
        m2, w2 = measure_frames(frames, centre, ctx.pose()[:2], ctx.fit_floor)
        st = next_step('spot', m2, ctx.x_grasp, ctx.table_w)
        rec['steps'].append(dict(_slim(st), moved_deg=sp[3], confirm_ok=bool(cok), confirm_why=cwhy, frame_why=w2, meas=m2))
        ctx.photo('standspot', dict(moved_deg=sp[3], action=st['action'], why=st['why'], W_A=None if m2 is None else m2['W_A']))
        ctx.log(f'[세운 물품] {sp[3]:+.0f}° 자리 잰 값: {_brief(m2)} → {st["why"]}')
        if m2 is not None:
            widths.append(m2['W_A'])
            centre = m2['centre_rect']
        if st['action'] == 'grasp':
            return dict(code=None, t=tuple(m2['centre_rect']), meas=m2, grip_w=st['grip_w'], grip_src=st['grip_src'],
                        moved_deg=sp[3], rec=rec, why=st['why'])
        if st['action'] == 'skip':
            return dict(code=SKIP_CODE, rec=rec, why=st['why'])
    ws = [v for v in widths if v is not None]
    klass = 'C' if ws and len(ws) == len(widths) and min(ws) > GRIP_MAX_OPEN else None
    why = ('모든 자리에서 옆 폭 > 그리퍼 최대 벌림 .0725 → C(이 그리퍼로 못 잡음), 건너뜀' if klass == 'C'
           else '둘레 네 자리에서 옆 폭 ≤ .060 못 찾음(또는 갈 길 없음) → 건너뜀')
    rec['klass'] = klass
    ctx.photo('standskip', dict(stage='spots', why=why, widths=widths))
    return dict(code=SKIP_CODE, rec=rec, why=why)
