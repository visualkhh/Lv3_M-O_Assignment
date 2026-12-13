"""누운 물품 집기 흐름 — TRASH-GRASP O4 (2026-12-10 밤 늦게, 「VLA 261210 3」). search_spin `--shape measured`(기본 꺼짐)에서만 씀.

Lv3 O4 승인(12-10 밤 늦게):
  - 끝 쪽 자리 standoff = 다시 재기 거리(--premeasure-x .42, link1에서 물품 중심). 그리 가는 이동은 기존 본 바닥 길·라이다 검사 그대로.
  - 물품까지 거리 r이 O2 창 밖이면 odom 직진으로 앞뒤를 맞춤(기존 정밀 접근 규칙: 앞 라이다, Pi .30 정지, FINAL_MOVE_MAX .20),
    맞춘 뒤에도 창 밖이면 팔을 내리지 않고 끝냄.
  - 견딤 < 인식 오차는 기록만(lying_grasp.records).
이 파일은 ROS를 모른다. search_spin이 ctx(콜백)를 넘긴다 → 가짜 ctx로 시험(tests/test_lying_pick.py).
"""
import math

import numpy as np

import lying_grasp as LG

R_OBJ = .13          # 대상 중심에서 물품 점 수평 반경(O1과 같음: 가장 긴 물품 .170의 절반 + 위치 오차)
H_OBJ_MAX = .25
FLOOR_FRAC_MIN = .5  # O1 floor_height와 같음(바닥 평면 맞춤 비율)
WIN_TOL = 0.         # O2 창 경계 여유. 0 = O2가 계산한 창 그대로(승인 규칙). 한 점 창(포켓볼 .32·초코 넓은 면 .315)은 odom으로 정확히 못 맞춰
                     # 사실상 못 내림 → 격자 반 칸(.0025) 허용 또는 더 촘촘한 O2 재계산은 Lv3 판단(스스로 넓히지 않음).
SKIP_CODE = 14       # 팔을 안 움직이고 끝(mission_run v1 정책 'skip'과 같은 뜻 — 다시 재기 실패와 같은 코드)


class Ctx:
    """run_flow에 넘길 콜백 묶음(search_spin이 만듦)."""
    def __init__(self, **kw):
        self.__dict__.update(kw)


# ---------------------------------------------------------------- Lv3 O4 F4: 두 단계 내리기·손가락–바닥 여유(S1·S2)
LOWER_STAGE_DZ = .03     # S1: 먼저 목표 +.03까지 내려 실제−명령 FK 차(처짐)를 잼
FINGER_FLOOR_MIN = .002  # S2: 도착 뒤 실제 관절 FK 손가락–바닥 여유 하한(O2 finger_floor_v2 기준과 같음)
# 패드 중심(arm_ik.fk 점) − 손가락 최저점(양쪽, 끝 c .002 포함) 높이 차(m)는 도구 각 φ만의 함수(x·y·z 36점에서 차 0).
# trash_grasp_o2_v1.finger_floor(ad838f83: URDF link5 + gripper_model_v2 871426d8, 열린 손가락)로 PC에서 계산(12-10 밤, φ .50~1.16, .01 간격).
FINGER_OFFSET_PHI0, FINGER_OFFSET_STEP = .50, .01
FINGER_OFFSET = [0.01632, 0.01636, 0.0164, 0.01644, 0.01648, 0.01652, 0.01655, 0.01658, 0.01662, 0.01665, 0.01668, 0.0167, 0.01673, 0.01675, 0.01677, 0.01679, 0.01681, 0.01683, 0.01684, 0.01686, 0.01687, 0.01688, 0.01689, 0.01689, 0.0169, 0.0169, 0.0169, 0.0169, 0.0169, 0.0169, 0.01689, 0.01689, 0.01688, 0.01687, 0.01686, 0.01684, 0.01683, 0.01681, 0.01679, 0.01677, 0.01675, 0.01672, 0.0167, 0.01667, 0.01664, 0.01661, 0.01658, 0.01655, 0.01651, 0.01648, 0.01644, 0.0164, 0.01635, 0.01631, 0.01627, 0.01622, 0.01617, 0.01612, 0.01607, 0.01602, 0.01596, 0.0159, 0.01585, 0.01579, 0.01573, 0.01566, 0.0156]


def finger_offset(phi):
    """φ → 패드 중심과 손가락 최저점 높이 차(m). 표 밖이면 None(판정 불가 → 닫지 않음)."""
    k = (phi - FINGER_OFFSET_PHI0) / FINGER_OFFSET_STEP
    if not (-1e-9 <= k <= len(FINGER_OFFSET) - 1 + 1e-9):
        return None
    i = min(int(k), len(FINGER_OFFSET) - 2)
    f = k - i
    return FINGER_OFFSET[i] * (1 - f) + FINGER_OFFSET[i + 1] * f


def finger_clearance(pad_above_floor, phi):
    """실제 패드 중심 바닥 위 높이·실제 φ → 손가락–바닥 여유(m) 또는 None."""
    off = finger_offset(phi)
    return None if off is None else pad_above_floor - off


def sag_target(target, cmd_fk, act_fk):
    """S1: 목표 +.03 자세에서 명령 FK − 실제 FK 차(ex, ey, ez)만큼 최종 목표를 옮김(처짐으로 낮으면 그만큼 높임)."""
    ex, ey, ez = (cmd_fk[i] - act_fk[i] for i in range(3))
    return (target[0] + ex, target[1] + ey, target[2] + ez), (ex, ey, ez)

# ---------------------------------------------------------------- 깊이 한 장 → 잰 값
def cloud(depth_mm, K, T):
    """깊이(mm) → odom 점 (H, W, 3)과 유효 표시. K는 9칸(행 우선). O1 cloud와 같음."""
    D = np.asarray(depth_mm, np.float64) / 1000.
    H, W = D.shape
    v, u = np.mgrid[0:H, 0:W]
    pc = np.stack([(u - K[2]) * D / K[0], (v - K[5]) * D / K[4], D], -1)
    T = np.asarray(T, float)
    return pc @ T[:3, :3].T + T[:3, 3], (D > .15) & (D < 1.5), D


def rect_centre(xy, th):
    """바닥 투영 점의 긴 축 θ 사각형 가운데(2~98 % 범위 가운데). 보이는 면 중앙값보다 물품 중심에 가까움(긴 물품 끝에서 볼 때)."""
    xy = np.asarray(xy, float)
    e1 = np.array([math.cos(th), math.sin(th)]); e2 = np.array([-math.sin(th), math.cos(th)])
    a1 = np.percentile(xy @ e1, LG.PCT); a2 = np.percentile(xy @ e2, LG.PCT)
    c = e1 * (a1[0] + a1[1]) / 2 + e2 * (a2[0] + a2[1]) / 2
    return [round(float(c[0]), 4), round(float(c[1]), 4)]


def frame_measure(dep_mm, K, T, target_xy, base_xy, fit_floor, seed=0):
    """깊이 한 장 → (잰 값 dict 또는 None, 이유). 바닥은 그 장 전체로 맞춤(search_spin의 OAR.fit_floor).
    닫는 방향 기준점 = 차체 중심 base_xy(다가가는 방향 base→물품에 수직으로 닫음). O1은 원주 사진이라 카메라=다가가는 쪽이었지만,
    로봇에서는 D435가 차체 중심선 왼쪽 .0325·앞 .0415(정면 자세 URDF FK)라 끝 쪽 자리(.287 m)에서 카메라 기준이면 보는 선이 축과 ~6.5° →
    긴 띠(.133)가 닫는 방향으로 .015 더 잡혀 누운 콜라 폭이 .062~.068로 W_MAX .060을 넘음(가짜 렌더 시험). 카메라 자리는 기록만."""
    P, ok, D = cloud(dep_mm, K, T)
    r = np.hypot(P[..., 0] - base_xy[0], P[..., 1] - base_xy[1])
    m = ok & (r > .25) & (P[..., 2] < .10)
    if m.sum() < 500:
        return None, f'바닥 점 {int(m.sum())} < 500'
    fl = fit_floor(P[m], np.random.default_rng(seed))
    if fl is None or fl[2] < FLOOR_FRAC_MIN:
        return None, '바닥 평면 못 찾음'
    n, d, _ = fl
    h = P @ np.asarray(n, float) + d
    sel = ok & (h > LG.H_OBJ_MIN) & (h < H_OBJ_MAX) & (np.hypot(P[..., 0] - target_xy[0], P[..., 1] - target_xy[1]) < R_OBJ)
    if sel.sum() < 3 * LG.BAND_MIN_PTS:
        return None, f'물품 점 {int(sel.sum())}개 모자람'
    cam_xy = (float(T[0][3]), float(T[1][3]))
    px_m = float(np.median(D[sel])) / float(K[0])
    meas = LG.measure_lying(P[sel][:, :2], h[sel], base_xy, px_m)
    if meas is None:
        return None, '물품 점 모자람'
    meas['centre_rect'] = rect_centre(P[sel][:, :2], meas['th1'])
    meas['cam_xy'] = [round(cam_xy[0], 4), round(cam_xy[1], 4)]
    meas['from_xy'] = [round(float(base_xy[0]), 4), round(float(base_xy[1]), 4)]
    return meas, 'ok'


def combine_meas(ms):
    """여러 장(정지 상태) → 장마다 값의 가운데값. 축 θ는 2θ 원형 평균(θ와 θ+π가 같은 축). 유효 장이 없으면 None.
    판정값 width_max = 장마다 띠 폭 최댓값의 가운데값(O1 Q2 값을 한 장 대신 여러 장 가운데로). 장마다 값은 기록."""
    ms = [m for m in ms if m is not None]
    if not ms:
        return None
    med = lambda k: (round(float(np.median([m[k] for m in ms if m.get(k) is not None])), 4)  # noqa: E731
                     if any(m.get(k) is not None for m in ms) else None)
    th2 = np.array([2 * m['th1'] for m in ms])
    th1 = (math.atan2(float(np.sin(th2).mean()), float(np.cos(th2).mean())) / 2) % math.pi
    c = [round(float(np.median([m['centre_rect'][i] for m in ms])), 4) for i in (0, 1)]
    fr = [float(np.median([m['from_xy'][i] for m in ms])) for i in (0, 1)]
    view = math.atan2(c[1] - fr[1], c[0] - fr[0])     # 다가가는 방향(차체 중심 → 물품)
    return dict(H=med('H'), width_max=med('width_max'), width_mid=med('width_mid'), L1=med('L1'), S1=med('S1'),
                th1=round(th1, 4), centre=c, centre_rect=c, view=round(view, 4), n=len(ms),
                per_frame=[dict(width_max=m['width_max'], width_mid=m['width_mid'], S1=m['S1'], L1=m['L1'], H=m['H'],
                                th1=m['th1']) for m in ms])


def measure_frames(frames, target_xy, base_xy, fit_floor):
    """[(깊이 mm, K, T)] → (합친 잰 값 또는 None, 장마다 이유)."""
    out, why = [], []
    for i, (dep, K, T) in enumerate(frames):
        m, w = frame_measure(dep, K, T, target_xy, base_xy, fit_floor, seed=i)
        out.append(m); why.append(w)
    return combine_meas(out), why


# ---------------------------------------------------------------- 창 맞추기
def window_dx(r, variant, tol=WIN_TOL):
    """물품까지 거리 r이 O2 창 [a − tol, b + tol] 밖이면 x_target까지 직진할 거리(+ 앞으로, − 뒤로), 안이면 0."""
    v = LG.LYING[variant]
    a, b = v['window']
    if a - tol - 1e-9 <= r <= b + tol + 1e-9:
        return 0.
    return r - v['x_target']


# ---------------------------------------------------------------- 흐름(O1 Q4)
SANITY_TOL = 0.010   # LYING-SANITY-01: 치수표와 다를 수 있는 폭(m) = 합성 시험 인식 오차 상한 .010(L3-38, 실물 미실측) — 「VLA 261211 3」 조건 (1)


def sanity(m, item):
    """LYING-SANITY-01: 잰 값 m이 물품 item의 누운 치수표(LYING variant H·across·L) ± SANITY_TOL 안이면 None, 밖이면 이유."""
    vs = [LG.LYING[v] for v in LG.ITEM_VARIANTS.get(item, []) if v in LG.LYING]
    if m is None or not vs:
        return None if vs else '치수표 없음'
    H = [v['H'] for v in vs]; W = [v.get('grip_w', v['across']) for v in vs] + [v['across'] for v in vs]; L = [v['L'] for v in vs]
    bad = []
    if m.get('H') is not None and not (min(H) - SANITY_TOL <= m['H'] <= max(H) + SANITY_TOL):
        bad.append(f'높이 {m["H"]:.3f}(표 {min(H):.3f}~{max(H):.3f})')
    if m.get('width_max') is not None and not (min(W) - SANITY_TOL <= m['width_max'] <= max(max(W), max(L)) + SANITY_TOL):
        bad.append(f'폭 최댓값 {m["width_max"]:.4f}(표 {min(W):.3f}~)')
    if m.get('L1') is not None and m['L1'] > max(L) + SANITY_TOL:
        bad.append(f'긴 변 {m["L1"]:.3f}(표 ≤{max(L):.3f})')
    return ', '.join(bad) if bad else None


def _slim(st):
    return {k: v for k, v in st.items() if k not in ('meas', 'records')}


BACK_RETRY = 0.06   # BACK-RETRY-01(12-11 19:46 초코): 끝 쪽 자리에서 손가락이 물품을 가려 못 재면 한 번 물러설 거리(m) — Claude 제안값. 「VLA 261211 3」: 끝 쪽 link1 .42 − x_target .29 = .13, 잰 뒤 이동 ≤ FINAL_MOVE_MAX .20이려면 ≤ .07


NEAR_SEE_D = 0.42     # NEAR-SEE-01: 너무 가까울 때 물러설 link1–물품 거리 = 끝 쪽 standoff(.42). 낮은 보기 보이는 범위
                      #   초코 누움 .35~.49·콜라 누움 .36~.45 안(artifacts/item_lowlook_v1 run1, FK+공장 K) — Claude 제안값
NEAR_SEE_TOL = 0.03   # NEAR-SEE-01: 이보다 더 가까우면 물러섬(.39 아래) — Claude 제안값


def run_flow(ctx, t):
    """찾은 물품 t(odom) → 끝 쪽 자리로 옮겨 다시 재기 → (±15° 한 번 더) → 잡을지.
    ctx: item, standoff_base, fit_floor, pose()→(x,y,yaw), frames()→[(dep,K,T)](방금 정지 확인 장), go_spot((x,y,heading))→(ok, 이유),
         look(centre)→([(dep,K,T)], 확인 ok, 이유), rotate(deg), log(msg), photo(tag, extra).
    → dict(code=None|int, t, variant, meas, rec). code가 있으면 팔을 안 움직이고 끝(SKIP_CODE)."""
    rec = dict(steps=[])
    base = ctx.pose()[:2]
    fr1 = ctx.frames()
    m1, w1 = measure_frames(fr1, t, base, ctx.fit_floor)
    if getattr(ctx, 'save_depth', None) is not None:   # FIRST-DEPTH-01(12-13 7회차 S1 .0925 오측정 원인 못 봄): 잰 뒤 한 번에 저장
        rec['depth_file'] = ctx.save_depth('lyingfirst', fr1, dict(t=[round(float(t[0]), 4), round(float(t[1]), 4)], meas=m1, frame_why=w1))
    st = LG.next_step('first', m1, ctx.item, robot_xy=base, standoff=ctx.standoff_base)
    if st['action'] == 'skip' and st.get('klass') == 'C' and m1 is not None:
        # FIRST-C-01(12-13 7회차 사용자 "a~d 모두"): 처음 잰 값만으로 C면 건너뛰지 않고 끝 쪽 자리에서 다시 잼.
        # 끝 쪽(end)·돌려 본(turned) 값도 C면 그때 건너뜀(LG.next_step 그대로 — 그 단계 C는 skip).
        st = dict(st, action='move_end', first_c=True, spots=LG.end_spots(m1['centre'], m1['th1'], base, ctx.standoff_base),
                  why=st['why'] + ' — 처음 잰 값만으로는 건너뛰지 않음, 끝 쪽 자리에서 다시 잼(FIRST-C-01)')
    rec['steps'].append(dict(_slim(st), frame_why=w1, meas=m1))
    ctx.log(f'[누운 물품] 처음 잰 값: {_brief(m1)} → {st["why"]}')
    if st['action'] != 'move_end':
        ctx.photo('lyingskip', dict(stage='first', why=st['why']))
        return dict(code=SKIP_CODE, rec=rec, why=st['why'])
    went = None
    for k, sp in enumerate(st['spots']):
        ok, why = ctx.go_spot(sp)
        rec['steps'].append(dict(go_spot=k, spot=[round(sp[0], 3), round(sp[1], 3), round(sp[2], 3)], ok=bool(ok), why=why))
        ctx.log(f'[누운 물품] 끝 쪽 자리 {k + 1}/{len(st["spots"])} ({sp[0]:.2f},{sp[1]:.2f}): {"도착" if ok else "못 감 — " + str(why)}')
        if ok:
            went = sp
            break
    if went is None:
        why = '끝 쪽 자리 두 곳 모두 갈 길 없음 → 건너뜀'
        ctx.photo('lyingskip', dict(stage='go_spot', why=why))
        return dict(code=SKIP_CODE, rec=rec, why=why)
    centre = m1['centre_rect']
    stage, m = 'end', None
    backed = False
    near_tried = set()   # NEAR-SEE-01: 단계마다 한 번
    while True:
        frames, cok, cwhy = ctx.look(centre)
        m, w = measure_frames(frames, centre, ctx.pose()[:2], ctx.fit_floor)
        st = LG.next_step(stage, m, ctx.item)
        rec['steps'].append(dict(_slim(st), confirm_ok=bool(cok), confirm_why=cwhy, frame_why=w, meas=m))
        ctx.photo('lying' + stage, dict(action=st['action'], why=st['why'], width_max=None if m is None else m['width_max']))
        ctx.log(f'[누운 물품] {stage} 잰 값: {_brief(m)} → {st["why"]}')
        bad = sanity(m, ctx.item) if st['action'] == 'grasp' else None   # LYING-SANITY-01
        if bad:
            rec['steps'].append(dict(stage=stage, sanity=bad))
            ctx.log(f'[누운 물품] {stage} 잰 값이 치수표 ±{SANITY_TOL} 밖({bad}) → 잡지 않음(못 잰 것으로 봄)')
            st = dict(st, action='skip', why=f'잰 값이 치수표와 안 맞음({bad})')
        if (m is None or m.get('width_max') is None or bad) and st['action'] != 'grasp' and stage not in near_tried \
                and getattr(ctx, 'near_see', None) is not None:
            near_tried.add(stage)   # NEAR-SEE-01: 가까이 봐서 남아 있나 확인 → 보이고 깊이 나오는 거리에서 다시 잼
            m2, nrec = ctx.near_see(centre)
            rec['steps'].append(dict(stage=stage, near_see=nrec))
            if m2 is not None:
                st2 = LG.next_step(stage, m2, ctx.item)
                bad2 = sanity(m2, ctx.item) if st2['action'] == 'grasp' else None
                rec['steps'].append(dict(_slim(st2), stage_near=stage, meas=m2, sanity=bad2))
                ctx.photo('lyingnear', dict(stage=stage, action=st2['action'], why=st2['why'], width_max=m2['width_max']))
                ctx.log(f'[누운 물품] {stage} 가까이 본 뒤 잰 값: {_brief(m2)} → {st2["why"]}' + (f' (치수표 밖 {bad2})' if bad2 else ''))
                if bad2:
                    st2 = dict(st2, action='skip', why=f'가까이 본 뒤 잰 값도 치수표와 안 맞음({bad2})')
                m, st, bad = m2, st2, bad2
            else:
                ctx.log(f'[누운 물품] {stage} 가까이 봐도 못 잼: {nrec.get("why")}')
        if (m is None or m.get('width_max') is None or bad) and not backed and getattr(ctx, 'back', None) is not None and st['action'] != 'grasp':
            backed = True   # BACK-RETRY-01: 한 번만
            ok_b, why_b = ctx.back(BACK_RETRY, centre)   # why_b: 성공이면 실제 물러선 거리, 실패면 이유
            rec['steps'].append(dict(stage=stage, back=BACK_RETRY, ok=bool(ok_b), why=why_b))
            ctx.log(f'[누운 물품] {stage}: 물품을 못 잼(손가락 가림 등) → ' + (f'{why_b} m 물러서 다시 잼' if ok_b else f'못 물러섬: {why_b}'))
            if ok_b:
                continue
        if st['action'] == 'turn' and stage == 'end':
            ctx.rotate(st['sign'] * st['deg'])
            if m is not None:
                centre = m['centre_rect']
            stage = 'turned'
            continue
        break
    if st['action'] != 'grasp':
        return dict(code=SKIP_CODE, rec=rec, why=st['why'])
    return dict(code=None, t=tuple(m['centre_rect']), variant=st['variant'], meas=m, rec=rec, why=st['why'])


def _brief(m):
    if m is None:
        return '없음'
    return (f'폭 최댓값 {m["width_max"]} 가운데 {m["width_mid"]} 높이 {m["H"]} 짧은 변 {m["S1"]} 긴 변 {m["L1"]} '
            f'축 {math.degrees(m["th1"]):.0f}° 보는 각 차 {LG.fold_angle_deg(m["view"], m["th1"]):.0f}° ({m["n"]}장)')
