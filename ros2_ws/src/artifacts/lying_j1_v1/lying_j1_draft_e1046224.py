"""J1 돌려 잡기(search_spin --lying-j1, 기본 꺼짐) — J1-DIAG-01 (2026-12-11, 「VLA 261210 3」). ROS를 모른다(가짜 ctx로 시험).

사용자(12-11): "J1으로 돌려잡기로 가자. 포기와 요청은 말도 안돼."
근거(모형, 실물 0): artifacts/j1_diag_v1/RESULTS.md
  - C1 보기 자세 LOOK_Q(c1.json 0628d70a): 잡는 자리(link1 .29)에서 정면 .42 재기보다 잘 보임, FCL·전류 통과.
  - C2(c2.json ef22bb58): x .29·.305에서 j1 −25~+25° 경로 FCL 통과(p1 정면 j1 0→a, p2 정면(a)→보기(a), p3 보기→위→잡기, p4 들기, p5 내려놓기,
    p6 위로, p7 위(a)→정면(j1 0)). 30~50°는 팔이 차체 판 앞 모서리에 닿음.
  - C3(c3.json 2afc7f88): 지금 흐름이 못 가는 자리 중 가까이 보기(θ 0) .169·±15° .262·±25° .287을 새로 잡음, 지금 되는 자리 잃음 0.
Lv3 계약(그대로):
  - j1 ≠ 0으로 잡을 때 집기 창 WIN(.29~.305), |j1| ≤ J1_MAX_DEG(25°) 밖은 거부. --bin과 같이 쓰지 않음(운반 j1≠0 시작 0).
  - 지금 흐름이 '끝 쪽 자리 갈 길 없음'일 때만 들어감. 지금 흐름이 되면 이 파일은 안 불림.
  - RUNLOG lying_j1에 어느 단계에서 됐는지(stage: near_t0 / theta±N) 기록(Lv3 조건 1).
  - θ마다 그 자리에서 보기 자세로 새로 잼(meas_source 'fresh', 같은 장 재사용 안 함), 집기는 마지막에 잰 값으로만(조건 2).
  - 팔 순서는 C2와 같음: 바퀴가 움직이는 동안 j1 0(정면). 도착 → 정면(j1) → 보기(j1) → 잼 → [잡기는 search_spin grasp_tail: 위→내리기→들기→
    내려놓기→위로→정면(j1 0)] / [못 잡으면 보기(j1) → 정면(j1) → 정면(j1 0) 역순 뒤 다음](조건 3).
Claude 제안값(사용자 결정 아님, Lv3 조건 4로 사용자에게 알림): THETAS_DEG 단계 ±5·±10·±15, RESPOT_MAX 1, X_EQ_GOAL .2975(창 가운데).
"""
import math

import lying_grasp as LG
import lying_pick as LP

LOOK_Q = [0.0, -0.5907, 0.9575, 0.35]     # C1 보기 자세(j1 자리는 돌릴 때 바꿈)
PIVOT_X = 0.012                           # link1 기준 joint1 회전축 x(arm_ik.SHOULDER[0], URDF joint1 원점)
WIN = (0.29, 0.305)                       # Lv3 계약: J1 집기 창(link1 기준 j1 0 등가 거리 = 회전축 거리 + PIVOT_X)
X_EQ_GOAL = 0.2975                        # Claude 제안값: 창 가운데로 자리를 잡음(자리 오차 ±.0075까지 창 안)
J1_MAX_DEG = 25.0                         # Lv3 계약: |j1| ≤ 25°(C2 Θ_ok, 30~50° 팔–차체 판)
THETAS_DEG = (0, 5, -5, 10, -10, 15, -15)  # Lv3 Q3 ±15 먼저(±25는 결과 뒤 다시 물음) — 5° 단계는 Claude 제안값
RESPOT_MAX = 1                            # Claude 제안값: 잰 값이 집기 아님이면 새 축·중심으로 자리 다시 잡기 1번
SKIP_CODE = LP.SKIP_CODE


def x_eq(gx, gy):
    """link1 기준 잡을 점 (gx, gy) → j1 0 등가 거리(C2의 x): 회전축에서의 거리 + PIVOT_X. j1 0이면 gx와 같음."""
    return PIVOT_X + math.hypot(gx - PIVOT_X, gy)


def j1_of(gx, gy):
    """그 점을 향하는 joint1(rad) — arm_ik.ik_phi와 같은 식."""
    return math.atan2(gy, gx - PIVOT_X)


def contract(gx, gy):
    """Lv3 계약 검사 → (ok, 이유, x_eq, j1 deg)."""
    xe, jd = x_eq(gx, gy), math.degrees(j1_of(gx, gy))
    if abs(jd) > J1_MAX_DEG + 1e-9:
        return False, f'j1 {jd:+.1f}° — |j1| > {J1_MAX_DEG:.0f}° 거부(C2: 30~50° 팔–차체 판)', xe, jd
    if not WIN[0] - 1e-9 <= xe <= WIN[1] + 1e-9:
        return False, f'잡을 거리(j1 0 등가) {xe:.4f} m가 J1 창 [{WIN[0]}, {WIN[1]}] 밖 거부', xe, jd
    return True, 'ok', xe, jd


def spot_fail(flow_rec):
    """지금 흐름(run_flow) 기록이 '끝 쪽 자리 갈 길 없음'(go_spot 시도가 있고 모두 실패, 끝 쪽 재기 없음)인지."""
    st = (flow_rec or {}).get('steps') or []
    gs = [s for s in st if isinstance(s, dict) and 'go_spot' in s]
    return bool(gs) and not any(s.get('ok') for s in gs) and not any(isinstance(s, dict) and 'confirm_ok' in s for s in st)


def spots(centre, th1, robot_xy, link1_x, thetas=THETAS_DEG, x_goal=X_EQ_GOAL):
    """J1 잡는 자리 후보(odom). 물품 축 연장선 위 회전축 자리 P(물품 중심에서 x_goal − PIVOT_X), 차체 heading = 축 방향 + θ, 팔 j1 = −θ.
    끝(두 쪽)은 로봇에서 가까운 쪽 먼저(lying_grasp.end_spots와 같은 규칙), θ 순서는 thetas 그대로(0 먼저).
    → [dict(theta, end, base=(x, y), h, face=(x, y, 물품 보는 heading), sb=차체 중심–물품 중심 거리, pivot=(x, y)), …]"""
    c = (float(centre[0]), float(centre[1]))
    piv_b = link1_x + PIVOT_X                         # 차체 중심 기준 회전축 x(보통 −.080)
    ends = []
    for s in (+1., -1.):
        ux, uy = math.cos(th1) * s, math.sin(th1) * s   # 물품 중심 → 그 끝 쪽
        p = (c[0] + (x_goal - PIVOT_X) * ux, c[1] + (x_goal - PIVOT_X) * uy)
        ends.append((math.hypot(p[0] - robot_xy[0], p[1] - robot_xy[1]), s, p, math.atan2(-uy, -ux)))
    ends.sort(key=lambda e: e[0])
    out = []
    for th in thetas:
        for k, (_, s, p, phi_d) in enumerate(ends):
            h = phi_d + math.radians(th)
            b = (p[0] - piv_b * math.cos(h), p[1] - piv_b * math.sin(h))
            psi = math.atan2(c[1] - b[1], c[0] - b[0])
            out.append(dict(theta=th, end=k, base=b, h=h, face=(b[0], b[1], psi), sb=math.hypot(c[0] - b[0], c[1] - b[1]), pivot=p))
    return out


def with_j1(q, j1):
    return [float(j1)] + [float(v) for v in q[1:]]


def stage_name(theta):
    return 'near_t0' if theta == 0 else f'theta{theta:+d}'


def run_j1(ctx, m1, entry_why):
    """지금 흐름이 끝 쪽 자리에 못 간 뒤 J1 흐름. m1 = 처음 잰 값(centre_rect·th1).
    ctx: item, fit_floor, link1_x, front_q(설계 정면 자세, j1 0), pose()→(x,y,yaw), go_spot(face, sb)→(ok, 이유),
         rotate(deg), arm(q, label), look(centre)→([(dep,K,T)], ok, 이유), log(msg), photo(tag, extra).
    → dict(code=None|SKIP_CODE, t, variant, meas, theta, j1, rec, why). code None이면 팔은 보기(j1) 자세 — 잡기는 search_spin이 계약 검사 뒤.
    code가 있으면 팔은 정면(j1 0)으로 돌아와 있음."""
    rec = dict(entry=entry_why, look_q=LOOK_Q, win=list(WIN), x_goal=X_EQ_GOAL, j1_max_deg=J1_MAX_DEG, thetas=list(THETAS_DEG),
               respot_max=RESPOT_MAX, tries=[], meas=[], respot=0)
    if m1 is None:
        rec['why'] = '처음 잰 값 없음 → J1 안 함'
        return dict(code=SKIP_CODE, rec=rec, why=rec['why'])
    centre, th1 = list(m1['centre_rect']), m1['th1']
    front0 = with_j1(ctx.front_q, 0.0)
    for attempt in range(1 + RESPOT_MAX):
        rec['respot'] = attempt
        cands = spots(centre, th1, ctx.pose()[:2], ctx.link1_x)
        arrived = None
        for c in cands:
            ok, why = ctx.go_spot(c['face'], c['sb'])
            rec['tries'].append(dict(attempt=attempt, theta=c['theta'], end=c['end'], base=[round(v, 3) for v in c['base']],
                                     h=round(c['h'], 4), ok=bool(ok), why=why if isinstance(why, str) else None,
                                     info=None if isinstance(why, str) else why))
            ctx.log(f'[J1] θ {c["theta"]:+d}° 끝 {c["end"] + 1} 자리 ({c["base"][0]:.2f},{c["base"][1]:.2f}): {"도착" if ok else "못 감 — " + str(why)}')
            if ok:
                x, y, yaw = ctx.pose()
                ctx.rotate(math.degrees(math.remainder(c['h'] - yaw, 2 * math.pi)))
                arrived = c
                break
        if arrived is None:
            why = f'J1 자리 {len(cands)}곳 모두 갈 길 없음(다시 자리 {attempt}번째) → 건너뜀'
            ctx.photo('lyingj1skip', dict(stage='go_spot', why=why))
            rec['why'] = why
            return dict(code=SKIP_CODE, rec=rec, why=why)
        th = arrived['theta']
        j1 = -math.radians(th)
        ctx.arm(with_j1(ctx.front_q, j1), f'J1/정면(j1 {math.degrees(j1):+.0f}°)')      # C2 p1
        ctx.arm(with_j1(LOOK_Q, j1), f'J1/보기 자세(j1 {math.degrees(j1):+.0f}°)')       # C2 p2
        frames, cok, cwhy = ctx.look(centre)
        m, w = LP.measure_frames(frames, centre, ctx.pose()[:2], ctx.fit_floor)
        st = LG.next_step('end', m, ctx.item)
        rec['meas'].append(dict(attempt=attempt, theta=th, stage=stage_name(th), meas_source='fresh', confirm_ok=bool(cok), confirm_why=cwhy,
                                frame_why=w, action=st['action'], why=st['why'], variant=st.get('variant'),
                                meas=None if m is None else {k: m[k] for k in ('width_max', 'width_mid', 'H', 'S1', 'L1', 'th1', 'centre_rect', 'view', 'n')}))
        ctx.photo('lyingj1look', dict(theta=th, action=st['action'], why=st['why'], width_max=None if m is None else m['width_max']))
        ctx.log(f'[J1] θ {th:+d}°(j1 {math.degrees(j1):+.0f}°) 보기 자세에서 잰 값: {LP._brief(m)} → {st["why"]}')
        if st['action'] == 'grasp':
            rec.update(stage=stage_name(th), theta=th, j1_look_deg=round(math.degrees(j1), 2))
            return dict(code=None, t=tuple(m['centre_rect']), variant=st['variant'], meas=m, theta=th, j1=j1, rec=rec, why=st['why'])
        ctx.arm(with_j1(ctx.front_q, j1), 'J1/정면(보기 끝, C2 p2 역순)')
        ctx.arm(front0, 'J1/정면 j1 0(C2 p1 역순) — 바퀴 움직이기 전')
        if m is not None:
            centre, th1 = list(m['centre_rect']), m['th1']
    why = f'J1 보기 자세에서 집기 아님(다시 자리 {RESPOT_MAX}번까지) → 건너뜀'
    ctx.photo('lyingj1skip', dict(stage='measure', why=why))
    rec['why'] = why
    return dict(code=SKIP_CODE, rec=rec, why=why)
