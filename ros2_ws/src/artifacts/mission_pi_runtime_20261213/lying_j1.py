"""J1 돌려 잡기(search_spin --lying-j1, 기본 꺼짐) — J1-DIAG-01 (2026-12-11, 「VLA 261210 3」 초안 e1046224 → 「VLA 261211 3」 v2). ROS를 모른다(가짜 ctx로 시험).

사용자(12-11): "J1으로 돌려잡기로 가자. 포기와 요청은 말도 안돼."
근거(모형, 실물 0): artifacts/j1_diag_v1/RESULTS.md
  - C1 보기 자세 LOOK_Q(c1.json 0628d70a): 잡는 자리(link1 .29)에서 정면 .42 재기보다 잘 보임, FCL·전류 통과.
  - C2(c2.json ef22bb58): x .29·.305에서 j1 −25~+25° 경로 FCL 통과(p1 정면 j1 0→a, p2 정면(a)→보기(a), p3 보기→위→잡기, p4 들기, p5 내려놓기,
    p6 위로, p7 위(a)→정면(j1 0)). 30~50°는 팔이 차체 판 앞 모서리에 닿음.
  - C3(c3.json 2afc7f88): 지금 흐름이 못 가는 자리 중 가까이 보기(θ 0) .169·±15° .262·±25° .287을 새로 잡음, 지금 되는 자리 잃음 0.
    C3는 '진입 직진(ψ, L) → 잡는 자리 → 제자리 ψ→h 회전'을 가정함(entry_ok·spot_ok). v2는 실물에서 그 두 단계를 그대로 함.
Lv3 계약(그대로):
  - j1 ≠ 0으로 잡을 때 집기 창 WIN(.29~.305), |j1| ≤ J1_MAX_DEG(25°) 밖은 거부. --bin과 같이 쓰지 않음(운반 j1≠0 시작 0).
  - 지금 흐름이 '끝 쪽 자리 갈 길 없음'일 때만 들어감. 지금 흐름이 되면 이 파일은 안 불림.
  - RUNLOG lying_j1에 어느 단계에서 됐는지(stage: near_t0 / theta±N) 기록(Lv3 조건 1).
  - θ마다 그 자리에서 보기 자세로 새로 잼(meas_source 'fresh', 같은 장 재사용 안 함), 집기는 마지막에 잰 값으로만(조건 2).
  - 팔 순서는 C2와 같음: 바퀴가 움직이는 동안 j1 0(정면). 도착 → 정면(j1) → 보기(j1) → 잼 → [잡기는 search_spin grasp_tail: 위→내리기→들기→
    내려놓기→위로→정면(j1 0)] / [못 잡으면 보기(j1) → 정면(j1) → 정면(j1 0) 역순 뒤 자리에서 빠져나옴(회전 h→ψ, 진입 직선 역방향 후진)](조건 3).
Claude 제안값(사용자 결정 아님, Lv3 조건 4로 사용자에게 알림): THETAS_DEG 단계 ±5·±10·±15, RESPOT_MAX 1, X_EQ_GOAL .2975(창 가운데),
  GRASP_PAD .015, ENTRY_CROSS_MAX .03(= 물품 여유), LOWOBS_ITEM_PAD .04, GO_E_SPREAD .10, ARM_STATIC_WALL .05(C3),
  search_spin 쪽: 좌우 보정 dy를 j1만큼 돌림.

v2 진입(직선) 설계 — 왜 두 단계인가:
  J1 자리는 차체 중심–물품 중심 .2055 m(θ 0). 지금 go_spot(본 바닥 길: 물품 칸이 장애물 / 직선: 길이 물품 중심에서 ≥ .315)으로는 못 감.
  ① 진입 출발점 E = 자리 − L·(cos ψ, sin ψ)까지는 기존 go_spot 규칙 그대로(본 바닥 길 → 없으면 직선 .315·.60·쓸기 .03), 도착 방향 ψ.
  ② E → 자리 직선(방향 ψ)·자리에서 ψ → h 제자리 회전은 C3 entry_ok와 같은 판정(prereg c3: entry_len .15/.30/.45/.60, 방향 5° 단계,
     표본 .02 m·회전 3°, 차체–벽 .05, 차체–물품 .03, 앞 라이다 ±20° .33) — 실물에는 벽 대신 지금 라이다 점(scan_xy, 차체 자신 뺌)과
     잰 물품 외곽(처음 잰 중심·축 + 그 물품 누운 변종 중 가장 큰 길이·폭)을 씀. 가는 동안 앞 라이다 .33·낮은 장애물 띠(물품 자신 뺌)·2 s 정체.
  ③ 자리에서 팔(j1 원호·보기·잡기 자세) 점–라이다 점 .05(C3 arm_static_wall, Claude 제안값). 잡기 자세 점은 C3 .29 값 + GRASP_PAD.
  벽은 라이다에 보이는 높은 것만 봄(.132 아래 낮은 것은 낮은 장애물 띠, 회전 중 낮은 것은 못 봄 — 지금 O4 회전과 같은 한계).

v2 재기 — 닫는 방향 기준점 = joint1:
  손목 돌림이 없어 닫는 방향은 늘 '팔 방향(joint1 → 물품)에 수직'. 초안은 차체 중심 기준(LP 기본)이라 θ 15°에서 실제 닫는 방향과
  약 5.7° 어긋나게 폭을 잼(콜라 긴 띠 .133·sin 5.7° = .013). v2는 LP.measure_frames에 joint1 자리를 넘김(LP 변경 0).
"""
import math

import numpy as np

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
TIMEOUT_TAG = '길찾기 시간'              # ASTAR-LIMIT-01: nav_seen.PLAN_TIMEOUT_TAG와 같은 말(go_spot 사유에 들어 옴)
# (Lv3 ASTAR-LIMIT-01 조건 2: 시간 넘음 횟수 제한은 안 둠 — 자리 후보 수가 정해져 있어 최악도 묶임. 횟수는 기록만)

# ---- v2 진입(C3 prereg c3 값 그대로 — artifacts/j1_diag_v1/prereg.json 16985489)
FOOT = (-0.205, 0.077, -0.155, 0.155)     # search_spin FOOT = C3 foot
ENTRY_LEN = (0.15, 0.30, 0.45, 0.60)      # C3 entry_len
ENTRY_HEAD_STEP_DEG = 5                   # C3 entry_heading_step_deg
SAMPLE_M = 0.02                           # C3 sample_m
ROT_STEP_DEG = 3.0                        # C3 rot_step_deg
WALL_MARGIN = 0.05                        # C3 wall_margin(= search_spin --sweep-margin 기본) — 실행은 ctx.margin(= a.sweep_margin)
ITEM_MARGIN = 0.03                        # C3 item_margin(= search_spin SWEEP_MIN, O4-STRAIGHT Lv3 조건 1)
FRONT_STOP = 0.33                         # C3 front_stop(= go_spot_straight·접근 루프 앞 라이다 정지)
FRONT_HALF_DEG = 20.0                     # C3 front_half_deg(= front_pt_xy)
FRONT_SELF = 0.22                         # front_pt_xy self_filter(Pi 정지 계산)
ARM_STATIC_WALL = 0.05                    # C3 arm_static_wall(Claude 제안값)
GRASP_PAD = 0.015                         # Claude 제안값: C3 잡기 자세 점은 r .29 → 창 끝 .305까지 덮도록 반지름 +.015
ENTRY_TOL = 0.005                         # 진입 직선 끝: 자리까지 남은 앞 거리(fine_to .006와 같은 급)
ENTRY_CROSS_MAX = ITEM_MARGIN             # Claude 제안값: 진입 직선에서 옆으로 이만큼 벗어나면 멈춤(검사한 길 밖 — 물품 여유와 같은 값)
ENTRY_LOOK = 0.10                         # 직선 따라가기 앞보기 거리(m)
ENTRY_T_MAX = 30.0                        # go_spot_straight와 같은 시간 상한(s)
ENTRY_STALL_S = 2.0                       # 2 s 안 줄면 Pi 안전 정지로 봄(접근 루프와 같음)
LOWOBS_ITEM_PAD = 0.04                    # 낮은 장애물 칸 중 물품 외곽 + 이 거리 안은 물품 자신(칸 .025 반대각 .018 + 위치 .02, Claude 제안값)
GO_E_SPREAD = 0.10                        # Claude 제안값: E까지 go_spot을 시도한 E에서 이 거리 안의 다른 E는 건너뜀(5° 이웃 방향 E는 .013 m 차라
                                          # 결과가 같음, 본 바닥 A*가 길을 못 찾으면 Pi에서 칸 전체를 훑어 오래 걸림). 시도 횟수 상한은 두지 않음
J1_AXIS_X = -0.080                        # base 기준 joint1 회전축 x(C3 j1_axis_x = link1 −.092 + .012)

# C3 팔 점(c3.json 2afc7f88 'arms': joint1 회전축 기준 x, y, 반지름 — URDF FK, j1 0). end_effector·link5·camera·link4·link3·손가락 좌우.
ARM_FRONT = ((.1976, 0., .04), (.0717, 0., .04), (.1215, .0175, .06), (-.0114, 0., .04), (0., 0., .04), (.1533, .031, .02), (.1533, -.031, .02))
ARM_LOOK = ((.1594, 0., .04), (.0644, 0., .04), (.1424, .0175, .06), (-.0514, 0., .04), (0., 0., .04), (.126, .031, .02), (.126, -.031, .02))
ARM_GRASP = (   # jp(위)·jg(잡기)·jl(들기), C3 r .29
    ((.2724, 0., .04), (.1941, 0., .04), (.2737, .0175, .06), (.0950, 0., .04), (0., 0., .04), (.2449, .031, .02), (.2449, -.031, .02)),
    ((.2724, 0., .04), (.1941, 0., .04), (.2737, .0175, .06), (.1189, 0., .04), (0., 0., .04), (.2449, .031, .02), (.2449, -.031, .02)),
    ((.2721, 0., .04), (.1889, 0., .04), (.2684, .0175, .06), (.0853, 0., .04), (0., 0., .04), (.2428, .031, .02), (.2428, -.031, .02)))


class Ctx:
    """run_j1 콜백 묶음(search_spin이 만듦)."""
    def __init__(self, **kw):
        self.__dict__.update(kw)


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


# ---------------------------------------------------------------- v2 진입 기하(C3 j1_diag_v1.py와 같은 식, numpy만)
def foot_poly(x, y, h, foot=FOOT):
    c, s = math.cos(h), math.sin(h)
    return np.array([(x + c * fx - s * fy, y + s * fx + c * fy) for fx, fy in ((foot[0], foot[2]), (foot[1], foot[2]), (foot[1], foot[3]), (foot[0], foot[3]))])


def item_poly(item):
    cx, cy = item['c']
    c, s = math.cos(item['th']), math.sin(item['th'])
    hl, hw = item['hl'], item['hw']
    return np.array([(cx + c * x - s * y, cy + s * x + c * y) for x, y in ((-hl, -hw), (hl, -hw), (hl, hw), (-hl, hw))])


def poly_gap(P, Q):
    """두 볼록 다각형 분리축 간격(C3 poly_gap과 같음). 실제 거리 이하(보수적), 겹치면 음수."""
    best = -1e9
    for poly in (P, Q):
        for i in range(len(poly)):
            e = poly[(i + 1) % len(poly)] - poly[i]
            n = np.array([-e[1], e[0]]) / np.linalg.norm(e)
            a, b = P @ n, Q @ n
            best = max(best, max(b.min() - a.max(), a.min() - b.max()))
    return float(best)


def foot_pts_gap(x, y, h, X, Y, foot=FOOT):
    """차체 바닥 사각형(자세 x, y, h)과 점들(odom) 최소 거리. 안에 든 점은 0. 점 없으면 inf."""
    if not len(X):
        return float('inf')
    c, s = math.cos(h), math.sin(h)
    dx, dy = X - x, Y - y
    u, v = c * dx + s * dy, -s * dx + c * dy
    du = np.maximum(np.maximum(foot[0] - u, u - foot[1]), 0.0)
    dv = np.maximum(np.maximum(foot[2] - v, v - foot[3]), 0.0)
    return float(np.hypot(du, dv).min())


def arm_world(x, y, h, j1, pts, pad=0.0):
    """팔 점(회전축 기준, j1 0)을 자세 (x, y, h)·j1로 odom에 → [(x, y, 반지름 + pad)]."""
    c, s = math.cos(h), math.sin(h)
    jx, jy = x + c * J1_AXIS_X, y + s * J1_AXIS_X
    cj, sj = math.cos(j1), math.sin(j1)
    out = []
    for ax, ay, rad in pts:
        rx, ry = cj * ax - sj * ay, sj * ax + cj * ay
        out.append((jx + c * rx - s * ry, jy + s * rx + c * ry, rad + pad))
    return out


def arm_pts_gap(arm, X, Y):
    if not len(X):
        return float('inf')
    return float(min(np.hypot(X - ax, Y - ay).min() - rad for ax, ay, rad in arm))


def front_dist(x, y, h, X, Y, lidar_b):
    """자세 (x, y, h)에서 Pi 앞 정지 계산(라이다에서 앞 ±20°, .22 넘는 점의 3번째 최소 거리, front_pt_xy와 같음). 점 3개 미만이면 inf."""
    if not len(X):
        return float('inf')
    c, s = math.cos(h), math.sin(h)
    lx, ly = x + c * lidar_b[0] - s * lidar_b[1], y + s * lidar_b[0] + c * lidar_b[1]
    dx, dy = X - lx, Y - ly
    r = np.hypot(dx, dy)
    ang = (np.arctan2(dy, dx) - h + math.pi) % (2 * math.pi) - math.pi
    m = (np.abs(ang) <= math.radians(FRONT_HALF_DEG)) & (r > FRONT_SELF)
    if int(m.sum()) < 3:
        return float('inf')
    return float(np.sort(r[m])[2])


def check_spot(spot, item, X, Y, margin=WALL_MARGIN):
    """J1 자리 자체(방향 ψ와 무관): 차체–물품 ≥ .03·차체–라이다 ≥ margin, 팔(정면 j1 0→−θ 원호·보기(−θ)·잡기 세 자세(−θ)+GRASP_PAD)–라이다 ≥ .05.
    → (ok, 이유, 기록)."""
    bx, by = spot['base']; h = spot['h']
    j1 = -math.radians(spot['theta'])
    ip = item_poly(item)
    gi = poly_gap(foot_poly(bx, by, h), ip)
    gw = foot_pts_gap(bx, by, h, X, Y)
    arc = np.linspace(0.0, j1, max(2, int(abs(spot['theta']) / ROT_STEP_DEG) + 1))
    ga = min(arm_pts_gap(arm_world(bx, by, h, jj, ARM_FRONT), X, Y) for jj in arc)
    gl = arm_pts_gap(arm_world(bx, by, h, j1, ARM_LOOK), X, Y)
    gg = min(arm_pts_gap(arm_world(bx, by, h, j1, P, GRASP_PAD), X, Y) for P in ARM_GRASP)
    rec = dict(foot_item=round(gi, 4), foot_lidar=round(min(gw, 9.), 4), arm_arc=round(min(ga, 9.), 4), arm_look=round(min(gl, 9.), 4),
               arm_grasp=round(min(gg, 9.), 4))
    if gi < ITEM_MARGIN:
        return False, f'자리에서 차체–물품 {gi:.3f} m < {ITEM_MARGIN}', rec
    if gw < margin:
        return False, f'자리에서 차체–라이다 점 {gw:.3f} m < {margin}', rec
    if min(ga, gl, gg) < ARM_STATIC_WALL:
        return False, f'자리에서 팔(j1 원호·보기·잡기)–라이다 점 {min(ga, gl, gg):.3f} m < {ARM_STATIC_WALL}', rec
    return True, 'ok', rec


def _psi_offsets():
    out = [0]
    for k in range(ENTRY_HEAD_STEP_DEG, 181, ENTRY_HEAD_STEP_DEG):
        out += [k] if k == 180 else [k, -k]
    return out


def check_entry(spot, item, X, Y, lidar_b, psi, L, margin=WALL_MARGIN):
    """방향 ψ로 길이 L 직진해 자리에 오고 제자리 ψ→h 회전(C3 entry_ok와 같은 판정). → (ok, 이유, 기록)."""
    bx, by = spot['base']; h = spot['h']
    ip = item_poly(item)
    dh = math.remainder(h - psi, 2 * math.pi)
    n = max(2, int(abs(math.degrees(dh)) / ROT_STEP_DEG) + 1)
    rmin_i, rmin_w = float('inf'), float('inf')
    for t in np.linspace(0.0, dh, n):
        rmin_i = min(rmin_i, poly_gap(foot_poly(bx, by, psi + t), ip))
        rmin_w = min(rmin_w, foot_pts_gap(bx, by, psi + t, X, Y), arm_pts_gap(arm_world(bx, by, psi + t, 0.0, ARM_FRONT), X, Y))
    rec = dict(psi_deg=round(math.degrees(psi), 1), L=L, rot_deg=round(math.degrees(dh), 1), rot_item=round(rmin_i, 4), rot_lidar=round(min(rmin_w, 9.), 4))
    if rmin_i < ITEM_MARGIN:
        return False, f'자리 회전 {math.degrees(dh):+.0f}° 중 차체–물품 {rmin_i:.3f} m < {ITEM_MARGIN}', rec
    if rmin_w < margin:
        return False, f'자리 회전 {math.degrees(dh):+.0f}° 중 차체·팔–라이다 {rmin_w:.3f} m < {margin}', rec
    smin_i, smin_w, smin_f = float('inf'), float('inf'), float('inf')
    for d in np.arange(L, -1e-9, -SAMPLE_M):
        x2, y2 = bx - math.cos(psi) * d, by - math.sin(psi) * d
        smin_i = min(smin_i, poly_gap(foot_poly(x2, y2, psi), ip))
        smin_w = min(smin_w, foot_pts_gap(x2, y2, psi, X, Y), arm_pts_gap(arm_world(x2, y2, psi, 0.0, ARM_FRONT), X, Y))
        smin_f = min(smin_f, front_dist(x2, y2, psi, X, Y, lidar_b))
        if smin_i < ITEM_MARGIN or smin_w < margin or smin_f < FRONT_STOP:
            break
    rec.update(line_item=round(smin_i, 4), line_lidar=round(min(smin_w, 9.), 4), line_front=round(min(smin_f, 9.), 4))
    if smin_i < ITEM_MARGIN:
        return False, f'진입 직선 중 차체–물품 {smin_i:.3f} m < {ITEM_MARGIN}', rec
    if smin_w < margin:
        return False, f'진입 직선 중 차체·팔–라이다 {smin_w:.3f} m < {margin}', rec
    if smin_f < FRONT_STOP:
        return False, f'진입 직선 중 앞 라이다(±{FRONT_HALF_DEG:.0f}° 3번째) {smin_f:.3f} m < {FRONT_STOP} — Pi·search_spin이 멈춤', rec
    return True, 'ok', rec


def plan_entry(spot, item, X, Y, lidar_b, margin=WALL_MARGIN, e_min=None, lens=ENTRY_LEN, psis=None):
    """J1 자리 하나의 진입 방법들. X, Y = 지금 라이다 점(odom, 차체 자신 뺌), lidar_b = base 기준 라이다 (x, y).
    e_min: E가 물품 중심에서 이만큼은 떨어져야 함(go_spot 직선 규칙 .315와 같은 값을 search_spin이 넘김, None이면 안 봄).
    psis: 이 방향(rad)만 봄(E에 도착한 뒤 새 scan으로 다시 확인할 때). → dict(ok, why, spot=자리 기록, options=[…], n_checked)."""
    ok, why, srec = check_spot(spot, item, X, Y, margin)
    out = dict(ok=False, why=why, spot=srec, options=[], n_checked=0, first_fail=None)
    if not ok:
        return out
    bx, by = spot['base']
    psi_list = list(psis) if psis is not None else [spot['h'] + math.radians(k) for k in _psi_offsets()]
    for psi in psi_list:
        for L in lens:
            ex, ey = bx - math.cos(psi) * L, by - math.sin(psi) * L
            if e_min is not None and math.hypot(ex - item['c'][0], ey - item['c'][1]) < e_min:
                continue
            out['n_checked'] += 1
            ok, why, rec = check_entry(spot, item, X, Y, lidar_b, psi, L, margin)
            if ok:
                out['options'].append(dict(rec, psi=psi, E=(ex, ey, psi)))
                break                      # 이 방향은 가장 짧은 L 하나만(C3 entry_ok와 같음)
            if out['first_fail'] is None:
                out['first_fail'] = dict(rec, why=why)
    out['ok'] = bool(out['options'])
    out['why'] = 'ok' if out['ok'] else (f'진입 방향 {out["n_checked"]}가지 모두 안 됨 — 첫 실패: {out["first_fail"]["why"]}'
                                          if out['first_fail'] else f'E가 물품 중심에서 {e_min} m 안(go_spot 규칙) — 진입 방법 없음')
    return out


def entry_cmd(pose, spot_xy, psi, vmax, spd=1.0):
    """진입 직선(자리를 지나고 방향 ψ인 선) 따라가기 한 번. → (v, w, 남은 앞 거리, 옆 벗어남(+왼쪽))."""
    x, y, yaw = pose
    ux, uy = math.cos(psi), math.sin(psi)
    dx, dy = spot_xy[0] - x, spot_xy[1] - y
    rem = dx * ux + dy * uy
    cross = -(-uy * dx + ux * dy)          # 선에서 왼쪽(+)으로 벗어난 거리
    hd = psi - math.atan2(cross, ENTRY_LOOK)
    err = math.remainder(hd - yaw, 2 * math.pi)
    v = min(vmax, 0.6 * max(rem, 0.0) + 0.015)
    w = max(-0.12 * spd, min(0.12 * spd, 1.5 * err))
    return v, w, rem, cross


def _item_cells(hits, item):
    """낮은 장애물 칸 중 물품 외곽 + LOWOBS_ITEM_PAD 안(물품 자신)을 뺌 → (남은 칸, 뺀 수)."""
    cx, cy = item['c']
    c, s = math.cos(item['th']), math.sin(item['th'])
    keep, n = [], 0
    for h in hits:
        dx, dy = h[0] - cx, h[1] - cy
        u, v = c * dx + s * dy, -s * dx + c * dy
        if abs(u) <= item['hl'] + LOWOBS_ITEM_PAD and abs(v) <= item['hw'] + LOWOBS_ITEM_PAD:
            n += 1
        else:
            keep.append(h)
    return keep, n


def drive_entry(ctx, spot, psi, item):
    """E(방향 ψ)에서 자리까지 직진. 바퀴는 ctx.send(Pi /robot_task)만. 팔은 정면(j1 0) 그대로.
    멈춤: 도착(남은 ≤ .005) / 앞 라이다 < .33 / 옆 벗어남 > .03 / 30 s / 2 s 정체.
    낮은 장애물 띠(물품 자신 뺌)에 칸이 있으면 바퀴 정지·그 자리에서 기다림(우회 안 함: 검사한 직선 밖으로 안 나감).
    기다리는 한도는 ctx.wait_lim(search_spin: 자동 교사 --guard면 --guard-wait, 아니면 무한 — WAIT-POLICY-01 그대로), 넘으면 ctx.wait_timeout.
    → dict(end, rem, cross, travelled, lowobs_blocks, lowobs_item_cells, waited_s)."""
    x0, y0, _ = ctx.pose()
    sx, sy = spot['base']
    cnt = dict(item=0)

    def band(rem_):
        hits = ctx.lowobs_hits((sx, sy), rem_)
        if not hits:
            return []
        keep, n_it = _item_cells(hits, item)
        cnt['item'] += n_it
        return keep

    ctx.lowobs_prime()                     # 가기 전 띠 깊이 쌓기(go_spot_straight와 같음, 감시 꺼져 있으면 아무것도 안 함)
    t0 = ctx.mono(); best = (float('inf'), ctx.mono()); end = 'arrive'
    blocks, waited, rem, cross = 0, 0.0, float('inf'), 0.0
    while True:
        ctx.spin(0.05); ctx.check()
        v, w, rem, cross = entry_cmd(ctx.pose(), (sx, sy), psi, ctx.vmax, ctx.spd)
        if rem <= ENTRY_TOL:
            break
        if abs(cross) > ENTRY_CROSS_MAX:
            end = 'cross'; break
        if ctx.front() < FRONT_STOP:
            end = 'front'; break
        if ctx.mono() - t0 > ENTRY_T_MAX:
            end = 'timeout'; break
        hits = band(rem)
        if hits:
            ctx.stop(); blocks += 1
            ctx.lowobs_note(hits, '누운 물품 J1 자리 직선 진입')
            t_w = ctx.mono()
            while hits:
                ctx.spin(0.2); ctx.check()
                _, _, rem_w, _ = entry_cmd(ctx.pose(), (sx, sy), psi, ctx.vmax, ctx.spd)
                hits = band(rem_w)
                if hits and ctx.mono() - t_w > ctx.wait_lim:
                    ctx.wait_timeout(hits, ctx.mono() - t_w)     # search_spin: 막힘 상세 기록 뒤 Blocked(자동 교사 대기 규칙)
                    end = 'lowobs_wait'; break
            waited += ctx.mono() - t_w
            if end != 'arrive':
                break
            t0 = ctx.mono(); best = (float('inf'), ctx.mono())   # 기다린 시간은 30 s·2 s에 안 셈
            continue
        if rem < best[0] - 0.003:
            best = (rem, ctx.mono())
        elif ctx.mono() - best[1] > ENTRY_STALL_S:
            end = 'stall'; break
        ctx.send(v, w)
    ctx.stop(); ctx.spin(0.8)
    x, y, yaw = ctx.pose()
    _, _, rem, cross = entry_cmd((x, y, yaw), (sx, sy), psi, ctx.vmax, ctx.spd)
    return dict(end=end, rem=round(rem, 4), cross=round(cross, 4), travelled=round(math.hypot(x - x0, y - y0), 4),
                lowobs_blocks=blocks, lowobs_item_cells=cnt['item'], waited_s=round(waited, 1))


def leave_spot(ctx, ent):
    """자리에서 빠져나옴(들어온 길 역순): 제자리 h → ψ 회전(검사한 원호) → 진입 직선 역방향 후진(ctx.back: 뒤 띠 라이다 검사).
    → (ok, 이유). 못 나오면 그 자리에 멈춤(팔 정면 j1 0)."""
    _, _, yaw = ctx.pose()
    d = math.degrees(math.remainder(ent['psi'] - yaw, 2 * math.pi))
    if abs(d) > 1.0:
        ctx.rotate(d)
    dist = ent['travelled']
    if dist <= 0.005:
        return True, '후진 0'
    if not ctx.back(dist):
        return False, f'진입 직선 역방향 후진 {dist:.2f} m — 뒤 띠에 물체'
    return True, f'후진 {dist:.2f} m'


def pivot_lat(pivot, centre, th):
    """joint1 자리의 물품 축 선에서 옆 거리(m) — 0이면 팔이 축과 나란(γ 0)."""
    dx, dy = pivot[0] - centre[0], pivot[1] - centre[1]
    return -math.sin(th) * dx + math.cos(th) * dy


def go_j1_spot(ctx, c, item, rec, attempt):
    """J1 자리 하나: 계획(지금 라이다) → E까지 go_spot(기존 규칙, 도착 방향 ψ) → E에서 새 scan으로 같은 ψ 다시 확인 → 직선 진입 → ψ→h 회전.
    → (도착 dict 또는 None, 멈춤 이유 또는 None). 멈춤 이유가 있으면 더 움직이지 않음(못 빠져나옴)."""
    X, Y, lid = ctx.scan_odom()
    pl = plan_entry(c, item, X, Y, lid, ctx.margin, ctx.e_min)
    tr = dict(attempt=attempt, theta=c['theta'], end=c['end'], base=[round(v, 3) for v in c['base']], h=round(c['h'], 4),
              plan=dict(ok=pl['ok'], why=pl['why'], spot=pl['spot'], n_checked=pl['n_checked'], n_options=len(pl['options'])), go=[])
    rec['tries'].append(tr)
    if not pl['ok']:
        ctx.log(f'[J1] θ {c["theta"]:+d}° 끝 {c["end"] + 1} 자리 ({c["base"][0]:.2f},{c["base"][1]:.2f}): 진입 안 됨 — {pl["why"]}')
        return None, None
    tried = []
    tr['skip_near'] = 0
    for opt in pl['options']:
        if any(math.hypot(opt['E'][0] - e[0], opt['E'][1] - e[1]) < GO_E_SPREAD for e in tried):
            tr['skip_near'] += 1           # 이미 시도한 E 가까이 — 같은 결과로 봄
            continue
        tried.append(opt['E'])
        g = dict(psi_deg=opt['psi_deg'], L=opt['L'], E=[round(v, 3) for v in opt['E'][:2]])
        tr['go'].append(g)
        ok, why = ctx.go_spot(opt['E'], item['c'], item['th'], opt['psi'])
        g['go_e'] = dict(ok=bool(ok), why=why if isinstance(why, str) else None, info=None if isinstance(why, str) else why)
        if not ok:
            if isinstance(why, str) and TIMEOUT_TAG in why:   # ASTAR-LIMIT-01: 같은 자리의 다른 E도 같은 막힌 곳 근처 → 다음 자리로
                g['timeout'] = True
                rec['plan_timeouts'] = rec.get('plan_timeouts', 0) + 1
                ctx.log(f'[J1] θ {c["theta"]:+d}° 끝 {c["end"] + 1} 자리: E 길찾기 시간 넘음 → 이 자리의 다른 진입은 건너뛰고 다음 자리'
                        f'(시간 넘음 누적 {rec["plan_timeouts"]}번)')
                tr['timeout_skip'] = len(pl['options']) - len(tried)
                return None, None
            continue
        x, y, yaw = ctx.pose()
        psi2 = math.atan2(c['base'][1] - y, c['base'][0] - x)
        L2 = math.hypot(c['base'][0] - x, c['base'][1] - y)
        X2, Y2, lid2 = ctx.scan_odom()
        ok2, why2, rec2 = check_entry(c, item, X2, Y2, lid2, psi2, L2, ctx.margin)
        g['recheck'] = dict(rec2, ok=ok2, why=why2)
        if not ok2:
            ctx.log(f'[J1] E에서 새 라이다로 다시 보니 진입 안 됨 — {why2} → 다음 진입 방법')
            continue
        d = math.degrees(math.remainder(psi2 - yaw, 2 * math.pi))
        if abs(d) > 1.0:
            ctx.rotate(d)
        ctx.log(f'[J1] θ {c["theta"]:+d}° 자리로 직선 진입 {L2:.2f} m(방향 {math.degrees(psi2):.0f}°, 자리 회전 {rec2["rot_deg"]:+.0f}°)')
        ent = drive_entry(ctx, c, psi2, item)
        ent['psi'] = psi2
        g['entry'] = {k: v for k, v in ent.items() if k != 'psi'}
        if ent['end'] != 'arrive':
            ok_b, why_b = leave_spot(ctx, ent)
            g['back'] = dict(ok=ok_b, why=why_b)
            ctx.log(f'[J1] 직선 진입 멈춤({ent["end"]}, 남은 {ent["rem"]:.3f} m) → {why_b}')
            if not ok_b:
                return None, f'직선 진입 멈춤({ent["end"]}) 뒤 못 빠져나옴: {why_b}'
            continue
        _, _, yaw = ctx.pose()
        ctx.rotate(math.degrees(math.remainder(c['h'] - yaw, 2 * math.pi)))
        piv = ctx.pivot()
        g['arrive'] = dict(pivot=[round(v, 4) for v in piv], pivot_lat_planned_axis=round(pivot_lat(piv, item['c'], item['th']), 4),
                           pivot_dist=round(math.hypot(piv[0] - item['c'][0], piv[1] - item['c'][1]), 4))
        return dict(c, psi=psi2, L=L2, travelled=ent['travelled']), None
    ctx.log(f'[J1] θ {c["theta"]:+d}° 끝 {c["end"] + 1} 자리: 진입 방법 {len(pl["options"])}가지 모두 못 감'
            f'(E 시도 {len(tried)}곳, 시도한 E {GO_E_SPREAD} m 안이라 건너뜀 {tr["skip_near"]})')
    return None, None


def run_j1(ctx, m1, entry_why):
    """지금 흐름이 끝 쪽 자리에 못 간 뒤 J1 흐름. m1 = 처음 잰 값(centre_rect·th1).
    ctx: item, item_half(hl, hw), fit_floor, link1_x, front_q(설계 정면 자세, j1 0), margin(a.sweep_margin), e_min(go_spot 직선 .315),
         vmax, spd, pose()→(x,y,yaw), pivot()→joint1 odom (x, y), scan_odom()→(X, Y, 라이다 base (x, y)),
         go_spot((x, y, ψ), 물품 중심, 물품 축, 도착 heading)→(ok, 이유), rotate(deg), back(dist)→bool, spin(dt), send(v, w), stop(), check(),
         mono(), front(), lowobs_prime(), lowobs_hits(목표 xy, 남은 거리)→[(x, y, 장 수, 앞 거리)], lowobs_note(칸, label),
         wait_lim(s), wait_timeout(칸, 기다린 s), arm(q, label),
         look(centre)→([(dep,K,T)], ok, 이유), log(msg), photo(tag, extra).
    → dict(code=None|SKIP_CODE, t, variant, meas, theta, j1, rec, why). code None이면 팔은 보기(j1) 자세 — 잡기는 search_spin이 계약 검사 뒤.
    code가 있으면 팔은 정면(j1 0)."""
    rec = dict(version='v2-entry', entry=entry_why, look_q=LOOK_Q, win=list(WIN), x_goal=X_EQ_GOAL, j1_max_deg=J1_MAX_DEG, thetas=list(THETAS_DEG),
               respot_max=RESPOT_MAX, axis_ref='joint1', tries=[], meas=[], respot=0, plan_timeouts=0,
               look_only=bool(getattr(ctx, 'look_only', False)))
    if m1 is None:
        rec['why'] = '처음 잰 값 없음 → J1 안 함'
        return dict(code=SKIP_CODE, rec=rec, why=rec['why'])
    centre, th1 = list(m1['centre_rect']), m1['th1']
    front0 = with_j1(ctx.front_q, 0.0)
    hl, hw = ctx.item_half
    for attempt in range(1 + RESPOT_MAX):
        rec['respot'] = attempt
        item = dict(c=(float(centre[0]), float(centre[1])), th=float(th1), hl=hl, hw=hw)
        arrived = None
        for c in spots(centre, th1, ctx.pose()[:2], ctx.link1_x):
            arrived, stuck = go_j1_spot(ctx, c, item, rec, attempt)
            if stuck:
                ctx.photo('lyingj1skip', dict(stage='stuck', why=stuck))
                rec['why'] = stuck + ' → 그 자리에 멈춤'
                return dict(code=SKIP_CODE, rec=rec, why=rec['why'])
            if arrived is not None:
                break
        if arrived is None:
            why = f'J1 자리 모두 진입 못 함(다시 자리 {attempt}번째) → 건너뜀'
            ctx.photo('lyingj1skip', dict(stage='go_spot', why=why))
            rec['why'] = why
            return dict(code=SKIP_CODE, rec=rec, why=why)
        th = arrived['theta']
        j1 = -math.radians(th)
        ctx.arm(with_j1(ctx.front_q, j1), f'J1/정면(j1 {math.degrees(j1):+.0f}°)')      # C2 p1
        ctx.arm(with_j1(LOOK_Q, j1), f'J1/보기 자세(j1 {math.degrees(j1):+.0f}°)')       # C2 p2
        frames, cok, cwhy = ctx.look(centre)
        piv = ctx.pivot()
        m, w = LP.measure_frames(frames, centre, piv, ctx.fit_floor)        # 닫는 방향 기준점 = joint1(팔 방향)
        st = LG.next_step('end', m, ctx.item)
        mr = dict(attempt=attempt, theta=th, stage=stage_name(th), meas_source='fresh', confirm_ok=bool(cok), confirm_why=cwhy,
                  frame_why=w, action=st['action'], why=st['why'], variant=st.get('variant'), pivot=[round(v, 4) for v in piv],
                  meas=None if m is None else {k: m[k] for k in ('width_max', 'width_mid', 'H', 'S1', 'L1', 'th1', 'centre_rect', 'view', 'n')})
        if m is not None:   # 기록만: 팔 방향과 잰 축 차(γ)·joint1의 축 선 옆 거리
            mr['gamma_deg'] = round(LG.fold_angle_deg(m['view'], m['th1']), 2)
            mr['pivot_lat'] = round(pivot_lat(piv, m['centre_rect'], m['th1']), 4)
        rec['meas'].append(mr)
        ctx.photo('lyingj1look', dict(theta=th, action=st['action'], why=st['why'], width_max=None if m is None else m['width_max']))
        ctx.log(f'[J1] θ {th:+d}°(j1 {math.degrees(j1):+.0f}°) 보기 자세에서 잰 값(joint1 기준): {LP._brief(m)} → {st["why"]}')
        if rec['look_only']:   # Lv3 ASTAR-LIMIT-01 Q3 (a′): 첫 실측 — 보기 자세 사진 직후, 내리기 전에 역순·빠져나와 끝(14)
            ctx.arm(with_j1(ctx.front_q, j1), 'J1/정면(첫 실측 끝, C2 p2 역순)')
            ctx.arm(front0, 'J1/정면 j1 0(C2 p1 역순) — 바퀴 움직이기 전')
            ok_l, why_l = leave_spot(ctx, arrived)
            mr['leave'] = dict(ok=ok_l, why=why_l)
            rec.update(stage=stage_name(th), theta=th, j1_look_deg=round(math.degrees(j1), 2), look_action=st['action'])
            why = (f'첫 실측(--lying-j1-look-only): 보기 자세 사진만 찍고 내리기 전에 끝냄(잰 판정 {st["action"]})'
                   + ('' if ok_l else f' — 자리에서 못 빠져나옴: {why_l} → 그 자리에 멈춤'))
            rec['why'] = why
            return dict(code=SKIP_CODE, rec=rec, why=why)
        if st['action'] == 'grasp':
            rec.update(stage=stage_name(th), theta=th, j1_look_deg=round(math.degrees(j1), 2), entered=dict(psi_deg=round(math.degrees(arrived['psi']), 1),
                       L=round(arrived['L'], 3), travelled=arrived['travelled']))
            return dict(code=None, t=tuple(m['centre_rect']), variant=st['variant'], meas=m, theta=th, j1=j1, rec=rec, why=st['why'],
                        entered=arrived)
        ctx.arm(with_j1(ctx.front_q, j1), 'J1/정면(보기 끝, C2 p2 역순)')
        ctx.arm(front0, 'J1/정면 j1 0(C2 p1 역순) — 바퀴 움직이기 전')
        ok_l, why_l = leave_spot(ctx, arrived)
        mr['leave'] = dict(ok=ok_l, why=why_l)
        if not ok_l:
            ctx.photo('lyingj1skip', dict(stage='leave', why=why_l))
            rec['why'] = f'J1 자리에서 못 빠져나옴: {why_l} → 그 자리에 멈춤'
            return dict(code=SKIP_CODE, rec=rec, why=rec['why'])
        if m is not None:
            centre, th1 = list(m['centre_rect']), m['th1']
    why = f'J1 보기 자세에서 집기 아님(다시 자리 {RESPOT_MAX}번까지) → 건너뜀'
    ctx.photo('lyingj1skip', dict(stage='measure', why=why))
    rec['why'] = why
    return dict(code=SKIP_CODE, rec=rec, why=why)
