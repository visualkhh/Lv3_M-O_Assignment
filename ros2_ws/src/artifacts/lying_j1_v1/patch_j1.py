#!/usr/bin/env python3
"""J1-DIAG-01 search_spin 연결(「VLA 261211 3」, 2026-12-11). 기준 판 search_spin 17a65a71(artifacts/roam_v1/merged, ROAM-SEARCH-01 (a))
사본에 --lying-j1(기본 꺼짐)을 얹어 artifacts/lying_j1_v1/merged/에 씀. 공유 pi/는 건드리지 않음(승인 전 판은 공유 경로 밖).

바꾸는 것(기본 꺼짐이면 동작 그대로):
  E1 import lying_j1
  E2 --lying-j1 인자 + 시작 검사(--bin과 같이 못 씀·--shape measured --orientation lying 필요)
  E3 go_spot_straight(sp, cxy=None, th=None, h_end=None): 기본값이면 지금과 같은 식. J1 진입 출발점 E에서는 물품 중심·축을 따로 받고
     도착 방향을 ψ로 맞춤(물품 쪽으로 돌지 않음).
  E4 go_spot(sp, cxy=None, th=None, h_end=None): 같은 뜻(본 바닥 길 → 없으면 직선).
  E5 pick_lying: run_flow가 '끝 쪽 자리 갈 길 없음'(LJ.spot_fail)이고 --lying-j1이면 J1 흐름(LJ.run_j1). 잡기면 J1 집기 목표(계약 검사·
     dy를 j1만큼 돌림·O2 창은 j1 0 등가 거리로)로 grasp_tail. 못 잡으면 팔 역순 복귀 뒤 자리에서 빠져나옴.
"""
import hashlib
import shutil
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
BASE = ROOT / 'lessons/13-react/demo_nav_pick_test_20261207/pi/search_spin.py'   # 12-11 Lv3 Q2: 지금 설치 판(SEARCH-DIR-01) 위에 다시 얹음
BASE_SHA = '1c6bc567'   # = 17a65a71 + --search-dir(「VLA 261211 2 - 교사학습」)
OUT = HERE / 'merged'

EDITS = []


def E(old, new):
    EDITS.append((old, new))


# E1
E("import lying_pick as LP  # noqa: E402  TRASH-GRASP O4\n",
  "import lying_pick as LP  # noqa: E402  TRASH-GRASP O4\n"
  "import lying_j1 as LJ  # noqa: E402  J1-DIAG-01(12-11 Lv3 조건부 승인): 누운 물품 J1 돌려 잡기(--lying-j1일 때만)\n")

# E2 인자
E("""                         'O2 창 안에서만 φ .9 수직으로 집음. 기본 off(누운 물품은 집지 않음 — 지금과 같음)')
""",
  """                         'O2 창 안에서만 φ .9 수직으로 집음. 기본 off(누운 물품은 집지 않음 — 지금과 같음)')
    ap.add_argument('--lying-j1', action='store_true',
                    help='J1-DIAG-01(12-11 Lv3 조건부 승인, 기본 꺼짐): 누운 물품 끝 쪽 자리 두 곳 모두 갈 길이 없을 때만, 물품 축 연장선 위에 '
                         'joint1을 두는 J1 자리(θ 0·±5·±10·±15°)로 직선 진입해 보기 자세로 다시 재고 j1 −θ로 집음. '
                         '--shape measured --orientation lying 필요, --bin과 같이 못 씀')
""")

# E2' 시작 검사(인자 해석 직후)
E("""    if not (0.5 <= a.speed <= 2.0):
        ap.error('--speed 는 0.5~2.0 (Pi pi_exec_cont twist 상한 .16 m/s·.40 rad/s = 12-10 전 속도의 2배)')
""",
  """    if not (0.5 <= a.speed <= 2.0):
        ap.error('--speed 는 0.5~2.0 (Pi pi_exec_cont twist 상한 .16 m/s·.40 rad/s = 12-10 전 속도의 2배)')
    if a.lying_j1 and a.bin:
        ap.error('--lying-j1 은 --bin과 같이 못 씀(Lv3 J1-DIAG-01: j1 ≠ 0으로 잡은 채 운반 시작은 계산 안 함)')
    if a.lying_j1 and not (a.shape == 'measured' and a.orientation == 'lying'):
        ap.error('--lying-j1 은 --shape measured --orientation lying 과 함께')
""")

# E3 go_spot_straight 일반화
E("""        def go_spot_straight(sp):
            \"\"\"O4-STRAIGHT-01(12-11): 본 바닥 지도가 없는 실행(--bin 아님) → 빈손 직선 이동(세운 물품 접근과 같은 규칙).
            물품 중심–직선 길 거리 ≥ 차체 반폭 .155 + 띠 여유 .03 + LP.R_OBJ .13(= .315, 물품 반 길이 + 위치 오차)이고 거리 ≤ STRAIGHT_MAX일 때만.
            돌기는 rotate(라이다 회전 궤적), 가기 전 1 s 서서 띠 깊이를 쌓고, 가는 동안 앞 라이다 .33·LOWOBS 띠(대상 제외 반경 0)·2 s 안 줄면 멈춤.\"\"\"
            x, y, yaw = pose()
            cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
""",
  """        def go_spot_straight(sp, cxy=None, th=None, h_end=None):
            \"\"\"O4-STRAIGHT-01(12-11): 본 바닥 지도가 없는 실행(--bin 아님) → 빈손 직선 이동(세운 물품 접근과 같은 규칙).
            물품 중심–직선 길 거리 ≥ 차체 반폭 .155 + 띠 여유 .03 + LP.R_OBJ .13(= .315, 물품 반 길이 + 위치 오차)이고 거리 ≤ STRAIGHT_MAX일 때만.
            돌기는 rotate(라이다 회전 궤적), 가기 전 1 s 서서 띠 깊이를 쌓고, 가는 동안 앞 라이다 .33·LOWOBS 띠(대상 제외 반경 0)·2 s 안 줄면 멈춤.
            J1-DIAG-01: cxy·th·h_end를 주면(J1 진입 출발점 E) 물품 중심·축은 그 값, 도착 뒤 h_end 방향으로 돎. 안 주면 지금과 같음
            (물품 중심 = 끝 쪽 자리 + sb·방향, 축 = sp[2], 도착 뒤 물품 쪽으로 돎).\"\"\"
            x, y, yaw = pose()
            if cxy is None:
                cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            th_i = sp[2] if th is None else th
""")
E("""            sw = straight_sweep_min((x, y, yaw), h_go, sp[:2], math.atan2(cxy[1] - sp[1], cxy[0] - sp[0]), cxy, sp[2], hl, hw)
""",
  """            h_face = math.atan2(cxy[1] - sp[1], cxy[0] - sp[0]) if h_end is None else h_end
            sw = straight_sweep_min((x, y, yaw), h_go, sp[:2], h_face, cxy, th_i, hl, hw)
""")
E("""            fine_to(sp)
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(math.atan2(cxy[1] - y, cxy[0] - x) - yaw, 2 * math.pi)))
            rec.update(err=round(math.dist((x, y), sp[:2]), 3))
            RUNLOG.append(dict(lying_straight=dict(rec, ok=True)))
""",
  """            fine_to(sp)
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder((math.atan2(cxy[1] - y, cxy[0] - x) if h_end is None else h_end) - yaw, 2 * math.pi)))
            rec.update(err=round(math.dist((x, y), sp[:2]), 3))
            if h_end is not None:
                rec.update(j1_entry_start=True, h_end=round(h_end, 4), item_c=[round(v, 3) for v in cxy], item_th=round(th_i, 4))
            RUNLOG.append(dict(lying_straight=dict(rec, ok=True)))
""")

# E4 go_spot 일반화
E("""        def go_spot(sp):
            if SEEN[0] is None:
                return go_spot_straight(sp)   # O4-STRAIGHT-01(12-11): 예전엔 '본 바닥 지도 없음' → 14
            here = pose()
            route, ln = SEEN[0].plan(here[:2], sp[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=sp[2])
            if route is None:   # O4-STRAIGHT-01: 본 바닥 길이 없으면 빈손 직선(같은 조건·검사)
                ok_s, info_s = go_spot_straight(sp)
                return (ok_s, info_s) if ok_s else (False, f'본 바닥 길 없음({ln}); 직선도 안 됨: {info_s}')
            if route:
                follow_route(route, '누운 물품 끝 쪽 자리', (lambda: ROUTE[-1], sp[2], FAR))
            fine_to(sp)
            x, y, yaw = pose()
            cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            rotate(math.degrees(math.remainder(math.atan2(cxy[1] - y, cxy[0] - x) - yaw, 2 * math.pi)))
            return True, dict(len=round(float(ln), 3), n=len(route), err=round(math.dist((x, y), sp[:2]), 3))
""",
  """        def go_spot(sp, cxy=None, th=None, h_end=None):
            \"\"\"J1-DIAG-01: cxy·th·h_end는 go_spot_straight와 같은 뜻(J1 진입 출발점 E). 안 주면 지금과 같음.\"\"\"
            if SEEN[0] is None:
                return go_spot_straight(sp, cxy, th, h_end)   # O4-STRAIGHT-01(12-11): 예전엔 '본 바닥 지도 없음' → 14
            here = pose()
            if h_end is not None:   # Lv3 J1-ENTRY-01 설치 전 확인: 길찾기(Pi 최악 28 s) 동안 주 루프가 멈추므로 바퀴 정지를 먼저 보냄(pi_exec_cont는 마지막 명령 유지)
                stop()
            t_pl = mono() if h_end is not None else None   # 지금 흐름(h_end 없음)은 그대로
            route, ln = SEEN[0].plan(here[:2], sp[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=sp[2])
            if h_end is not None:   # Lv3 J1-ENTRY-01 조건 2: J1 E 길찾기 1회 시간(길 없으면 칸 전체를 훑음 — 12-11 Pi 실측 최악 28.5 s)
                RUNLOG.append(dict(lying_j1_plan=dict(ms=round((mono() - t_pl) * 1000), ok=route is not None,
                                                      why=None if route is not None else str(ln), E=[round(v, 3) for v in sp])))
            if route is None:   # O4-STRAIGHT-01: 본 바닥 길이 없으면 빈손 직선(같은 조건·검사)
                ok_s, info_s = go_spot_straight(sp, cxy, th, h_end)
                return (ok_s, info_s) if ok_s else (False, f'본 바닥 길 없음({ln}); 직선도 안 됨: {info_s}')
            if route:
                follow_route(route, '누운 물품 끝 쪽 자리' if h_end is None else '누운 물품 J1 진입 출발점', (lambda: ROUTE[-1], sp[2], FAR))
            fine_to(sp)
            x, y, yaw = pose()
            if cxy is None:
                cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            rotate(math.degrees(math.remainder((math.atan2(cxy[1] - y, cxy[0] - x) if h_end is None else h_end) - yaw, 2 * math.pi)))
            return True, dict(len=round(float(ln), 3), n=len(route), err=round(math.dist((x, y), sp[:2]), 3))
""")

# E5 J1 흐름 연결(run_flow 직후)
E("""        out = LP.run_flow(ctx, t)
        rec.update(flow=out['rec'], why=out['why'])
        if out['code'] is not None:
""",
  """        out = LP.run_flow(ctx, t)
        rec.update(flow=out['rec'], why=out['why'])
        J1 = None   # J1-DIAG-01: J1으로 잡기로 했을 때 run_j1 결과(팔은 보기 자세 j1)
        if out['code'] is not None and a.lying_j1 and LJ.spot_fail(out['rec']):
            jr = run_lying_j1(out['rec'])
            if isinstance(jr, int):
                return jr
            J1 = jr
            out = dict(out, code=None, t=jr['t'], variant=jr['variant'], meas=jr['meas'], why=jr['why'])
        if out['code'] is not None:
""")

# E5' J1 흐름 함수(ctx)·빠져나오기 — pick_lying 안, run_flow 호출 바로 앞(ctx = LP.Ctx 앞)에 둠
E("""        ctx = LP.Ctx(item=a.item, standoff_base=sb, fit_floor=OAR.fit_floor, pose=pose, frames=frames_now, go_spot=go_spot,
""",
  """        J1C = [None]   # J1-DIAG-01: run_lying_j1이 만든 LJ.Ctx(빠져나오기에 다시 씀)

        def j1_scan_odom():
            \"\"\"지금 라이다 점(LIDAR-CLUSTER 뺀 것, 차체 자신 FOOT+.01 안 뺌 — relocate와 같음) → odom (X, Y), base 기준 라이다 (x, y).
            O4-FRESH-01과 같게 부른 뒤 stamp의 scan·odom을 받고 셈(서 있을 때만 부름).\"\"\"
            fresh_wait('누운 물품 J1 라이다 계획')
            X, Y = scan_xy()
            own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
            X, Y = X[~own], Y[~own]
            x, y, yaw = pose()
            c, s_ = math.cos(yaw), math.sin(yaw)
            return x + c * X - s_ * Y, y + s_ * X + c * Y, lidar_xy()

        def j1_back(dist):
            \"\"\"진입 직선 역방향 후진: forward_back(뒤 띠 라이다 검사). 끝까지 갔을 때만 True(중간에 멈추면 False).\"\"\"
            x0, y0, _ = pose()
            if not forward_back(dist):
                return False
            x1, y1, _ = pose()
            return math.hypot(x1 - x0, y1 - y0) >= dist - 0.01

        def j1_lowobs_prime():
            if LOWOBS['on']:
                t_w = mono()
                while mono() - t_w < 1.0:   # go_spot_straight와 같음(가기 전 띠 깊이 쌓기)
                    spin(0.1); lowobs_tick()

        def j1_lowobs_hits(tgt, rem):
            if not LOWOBS['on']:
                return []
            lowobs_tick()
            x, y, _ = pose()
            return lowobs_band(LOWOBS['cnt'], x, y, tgt, rem, 0.0)   # 물품 칸은 LJ가 물품 외곽 + .04로 뺌

        def j1_lowobs_note(hits, label):
            \"\"\"lowobs_blocked 앞부분과 같은 기록(우회는 안 함: 검사한 진입 직선 밖으로 안 나감).\"\"\"
            LOWOBS['blocks'] += 1
            x, y, yaw = pose()
            first = hits[0]
            info = dict(label=label, n_cells=len(hits), nearest_ahead_m=round(first[3], 3), frames=LOWOBS['n'],
                        cells=[[round(h[0], 3), round(h[1], 3), h[2], round(h[3], 3)] for h in hits[:8]], pose=[round(x, 3), round(y, 3), round(yaw, 3)],
                        detour=False)
            print(f'[낮은 장애물] {label}: 남은 진입 띠에 카메라로 {LOWOBS_NEED}장 넘게 본 장애물 칸 {len(hits)}개'
                  f'(가장 가까운 것 범퍼 앞 {first[3]:.2f} m) → 바퀴 정지·그 자리에서 기다림(검사한 직선 밖으로 우회 안 함, '
                  f'최대 {"무한" if not a.guard else f"{a.guard_wait:.0f} s(자동 교사)"})', flush=True)
            if LOWOBS['photos'] < 3:
                LOWOBS['photos'] += 1
                info['photo'] = save_photo('lowobs', 'item', dict(lowobs=info))
            RUNLOG.append(dict(lowobs=info))

        def j1_wait_timeout(hits, waited):
            label = '누운 물품 J1 자리 직선 진입'
            x, y, yaw = pose()
            h0 = hits[0]
            c, s_ = math.cos(yaw), math.sin(yaw)
            dx, dy_ = h0[0] - x, h0[1] - y
            pt = (c * dx + s_ * dy_, -s_ * dx + c * dy_)
            RUNLOG.append(dict(lowobs_wait=label, waited_s=round(waited, 1), cleared=False, n_cells=len(hits)))
            det = block_report(f'{label}: 낮은 장애물이 {a.guard_wait:.0f} s 동안 안 비킴(자동 교사 대기 규칙)', 'blocklowobs',
                               f'손목 D435 깊이 — 바닥 위 {NS.OBST_H[0]:.2f}~{NS.OBST_H[1]:.2f} m 점을 {LOWOBS_NEED}장 넘게 연속으로 본 칸 '
                               f'{len(hits)}개가 남은 진입 띠 안(물품 외곽 + {LJ.LOWOBS_ITEM_PAD} m는 뺌)',
                               pt, h0[3], dict(cells=[[round(h[0], 3), round(h[1], 3), h[2]] for h in hits[:8]], waited_s=round(waited, 1)))
            raise Blocked(f'{label}: 낮은 장애물이 {a.guard_wait:.0f} s 동안 안 비킴 → 정지', det)

        def run_lying_j1(flow_rec):
            \"\"\"J1-DIAG-01: 지금 흐름이 끝 쪽 자리에 못 간 뒤 J1 흐름 → int(종료 코드, 팔 정면 j1 0) 또는 run_j1 결과 dict(팔 보기 자세 j1).\"\"\"
            q_now, _ = logical_now()
            m1 = ((flow_rec or {}).get('steps') or [{}])[0].get('meas')
            jrec = dict(entry='spot_fail', axis_ref='joint1')
            if home_of(q_now) != 'front':   # C2 FCL은 정면 자세에서 시작하는 경로만 계산함
                jrec['why'] = f'팔 시작 자세가 정면이 아님({home_of(q_now)}) → J1 안 함(C2는 정면에서만 계산)'
                RUNLOG.append(dict(lying_j1=jrec))
                print(f'[J1] {jrec["why"]}', flush=True)
                return LP.SKIP_CODE
            if not LOWOBS['on']:   # Lv3 J1-ENTRY-01 조건 1: 누운 물품 둘레(라이다 .132 아래)는 손목 D435 띠로만 봄 → 꺼져 있으면 진입 안 함
                jrec['why'] = '손목 D435 낮은 장애물 띠 검사 꺼짐(--no-lowobs) → J1 진입 안 함(누운 물품 둘레는 라이다에 안 보임)'
                RUNLOG.append(dict(lying_j1=jrec))
                print(f'[J1] {jrec["why"]}', flush=True)
                return LP.SKIP_CODE
            vs = [LG.LYING[v] for v in LG.ITEM_VARIANTS.get(a.item, [])]
            hl = max([v['L'] for v in vs], default=2 * LP.R_OBJ) / 2
            hw = max([v['across'] for v in vs], default=2 * LP.R_OBJ) / 2
            af_stage('drive:누운 물품 J1 자리')
            jc = LJ.Ctx(item=a.item, item_half=(hl, hw), fit_floor=OAR.fit_floor, link1_x=lx, front_q=list(FRONT_REF),
                        margin=a.sweep_margin, e_min=FOOT[3] + LOWOBS_MARGIN + LP.R_OBJ, vmax=a.vx, spd=SPD,
                        pose=pose, pivot=lambda: tuple(tf_pt('odom', 'link1', (LJ.PIVOT_X, 0.0, 0.0))[:2]), scan_odom=j1_scan_odom,
                        go_spot=lambda E_, c_, th_, h_: go_spot(E_, c_, th_, h_), rotate=rotate, back=j1_back,
                        spin=spin, send=send, stop=stop, check=check, mono=mono, front=front,
                        lowobs_prime=j1_lowobs_prime, lowobs_hits=j1_lowobs_hits, lowobs_note=j1_lowobs_note,
                        wait_lim=a.guard_wait if a.guard else float('inf'), wait_timeout=j1_wait_timeout,
                        arm=lambda q, label: arm_to(q, 3.0, label, tol=0.2), look=look_here,
                        log=lambda m: print(m, flush=True), photo=lambda tag, extra=None: save_photo(tag, 'item', extra or {}))
            J1C[0] = jc
            print('[J1] 끝 쪽 자리 두 곳 모두 갈 길 없음 → J1 자리(물품 축 연장선 위 joint1, θ 0·±5·±10·±15°)로 직선 진입 시도(--lying-j1)', flush=True)
            jr = LJ.run_j1(jc, m1, 'spot_fail')
            RUNLOG.append(dict(lying_j1=jr['rec']))
            rec['j1'] = dict(stage=jr['rec'].get('stage'), why=jr.get('why'))
            if jr['code'] is not None:
                print(f'[J1] {jr["why"]} → 끝({jr["code"]})', flush=True)
                RUNLOG.append(dict(pick_stop='lying_j1', why=jr['why']))
                return jr['code']
            return jr

        def j1_out(why):
            \"\"\"J1으로 잡기로 했으나 집기 목표 단계에서 그만둠 → 팔 보기(j1) → 정면(j1) → 정면(j1 0)(C2 p2·p1 역순) → 자리에서 빠져나옴.\"\"\"
            if J1 is None:
                return
            j1v = J1['j1']
            arm_to(LJ.with_j1(FRONT_REF, j1v), 3.0, 'J1/정면(집기 그만둠, C2 p2 역순)', tol=0.2)
            arm_to(LJ.with_j1(FRONT_REF, 0.0), 3.0, 'J1/정면 j1 0(C2 p1 역순) — 바퀴 움직이기 전', tol=0.2)
            ok_l, why_l = LJ.leave_spot(J1C[0], J1['entered'])
            RUNLOG.append(dict(lying_j1_out=dict(why=why, leave_ok=ok_l, leave_why=why_l)))
            print(f'[J1] 집기 그만둠({why}) → 팔 정면 j1 0·자리에서 빠져나옴: {why_l}', flush=True)

        ctx = LP.Ctx(item=a.item, standoff_base=sb, fit_floor=OAR.fit_floor, pose=pose, frames=frames_now, go_spot=go_spot,
""")

# E6 af_begin 단계 이름
E("""        af_begin('precise', stage='lying', goal=t)
""",
  """        af_begin('precise', stage='lying' if J1 is None else 'lying_j1', goal=t)
""")

# E7 target_now: J1이면 joint1 기준 집기 목표(계약 검사·dy를 j1만큼 돌림·O2 창은 j1 0 등가 거리)
E("""        def target_now():
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            floor = tf_pt('link1', 'base_footprint', (0.0, 0.0, 0.0))[2]
            gx, gy = p1[0], p1[1] + dy
            g, why = LG.grasp_params(variant, gx, gy, floor, tol=LP.WIN_TOL)
            return gx, gy, floor, g, why

        approach_x(v['x_target'], '누운 물품 집는 자리 접근')
        gx, gy, floor, g, why = target_now()
        rec['first'] = dict(gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
        if g is None:
""",
  """        def target_now():
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            floor = tf_pt('link1', 'base_footprint', (0.0, 0.0, 0.0))[2]
            if J1 is not None:
                # J1-DIAG-01: 좌우 보정 dy는 팔 방향에 수직(j1 0에서 잰 값) → j1만큼 돌림(Claude 제안). O2 창·dz는 j1 0 등가 거리(C2의 x)로 찾음.
                jj = LJ.j1_of(p1[0], p1[1])
                gx, gy = p1[0] - dy * math.sin(jj), p1[1] + dy * math.cos(jj)
                ok_c, why_c, xe, jd = LJ.contract(gx, gy)
                rec['j1_target'] = dict(gx=round(gx, 4), gy=round(gy, 4), x_eq=round(xe, 4), j1_deg=round(jd, 2), ok=ok_c, why=why_c,
                                        j1_look_deg=round(math.degrees(J1['j1']), 2))
                if not ok_c:
                    return gx, gy, floor, None, why_c
                g, why = LG.grasp_params(variant, xe, 0.0, floor, tol=LP.WIN_TOL)
                if g is not None:
                    g = dict(g, gx=gx, gy=gy)
                return gx, gy, floor, g, why
            gx, gy = p1[0], p1[1] + dy
            g, why = LG.grasp_params(variant, gx, gy, floor, tol=LP.WIN_TOL)
            return gx, gy, floor, g, why

        if J1 is None:
            approach_x(v['x_target'], '누운 물품 집는 자리 접근')
        gx, gy, floor, g, why = target_now()
        rec['first'] = dict(gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
        if g is None and J1 is None:
""")
E("""        if g is None:
            print(f'[누운 물품] 맞춘 뒤에도 {why}', flush=True)
            RUNLOG.append(dict(pick_stop='lying_window', why=why)); return LP.SKIP_CODE
        if not final_move_ok(moved):
            print(f'[누운 물품] 잰 뒤 odom {moved:.3f} m 이동 > {FINAL_MOVE_MAX} m → 집기 안 함(팔 안 내림)', flush=True)
            RUNLOG.append(dict(pick_stop='lying_final', why=f'moved {moved:.3f} > {FINAL_MOVE_MAX}')); return LP.SKIP_CODE
""",
  """        if g is None:
            print(f'[누운 물품] {"J1 자리에서" if J1 is not None else "맞춘 뒤에도"} {why}', flush=True)
            j1_out(why)
            RUNLOG.append(dict(pick_stop='lying_window' if J1 is None else 'lying_j1_window', why=why)); return LP.SKIP_CODE
        if not final_move_ok(moved):
            print(f'[누운 물품] 잰 뒤 odom {moved:.3f} m 이동 > {FINAL_MOVE_MAX} m → 집기 안 함(팔 안 내림)', flush=True)
            j1_out(f'moved {moved:.3f}')
            RUNLOG.append(dict(pick_stop='lying_final', why=f'moved {moved:.3f} > {FINAL_MOVE_MAX}')); return LP.SKIP_CODE
""")
E("""        if jg is None or jp is None or jl is None:
            print(f'IK 실패(φ {phi} 고정, R6): link1 앞 {gx:.3f} m·높이 {gz:.3f} m → 팔 안 움직임'); return 8
""",
  """        if jg is None or jp is None or jl is None:
            print(f'IK 실패(φ {phi} 고정, R6): link1 앞 {gx:.3f} m·높이 {gz:.3f} m → 팔 안 움직임')
            j1_out('IK 실패')
            return 8
        if J1 is not None:   # J1-DIAG-01: IK j1이 계약 j1과 같은지 기록(같은 식이라 차 0이어야 함)
            rec['j1_target']['ik_j1_deg'] = [round(math.degrees(q_[0]), 2) for q_ in (jp, jg, jl)]
""")


def sha8(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()[:8]


def main():
    """python3 patch_j1.py                → 공유 pi 1c6bc567(SHA 확인)에 얹어 merged/에 씀
    python3 patch_j1.py <기준> <출력>   → 다른 기준 판(예: ROAM-SEARCH-02)에 다시 얹기(바꿀 글이 1번씩 그대로 있어야 함, 출력 파일만 씀)"""
    if len(sys.argv) == 3:
        base, out = Path(sys.argv[1]), Path(sys.argv[2])
    else:
        base, out = BASE, None
        if sha8(BASE) != BASE_SHA:
            print(f'기준 판 SHA {sha8(BASE)} ≠ {BASE_SHA} → 멈춤'); return 2
    s = base.read_text(encoding='utf-8')
    for i, (old, new) in enumerate(EDITS):
        n = s.count(old)
        if n != 1:
            print(f'E{i}: 바꿀 글이 {n}번 나옴(1번이어야 함) → 멈춤\n{old[:200]}'); return 2
        s = s.replace(old, new)
    if out is not None:
        out.write_text(s, encoding='utf-8')
        print(f'{base} {sha8(base)} → {out} {sha8(out)}')
        return 0
    OUT.mkdir(exist_ok=True)
    (OUT / 'search_spin.py').write_text(s, encoding='utf-8')
    shutil.copy2(BASE.with_name('roam_mem.py'), OUT / 'roam_mem.py')
    shutil.copy2(HERE / 'lying_j1.py', OUT / 'lying_j1.py')
    for f in ('search_spin.py', 'roam_mem.py', 'lying_j1.py'):
        print(f, sha8(OUT / f))
    return 0


if __name__ == '__main__':
    sys.exit(main())
