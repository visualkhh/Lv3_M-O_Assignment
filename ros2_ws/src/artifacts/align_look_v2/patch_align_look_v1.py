"""ALIGN-LOOK-01(12-13 10회차, 사용자 "수직으로 다가가지 못했는데"·"그렇게 고치고 설치"): 누운 물품 보통 길(끝 쪽 자리)에서 내리기 직전
같은 자리에서 J1 보기 자세(LOOK_Q, j1 0 — j1-DIAG C1·C2 a 0 p2·p3 FCL)로 다시 재서 팔 방향(joint1) 기준 띠 폭·중심을 확인.
잡을 수 있고(띠 ≤ .06·치수표·같은 변종) 중심 차 ≤ .03 m면 새 중심으로 잡음. 아니면 정면으로 돌아와 --lying-j1이면 J1 자리(joint1을 물품 축 위)로,
아니면 14. 입력 search_spin(5ab6613b J1-CARRY-01) → 출력."""
import sys
src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()

def rep(old, new, n=1):
    global s
    assert s.count(old) == n, (old[:90], s.count(old))
    s = s.replace(old, new)

rep("""    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')
""", """    ap.add_argument('--lying-align-look', action='store_true',
                    help='ALIGN-LOOK-01(12-13 사용자, 기본 꺼짐 — 미션이 켬): 누운 물품 내리기 직전 같은 자리에서 J1 보기 자세(j1 0)로 다시 재서 '
                         '팔 방향 기준 띠 폭·중심 확인 → 안 맞으면 --lying-j1이면 J1 자리로, 아니면 14')
    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')
""")
rep("""FINAL_MOVE_MAX = 0.20 """, """ALIGN_SHIFT_MAX = 0.03  # ALIGN-LOOK-01(Claude 제안값): 내리기 전 다시 본 중심이 앞 잰 중심과 이보다 멀면 그 자리에서 안 잡음(J1 또는 14)
FINAL_MOVE_MAX = 0.20 """)
rep("""        def run_lying_j1(flow_rec):
""", """        def run_lying_j1(flow_rec, entry='spot_fail'):
""")
rep("""            jrec = dict(entry='spot_fail', axis_ref='joint1')
""", """            jrec = dict(entry=entry, axis_ref='joint1')
""")
rep("""            print('[J1] 끝 쪽 자리 두 곳 모두 갈 길 없음 → J1 자리(물품 축 연장선 위 joint1, θ 0·±5·±10·±15°)로 직선 진입 시도(--lying-j1)', flush=True)
            jr = LJ.run_j1(jc, m1, 'spot_fail')
""", """            print(('[J1] 끝 쪽 자리 두 곳 모두 갈 길 없음' if entry == 'spot_fail' else '[J1] 내리기 전 다시 보니 팔 방향과 물품이 안 맞음(ALIGN-LOOK-01)')
                  + ' → J1 자리(물품 축 연장선 위 joint1, θ 0·±5·±10·±15°)로 직선 진입 시도(--lying-j1)', flush=True)
            jr = LJ.run_j1(jc, m1, entry)
""")
rep("""        gz, phi = g['gz'], g['phi']
        jg = arm_ik.ik_phi(gx, gy, gz, phi)                  # O2가 계산한 φ 그대로(다른 φ로 바꾸지 않음)
""", """        if J1 is None and getattr(a, 'lying_align_look', False):
            # ALIGN-LOOK-01(12-13 10회차 run 230807: 끝 쪽 자리에서 잰 뒤 .155 m 다가가며 물품 중심 쪽으로 돌아 팩 긴 축이 닫는 방향에서
            # 크게 틀어진 채 내림 → 41.8 mm까지 닫혀 빈손). 내리기 직전 같은 자리에서 다시 재서 팔 방향(joint1) 기준으로 확인.
            al = dict(shift_max=ALIGN_SHIFT_MAX, before=[round(t[0], 4), round(t[1], 4)], variant_before=variant)
            RUNLOG.append(dict(lying_align=al))
            arm_to(LJ.with_j1(LJ.LOOK_Q, 0.0), 3.0, '누운 물품 내리기 전 다시 보기(ALIGN-LOOK-01, C2 p2 a 0)', tol=0.2)
            frames_a, cok_a, cwhy_a = look_here(t)
            piv_a = tuple(tf_pt('odom', 'link1', (LJ.PIVOT_X, 0.0, 0.0))[:2])
            ma, wa = LP.measure_frames(frames_a, t, piv_a, OAR.fit_floor)
            sta = LG.next_step('end', ma, a.item)
            bada = LP.sanity(ma, a.item) if sta['action'] == 'grasp' else None
            shift = None if ma is None else math.dist(ma['centre_rect'], t)
            al.update(confirm_ok=bool(cok_a), confirm_why=cwhy_a, frame_why=wa, action=sta['action'], step_why=sta['why'],
                      variant=sta.get('variant'), sanity=bada, shift=None if shift is None else round(shift, 4),
                      meas=None if ma is None else {k: ma[k] for k in ('width_max', 'width_mid', 'H', 'S1', 'L1', 'th1', 'centre_rect', 'view', 'n')})
            if ma is not None:
                al['gamma_deg'] = round(LG.fold_angle_deg(ma['view'], ma['th1']), 2)
            save_photo('lyingalign', 'item', dict(action=sta['action'], width_max=None if ma is None else ma['width_max']))
            print(f'[누운 물품] 내리기 전 다시 보기(팔 방향 기준): {LP._brief(ma)} → {sta["why"]}'
                  + (f' (치수표 밖 {bada})' if bada else '') + ('' if shift is None else f', 앞 잰 중심과 {shift * 100:.1f} cm'), flush=True)
            ok_a = (sta['action'] == 'grasp' and not bada and shift is not None and shift <= ALIGN_SHIFT_MAX
                    and sta.get('variant') == variant)
            if ok_a:
                t = (float(ma['centre_rect'][0]), float(ma['centre_rect'][1]))   # 더 가까이·팔 방향으로 잰 새 중심
                gx, gy, floor, g, why = target_now()
                al['after'] = dict(gx=round(gx, 4), gy=round(gy, 4), ok=g is not None, why=why)
                if g is None:
                    ok_a = False
                    al['why_not'] = f'새 중심으로 집기 창 밖: {why}'
            arm_to(list(FRONT_REF), 3.0, '정면(다시 보기 끝, C2 p2 역순)', tol=0.2)   # 잡기는 지금과 같은 정면→'3/물품 위' 길(C2 p3는 x .29~.305만이라 안 씀)
            if ok_a:
                al['result'] = 'grasp'
                print('[누운 물품] 다시 보기 맞음 → 새 중심으로 잡음', flush=True)
            else:
                why_al = al.get('why_not') or (f'다시 보기: {sta["why"]}' + (f'·치수표 밖 {bada}' if bada else '')
                                               + ('' if shift is None or shift <= ALIGN_SHIFT_MAX else f'·중심 {shift:.3f} m 차 > {ALIGN_SHIFT_MAX}')
                                               + ('' if sta.get('variant') in (None, variant) else f'·변종 {sta.get("variant")} ≠ {variant}'))
                if not a.lying_j1 or ma is None:
                    al['result'] = 'skip'
                    print(f'[누운 물품] {why_al} → 팔 안 내리고 끝(14)', flush=True)
                    RUNLOG.append(dict(pick_stop='lying_align', why=why_al)); return LP.SKIP_CODE
                al['result'] = 'j1'
                print(f'[누운 물품] {why_al} → J1 자리로 다시 잡기', flush=True)
                jr = run_lying_j1(dict(steps=[dict(meas=ma)]), entry='align')
                if isinstance(jr, int):
                    return jr
                J1 = jr
                t, variant = jr['t'], jr['variant']
                v = LG.LYING[variant]
                rec['variant'] = variant
                rec['j1_from_align'] = True
                rem_xy = pose()[:2]
                gx, gy, floor, g, why = target_now()
                rec['first_j1'] = dict(gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
                if g is None:
                    print(f'[누운 물품] J1 자리에서 {why}', flush=True)
                    j1_out(why)
                    RUNLOG.append(dict(pick_stop='lying_j1_window', why=why)); return LP.SKIP_CODE
                moved = math.dist(rem_xy, pose()[:2])
        gz, phi = g['gz'], g['phi']
        jg = arm_ik.ik_phi(gx, gy, gz, phi)                  # O2가 계산한 φ 그대로(다른 φ로 바꾸지 않음)
""")
open(dst, 'w').write(s)
print('ok')
