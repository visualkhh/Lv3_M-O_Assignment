"""TRASH-GRASP O4 패치 — search_spin.py 아무 판에 다시 얹을 수 있게 문자열 바꾸기로. 사용: python3 o4_patch.py <in> <out>"""
import sys

src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()


def rep(old, new, count=1):
    global s
    n = s.count(old)
    assert n == count, f'{n}번 나옴(기대 {count}): {old[:80]!r}'
    s = s.replace(old, new)


# E1 import
rep("from orbit_auto_roi import combine, find_roi  # noqa: E402\n",
    "from orbit_auto_roi import combine, find_roi  # noqa: E402\n"
    "import lying_grasp as LG  # noqa: E402  TRASH-GRASP O3/O4(--shape measured일 때만 씀)\n"
    "import lying_pick as LP  # noqa: E402  TRASH-GRASP O4\n")

# E2 인자
rep("    ap.add_argument('--orientation', default='standing', choices=['standing', 'lying'])\n",
    "    ap.add_argument('--orientation', default='standing', choices=['standing', 'lying'])\n"
    "    ap.add_argument('--shape', default='off', choices=['off', 'measured'],\n"
    "                    help='TRASH-GRASP O4(Lv3 승인): measured + --orientation lying이면 누운 물품을 끝 쪽 자리에서 다시 재고(O1) '\n"
    "                         'O2 창 안에서만 φ .9 수직으로 집음. 기본 off(누운 물품은 집지 않음 — 지금과 같음)')\n")

# E3 깊이 장 보관
rep("    PICKED = [None]     # 집은 물품 odom 자리\n",
    "    PICKED = [None]     # 집은 물품 odom 자리\n"
    "    RAW = deque(maxlen=12)   # TRASH-GRASP O4: --shape measured일 때만 frame_result 깊이 장(깊이 mm, K, odom←카메라 T)\n")
rep("        dep = img_array(d)\n        seen_add(dep, T)\n",
    "        dep = img_array(d)\n        seen_add(dep, T)\n"
    "        if a.shape == 'measured':\n"
    "            RAW.append((dep, list(S['info'].k), T))   # TRASH-GRASP O4: 누운 물품 재기(lying_pick)용\n")

# E4 pick 분기 + pick_lying
PICK_LYING = '''    def pick_lying(res, bin_front=None):
        """TRASH-GRASP O4(Lv3 승인, --shape measured · --orientation lying): 누운 물품 → O1 재기(끝 쪽 자리·±15° 한 번) → O2 창 안에서만
        φ .9 수직 집기 → grasp_tail(세운 물품과 같은 내리기·처짐 보정·닫기·들기·확인·운반·놓기).
        - 끝 쪽 자리(물품 중심이 link1 앞 --premeasure-x) 이동: 본 바닥 길(빈손 원 .25, 출발 둘레 .20 면제 — reset_return과 같음) + follow_route
          (운반과 같은 앞 통로·막힘 검사·우회/대기). 길 없으면 다른 끝, 둘 다 없으면 14.
        - 집는 자리: 지금 집는 자리 접근과 같은 루프(앞 라이다·Pi .30 정지·2초 정체)로 x_target까지, 잰 뒤 이동 ≤ FINAL_MOVE_MAX.
        - 물품까지 r이 O2 창 밖이면 odom 직진 한 번(앞: 같은 루프, 뒤: forward_back 뒤 띠 검사)으로 맞춤, 그래도 밖이면 팔 안 내림(14).
        - 견딤 < 인식 오차는 기록만(lying_grasp.records, Lv3 Q2)."""
        t = target_of(res)
        if t is None:
            print('대상 좌표 없음'); return 3
        if a.item not in LG.ITEM_VARIANTS:
            print(f'누운 물품 표(lying_grasp.LYING)에 없는 물품 {a.item} → 집기 안 함'); return 7
        q0, _ = logical_now()
        if home_of(q0) is None:
            print(f'팔이 정면·B 자세가 아님 {[round(v, 3) for v in q0]} → 집기 안 함'); return 7
        q0 = list(FRONT_REF if home_of(q0) == 'front' else B_REF)
        ITEM_T[0] = None
        af_begin('approach', stage='found', goal=t)
        lx = float(tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0])
        sb = a.premeasure_x + lx            # 끝 쪽 자리: 차체 중심에서 물품 중심까지(link1 앞 premeasure_x)
        rec = dict(odom_found=[round(t[0], 3), round(t[1], 3)], standoff_link1=a.premeasure_x, standoff_base=round(sb, 4),
                   win_tol=LP.WIN_TOL, o2=LG.O2_RESULTS_SHA)
        RUNLOG.append(dict(lying=rec))
        print(f'[누운 물품] 찾은 자리 odom ({t[0]:.3f},{t[1]:.3f}) → 정지해서 재기(O1)', flush=True)

        def frames_now():
            RAW.clear(); gather('item')
            return list(RAW)

        def go_spot(sp):
            if SEEN[0] is None:
                return False, '본 바닥 지도 없음'
            here = pose()
            route, ln = SEEN[0].plan(here[:2], sp[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=sp[2])
            if route is None:
                return False, f'본 바닥 길 없음({ln})'
            if route:
                follow_route(route, '누운 물품 끝 쪽 자리', (lambda: ROUTE[-1], sp[2], FAR))
            fine_to(sp)
            x, y, yaw = pose()
            cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            rotate(math.degrees(math.remainder(math.atan2(cxy[1] - y, cxy[0] - x) - yaw, 2 * math.pi)))
            return True, dict(len=round(float(ln), 3), n=len(route), err=round(math.dist((x, y), sp[:2]), 3))

        def fine_to(sp, tol=0.006):
            """follow_route는 경유점 .04 안에서 멈춤 → 끝 쪽 자리에 곧장 맞춤(본 바닥 길 도착 원 안, ≤ .04 m). 옆으로 어긋나면 다가가는 방향이
            축과 틀어져(.02 m면 3.5°) 긴 띠가 닫는 방향으로 더 잡힘(.133·sin 3.5° = .008). 회전은 rotate(라이다 회전 궤적), 직진은 앞 라이다 .33."""
            x, y, yaw = pose()
            d = math.dist((x, y), sp[:2])
            if d <= tol:
                return
            rotate(math.degrees(math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)))
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                x, y, yaw = pose()
                d = math.dist((x, y), sp[:2])
                err = math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)
                if d <= tol or abs(err) > math.radians(60) or mono() - t0 > 15 or front() < 0.33:
                    break
                if d < best[0] - 0.002:
                    best = (d, mono())
                elif mono() - best[1] > 2.0:
                    break
                send(min(a.vx, 0.6 * d + 0.01), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * err)))
            stop(); spin(0.5)

        def look_here(centre):
            RAW.clear()
            res2, why2, _ = confirm('item', near=tuple(centre), near_r=0.10, allow_grip_zone=True)
            return list(RAW), res2 is not None, why2

        ctx = LP.Ctx(item=a.item, standoff_base=sb, fit_floor=OAR.fit_floor, pose=pose, frames=frames_now, go_spot=go_spot,
                     look=look_here, rotate=rotate, log=lambda m: print(m, flush=True),
                     photo=lambda tag, extra=None: save_photo(tag, 'item', extra or {}))
        out = LP.run_flow(ctx, t)
        rec.update(flow=out['rec'], why=out['why'])
        if out['code'] is not None:
            print(f'[누운 물품] {out["why"]} → 팔 안 움직이고 끝({out["code"]})', flush=True)
            RUNLOG.append(dict(pick_stop='lying', why=out['why'])); return out['code']
        t, variant = out['t'], out['variant']
        v = LG.LYING[variant]
        rec['variant'] = variant
        af_end(True)
        af_begin('precise', stage='lying', goal=t)
        TEACH['goal'] = t
        dy = a.grasp_dy
        if dy is None:
            try:
                dy = float(json.load(open(os.path.expanduser('~/p3_demo_search/grasp_calib.json')))['dy'])
            except Exception:
                dy = 0.0
        rem_xy = pose()[:2]

        def approach_x(stop_x, label, tol=0.005):
            """물품 중심이 link1 앞 stop_x까지(pick 집는 자리 접근과 같은 루프). 창 맞추기는 tol .001(작은 dx도 움직이게)."""
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= tol or mono() - t0 > 40:
                    break
                if remain < best[0] - 0.003:
                    best = (remain, mono())
                elif mono() - best[1] > 2.0:
                    print(f'{label}: 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m). 이 자리(link1 앞 {p1[0]:.3f} m)에서 계속', flush=True)
                    break
                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)

        def target_now():
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            floor = tf_pt('link1', 'base_footprint', (0.0, 0.0, 0.0))[2]
            gx, gy = p1[0], p1[1] + dy
            g, why = LG.grasp_params(variant, gx, gy, floor, tol=LP.WIN_TOL)
            return gx, gy, floor, g, why

        approach_x(v['x_target'], '누운 물품 집는 자리 접근')
        gx, gy, floor, g, why = target_now()
        rec['first'] = dict(gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
        if g is None:
            dx = LP.window_dx(math.hypot(gx, gy), variant)
            print(f'[누운 물품] {why} → odom 직진 {dx:+.3f} m로 맞춤', flush=True)
            if dx > 0:
                approach_x(gx - dx, '누운 물품 창 맞추기(앞)', tol=0.001)
            elif dx < 0:
                forward_back(-dx)
            gx, gy, floor, g, why = target_now()
            rec['fix'] = dict(dx=round(dx, 4), gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
        moved = math.dist(rem_xy, pose()[:2])
        rec['moved_since_measure_m'] = round(moved, 3)
        if g is None:
            print(f'[누운 물품] 맞춘 뒤에도 {why}', flush=True)
            RUNLOG.append(dict(pick_stop='lying_window', why=why)); return LP.SKIP_CODE
        if not final_move_ok(moved):
            print(f'[누운 물품] 잰 뒤 odom {moved:.3f} m 이동 > {FINAL_MOVE_MAX} m → 집기 안 함(팔 안 내림)', flush=True)
            RUNLOG.append(dict(pick_stop='lying_final', why=f'moved {moved:.3f} > {FINAL_MOVE_MAX}')); return LP.SKIP_CODE
        gz, phi = g['gz'], g['phi']
        jg = arm_ik.ik_phi(gx, gy, gz, phi)                  # O2가 계산한 φ 그대로(다른 φ로 바꾸지 않음)
        jp = arm_ik.ik_phi(gx, gy, gz + 0.06, phi) if jg is not None else None
        if jp is None and jg is not None:
            jp, _ = arm_ik.ik(gx, gy, gz + 0.06)
        jl = arm_ik.ik_phi(gx, gy, gz + 0.08, phi) if jg is not None else None
        if jl is None and jg is not None:
            jl, _ = arm_ik.ik(gx, gy, gz + 0.08)
        MEAS = [dict(stage='lying', variant=variant, odom=[round(t[0], 3), round(t[1], 3)], r=g['r'], dz=g['dz'],
                     width_max=out['meas']['width_max'], moved_since_measure_m=round(moved, 3))]
        print(f'[누운 물품] {variant}: 집기 목표 link1 ({gx:.3f},{gy:.3f},{gz:.3f}) r {g["r"]:.3f}, 바닥 {floor:.3f}, φ {phi}, dz {g["dz"]}, '
              f'닫는 폭 {g["grip_w"]}, 넣는 깊이 {g["inside"]} | 기록만: {g.get("note", "")}', flush=True)
        RUNLOG.append(dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], target_odom=[round(t[0], 3), round(t[1], 3)], dy=dy,
                           phi=phi, lying=dict(variant=variant, grasp={k: g[k] for k in g if k not in ('gx', 'gy', 'gz')}), candidates=MEAS))
        PICKED[0] = (float(t[0]), float(t[1]))
        if jg is None or jp is None or jl is None:
            print(f'IK 실패(φ {phi} 고정, R6): link1 앞 {gx:.3f} m·높이 {gz:.3f} m → 팔 안 움직임'); return 8

        def lower_two_step():
            """Lv3 O4 F4(충돌 방지): S1 목표 +.03까지 내려 명령 FK − 실제 FK 차(처짐 dz_sag·ex·ey)를 재고 그만큼 옮긴 최종 목표로(같은 φ IK, 없으면 14).
            S2 최종 도착 뒤 실제 관절 FK로 손가락–바닥 여유(lying_pick.finger_clearance) < .002면 닫지 않고 +.06 위로 올린 뒤 14.
            → (None, 최종 관절) 또는 (14, None). 12-10 14:41 세운 집기 실측 처짐 1.45 cm > O2 손가락–바닥 .002(900 mA 정지는 닿은 뒤)."""
            rl = dict(stage_dz=LP.LOWER_STAGE_DZ, need=LP.FINGER_FLOOR_MIN)
            RUNLOG.append(dict(lying_lower=rl))

            def abort(why):
                rl['abort'] = why
                print(f'[누운 물품] {why} → 닫지 않고 위로(+.06)·팔 복귀, 14', flush=True)
                arm_to(jp, 2.0, '4x/위로(+.06)', tol=0.25)
                save_photo('lyingabort', 'item', dict(why=why))
                go_home(q0)
                return LP.SKIP_CODE, None

            r4 = lambda v: [round(float(u), 4) for u in v]  # noqa: E731
            jh = arm_ik.ik_phi(gx, gy, gz + LP.LOWER_STAGE_DZ, phi)
            if jh is None:
                return abort(f'목표 +{LP.LOWER_STAGE_DZ} m 같은 φ IK 없음 → 내리지 않음')
            arm_to(jh, 2.5, f'4a/내리기(목표 +{LP.LOWER_STAGE_DZ})', tol=0.25)
            cur, _ = logical_now()
            pa, pha = arm_ik.fk(cur)
            pc, _ = arm_ik.fk(jh)
            tgt, e = LP.sag_target((gx, gy, gz), pc, pa)
            rl['stage'] = dict(cmd=r4(pc), actual=r4(pa), phi_actual=round(pha, 4), ex=round(e[0], 4), ey=round(e[1], 4), dz_sag=round(e[2], 4))
            print(f'[누운 물품] +{LP.LOWER_STAGE_DZ} 자세 처짐: 높이 {e[2] * 100:+.1f} cm·앞 {e[0] * 100:+.1f}·옆 {e[1] * 100:+.1f} → 그만큼 옮겨 내림', flush=True)
            jf = arm_ik.ik_phi(tgt[0], tgt[1], tgt[2], phi)
            rl['final_cmd'] = r4(tgt)
            if jf is None:
                return abort('처짐 보정 목표 같은 φ IK 없음 → 내리지 않음')
            arm_to(jf, 2.5, '4b/내리기(처짐 보정)', tol=0.25)
            cur, _ = logical_now()
            pf, phf = arm_ik.fk(cur)
            clr = LP.finger_clearance(pf[2] - floor, phf)
            rl['final'] = dict(actual=r4(pf), phi_actual=round(phf, 4), pad_above_floor=round(pf[2] - floor, 4),
                               clearance=None if clr is None else round(clr, 4), miss=r4((gx - pf[0], gy - pf[1], gz - pf[2])))
            if clr is None or clr < LP.FINGER_FLOOR_MIN:
                return abort(f'도착 뒤 손가락–바닥 여유 {"판정 불가(φ 표 밖)" if clr is None else f"{clr * 1000:.1f} mm"} < {LP.FINGER_FLOOR_MIN * 1000:.0f} mm')
            print(f'[누운 물품] 도착: 손가락–바닥 여유 {clr * 1000:.1f} mm, 목표와 차 높이 {(gz - pf[2]) * 100:+.1f} cm', flush=True)
            return None, jf

        return grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, g['grip_w'],
                          dict(inside=g['inside'], grip_w=g['grip_w'], drop_window=list(v['drop_window']), lying=variant),
                          lower=lower_two_step)

    def pick(res, bin_front=None):
        if a.shape == 'measured' and a.orientation == 'lying':
            return pick_lying(res, bin_front)   # TRASH-GRASP O4(기본 off라 지금 동작 그대로)
'''
rep("    def pick(res, bin_front=None):\n", PICK_LYING)

# E5 잡기 뒤 공통 부분을 grasp_tail로(본문 그대로)
rep("        save_photo('prepick', 'item', dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], candidates=MEAS))\n"
    "        try:\n            leave_home(q0)\n",
    "        return grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, ITEM_GRIP_W[a.item])\n\n"
    "    def grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, grip_w, G_extra=None, lower=None):\n"
    "        \"\"\"pick()의 집기 뒤 공통 부분(물품 위→내리기→처짐 보정→닫기→들기→확인→운반/내려놓기). TRASH-GRASP O4: pick_lying도 씀.\n"
    "        본문은 앞 판 pick()과 같고 닫는 폭(grip_w)·deliver/reset에 넘기는 G_extra(inside·grip_w·drop_window·lying)만 인자로 받음.\"\"\"\n"
    "        save_photo('prepick', 'item', dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], candidates=MEAS))\n"
    "        try:\n            leave_home(q0)\n")
rep("            held = grip_close_g3(ITEM_GRIP_W[a.item])\n            save_photo('grasp'",
    "            held = grip_close_g3(grip_w)\n            save_photo('grasp'")
rep("                Gd = dict(gx=gx, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl)\n",
    "                Gd = dict(gx=gx, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl, **(G_extra or {}))   # O4: 누운 물품은 inside·grip_w 등\n")

# E6 deliver: 넣는 깊이(G['inside'] 없으면 BIN_INSIDE 그대로)
rep("        stop_x = a.bin_front_x if a.bin_front_x is not None else bin_stop_front_x(cx)\n",
    "        ins_t = G.get('inside', BIN_INSIDE)   # TRASH-GRASP O4: 누운 물품은 O2 놓기 창 안 값(포켓볼 .098), 세운 물품은 BIN_INSIDE 그대로\n"
    "        stop_x = a.bin_front_x if a.bin_front_x is not None else bin_stop_front_x(cx, ins_t)\n")
rep("        if inside < BIN_INSIDE - 0.02:\n", "        if inside < ins_t - 0.02:\n")
rep("                want = p1[0] + BIN_INSIDE - k\n", "                want = p1[0] + ins_t - k\n")
rep("lateral_diff=round(ld, 3), lateral_limit=round(llim, 3), bin_half_w=BIN_HALF_W, stop_x=stop_x)))\n",
    "lateral_diff=round(ld, 3), lateral_limit=round(llim, 3), bin_half_w=BIN_HALF_W, stop_x=stop_x,\n"
    "                                          inside_target=ins_t, drop_window=G.get('drop_window'),   # O4 기록(놓기 창 밖이어도 기록만)\n"
    "                                          in_drop_window=None if not G.get('drop_window') else\n"
    "                                          bool(G['drop_window'][0] <= inside <= G['drop_window'][1]))))\n")

# E7 reset_cycle 다시 잡기 폭
rep("        held = grip_close_g3(ITEM_GRIP_W[a.item])\n        arm_to(G['jl'], 2.5, '원위치/들기'",
    "        held = grip_close_g3(G.get('grip_w', ITEM_GRIP_W[a.item]))   # O4: 누운 물품은 잡은 폭\n        arm_to(G['jl'], 2.5, '원위치/들기'")

# E8 Lv3 O4 F4: grasp_tail 내리기를 lower(누운 물품 두 단계)로 바꿀 수 있게 — 세운 물품(lower None)은 원래 줄 그대로(4칸 들여쓰기만)
i0 = s.index("            arm_to(jp, 3.0, '3/물품 위', tol=0.2)\n")
i0 = s.index("\n", i0) + 1
i1 = s.index("            held = grip_close_g3(grip_w)\n", i0)
blk = s[i0:i1]
assert blk.startswith("            arm_to(jg, 2.5, '4/내리기', tol=0.25)\n") and blk.count('sag_aim(') == 1, blk[:200]
ind = ''.join(('    ' + ln if ln.strip() else ln) for ln in blk.splitlines(True))
s = s[:i0] + ("            if lower is not None:   # TRASH-GRASP O4 누운 물품: Lv3 F4 두 단계 내리기(S1)·도착 뒤 손가락–바닥 확인(S2)\n"
              "                code_, jg = lower()   # 이후 내려놓기·deliver·reset은 보정한 최종 관절을 씀\n"
              "                if code_ is not None:\n"
              "                    return code_\n"
              "            else:\n") + ind + s[i1:]

open(dst, 'w').write(s)
print('patched', dst)
