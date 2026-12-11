"""BIN-RELOC-02(12-11, Lv3 설계 승인 Q1~Q4, 요청서 95bbba02): FRONT-FRAC-01 설치판 75cd37fe 위에
- 정렬점 재고정이 품질 통과 + Q4 한계(.20 m·10°) 초과면, 큰 보정 상한(.50 m·25°) 안에서 시작점 8개 ICP로 모호하지 않을 때만 받고(lo_apply),
  고친 정렬점으로 본 바닥 길(운반과 같은 follow_route)을 따라 다시 가서 정면에서 bin_reloc 한 번 더(Q4 그대로). 한 실행 1번.
- thin_lidar 기록(near 묶음)에서 차체 바닥 FOOT 안 점은 뺌(기록만, Lv3 조건 ②).
bin_reloc의 판정 줄·이름·인자는 그대로(test_front_frac L1~L6), 새 함수는 deliver 안(test_bin_deliver·test_sensor_wait S7).
사용: python3 patch_bigreloc.py 기준.py 출력.py"""
import sys

src, dst = sys.argv[1], sys.argv[2]
s = open(src).read()


def rep(old, new, cnt=1):
    global s
    n = s.count(old)
    assert n == cnt, (n, old[:80])
    s = s.replace(old, new)


# 1) 모듈 상수·순수 함수(numpy만, NS 안 씀: 시험이 모듈 문장만 따로 실행)
rep('''    return dict(frac_front=float(ok[front].mean()) if nf else 0.0, n_front=nf, n_all=int(len(B)),
                frac_all=float(ok.mean()) if len(B) else 0.0, n_bin_now=int(inb.sum()), n_bin_ok=int((inb & ok).sum()))
''', '''    return dict(frac_front=float(ok[front].mean()) if nf else 0.0, n_front=nf, n_all=int(len(B)),
                frac_all=float(ok.mean()) if len(B) else 0.0, n_bin_now=int(inb.sum()), n_bin_ok=int((inb & ok).sum()))


# BIN-RELOC-02(12-11 Lv3 Q1~Q3 승인, 값은 모두 Claude 제안값): 105913 정렬점 재고정 .354 m·15°는 맞는 보정이었음(재생 3 cm 짝 77 % 대 13 %,
# 시작점 40개 중 품질 통과 다른 답 0) — 그런데 한계(.20 m·10°)만 풀면 그 자리에서 53° 비스듬히 휘어 들어가 수거함 벽에 닿음(4 재생).
RELOC_BIG_D = 0.50                   # Q1: 큰 보정 상한(수거함 중심 이동 m)
RELOC_BIG_TH = math.radians(25)      # Q1: 큰 보정 상한(회전)
RELOC_MS_STARTS = ((0.0, 0.0, 10.0), (0.0, 0.0, -10.0), (0.0, 0.0, 20.0), (0.0, 0.0, -20.0),
                   (0.15, 0.0, 0.0), (-0.15, 0.0, 0.0), (0.0, 0.15, 0.0), (0.0, -0.15, 0.0))   # Q2: odom 시작값에 더하는 (dx m, dy m, dθ°) 8개
RELOC_MS_D = 0.03                    # Q2: 같은 답으로 보는 이동 차(m)
RELOC_MS_TH = math.radians(1.0)      # Q2: 같은 답으로 보는 회전 차


def se2_gap(T1, T2):
    """두 SE2(3×3)의 차 T2⁻¹·T1 → (이동 m, |회전| rad)."""
    T1 = np.asarray(T1, float)
    T2 = np.asarray(T2, float)
    R2 = T2[:2, :2]
    dR = R2.T @ T1[:2, :2]
    dt = R2.T @ (T1[:2, 2] - T2[:2, 2])
    return float(math.hypot(dt[0], dt[1])), abs(math.atan2(dR[1, 0], dR[0, 0]))


def ms_inits(D, starts=RELOC_MS_STARTS):
    """여러 시작점: odom 시작값 D(3×3)의 (x, y, θ)에 starts를 더한 목록."""
    D = np.asarray(D, float)
    x0, y0, t0 = float(D[0, 2]), float(D[1, 2]), math.atan2(D[1, 0], D[0, 0])
    return [(x0 + dx, y0 + dy, t0 + math.radians(dth)) for dx, dy, dth in starts]


def ms_others(results, T0, max_d=RELOC_MS_D, max_th=RELOC_MS_TH):
    """results = [(T, 품질 통과)] 중 통과인데 본 답 T0과 max_d·max_th 밖인 것의 번호 목록(모호함 판정)."""
    out = []
    for i, (T, ok) in enumerate(results):
        if not ok:
            continue
        dl, da = se2_gap(T, T0)
        if dl > max_d or da > max_th:
            out.append(i)
    return out
''')

# 2) bin_reloc: 판정 줄은 그대로. Q4 초과일 때 큰 보정 후보를 REF[0]['big']에 남김(deliver의 reloc_big만 씀), 부를 때마다 지움
rep('''        ref = REF[0]
        if ref is None or not ref['ok']:
            return None, '기준 scan 없음'
        lo_quiet()''', '''        ref = REF[0]
        if ref is None or not ref['ok']:
            return None, '기준 scan 없음'
        ref.pop('big', None)   # BIN-RELOC-02: 지난 큰 보정 후보는 버림
        lo_quiet()''')
rep('''            if sh > RELOC_MAX_D or abs(th) > RELOC_MAX_TH:
                return None, f'보정이 큼(''', '''            if sh > RELOC_MAX_D or abs(th) > RELOC_MAX_TH:
                ref['big'] = dict(pts=pts, P=P, D=D, T=T, G=G, sh=sh, th=th)   # BIN-RELOC-02: 품질 통과한 큰 보정 후보(받을지는 deliver의 reloc_big)
                return None, f'보정이 큼(''')

# 3) deliver: 운반 반복을 follow_route로(운반·다시 가기 같은 경로), reloc_big·realign_big 추가
rep('''        k, n_detour = 0, 0
        goal = (lambda: ROUTE[-1], face, B['center'])
        while k < len(ROUTE):
            last = k == len(ROUTE) - 1
            TEACH.update(wp=k, n_wp=len(ROUTE))
            try:
                carry_goto(lambda k=k: ROUTE[k], '정렬점' if last else f'경유 {k + 1}/{len(ROUTE) - 1}', rest_of=lambda k=k: path_len(ROUTE[k:]), goal=goal)
            except Detour as dt:   # 12-10: 본 바닥 칸 안 다른 길로 바꿈(정렬점은 그대로)
                n_detour += 1
                if dt.back and not forward_back(dt.back):
                    print('[운반] 우회 전 후진이 막힘 → 지금 자리에서 다시 봄', flush=True)
                ROUTE[:] = dt.route; k = 0; use_seen = True
                af_route('search_spin_seen', ROUTE, change=True)
                RUNLOG.append(dict(carry_route_changed=n_detour, route=[r3(p_) for p_ in ROUTE]))
                continue
            if not last and (k < 6 or k == len(ROUTE) - 2):   # 12-10 사용자: 경유점 도달 사진(앞 6점과 마지막)
                save_photo('carrywp', 'item', dict(k=k + 1, n=len(ROUTE) - 1, wp=r3(ROUTE[k]), kind='seen' if use_seen else 'retrace'))
            k += 1
        af_end(True)          # V2: carry 끝(정렬점 도착)''', '''        def follow_route(face, use_seen):
            """ROUTE 경유점을 든 채로(carry_goto: 센서 끊김 check_wheels·물품 감시 carry_watch·막힘/Pi 정지 carry_blocked·회전 carry_turn).
            본 바닥 칸 안 우회(Detour)는 ROUTE를 바꿔 처음부터. BIN-RELOC-02: 운반과 큰 보정 뒤 다시 가기가 이 함수 하나를 씀. → 우회 수."""
            k, n_detour = 0, 0
            goal = (lambda: ROUTE[-1], face, B['center'])
            while k < len(ROUTE):
                last = k == len(ROUTE) - 1
                TEACH.update(wp=k, n_wp=len(ROUTE))
                try:
                    carry_goto(lambda k=k: ROUTE[k], '정렬점' if last else f'경유 {k + 1}/{len(ROUTE) - 1}', rest_of=lambda k=k: path_len(ROUTE[k:]), goal=goal)
                except Detour as dt:   # 12-10: 본 바닥 칸 안 다른 길로 바꿈(정렬점은 그대로)
                    n_detour += 1
                    if dt.back and not forward_back(dt.back):
                        print('[운반] 우회 전 후진이 막힘 → 지금 자리에서 다시 봄', flush=True)
                    ROUTE[:] = dt.route; k = 0; use_seen = True
                    af_route('search_spin_seen', ROUTE, change=True)
                    RUNLOG.append(dict(carry_route_changed=n_detour, route=[r3(p_) for p_ in ROUTE]))
                    continue
                if not last and (k < 6 or k == len(ROUTE) - 2):   # 12-10 사용자: 경유점 도달 사진(앞 6점과 마지막)
                    save_photo('carrywp', 'item', dict(k=k + 1, n=len(ROUTE) - 1, wp=r3(ROUTE[k]), kind='seen' if use_seen else 'retrace'))
                k += 1
            return n_detour

        def reloc_big(why1):
            """BIN-RELOC-02 B1·B2·B3: bin_reloc가 남긴 큰 보정 후보(REF[0]['big'], 품질 통과·Q4 초과). 상한(RELOC_BIG_D·TH) 안이고
            시작점 8개 ICP 중 품질 통과(bin_reloc와 같은 판정: 정면 짝·수거함 상자 짝 ≥ BIN_REF_MIN)인데 다른 답(3 cm·1° 밖)이 없을 때만
            lo_apply(G) → (('big', 중심 m, 회전 °), 설명). 아니면 (None, 사유)."""
            ref = REF[0]
            c_ = ref.get('big') if ref else None
            if c_ is None:
                return None, why1
            sh, th = c_['sh'], c_['th']
            rec = dict(shift=round(sh, 3), rot_deg=round(math.degrees(th), 2), max_d=RELOC_BIG_D, max_deg=math.degrees(RELOC_BIG_TH))
            if sh > RELOC_BIG_D or abs(th) > RELOC_BIG_TH:
                rec.update(ok=False, why='큰 보정 상한 넘음')
                RUNLOG.append(dict(bin_reloc_big=rec))
                return None, f'{why1}; 큰 보정 상한({RELOC_BIG_D * 100:.0f} cm·{math.degrees(RELOC_BIG_TH):.0f}°)도 넘음'
            lo_quiet()
            try:
                t0 = mono()
                res, starts = [], []
                for (dx, dy, dth), ini in zip(RELOC_MS_STARTS, ms_inits(c_['D'])):
                    Ti, rmsi, fraci = icp_remote(ref['pts'], c_['pts'], ini)
                    fci = reloc_front_check(ref['pts'], c_['pts'], Ti, ref['P'], BREF[0]['center'], BREF[0]['n'], pair_d=NS.ICP_PAIR_D)
                    oki, _w = NS.icp_ok(Ti, rmsi, fci['frac_front'], c_['D'], check_odom=False)
                    oki = bool(oki and fci['n_bin_ok'] >= BIN_REF_MIN)
                    dl, da = se2_gap(Ti, c_['T'])
                    res.append((Ti, oki))
                    starts.append(dict(start=[dx, dy, dth], ok=oki, rms=round(rmsi, 4) if math.isfinite(rmsi) else None,
                                       frac_front=round(fci['frac_front'], 3), n_bin_ok=fci['n_bin_ok'], d=round(dl, 3), deg=round(math.degrees(da), 2)))
                dt_ = mono() - t0
                other = ms_others(res, c_['T'])
                rec.update(starts=starts, ms_dt=round(dt_, 3), n_other=len(other))   # Lv3 (b): 8회 ICP Pi 실측 시간
                if other:
                    rec.update(ok=False, why='여러 시작점에서 다른 답')
                    RUNLOG.append(dict(bin_reloc_big=rec))
                    return None, f'{why1}; 여러 시작점 {len(starts)}개 중 {len(other)}개가 품질 통과인데 다른 곳 → 정합이 모호함'
                lo_apply(c_['G'])
                LT.reset(c_['pts'], c_['P'], stamp_s(S['scan']))
                ref.pop('big', None)
                rec.update(ok=True)
                RUNLOG.append(dict(bin_reloc_big=rec))
                n_ok = sum(1 for q_ in starts if q_['ok'])
                return ('big', sh, math.degrees(th)), (f'{why1} → 여러 시작점 {len(starts)}개 중 품질 통과 {n_ok}개 모두 같은 답({dt_:.1f} s), '
                                                       f'큰 보정을 받고 고친 정렬점으로 다시 감')
            finally:
                LO['pause'] = False

        def realign_big(first, why1):
            """BIN-RELOC-02 B4·B5(Lv3 Q3: 한 실행 1번): 큰 보정을 받은 뒤(lo_apply가 B=BREF[0]·본 바닥 지도를 고침) 고친 정렬점까지 본 바닥 길
            (plan_carry, 출발 면제 START_FREE_R, 못 찾으면 ALIGN_TRY_STEP씩 당겨 ALIGN_LO까지)을 운반과 같은 follow_route로 가서
            정면에서 bin_reloc 한 번 더(Q4 .20 m·10°·품질·수거함 상자 안 점 그대로 — 또 크면 실패). 길 없음·두 번째 실패면 (None, 사유)."""
            rec = dict(first=dict(shift=round(first[1], 3), rot_deg=round(first[2], 2)), first_why=why1)
            here = pose()[:2]
            bfr2, n2 = B['front'], B['n']
            face2 = math.atan2(-n2[1], -n2[0])
            ad2 = align_dist(bfr2, n2, B['sight'])
            tries, sp, sl = [], None, 'SEEN 없음'
            while SEEN[0] is not None and ad2 >= ALIGN_LO - 1e-9:
                al2 = (bfr2[0] + n2[0] * ad2, bfr2[1] + n2[1] * ad2)
                sp, sl, _sr = NS.plan_carry(SEEN[0], here, al2, goal_heading=face2, start_free_r=NS.START_FREE_R)
                tries.append((round(ad2, 3), sp is not None))
                if sp is not None:
                    break
                ad2 -= ALIGN_TRY_STEP
            rec.update(here=r3(here), align_tries=tries)
            if sp is None:
                rec.update(ok=False, why=f'고친 정렬점까지 본 바닥 길 없음({sl})')
                RUNLOG.append(dict(bin_realign=rec))
                return None, f'{why1}; 고친 정렬점까지 본 바닥 길 없음({sl})'
            rec.update(route=[r3(p_) for p_ in [here] + list(sp)], len=round(sl, 3), align_d=round(ad2, 3))
            print(f'[수거함] 큰 보정(중심 {first[1] * 100:.1f} cm·{first[2]:+.1f}°)을 받아 고친 정렬점(앞 끝 바깥 {ad2:.2f} m)으로 '
                  f'본 바닥 길 {len(sp)}점 {sl:.2f} m 다시 감', flush=True)
            ROUTE[:] = list(sp)
            n_det = follow_route(face2, True)
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(face2 - yaw, 2 * math.pi)))
            save_photo('binrealign', 'bin', dict(first=rec['first'], len=rec['len'], align_d=rec['align_d']))
            res, why2 = bin_reloc()
            rec.update(n_detour=n_det, ok=res is not None, why=why2)
            RUNLOG.append(dict(bin_realign=rec))
            if res is None:
                return None, f'{why1}; 다시 간 정렬점에서: {why2}'
            return res, f'큰 보정 뒤 다시 간 정렬점에서 {why2}'

        follow_route(face, use_seen)
        af_end(True)          # V2: carry 끝(정렬점 도착)''')
rep('''            rotate(turn)
            res_rl, why_rl = bin_reloc()
''', '''            rotate(turn)
            res_rl, why_rl = bin_reloc()
            if res_rl is None and REF[0] and REF[0].get('big') is not None:   # BIN-RELOC-02: 품질 통과 + Q4 초과 → 큰 보정 확인 → 다시 가기(1번)
                res_rl, why_rl = reloc_big(why_rl)
                if res_rl is not None:
                    res_rl, why_rl = realign_big(res_rl, why_rl)
''')

# 4) thin_lidar 기록에서 차체 FOOT 안 점 빼기(기록만, Lv3 조건 ②). 기본값은 FOOT와 같은 숫자(시험이 이 함수만 따로 실행)
rep('''def thin_near_groups(x, y, keep, near_r=THIN_NEAR_R, link_d=LIDAR_LINK_D):
    """LIDAR-CLUSTER로 뺀 점(keep False) 중 base 원점에서 near_r 안인 점을 각도 순서로 이어진 묶음(이웃 간격 ≤ link_d)별로
    → [dict(x, y, n, r)]: 묶음 중심 x·y(m), 점 수, 원점 거리. 기록용(판단에 안 씀)."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    keep = np.asarray(keep, bool)
    idx = np.flatnonzero(~keep & (np.hypot(x, y) < near_r))''', '''def thin_near_groups(x, y, keep, near_r=THIN_NEAR_R, link_d=LIDAR_LINK_D, foot=(-0.205, 0.077, -0.155, 0.155)):
    """LIDAR-CLUSTER로 뺀 점(keep False) 중 base 원점에서 near_r 안인 점을 각도 순서로 이어진 묶음(이웃 간격 ≤ link_d)별로
    → [dict(x, y, n, r)]: 묶음 중심 x·y(m), 점 수, 원점 거리. 기록용(판단에 안 씀).
    BIN-RELOC-02(Lv3 조건 ②, 112820 r .116~.126): 차체 바닥 foot(= FOOT, x 최소·최대·y 최소·최대) 안 점(자기 몸)은 묶음에 안 넣음. foot=None이면 전과 같음."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    keep = np.asarray(keep, bool)
    sel = ~keep & (np.hypot(x, y) < near_r)
    if foot is not None:
        sel &= ~((x >= foot[0]) & (x <= foot[1]) & (y >= foot[2]) & (y <= foot[3]))
    idx = np.flatnonzero(sel)''')
open(dst, 'w').write(s)
print('ok', dst)
