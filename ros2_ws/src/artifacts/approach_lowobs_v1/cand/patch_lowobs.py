#!/usr/bin/env python3
"""APPROACH-LOWOBS-01(Lv3 조건부 승인) 후보 패치: search_spin(CONFIRM-EARLY 판) → 낮은 장애물 판. 정확한 문자열 바꾸기, 하나라도 안 맞으면 멈춤.
사용: python3 patch_lowobs.py <입력 search_spin.py> <출력>"""
import sys

src = open(sys.argv[1], encoding='utf-8').read()


def rep(old, new, n=1):
    global src
    c = src.count(old)
    assert c == n, f'{c}번 나옴(기대 {n}): {old[:80]!r}'
    src = src.replace(old, new)


# 1) 모듈 상수·순수 함수(corridor_len 바로 뒤)
rep('''    return min(full, max(0.0, d) + margin)


FINAL_MOVE_MAX''', '''    return min(full, max(0.0, d) + margin)


# ---------------- 12-10 밤 APPROACH-LOWOBS-01(Lv3 조건부 승인): 다시 재기 전 접근 중 낮은 장애물(라이다 .132 아래) ----------------
# 근거: artifacts/approach_lowobs_v1/cand(실제 접근 6회차를 이 함수로 재생, 회전 끝난 장부터 = 실제 코드와 같음, grid_summary_v2.txt
# + 가짜 누운 캔 상자 6.6×6.6×5.3). 회전 끝난 자리에서 상자 앞면이 범퍼 앞 ≥ .24 m면 6/6, .19 m는 왼쪽 옆 .12만 5/6, .14 m는 오른쪽 .12 6/6·
# 가운데 5/6·가운데 오른쪽 .06 3/6·왼쪽 .12 1/6, .09 m 이하는 대부분 못 봄. 왼쪽이 약한 까닭: 깊이(D435 스테레오)는 가까운 그리퍼 손가락의
# 왼쪽에 그림자(깊이 0)가 생김 — 컬러로는 바닥이 보여도 깊이가 없음(why_left_ep001.jpg). 사각 = 범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안·
# 가운데 오른쪽 일부. 높이 3 cm 미만(nav_seen OBST_H)도 못 봄.
LOWOBS_CROP_FRAC = 0.0375   # 깊이 좌우 가장자리 버림(화면 폭 비율, 폭 640이면 24 px) — 재생 거짓 막힘 2/6의 원인(222416 왼쪽 아래 모서리·211023 오른쪽 끝 잡음)
LOWOBS_NEED = 2         # 장애물 칸 확인 = 연속으로 장애물을 본 장 수 ≥ 이것(가장자리 버림과 함께 재생 6/6 거짓 막힘 0)
LOWOBS_MARGIN = 0.03    # 접근 띠 반폭 = 차체 반폭 .155 + 이것
LOWOBS_CELL = 0.025     # nav_seen 칸과 같은 크기(m)
LOWOBS_DT = 0.3         # 깊이 처리 간격(s) — Pi CPU(CPU-GUARD-01), seen_add와 같음
LOWOBS_SAY = 30.0       # 기다리는 동안 살아 있음 알림 간격(s)


def lowobs_item_r(item, orientation):
    """대상 물품 제외 반경(Lv3: 대상 깊이 덩어리를 장애물로 세지 않음) = 바닥에서 본 물품 반 길이(세움 = 반폭, 눕힘 = 높이 절반) + .10, 최소 .12.
    +.10 = 대상 자리 오차(≤ .04) + 칸 대각 .035 + 한 칸 .025. 재생(접근 6회차, 띠를 대상 중심 .03 m까지 늘린 stop_x .20)에서 세운 콜라 덩어리는
    반경 .09까지 남고 .10부터 0 → 한 칸 더. 물품 모르면 .15. (stop_x .42면 띠 끝이 대상 중심 앞 ≈ .25 m라 보통 띠에 안 닿음)"""
    t = ITEM_TOP.get(item)
    if t is None:
        return 0.15
    half = t['standing'] / 2 if orientation == 'lying' else max(ITEM_HALF_W.get(item, 0.031), ITEM_HALF_DEPTH.get(item, 0.031))
    return max(0.12, half + 0.10)


def lowobs_cells(xy, cell=LOWOBS_CELL):
    xy = np.asarray(xy, float).reshape(-1, 2)
    return set(map(tuple, np.floor(xy / cell).astype(int).tolist())) if len(xy) else set()


def lowobs_frame(cnt, dep_mm, K, T, crop_frac=LOWOBS_CROP_FRAC, step=4, cell=LOWOBS_CELL):
    """깊이 한 장 → cnt(odom 칸 → 장애물로 연속 본 장 수) 갱신. 이 장에 장애물 점(바닥 위 nav_seen.OBST_H)이 있는 칸은 +1, 바닥 점만 있는 칸은 지움
    (나중 관측이 이김 — 치운 물체·한 장 잡음). 좌우 crop_frac(폭 비율)을 버리고 그리퍼 손가락(nav_seen.finger_mask)을 뺌(재생과 같은 순서).
    반환 (장애물 칸 수, 바닥 칸 수) 또는 None(점 부족·바닥 못 맞춤 → cnt 안 바꿈)."""
    dep = np.asarray(dep_mm)
    c = int(round(crop_frac * dep.shape[1]))   # 화소 상수 없이 메시지 크기로(test_pick360 T7)
    if c > 0:
        dep = dep.copy()
        dep[:, :c] = 0
        dep[:, -c:] = 0
    P = NS.depth_to_odom(dep, K, T, step, drop=NS.finger_mask(dep, step))
    if len(P) < 200:
        return None
    h = NS.floor_heights(P)
    if h is None:
        return None
    o = (h >= NS.OBST_H[0]) & (h <= NS.OBST_H[1])
    ko = lowobs_cells(P[o, :2], cell)
    kf = lowobs_cells(P[np.abs(h) <= NS.FLOOR_H, :2], cell) - ko
    for k in ko:
        cnt[k] = cnt.get(k, 0) + 1
    for k in kf:
        cnt.pop(k, None)
    return len(ko), len(kf)


def lowobs_clear_foot(cnt, x, y, th, foot=FOOT, cell=LOWOBS_CELL):
    """차체 바닥 사각형 안(칸 중심) 칸의 수를 지움 — 지금 차체가 그 위(nav_seen.mark_rect와 같은 규칙)."""
    if not cnt:
        return 0
    c, s_ = math.cos(th), math.sin(th)
    n = 0
    for k in list(cnt):
        dx, dy = (k[0] + 0.5) * cell - x, (k[1] + 0.5) * cell - y
        bx, by = c * dx + s_ * dy, -s_ * dx + c * dy
        if foot[0] <= bx <= foot[1] and foot[2] <= by <= foot[3]:
            del cnt[k]; n += 1
    return n


def lowobs_rekey(cnt, G, cell=LOWOBS_CELL):
    """LO가 odom을 고치면(G) 칸 중심을 옮겨 다시 칸에 넣음(겹치면 큰 수)."""
    out = {}
    for k, v in cnt.items():
        p = NS.apply_pt(G, ((k[0] + 0.5) * cell, (k[1] + 0.5) * cell))
        nk = (math.floor(p[0] / cell), math.floor(p[1] / cell))
        out[nk] = max(out.get(nk, 0), v)
    return out


def lowobs_band(cnt, x, y, tgt, ahead, item_r, need=LOWOBS_NEED, margin=LOWOBS_MARGIN, front=FOOT[1], half_w=FOOT[3], cell=LOWOBS_CELL):
    """남은 접근 띠: 대상 쪽 방향으로 차체 앞 끝(front)부터 ahead m 더, 반폭 half_w+margin, 대상 원 item_r 안 표본은 뺌(재생 replay_corridor와 같음).
    → 확인된(need장 이상) 장애물 칸 [(칸 중심 odom x, y, 장 수, 앞 끝에서 앞쪽 거리)] 가까운 순."""
    if ahead <= 0 or not cnt:
        return []
    hd = math.atan2(tgt[1] - y, tgt[0] - x)
    c, s_ = math.cos(hd), math.sin(hd)
    S_, L_ = np.meshgrid(np.arange(front, front + ahead + 1e-9, cell / 2),
                         np.arange(-(half_w + margin), half_w + margin + 1e-9, cell / 2), indexing='ij')
    px, py = x + c * S_ - s_ * L_, y + s_ * S_ + c * L_
    keep = np.hypot(px - tgt[0], py - tgt[1]) >= item_r
    hits = {}
    for X_, Y_, d in zip(px[keep].tolist(), py[keep].tolist(), (S_[keep] - front).tolist()):
        k = (math.floor(X_ / cell), math.floor(Y_ / cell))
        n = cnt.get(k, 0)
        if n >= need and (k not in hits or d < hits[k][1]):
            hits[k] = (n, d)
    return sorted((((k[0] + 0.5) * cell, (k[1] + 0.5) * cell, n, d) for k, (n, d) in hits.items()), key=lambda r: r[3])


FINAL_MOVE_MAX''')

# 2) 인자
rep('''    ap.add_argument('--no-lo', action='store_true', help='12-10: 라이다 위치 보정(LO) 끔(odom만)')''',
    '''    ap.add_argument('--no-lo', action='store_true', help='12-10: 라이다 위치 보정(LO) 끔(odom만)')
    ap.add_argument('--no-lowobs', action='store_true', help='12-10 밤 APPROACH-LOWOBS-01 끔: 다시 재기 전 접근 중 카메라 낮은 장애물 검사(기본 켬)')''')

# 3) 상태
rep('''    SEEN = [None]       # --bin: NS.SeenFloor
''', '''    SEEN = [None]       # --bin: NS.SeenFloor
    LOWOBS = dict(on=False, cnt={}, t=0.0, stamp=None, n=0, photos=0, tried=set(), item_r=0.10, blocks=0)   # APPROACH-LOWOBS-01
''')

# 4) LO가 odom을 고치면 칸도 옮김
rep('''    def lo_apply(G):
        if TRAIL[0]:''', '''    def lo_apply(G):
        if LOWOBS['cnt']:   # APPROACH-LOWOBS-01
            LOWOBS['cnt'] = lowobs_rekey(LOWOBS['cnt'], G)
        if TRAIL[0]:''')

# 5) 켜기(시작 때)
rep('''        if a.bin:
            SEEN[0] = NS.SeenFloor()
''', '''        if a.bin:
            SEEN[0] = NS.SeenFloor()
        LOWOBS['on'] = not a.no_lowobs   # APPROACH-LOWOBS-01(기본 켬)
        LOWOBS['item_r'] = lowobs_item_r(a.item, a.orientation)
''')

# 6) main 안 함수: lowobs_tick·lowobs_blocked(forward_back 앞)
rep('''    def forward_back(dist):
''', '''    def lowobs_tick():
        """APPROACH-LOWOBS-01: 차체 아래 칸 수를 지우고, 새 깊이 한 장(LOWOBS_DT 간격)을 장애물 칸 수에 넣음. 실패하면 그 장만 빠짐."""
        x, y, th = pose()
        lowobs_clear_foot(LOWOBS['cnt'], x, y, th)
        if not S['depth'] or S['info'] is None or time.monotonic() - LOWOBS['t'] < LOWOBS_DT:
            return
        d = S['depth'][-1]
        if stamp_s(d) == LOWOBS['stamp']:
            return
        try:
            T = cam_fix(tf_to_mat(buf.lookup_transform('odom', d.header.frame_id, Time(), timeout=Duration(seconds=0.1))))
        except Exception:   # noqa: BLE001
            return
        LOWOBS['t'] = time.monotonic(); LOWOBS['stamp'] = stamp_s(d)
        try:
            if lowobs_frame(LOWOBS['cnt'], img_array(d), list(S['info'].k), T) is not None:
                LOWOBS['n'] += 1
        except Exception as e:   # noqa: BLE001
            print(f'[낮은 장애물] 깊이 처리 실패 {e!r}', flush=True)

    def lowobs_blocked(hits, t_of, stop_x, label):
        """APPROACH-LOWOBS-01 D2(Lv3: 사용자 대기 규칙 WAIT-POLICY-01을 따름). 남은 접근 띠에 확인된 낮은 장애물 → 바퀴 정지 →
        (1) 본 바닥 지도(--bin)가 있고 처음 막은 칸이면: 그 칸을 지도 장애물로 넣고 멈출 자리(대상 앞 link1 stop_x)까지 본 바닥 칸 안 우회
            (누운 물품 끝 쪽 자리 go_spot과 같은 plan + follow_route) → 'detour'
        (2) 우회 길이 없거나 같은 칸으로 이미 우회했으면 그 자리에서 기다림: 띠가 비면(그 칸에 바닥만 보이면) 'clear'.
            자동 교사(--guard)는 --guard-wait(기본 120 s) 뒤 정지(종료 5, 상세 기록), 그 밖은 무한 대기(30 s마다 알림, Ctrl+C로 끝냄).
        사각(범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안)에 든 칸은 다시 볼 수 없어 치워도 안 비워질 수 있음 → 알림에 적음."""
        stop()
        LOWOBS['blocks'] += 1
        x, y, yaw = pose()
        t = t_of()
        first = hits[0]
        info = dict(label=label, n_cells=len(hits), nearest_ahead_m=round(first[3], 3), frames=LOWOBS['n'],
                    cells=[[round(h[0], 3), round(h[1], 3), h[2], round(h[3], 3)] for h in hits[:8]], pose=[round(x, 3), round(y, 3), round(yaw, 3)])
        print(f'[낮은 장애물] {label}: 남은 접근 띠에 카메라로 {LOWOBS_NEED}장 넘게 본 장애물 칸 {len(hits)}개'
              f'(가장 가까운 것 범퍼 앞 {first[3]:.2f} m) → 바퀴 정지', flush=True)
        if LOWOBS['photos'] < 3:   # 막힘 사진(한 실행 3장까지 — BLOCK_N과 같은 방식)
            LOWOBS['photos'] += 1
            info['photo'] = save_photo('lowobs', 'item', dict(lowobs=info))
        RUNLOG.append(dict(lowobs=info))
        keys = {(math.floor(h[0] / LOWOBS_CELL), math.floor(h[1] / LOWOBS_CELL)) for h in hits}
        if SEEN[0] is not None and not keys <= LOWOBS['tried']:
            LOWOBS['tried'] |= keys
            n_mark = SEEN[0].mark_obstacles([(h[0], h[1]) for h in hits])
            l1x = tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0]
            hd = math.atan2(t[1] - y, t[0] - x)
            dd = stop_x + l1x
            sp = (t[0] - dd * math.cos(hd), t[1] - dd * math.sin(hd), hd)
            route, ln = SEEN[0].plan((x, y), sp[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=hd)
            RUNLOG.append(dict(lowobs_detour=dict(cells_marked=n_mark, found=route is not None, why=None if route is not None else str(ln),
                                                  n=None if route is None else len(route), len=None if route is None else round(float(ln), 3),
                                                  spot=[round(v, 3) for v in sp])))
            if route is not None:
                print(f'[낮은 장애물] 본 바닥 칸 안 우회: {len(route)}점 {float(ln):.2f} m → 멈출 자리(대상 link1 앞 {stop_x:.2f} m)', flush=True)
                if route:
                    follow_route(route, '낮은 장애물 우회', (lambda: ROUTE[-1], hd, FAR))
                return 'detour'
            print(f'[낮은 장애물] 본 바닥 칸 안 우회 길 없음({ln}) → 그 자리에서 기다림', flush=True)
        lim = a.guard_wait if a.guard else float('inf')
        lim_txt = '무한' if math.isinf(lim) else f'{lim:.0f} s(자동 교사)'
        print(f'[낮은 장애물] 정지 대기(최대 {lim_txt}) — 그 칸에 바닥만 보이면 다시 감. 범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안은 카메라 사각이라 치워도 '
              f'안 비워질 수 있음(그때는 Ctrl+C)', flush=True)
        t_w = time.monotonic(); t_say = t_w
        while True:
            spin(0.2); check()
            lowobs_tick()
            x, y, yaw = pose()
            t = t_of()
            remain = tf_pt('link1', 'odom', (t[0], t[1], 0.0))[0] - stop_x
            now_hits = lowobs_band(LOWOBS['cnt'], x, y, t, remain, LOWOBS['item_r'])
            waited = time.monotonic() - t_w
            if not now_hits:
                RUNLOG.append(dict(lowobs_wait=label, waited_s=round(waited, 1), cleared=True))
                print(f'[낮은 장애물] 띠가 비어 다시 감({waited:.0f} s 기다림)', flush=True)
                return 'clear'
            if waited > lim:
                h0 = now_hits[0]
                c, s_ = math.cos(yaw), math.sin(yaw)
                dx, dy = h0[0] - x, h0[1] - y
                pt = (c * dx + s_ * dy, -s_ * dx + c * dy)
                RUNLOG.append(dict(lowobs_wait=label, waited_s=round(waited, 1), cleared=False, n_cells=len(now_hits)))
                det = block_report(f'{label}: 낮은 장애물이 {lim:.0f} s 동안 안 비킴(자동 교사 대기 규칙)', 'blocklowobs',
                                   f'손목 D435 깊이(좌우 폭 {LOWOBS_CROP_FRAC * 100:.2f} % 버림, 그리퍼 손가락 뺌) — 바닥 위 {NS.OBST_H[0]:.2f}~{NS.OBST_H[1]:.2f} m 점을 '
                                   f'{LOWOBS_NEED}장 넘게 연속으로 본 칸 {len(now_hits)}개가 남은 접근 띠(폭 ±{FOOT[3] + LOWOBS_MARGIN:.3f} m) 안',
                                   pt, h0[3], dict(cells=[[round(h[0], 3), round(h[1], 3), h[2]] for h in now_hits[:8]], waited_s=round(waited, 1)))
                raise Blocked(f'{label}: 낮은 장애물이 {lim:.0f} s 동안 안 비킴 → 정지', det)
            if time.monotonic() - t_say >= LOWOBS_SAY:
                t_say = time.monotonic()
                print(f'[낮은 장애물] 아직 막힘 {waited:.0f} s(칸 {len(now_hits)}개, 가장 가까운 것 범퍼 앞 {now_hits[0][3]:.2f} m) — 기다리는 중', flush=True)

    def forward_back(dist):
''')

# 7) drive_to: 접근 중 검사
rep('''            x, y, yaw = pose()
            t = cur()
            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                t = cur()
                p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= 0.005 or mono() - t0 > 40:
                    break
''', '''            x, y, yaw = pose()
            t = cur()
            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
            low = LOWOBS['on']   # APPROACH-LOWOBS-01: 이 접근(다시 재기 전)만
            if low:
                n0, b0 = LOWOBS['n'], LOWOBS['blocks']
                print(f'[낮은 장애물] 감시 켬: 남은 접근 띠(폭 ±{FOOT[3] + LOWOBS_MARGIN:.3f} m)에 카메라로 {LOWOBS_NEED}장 넘게 본 낮은 장애물이면 정지'
                      f'(사각: 범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안, 3 cm 미만)', flush=True)
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                t = cur()
                p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= 0.005 or mono() - t0 > 40:
                    break
                if low:
                    lowobs_tick()
                    x, y, yaw = pose()
                    hits = lowobs_band(LOWOBS['cnt'], x, y, t, remain, LOWOBS['item_r'])
                    if hits:
                        how = lowobs_blocked(hits, cur, stop_x, label)
                        if how == 'detour':
                            x, y, yaw = pose(); t = cur()
                            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
                        t0 = mono(); best = (float('inf'), mono())   # 기다리기·우회 시간은 40 s·2 s 판정에 안 셈
                        continue
''')

rep('''                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)

        p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))''', '''                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)
            if low:
                RUNLOG.append(dict(lowobs_summary=dict(label=label, frames=LOWOBS['n'] - n0, blocks=LOWOBS['blocks'] - b0,
                                                       cells_now=sum(1 for v in LOWOBS['cnt'].values() if v >= LOWOBS_NEED))))

        p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))''')

open(sys.argv[2], 'w', encoding='utf-8').write(src)
print('ok')
