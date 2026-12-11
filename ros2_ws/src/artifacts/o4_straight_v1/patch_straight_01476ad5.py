"""O4-STRAIGHT-01(12-11, 「VLA 261210 3」): --bin 없는 누운 물품 실행의 끝 쪽 자리 이동.
실물 095939·100027: SEEN(본 바닥 지도)은 --bin일 때만 만들어 go_spot이 항상 '본 바닥 지도 없음' → 14(O4 연결 결함, 가짜 시험은 SEEN을 늘 넣어 못 잡음).
빈손 이동이라 세운 물품 접근과 같은 규칙으로 직선 이동: 물품을 비껴가는 직선만(물품 중심–길 ≥ 차체 반폭+.03+R_OBJ), 거리 ≤ .60,
회전 rotate(라이다 회전 궤적), 직진 앞 라이다 .33·낮은 장애물 띠(LOWOBS, 막히면 WAIT-POLICY 대기)·Pi .30 정지. 본 바닥 지도가 있으면(--bin) 그대로 plan.
사용: python3 patch_straight.py <기준 search_spin.py> <출력>"""
import sys

src, dst = sys.argv[1], sys.argv[2]
t = open(src).read()

OLD = """        def go_spot(sp):
            if SEEN[0] is None:
                return False, '본 바닥 지도 없음'
"""
NEW = """        def go_spot_straight(sp):
            \"\"\"O4-STRAIGHT-01(12-11): 본 바닥 지도가 없는 실행(--bin 아님) → 빈손 직선 이동(세운 물품 접근과 같은 규칙).
            물품 중심–직선 길 거리 ≥ 차체 반폭 .155 + 띠 여유 .03 + LP.R_OBJ .13(= .315, 물품 반 길이 + 위치 오차)이고 거리 ≤ STRAIGHT_MAX일 때만.
            돌기는 rotate(라이다 회전 궤적), 가기 전 1 s 서서 띠 깊이를 쌓고, 가는 동안 앞 라이다 .33·LOWOBS 띠(대상 제외 반경 0)·2 s 안 줄면 멈춤.\"\"\"
            x, y, yaw = pose()
            cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            d0 = math.dist((x, y), sp[:2])
            vx_, vy_ = sp[0] - x, sp[1] - y
            ll = vx_ * vx_ + vy_ * vy_
            u_ = 0.0 if ll < 1e-12 else max(0.0, min(1.0, ((cxy[0] - x) * vx_ + (cxy[1] - y) * vy_) / ll))
            clr = math.hypot(x + u_ * vx_ - cxy[0], y + u_ * vy_ - cxy[1])
            need = FOOT[3] + LOWOBS_MARGIN + LP.R_OBJ
            rec = dict(spot=[round(v, 3) for v in sp], start=[round(x, 3), round(y, 3)], dist=round(d0, 3), item_clear=round(clr, 3),
                       need=round(need, 3), max=STRAIGHT_MAX, lowobs=bool(LOWOBS['on']))
            why = None
            if d0 > STRAIGHT_MAX:
                why = f'직선 {d0:.2f} m > {STRAIGHT_MAX} m'
            elif clr < need:
                why = f'직선 길이 물품 중심에서 {clr:.3f} m(< {need:.3f}) — 물품을 지남'
            if why is not None:
                RUNLOG.append(dict(lying_straight=dict(rec, ok=False, why=why)))
                return False, f'본 바닥 지도 없음(--bin 아님) → {why}'
            print(f'[누운 물품] 끝 쪽 자리까지 직선 {d0:.2f} m(물품과 {clr:.2f} m 비낌, 본 바닥 지도 없음 → 세운 물품 접근과 같은 규칙: '
                  f'라이다 회전·앞 .33·낮은 장애물 띠)', flush=True)
            rotate(math.degrees(math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)))
            ir0 = LOWOBS['item_r']
            LOWOBS['item_r'] = 0.0   # 대상은 끝 쪽 자리(바닥) — 물품은 길 밖(clr ≥ need)이라 빼지 않음
            n0, b0 = LOWOBS['n'], LOWOBS['blocks']
            try:
                if LOWOBS['on']:
                    t_w = mono()
                    while mono() - t_w < 1.0:   # 가기 전 띠 깊이 쌓기(LOWOBS_NEED장 확인)
                        spin(0.1); lowobs_tick()
                t0 = mono(); best = (float('inf'), mono()); end = 'arrive'
                while True:
                    spin(0.05); check()
                    x, y, yaw = pose()
                    d = math.dist((x, y), sp[:2])
                    err = math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)
                    if d <= 0.04:
                        break
                    if abs(err) > math.radians(60) or mono() - t0 > 30 or front() < 0.33:
                        end = 'front' if front() < 0.33 else ('timeout' if mono() - t0 > 30 else 'heading')
                        break
                    if LOWOBS['on']:
                        lowobs_tick()
                        x, y, yaw = pose()
                        hits = lowobs_band(LOWOBS['cnt'], x, y, sp[:2], d, 0.0)
                        if hits:
                            lowobs_blocked(hits, lambda: sp[:2], -lx, '누운 물품 끝 쪽 자리')   # 지도 없음 → 우회 없이 대기(WAIT-POLICY)
                            x, y, yaw = pose()
                            rotate(math.degrees(math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)))
                            t0 = mono(); best = (float('inf'), mono())
                            continue
                    if d < best[0] - 0.003:
                        best = (d, mono())
                    elif mono() - best[1] > 2.0:
                        end = 'stall'
                        break
                    send(min(a.vx, 0.6 * d + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * err)))
                stop(); spin(0.8)
            finally:
                LOWOBS['item_r'] = ir0
            x, y, yaw = pose()
            d = math.dist((x, y), sp[:2])
            rec.update(end=end, err=round(d, 3), lowobs_frames=LOWOBS['n'] - n0, lowobs_blocks=LOWOBS['blocks'] - b0)
            if d > 0.04:
                RUNLOG.append(dict(lying_straight=dict(rec, ok=False, why=f'도착 못 함({end}, 남은 {d:.3f} m)')))
                return False, f'직선 이동 도착 못 함({end}, 남은 {d:.3f} m)'
            fine_to(sp)
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(math.atan2(cxy[1] - y, cxy[0] - x) - yaw, 2 * math.pi)))
            rec.update(err=round(math.dist((x, y), sp[:2]), 3))
            RUNLOG.append(dict(lying_straight=dict(rec, ok=True)))
            return True, dict(len=round(d0, 3), n=0, err=rec['err'], mode='straight')

        def go_spot(sp):
            if SEEN[0] is None:
                return go_spot_straight(sp)   # O4-STRAIGHT-01(12-11): 예전엔 '본 바닥 지도 없음' → 14
"""
assert t.count(OLD) == 1, 'go_spot 원문을 못 찾음'
t = t.replace(OLD, NEW)
OLD2 = "FINAL_MOVE_MAX = 0.20   #"
NEW2 = ("STRAIGHT_MAX = 0.60     # O4-STRAIGHT-01: 본 바닥 지도 없이 끝 쪽 자리로 직선 이동하는 최대 거리(실물 095939·100027 끝 쪽 자리 .41·.46 m;"
        " 배치 .50~.60 + standoff .328이면 가까운 끝은 ≤ .6)\n" + OLD2)
assert t.count(OLD2) == 1
t = t.replace(OLD2, NEW2)
open(dst, 'w').write(t)
print('ok')
