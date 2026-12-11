#!/usr/bin/env python3
"""O4-NEAR-01(12-11 사용자 "처음 거리가 먼건 가까이 가서 다시 봐야지 … 그거로 진행하자"): 누운 물품을 찾은 거리가 멀면
다가가서 다시 찾은 뒤 O1 재기를 한다. 기준판 d5056462(Lv3 O4-FRESH-01 승인) 위.
사용: python3 patch_near.py <기준 search_spin.py> <출력>"""
import sys

src = open(sys.argv[1]).read()


def rep(old, new, count=1):
    global src
    n = src.count(old)
    assert n == count, (n, old[:80])
    src = src.replace(old, new)


OLD1 = "SWEEP_MIN = 0.03        # O4-STRAIGHT-01 Lv3 조건 1"
NEW1 = ("NEAR_D_MAX = 0.50       # O4-NEAR-01(Claude 제안값): 누운 물품을 찾은 base 거리가 이보다 멀면 다가가 다시 찾음. 실물 처음 재기 짧은 변 오차\n"
        "                        # .449 m −3 mm(103100)·.584 m +6.5(095939)·.616 m +14.5(100027)·.89 m +56(095430 → C로 잘못 건너뜀), 참값 .0525\n"
        "NEAR_D_GOAL = 0.45      # O4-NEAR-01: 다가가 멈출 base 거리(실물 성공 .449). 시야 검증 artifacts/o4_near_v1/near_fov_calc.py(FK FRONT·640×360\n"
        "                        # 공장 K·기울기 ±4.5°·좌우 ±10°·축 0~170°·가장자리 8 px): 누운 콜라·초코 .375~.80, 포켓볼 .40~.775에서 전체 보임\n"
        + OLD1)
rep(OLD1, NEW1)

OLD2 = "        ctx = LP.Ctx(item=a.item, standoff_base=sb, fit_floor=OAR.fit_floor, pose=pose, frames=frames_now, go_spot=go_spot,\n"
NEW2 = '''        def near_first(t0_):
            """O4-NEAR-01: 찾은 base 거리 > NEAR_D_MAX → 물품 쪽으로 NEAR_D_GOAL까지 다가가 confirm으로 다시 찾음 → (ok, 새 t, 이유).
            세운 물품 다시 재기 전 접근(drive_to)과 같은 규칙: 정면 회전(rotate: 라이다 회전 궤적·센서 새 값), 남은 접근 띠 낮은 장애물
            (대상 제외 LOWOBS['item_r'])이면 lowobs_blocked(본 칸 우회/대기), 2 s 안 줄면 Pi 안전 정지로 보고 그 자리, 40 s 상한.
            바퀴는 send(Pi /robot_task)만. 다시 못 찾으면 팔 안 움직이고 건너뜀."""
            af_stage('drive:누운 물품 가까이')
            x, y, yaw = pose()
            d0 = math.hypot(t0_[0] - x, t0_[1] - y)
            stop_x = NEAR_D_GOAL - lx   # link1 앞 거리(lowobs_blocked 대기 루프와 같은 기준)
            nrec = dict(d_found=round(d0, 3), d_max=NEAR_D_MAX, d_goal=NEAR_D_GOAL, odom_found=[round(t0_[0], 3), round(t0_[1], 3)])
            print(f'[누운 물품] 찾은 거리 {d0:.2f} m > {NEAR_D_MAX} m → {NEAR_D_GOAL} m까지 다가가 다시 찾기'
                  f'(멀면 짧은 변을 크게 잼: 실물 .62 m +14.5 mm·.89 m +56 mm)', flush=True)
            rotate(math.degrees(math.remainder(math.atan2(t0_[1] - y, t0_[0] - x) - yaw, 2 * math.pi)))
            low = LOWOBS['on']
            n0, b0 = LOWOBS['n'], LOWOBS['blocks']
            tm = mono(); best = (float('inf'), mono()); end = 'arrive'
            while True:
                spin(0.05); check()
                p1 = tf_pt('link1', 'odom', (t0_[0], t0_[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= 0.005:
                    break
                if mono() - tm > 40:
                    end = 'timeout'; break
                if low:
                    lowobs_tick()
                    x, y, yaw = pose()
                    hits = lowobs_band(LOWOBS['cnt'], x, y, t0_, remain, LOWOBS['item_r'])
                    if hits:
                        how = lowobs_blocked(hits, lambda: t0_, stop_x, '누운 물품 가까이')
                        if how == 'detour':
                            x, y, yaw = pose()
                            rotate(math.degrees(math.remainder(math.atan2(t0_[1] - y, t0_[0] - x) - yaw, 2 * math.pi)))
                        tm = mono(); best = (float('inf'), mono())   # 기다리기·우회 시간은 40 s·2 s 판정에 안 셈
                        continue
                if remain < best[0] - 0.003:
                    best = (remain, mono())
                elif mono() - best[1] > 2.0:
                    end = 'stall'
                    print(f'[누운 물품] 가까이 가기: 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m). 이 자리에서 다시 찾음', flush=True)
                    break
                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)
            x, y, yaw = pose()
            nrec.update(end=end, d_now=round(math.hypot(t0_[0] - x, t0_[1] - y), 3))
            if low:
                nrec.update(lowobs_frames=LOWOBS['n'] - n0, lowobs_blocks=LOWOBS['blocks'] - b0)
            res2, why2, _ = confirm('item', near=tuple(t0_), near_r=0.10)
            t2 = target_of(res2) if res2 is not None else None
            if t2 is None:
                nrec.update(ok=False, why=f'다가간 자리에서 다시 못 찾음({why2})')
                RUNLOG.append(dict(lying_near=nrec))
                return False, None, nrec['why']
            x, y, yaw = pose()
            nrec.update(ok=True, odom_near=[round(t2[0], 3), round(t2[1], 3)], shift=round(math.dist(t2, t0_), 3),
                        d_after=round(math.hypot(t2[0] - x, t2[1] - y), 3))
            RUNLOG.append(dict(lying_near=nrec))
            print(f'[누운 물품] 다가가 다시 찾음: 거리 {nrec["d_after"]:.2f} m, 찾은 자리와 {nrec["shift"] * 100:.1f} cm 차이', flush=True)
            return True, t2, None

        x_, y_, _ = pose()
        if math.hypot(t[0] - x_, t[1] - y_) > NEAR_D_MAX:
            ok_n, t_n, why_n = near_first(t)
            if not ok_n:
                save_photo('lyingskip', 'item', dict(stage='near', why=why_n))
                print(f'[누운 물품] {why_n} → 팔 안 움직이고 끝({LP.SKIP_CODE})', flush=True)
                RUNLOG.append(dict(pick_stop='lying', why=why_n)); return LP.SKIP_CODE
            t = t_n
            rec['odom_near'] = [round(t[0], 3), round(t[1], 3)]

''' + OLD2
rep(OLD2, NEW2)
open(sys.argv[2], 'w').write(src)
print('ok')
