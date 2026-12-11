"""NEAR-CLOSER-01 패치(12-10 밤, 「VLA 261210 1」, 사용자 지시 "1~5번 모두 진행"의 3번): 정렬점 수거함 맞춤(bin_near)이 실패하면
승인된 정렬점 범위 하한(ALIGN_LO .30)까지 수거함 쪽으로 곧장 다가가 한 번 더 맞춤.
근거: run 202249 — 수거함 뒷벽이 방 벽에 붙어 라이다에 한 줄로 보이고 옆벽 안쪽 면은 .45에서 비스듬히만 보여 점 왼 0·오른 3(맞춤 거부).
모형(artifacts/bin_replay_v2/side_points_model.py): .45→.30이면 옆벽 점 약 1.7배(어긋남 +.08: 오른 7→12). 모형이라 실제 효과는 첫 실물로 확인.
다가가는 길: 본 바닥 길(plan_carry, 출발 면제 없음 .05·Q1 회전 원)이 있고 수거함 쪽 방향 차이 ≤ 25°일 때만. 움직임은 넣기 접근(5단계)과 같은 방식
(≤ .04 m/s·2 s 안 다가가면 Pi 안전 정지로 보고 그 자리에서 다시 봄) — carry_goto의 앞 .35 검사는 수거함 옆벽 자체에 걸리므로 안 씀.
사용: python3 patch_nearcloser.py <search_spin.py>  (patch_turnside 다음에 — carry_turn은 안 씀, 순서 무관하나 둘 다 얹음)"""
import sys

p = sys.argv[1]
s = open(p, encoding='utf-8').read()


def rep(old, new):
    global s
    assert s.count(old) == 1, (s.count(old), old[:80])
    s = s.replace(old, new)


rep('''        if near_mode:          # BIN-NEAR-LOOK-01: 20° 덜 돈 자리 scan + 정면 scan(돌기는 bin_near 안에서)
            res_rl, why_rl = bin_near(turn)
''', '''        if near_mode:          # BIN-NEAR-LOOK-01: 20° 덜 돈 자리 scan + 정면 scan(돌기는 bin_near 안에서)
            res_rl, why_rl = bin_near(turn)
            if res_rl is None:   # NEAR-CLOSER-01: 승인 범위 하한 .30까지 다가가 한 번 더(run 202249 옆벽 점 부족)
                res_rl, why_rl = near_closer(ad, why_rl)
''')

rep('    def deliver(B, G, q0):\n', '''    NEAR_CLOSER_D = ALIGN_LO   # NEAR-CLOSER-01: 다시 볼 정렬점 거리(수거함 앞 끝 바깥) = 승인된 align_dist 범위 하한

    def near_closer(ad, why1):
        """NEAR-CLOSER-01(12-10 밤, run 202249): 정렬점(앞 끝 바깥 ad)에서 bin_near 실패 → 같은 n 위 NEAR_CLOSER_D 자리까지 곧장 다가가 bin_near 한 번 더.
        본 바닥 길(plan_carry, 면제 없음)·방향 차이 ≤ 25°일 때만. 못 가면 처음 실패 그대로(→ 내려놓기 13). → (res, why)."""
        B = BREF[0]
        if ad - NEAR_CLOSER_D < 0.04:
            return None, f'{why1}; 더 다가갈 거리 없음(정렬점 {ad:.2f} m)'
        if SEEN[0] is None:
            return None, f'{why1}; 본 바닥 지도 없음 → 다가가 다시 보기 안 함'
        fr = B.get('front') or (B['center'][0] + B['n'][0] * BIN_HALF_DEPTH, B['center'][1] + B['n'][1] * BIN_HALF_DEPTH)
        tgt = (fr[0] + B['n'][0] * NEAR_CLOSER_D, fr[1] + B['n'][1] * NEAR_CLOSER_D)
        face = math.atan2(-B['n'][1], -B['n'][0])
        x, y, yaw = pose()
        err = math.remainder(math.atan2(tgt[1] - y, tgt[0] - x) - yaw, 2 * math.pi)
        sp, sl, sr = NS.plan_carry(SEEN[0], (x, y), tgt, goal_heading=face)
        rec = dict(first_why=why1, from_ad=round(ad, 3), to_ad=NEAR_CLOSER_D, target=r3(tgt), dist=round(math.hypot(tgt[0] - x, tgt[1] - y), 3),
                   err_deg=round(math.degrees(err), 1), seen_ok=sp is not None, seen_why=None if sp is not None else sl)
        if sp is None or abs(err) > math.radians(25):
            RUNLOG.append(dict(near_closer=rec))
            why = f'.30까지 본 바닥 길 없음({sl})' if sp is None else f'다가갈 방향이 정면에서 {math.degrees(err):+.0f}°(> 25°)'
            return None, f'{why1}; {why} → 다가가 다시 보기 안 함'
        print(f'[수거함] 정렬점 맞춤 실패({why1}) → 수거함 쪽으로 {rec["dist"]:.2f} m 다가가(앞 끝 바깥 {NEAR_CLOSER_D:.2f} m) 한 번 더 맞춤', flush=True)
        save_photo('bincloser', 'bin', dict(first_why=why1, target=r3(tgt)))
        t0 = mono(); best = (float('inf'), mono()); stopped = None
        while True:
            spin(0.05); check_wheels(); carry_watch()
            x, y, yaw = pose()
            d = math.hypot(tgt[0] - x, tgt[1] - y)
            along = (tgt[0] - x) * math.cos(yaw) + (tgt[1] - y) * math.sin(yaw)
            if along <= 0.01 or mono() - t0 > 20:
                break
            if d < best[0] - 0.003:
                best = (d, mono())
            elif mono() - best[1] > 2.0:
                stopped = round(d, 3)
                print(f'[수거함] 2초 동안 안 다가감 → Pi 안전 정지로 보임(남은 {d:.2f} m, 앞 {front():.2f} m). 이 자리에서 다시 맞춤', flush=True)
                break
            e2 = math.remainder(math.atan2(tgt[1] - y, tgt[0] - x) - yaw, 2 * math.pi)
            send(min(0.04 * SPD, 0.6 * d + 0.01), max(-0.10 * SPD, min(0.10 * SPD, 1.5 * e2)))
        stop(); spin(0.5)
        x, y, yaw = pose()
        rec.update(moved_to=r3((x, y)), left=round(math.hypot(tgt[0] - x, tgt[1] - y), 3), pi_stop_left=stopped)
        turn2 = math.degrees(math.remainder(face - yaw, 2 * math.pi))
        res, why2 = bin_near(turn2)
        rec.update(ok=res is not None, why=why2)
        RUNLOG.append(dict(near_closer=rec))
        return res, (f'.30에서 다시 맞춤: {why2}' if res is not None else f'{why1}; .30에서 다시: {why2}')

    def deliver(B, G, q0):
''')
open(p, 'w', encoding='utf-8').write(s)
print('patched', p)
