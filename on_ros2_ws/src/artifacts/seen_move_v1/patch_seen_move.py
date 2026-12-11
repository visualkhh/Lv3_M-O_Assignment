"""SEEN-MOVE-01(12-11, 「VLA 261210 4」, 사용자 "처음에 확인하고 맵 먼저 만들면되지 … 이번 실행 뒤 말고 전에 해서 적용해"):
search_spin `--move`(전진)에 손목 D435 낮은 장애물 띠 검사(APPROACH-LOWOBS-01 함수 그대로)를 넣음.
- 가기 전: 서서 띠 깊이를 쌓음(1 s, LOWOBS_NEED장 못 받으면 3 s까지). 그래도 LOWOBS_NEED장 미만이면 카메라로 길을 못 본 것 → 시작 거부(2, 바퀴 0).
- 가는 중: 매 순간 남은 길 띠(차체 앞 끝 ~ 남은 거리, 반폭 차체 + .03)에 2장 넘게 본 낮은 장애물 → lowobs_blocked(정지 → 비면 다시 감, 지도 없으면 대기 = WAIT-POLICY 그대로).
  기다린 시간은 시간 초과(10)에서 뺌.
- --no-lowobs 또는 후진(−)이면 전과 같음. 라이다 앞 거리 검사(front < move + .30 → 5)도 그대로.
사용: python3 patch_seen_move.py <in search_spin.py> <out>"""
import sys
from pathlib import Path

src = Path(sys.argv[1]).read_text()
A = """            x0, y0, _ = pose(); t0 = mono(); mv_to = False
            while True:
                spin(0.05); check()
                x, y, _ = pose(); d = math.hypot(x - x0, y - y0)
                if d >= abs(a.move) - 0.005:
                    break
                if mono() - t0 > abs(a.move) / 0.04 + 3:   # TIMEOUT-RC-01: 시간 초과는 따로 표시
"""
B = """            x0, y0, _ = pose(); t0 = mono(); mv_to = False
            mv_cam = a.move > 0 and LOWOBS['on']   # SEEN-MOVE-01(12-11 사용자 "처음에 확인하고 맵 먼저 만들면되지"): 전진 길을 손목 D435 깊이로 먼저 봄
            if mv_cam:
                yaw0 = pose()[2]
                mv_tgt = (x0 + a.move * math.cos(yaw0), y0 + a.move * math.sin(yaw0))
                mv_l1x = float(tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0])
                mv_n0, mv_b0 = LOWOBS['n'], LOWOBS['blocks']
                t_w = mono()
                while mono() - t_w < 3.0 and (mono() - t_w < 1.0 or LOWOBS['n'] - mv_n0 < LOWOBS_NEED):   # 가기 전 띠 깊이 쌓기(1 s, 모자라면 3 s까지)
                    spin(0.1); lowobs_tick()
                mv_pre = LOWOBS['n'] - mv_n0
                x, y, _ = pose()
                mv_hits0 = lowobs_band(LOWOBS['cnt'], x, y, mv_tgt, a.move, 0.0)
                RUNLOG.append(dict(move_cam=dict(frames_before=mv_pre, hits_before=len(mv_hits0), move_m=a.move,
                                                 band_half_w=round(FOOT[3] + LOWOBS_MARGIN, 3), wait_s=round(mono() - t_w, 1))))
                print(f'[이동 길] 손목 카메라 깊이 {mv_pre}장으로 앞 {a.move:.2f} m 띠(폭 ±{FOOT[3] + LOWOBS_MARGIN:.3f} m)를 봄 — 낮은 장애물 칸 {len(mv_hits0)}개'
                      f'(범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안은 카메라 사각)', flush=True)
                if mv_pre < LOWOBS_NEED:
                    print(f'[이동 길] 깊이 {mv_pre}장(< {LOWOBS_NEED})이라 길을 못 봄 → {a.move} m 전진 안 함(바퀴 0)'); return done(2)
                t0 = mono()
            while True:
                spin(0.05); check()
                x, y, _ = pose(); d = math.hypot(x - x0, y - y0)
                if d >= abs(a.move) - 0.005:
                    break
                if mv_cam:   # SEEN-MOVE-01: 남은 길 띠에 확인된 낮은 장애물 → 정지·대기(WAIT-POLICY, 지도 없음 → 우회 없음)
                    lowobs_tick()
                    x, y, _ = pose()
                    hits = lowobs_band(LOWOBS['cnt'], x, y, mv_tgt, abs(a.move) - d, 0.0)
                    if hits:
                        t_b = mono()
                        lowobs_blocked(hits, lambda: mv_tgt, -mv_l1x, '처음 보기 이동')
                        t0 += mono() - t_b   # 기다린 시간은 시간 초과에서 뺌
                        continue
                if mono() - t0 > abs(a.move) / 0.04 + 3:   # TIMEOUT-RC-01: 시간 초과는 따로 표시
"""
assert src.count(A) == 1, 'move 블록 못 찾음'
src = src.replace(A, B)
A2 = """            print(f'이동 끝: {got_m:.3f} m'); return done(0)
"""
B2 = """            if mv_cam:
                RUNLOG.append(dict(move_cam_end=dict(frames=LOWOBS['n'] - mv_n0, blocks=LOWOBS['blocks'] - mv_b0, got_m=round(got_m, 3))))
            print(f'이동 끝: {got_m:.3f} m'); return done(0)
"""
assert src.count(A2) == 1
src = src.replace(A2, B2)
Path(sys.argv[2]).write_text(src)
