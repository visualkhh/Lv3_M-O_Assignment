"""TIMEOUT-RC-01 패치(12-11 「VLA 261210 1」): search_spin --turn·--move가 시간 초과로 끝나도 종료 0을 내던 결함.
「VLA 261210 4」가 넘김(Lv3 MISSION-RUN-V2 Q4b (c) 판정: "시간 초과인데도 종료 0은 search_spin 결함 → 담당 세션이 0 아닌 값으로").
- rotate(): 시간 초과로 끝났으면 ROT_TO[0] = True·RUNLOG rotate_timeout(명령·돈 각·초). 돌려주는 값·멈춤 기준·다른 호출(--bin 회전 등)
  동작은 그대로(기록만 더함).
- --turn: ROT_TO면 종료 10(새 번호 — 0·2~9·11~14·130은 이미 씀), 아니면 지금처럼 0.
- --move: 시간 초과로 끝났으면 RUNLOG move_timeout·종료 10. 그리고 같은 블록의 앞 막힘 거부가 `return 5`로 RUNLOG에 종료 코드를
  안 남기던 것을 `return done(5)`로(Lv3 K2 '어떤 종료든 RUNLOG에 종료 코드'; 코드 값 5는 그대로).
사용: python3 patch_timeout_rc.py <search_spin.py>"""
import sys
from pathlib import Path

p = Path(sys.argv[1])
s = p.read_text()


def rep(old, new):
    global s
    n = s.count(old)
    assert n == 1, f'기준 줄 {n}번: {old[:70]!r}'
    s = s.replace(old, new)


rep("    def rotate(deg):\n",
    "    ROT_TO = [False]   # TIMEOUT-RC-01: 마지막 rotate()가 시간 초과로 끝났나(명령 각을 .03 rad 안으로 못 채움)\n\n"
    "    def rotate(deg):\n")
rep("        tr = Turn()\n        t0 = mono()\n",
    "        tr = Turn()\n        ROT_TO[0] = False\n        t0 = mono()\n")
rep("""            if abs(goal - done) < 0.03 or mono() - t0 > abs(deg) / math.degrees(wz) * 2.5 + 2:
                break
""", """            if abs(goal - done) < 0.03:
                break
            if mono() - t0 > abs(deg) / math.degrees(wz) * 2.5 + 2:   # TIMEOUT-RC-01: 시간 초과는 따로 표시(돌려주는 값·멈춤은 그대로)
                ROT_TO[0] = True
                RUNLOG.append(dict(rotate_timeout=dict(cmd_deg=round(deg, 1), done_deg=round(math.degrees(done), 1), s=round(mono() - t0, 1))))
                break
""")
rep("""            got = rotate(a.turn)
            print(f'회전 끝: {got:.1f}° (명령 {a.turn:+.0f}°)'); return done(0)
""", """            got = rotate(a.turn)
            if ROT_TO[0]:   # TIMEOUT-RC-01(Lv3 MISSION-RUN-V2 Q4b (c)): 시간 안에 명령 각을 못 채움 → 0 아님
                print(f'회전 시간 초과: {got:.1f}° (명령 {a.turn:+.0f}°) → 종료 코드 10'); return done(10)
            print(f'회전 끝: {got:.1f}° (명령 {a.turn:+.0f}°)'); return done(0)
""")
rep("print(f'앞 {front():.2f} m라 {a.move} m 전진 안 함(Pi는 .30 m 미만이면 막음)'); return 5\n",
    "print(f'앞 {front():.2f} m라 {a.move} m 전진 안 함(Pi는 .30 m 미만이면 막음)'); return done(5)   # TIMEOUT-RC-01: K2 종료 코드 기록\n")
rep("""            x0, y0, _ = pose(); t0 = mono()
            while True:
                spin(0.05); check()
                x, y, _ = pose(); d = math.hypot(x - x0, y - y0)
                if d >= abs(a.move) - 0.005 or mono() - t0 > abs(a.move) / 0.04 + 3:
                    break
""", """            x0, y0, _ = pose(); t0 = mono(); mv_to = False
            while True:
                spin(0.05); check()
                x, y, _ = pose(); d = math.hypot(x - x0, y - y0)
                if d >= abs(a.move) - 0.005:
                    break
                if mono() - t0 > abs(a.move) / 0.04 + 3:   # TIMEOUT-RC-01: 시간 초과는 따로 표시
                    mv_to = True
                    RUNLOG.append(dict(move_timeout=dict(cmd_m=a.move, done_m=round(d, 3), s=round(mono() - t0, 1))))
                    break
""")
rep("""            x, y, _ = pose(); print(f'이동 끝: {math.hypot(x - x0, y - y0):.3f} m'); return done(0)
""", """            x, y, _ = pose(); got_m = math.hypot(x - x0, y - y0)
            if mv_to:   # TIMEOUT-RC-01(Lv3 MISSION-RUN-V2 Q4b (c))
                print(f'이동 시간 초과: {got_m:.3f} m (명령 {a.move} m) → 종료 코드 10'); return done(10)
            print(f'이동 끝: {got_m:.3f} m'); return done(0)
""")
p.write_text(s)
print('patched', p)
