#!/usr/bin/env python3
"""12-10 smooth 그리퍼 양 끝 처리 가짜 시험(실물 12:07: 닫힘 끝 2483 tick = -.01001 → launch 활성화 거부).
대상 파일을 인자로 받는다(PC lessons 67c3db4f / Pi 설치 후보 hotfix 63bd2844). 정면 자세에서 --to front(동작 0) 한 번 = grip_inside만.
    python3 test_smooth_grip_ends.py <smooth_arm_move.py>
"""
import importlib.util, os, sys, time, types
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
spec = importlib.util.spec_from_file_location('smooth_under_test', sys.argv[1]); S = importlib.util.module_from_spec(spec); spec.loader.exec_module(S)
R = types.SimpleNamespace(GOAL=(200, 204, 208, 212, 216), PRESENT=(224, 228, 232, 236, 240), CURRENT=(264, 266, 268, 270),
                          ACC=(284, 288, 292, 296), VEL=(308, 312, 316, 320), SENTINEL=tuple(0x7FFFFF00 + i for i in range(5)),
                          WINDOW_S=.35, PROFILE_SENTINEL=0x7FFFFE00, ID=200)
class Fault(Exception): pass
R.Fault = R.CommFault = Fault
off = [.7563, .0245, .6243, .0276]
FRONT = [S.to_tick(q, o) for q, o in zip([0.0, -0.27303, 1.10982, -0.80752], off)]

class Bus:
    """팔 4관절은 정지(정면), 그리퍼는 221 커밋 때 목표로 감(stuck이면 안 감). 222 = 메일박스에 실제 목표 5개."""
    def __init__(s, grip, stuck=False):
        s.reg = {14: 0, 16: 1, 199: 1, 15: 0, 19: 0, 42: 1240}
        s.pos = list(FRONT) + [grip]; s.goal = list(s.pos); s.mail = list(s.pos); s.stuck = stuck; s.writes = []
    def read(s, a, n):
        if a in R.PRESENT: return int(s.pos[R.PRESENT.index(a)])
        if a in R.CURRENT: return 30
        if a in R.GOAL: return s.mail[R.GOAL.index(a)]
        if a == 15: return 1 if time.monotonic() - getattr(s, 'hbt', -9) < .5 else 0
        return s.reg.get(a, 0)
    def write(s, a, n, v):
        s.writes.append((a, v))
        if a in R.GOAL: s.mail[R.GOAL.index(a)] = v
        elif a == 221:
            s.goal[4] = s.mail[4]
            if not s.stuck: s.pos[4] = s.goal[4]
        elif a == 220: s.goal[:4] = s.mail[:4]
        elif a == 222: s.mail = list(s.goal)
        elif a == 19: s.reg[19] = v; s.hbt = time.monotonic()

def case(grip, stuck=False):
    b = Bus(grip, stuck); ev = []
    log = lambda k, **kw: ev.append(dict(kind=k, **kw))
    try:
        S.run(S.Arm(b, R, log), R, off, [0.0, -0.27303, 1.10982, -0.80752], 12, 4, 900, log, 'sequential'); res = 'ok'
    except Exception as e:  # noqa: BLE001
        res = f'{type(e).__name__}: {e}'
    grip_w = [v for a, v in b.writes if a == 216 and v < 0x7FFFFE00]
    return res, b.pos[4], grip_w, [e['kind'] for e in ev], [w for w in b.writes if w[0] in (200, 204, 208, 212, 220)]

def main():
    ok = 0; tests = []
    def check(name, cond, info):
        nonlocal ok
        tests.append(name); ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)

    r = case(2483)                                                     # 실물 12:07: 닫힘 끝
    check('closed end 2483 (-.01001) -> -.009', r[0] == 'ok' and r[1] == S.grip_tick(-0.009) == 2439 and 'gripper_opened_to_safe' in r[3]
          and 'already_at_target' in r[3] and not [w for w in r[4] if w[0] == 220], r[:4])
    r = case(2461)                                                     # -.009504: 경계 바로 밖
    check('closed side 2461 (-.009504) -> -.009', r[0] == 'ok' and r[1] == 2439, r[:3])
    r = case(2460)                                                     # -.009481: 경계 안 → 쓰기 0
    check('closed side 2460 (-.009481) inside -> no gripper write', r[0] == 'ok' and r[1] == 2460 and r[2] == [], r[:3])
    r = case(S.grip_tick(0.019))                                       # 12-08 열림 끝(기존 동작 유지)
    check('open end .019 -> .018 (unchanged)', r[0] == 'ok' and r[1] == S.grip_tick(0.018) and 'gripper_closed_to_safe' in r[3], r[:4])
    r = case(S.grip_tick(0.0))
    check('middle 0 -> no gripper write', r[0] == 'ok' and r[2] == [], r[:3])
    r = case(2483, stuck=True)                                         # 그리퍼가 안 움직이면 Fault(팔 쓰기 0)
    check('closed end stuck -> Fault, no arm commit', r[0].startswith('Fault') and 'did not reach' in r[0] and not [w for w in r[4] if w[0] == 220], r[:3])
    print(f'{ok}/{len(tests)} passed', S.__file__)
    sys.exit(0 if ok == len(tests) else 1)


if __name__ == '__main__':
    main()
