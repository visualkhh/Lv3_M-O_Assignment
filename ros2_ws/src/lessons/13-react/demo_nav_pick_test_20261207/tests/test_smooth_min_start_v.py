#!/usr/bin/env python3
"""12-10 사용자 결정 --min-start-v(시작 전압 하한을 사람이 낮춤, 11.5 미만 불가) 가짜 시험. 대상 파일을 인자로.
    python3 test_smooth_min_start_v.py <smooth_arm_move.py>
"""
import importlib.util, os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_smooth_grip_ends as G    # noqa: E402  (같은 가짜 Bus·정면 자세; 인자로 같은 파일을 받는다)
S = G.S
ok = 0; n = 0
def check(name, cond, info=''):
    global ok, n
    n += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)

def run_at(raw):
    b = G.Bus(2483); b.reg[42] = raw; ev = []
    try:
        S.run(S.Arm(b, G.R, lambda k, **kw: ev.append(k)), G.R, G.off, [0.0, -0.27303, 1.10982, -0.80752], 12, 4, 900,
              lambda k, **kw: ev.append(k), 'sequential'); return 'ok', b, ev
    except Exception as e:  # noqa: BLE001
        return f'{type(e).__name__}: {e}', b, ev

saved = S.V_MIN_START
r = run_at(1178); check('default 12.0: 11.78 V refused, no write', r[0].startswith('Refused') and not [w for w in r[1].writes if w[0] in (216, 220, 221)], r[0][:60])
S.V_MIN_START = 11.7
r = run_at(1178); check('lowered 11.7: 11.78 V -> runs, gripper opened, no arm commit', r[0] == 'ok' and r[1].pos[4] == 2439 and 'gripper_opened_to_safe' in r[2]
                        and not [w for w in r[1].writes if w[0] == 220], r[0])
r = run_at(1165); check('lowered 11.7: 11.65 V still refused', r[0].startswith('Refused'), r[0][:60])
S.V_MIN_START = saved
for v, want in (('11.4', 'min-start-v'), ('12.1', 'min-start-v')):
    try:
        S.main(['--to', 'front', '--min-start-v', v]); res = 'no exit'
    except SystemExit as e:
        res = str(e)
    S.V_MIN_START = saved
    check(f'--min-start-v {v} rejected before any Pi access', want in res, res[:60])
try:
    S.main(['--to', 'front', '--min-start-v', '11.7']); res = 'no exit'
except SystemExit as e:
    res = str(e)
check('--min-start-v 11.7 accepted (then stops at a later PC-side check)', 'min-start-v' not in res and S.V_MIN_START == 11.7, res[:70])
S.V_MIN_START = saved
check('V_MIN_RUN 11.5 unchanged', S.V_MIN_RUN == 11.5)
print(f'{ok}/{n} passed', S.__file__)
sys.exit(0 if ok == n else 1)
