#!/usr/bin/env python3
"""12-10 밤 사용자 결정 --no-battery-check(펴기 unfold_only.sh만) 가짜 시험. 대상 파일을 인자로.
    python3 test_smooth_no_battery_check.py <smooth_arm_move.py>
"""
import os, sys
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import test_smooth_grip_ends as G    # noqa: E402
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

check('기본: 검사 켜짐', S.BATTERY_CHECK is True)
r = run_at(1143); check('검사 켜짐: 11.43 V 거부·쓰기 0', r[0].startswith('Refused') and not [w for w in r[1].writes if w[0] in (216, 220, 221)], r[0][:60])
S.BATTERY_CHECK = False
r = run_at(1143); check('검사 끔: 11.43 V → 진행·기록 battery_check_off', r[0] == 'ok' and 'battery_check_off' in r[2], r[0][:80])
r = run_at(0); check('검사 끔: 전압 못 읽음(0) → 진행(기록만)', r[0] == 'ok' and 'battery_check_off' in r[2], r[0][:80])
S.BATTERY_CHECK = True
try:
    S.main(['--to', 'front', '--no-battery-check']); res = 'no exit'
except SystemExit as e:
    res = str(e)
check('--no-battery-check 받음 → BATTERY_CHECK False(뒤 PC 검사에서 멈춤)', S.BATTERY_CHECK is False, res[:70])
S.BATTERY_CHECK = True
try:
    S.main(['--to', 'front']); res = 'no exit'
except SystemExit as e:
    res = str(e)
check('옵션 없으면 BATTERY_CHECK True 그대로', S.BATTERY_CHECK is True, res[:70])
src = open(S.__file__).read()
check('이동 중 hold는 BATTERY_CHECK일 때만', "if v < V_MIN_RUN and BATTERY_CHECK:" in src)
sh = open(os.path.join(os.path.dirname(os.path.abspath(S.__file__)), 'unfold_only.sh')).read()
check('unfold_only.sh만 --no-battery-check 넘김(--to front)', '--to front --no-battery-check' in sh)
print(f'{ok}/{n} passed', S.__file__)
sys.exit(0 if ok == n else 1)
