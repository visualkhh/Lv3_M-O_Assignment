#!/usr/bin/env python3
"""MISSION-RUN-V1 시험(ROS·ssh·Pi 없음): 가짜 runner로 종료 코드 정책·순서·정지·dry를 확인한다."""
import ast
import contextlib
import io
from pathlib import Path
import re
import sys

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import mission_run as M  # noqa: E402

FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


def fake(codes):
    calls = []

    def run(cmd):
        calls.append(cmd)
        rc = codes[len(calls) - 1]
        if rc == 'KI':
            raise KeyboardInterrupt
        return rc
    return run, calls


ALL3 = M.parse_items('coke250,pokeball_soda220_label:standing,chocoemong190_choco')
logs = []
run, calls = fake([0, 0, 0])
s = M.run_mission(ALL3, run, logs.append, max_items=3)
check('세 물품 모두 0 → 셋 다 넣음, 순서 유지', s['placed'] == ['coke250', 'pokeball_soda220_label', 'chocoemong190_choco']
      and len(calls) == 3 and s['stopped'] is None)
check('각 실행은 --pick --bin --bin-max-carry 1.5, 세움', all('--pick --item' in c and '--orientation standing --bin --bin-max-carry 1.5' in c for c in calls))
check('기록: start/end 3쌍 + summary', [r['event'] for r in logs] == ['start', 'end'] * 3 + ['summary'])

for rc in (3, 8, 14):
    run, calls = fake([rc, 0, 0])
    s = M.run_mission(ALL3, run, lambda r: None, max_items=3)
    check(f'종료 {rc} → 그 물품 건너뛰고 다음 계속', s['skipped'] == ['coke250'] and len(calls) == 3 and not s['stopped'])

for rc in (2, 4, 5, 6, 7, 9, 11, 12, 13, 130, 255, 1, 99):
    run, calls = fake([0, rc, 0])
    s = M.run_mission(ALL3, run, lambda r: None, max_items=3)
    check(f'종료 {rc} → 미션 정지, 남은 물품 실행 안 함', len(calls) == 2 and s['not_run'] == ['chocoemong190_choco']
          and s['stopped'] and s['stopped'].startswith(f'종료 {rc}'))

run, calls = fake([0, 'KI', 0])
s = M.run_mission(ALL3, run, lambda r: None, max_items=3)
check('Ctrl+C(KeyboardInterrupt) → 130 정지', len(calls) == 2 and s['stopped'].startswith('종료 130'))

mix = M.parse_items('coke250:lying,chocoemong190_choco:standing')
run, calls = fake([0])
s = M.run_mission(mix, run, lambda r: None, max_items=2)
check('누운 물품은 실행 안 함(세운 물품만 승인)', s['refused'] == ['coke250'] and len(calls) == 1 and 'chocoemong190_choco' in calls[0])

for bad in ('sprite:standing', 'coke250:sideways', '', 'coke250,coke250'):
    try:
        M.parse_items(bad)
        check(f'잘못된 목록 거부 {bad!r}', False)
    except ValueError:
        check(f'잘못된 목록 거부 {bad!r}', True)
for mc in (0.1, 5.0):
    try:
        M.pi_command('coke250', 'standing', mc)
        check(f'--bin-max-carry {mc} 거부', False)
    except ValueError:
        check(f'--bin-max-carry {mc} 거부', True)

buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', 'coke250,chocoemong190_choco:lying'])
out = buf.getvalue()
check('dry 기본: 실행 없이 명령만 출력, 누운 것은 명령 없음', rc == 0 and '"cmd": null' in out and 'dry' in out
      and not M.OUT_ROOT.joinpath('should_not_exist').exists())

src = (HERE / 'mission_run.py').read_text()
tree = ast.parse(src)
names = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name)} | {n.attr for n in ast.walk(tree) if isinstance(n, ast.Attribute)}
check('ROS·/cmd_vel·/robot_task 발행 코드 없음', not ({'rclpy', 'create_publisher'} & names)
      and '/cmd_vel' not in src.split('"""', 2)[2] and '/robot_task' not in src.split('"""', 2)[2])
check('pkill·killall 없음', not re.search(r'pkill|killall', src))
check('정책 표가 search_spin 문서의 정지 코드 4·11·12·13을 정지로 둠', all(M.classify(c)[0] == 'stop' for c in (4, 11, 12, 13)))
# --- Lv3 M1·M3·M4 (12-10) ---
try:
    M.run_mission(M.parse_items('coke250,chocoemong190_choco'), fake([0, 0])[0], lambda r: None)
    check('M3: 기본 물품 1개 초과 거부', False)
except ValueError:
    check('M3: 기본 물품 1개 초과 거부', True)
buf = io.StringIO()
with contextlib.redirect_stdout(buf):
    rc = M.main(['--items', 'coke250,chocoemong190_choco', '--run'])
check('M3: --run 물품 2개 → 실행 안 함(종료 2)', rc == 2 and 'B2b' in buf.getvalue())
GOOD = '\n'.join(f'{v}  {k}' for k, v in M.APPROVED_PI_SHA.items())
BAD = GOOD.replace(M.APPROVED_PI_SHA['search_spin.py'], 'd02538fa' + '0' * 56)
reads = []


def reader(out):
    def r():
        reads.append(1)
        if isinstance(out, Exception):
            raise out
        return out
    return r


run, calls = fake([0])
s = M.run_mission(M.parse_items('coke250'), run, lambda r: None, sha_reader=reader(GOOD))
check('M1: Pi SHA 일치 → 실행', len(calls) == 1 and s['placed'] == ['coke250'] and reads)
for name, out in (('불일치(옛 d02538fa)', BAD), ('읽기 실패', RuntimeError('ssh exit 255')), ('빈 출력', '')):
    run, calls = fake([0])
    s = M.run_mission(M.parse_items('coke250'), run, lambda r: None, sha_reader=reader(out))
    check(f'M1: Pi SHA {name} → 실행 안 함·정지', not calls and s['not_run'] == ['coke250'] and 'Pi SHA' in s['stopped'], s['stopped'])
reads.clear()
run, calls = fake([3, 0])
s = M.run_mission(ALL3[:2], run, lambda r: None, sha_reader=reader(GOOD), max_items=2)
check('M1: 매 물품 전에 SHA 대조', len(reads) == 2 and len(calls) == 2)
run, calls = fake([255])
s = M.run_mission(M.parse_items('coke250'), run, lambda r: None)
check('255 → 로봇 상태 모름(unknown)·정지', s['unknown_robot_state'] == ['coke250'] and '사람 확인' in s['stopped'])
check('M4: 9는 정지(잡음 판정 근거 없음)', M.classify(9)[0] == 'stop' and '그리퍼에 물품' in M.classify(9)[1])
check('승인 SHA 상수 = 현재 PC search_spin·표', M.APPROVED_PI_SHA['search_spin.py'].startswith('42d53743')
      and M.APPROVED_PI_SHA['gripper_tip_table_v1.json'].startswith('8a361a05'))
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
raise SystemExit(1 if FAILS else 0)
