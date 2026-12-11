# -*- coding: utf-8 -*-
"""SEARCH-DIR-01 시험(가짜, ROS·실물 없음). 복사 트리 tests/에서 python3 test_search_dir.py"""
import math
import re
from pathlib import Path
from collections import Counter

HERE = Path(__file__).resolve().parent
SS = (HERE.parent / 'pi' / 'search_spin.py').read_text()
src = (HERE / 'test_auto_teach.py').read_text().split('\n# 1) ')[0]
g = {'__file__': str(HERE / 'test_auto_teach.py'), '__name__': 'harness'}
exec(compile(src, 'test_auto_teach_harness', 'exec'), g)
run, kind, check, FAILS = g['run'], g['kind'], g['check'], g['FAILS']

# S1 search_spin: 옵션·기본 left, 회전 세 곳이 부호를 따름
check('S1 --search-dir 옵션 기본 left', re.search(r"'--search-dir', choices=\['left', 'right'\], default='left'", SS) is not None)
body = SS[SS.index('    def search_cont('):SS.index('    THIN = dict(')]
check('S1 send 부호', 'send(0, sgn * a.search_wz)' in body and 'send(0, a.search_wz)' not in body)
check('S1 guard 남은 각 부호', 'guard_turn(math.degrees(sgn * turn - tr.done()), tr.done())' in body)
check('S1 끝 조건은 abs(누적)', 'while abs(tr.done()) < turn' in body)
check('S1 RUNLOG search_dir', "search_dir=getattr(a, 'search_dir', 'left')" in body)

# S2 회전 흉내: right면 누적이 음수로 가고 남은 각이 0에 가까워짐(끝 조건·guard 같은 쪽)
for d, sg in (('left', 1), ('right', -1)):
    turn = math.radians(400); done = 0.0; wz = .3; rem = []
    while abs(done) < turn:
        rem.append(math.degrees(sg * turn - done)); done += sg * wz * 0.05
    check(f'S2 {d}: 끝 누적 부호', math.copysign(1, done) == sg and abs(math.degrees(done)) >= 400)
    check(f'S2 {d}: 남은 각 부호 고정·줄어듦', all(math.copysign(1, x) == sg for x in rem) and abs(rem[-1]) < abs(rem[0]))

# S3 auto_teach 기본 random: 찾기 호출 모두 --search-dir, 회차 안 세운/누운 같은 방향, 기록 row.search_dir
r = run([0, 0, 0] * 40, ['--episodes', '30', '--seed', '11'])
picks = [c for c in r['calls'] if kind(c) in ('pick', 'lpick', 'lying')]
dirs = [c['argv'][c['argv'].index('--search-dir') + 1] for c in picks if '--search-dir' in c['argv']]
check('S3 찾기 호출 모두 --search-dir', len(dirs) == len(picks) and len(picks) == 30, (len(dirs), len(picks)))
cnt = Counter(dirs)
check('S3 left·right 둘 다(30회)', cnt['left'] > 0 and cnt['right'] > 0, cnt)
check('S3 회차 기록 search_dir', [e.get('search_dir') for e in r['eps']] == dirs, [e.get('search_dir') for e in r['eps']][:5])
nd = [c for c in r['calls'] if kind(c) in ('back', 'turn') and '--search-dir' in c['argv']]
check('S3 뒤로·회전에는 안 붙음', not nd)

# S4 기존 뒤로·회전 난수 순서 그대로(같은 seed면 back_m·turn_deg가 패치 전과 같음): SDIR_RNG 따로
import random
rng = random.Random(11); exp = []
for ep in range(1, 30):
    exp.append((round(rng.uniform(.25, .5), 3), round(rng.uniform(30, 180) * rng.choice((-1, 1)), 1)))
got = [(e.get('back_m'), e.get('turn_deg')) for e in r['eps'][:29]]
check('S4 뒤로·회전 난수 순서 그대로', got == exp, (got[:3], exp[:3]))
tsign = Counter(math.copysign(1, t) for _, t in got)
check('S4 출발 회전 부호 양쪽', tsign[1] > 0 and tsign[-1] > 0, tsign)

# S5 고정 left/right
for d in ('left', 'right'):
    r = run([0, 0, 0] * 5, ['--episodes', '3', '--seed', '2', '--search-dir', d])
    ds = {c['argv'][c['argv'].index('--search-dir') + 1] for c in r['calls'] if kind(c) == 'pick'}
    check(f'S5 --search-dir {d} 고정', ds == {d}, ds)

# S6 누운 캔으로 이어질 때 같은 방향
r = run([3, 0, 0, 0] * 10, ['--episodes', '4', '--seed', '5'])
by_ep = {}
for c in r['calls']:
    if kind(c) in ('pick', 'lpick', 'lying'):
        by_ep.setdefault(c['argv'][c['argv'].index('--photo-dir') + 1], set()).add(c['argv'][c['argv'].index('--search-dir') + 1])
check('S6 한 회차 안 세운·누운 같은 방향', by_ep and all(len(v) == 1 for v in by_ep.values()), by_ep)

# S7 (Lv3 조건) 오른쪽 회전의 남은 각(음수)에서 guard_turn→sweep_gap이 오른쪽 궤적을 검사하는지:
#   팔 끝(앞 .35 m, 반지름 .04)이 도는 동안 오른쪽 옆(0, −.36) 라이다 점 → right는 Blocked, left는 안 막힘.
import textwrap
import numpy as np
def fn_src(name):
    i = SS.index(f'    def {name}('); j = SS.index('\n    def ', i + 10)
    k = SS.find('\n    class ', i + 10)
    j = min(j, k) if k > 0 else j
    return textwrap.dedent(SS[i:j])
class Blocked(Exception):
    pass
class NS:
    pass
env = dict(np=np, math=math, time=__import__('time'), FOOT=tuple(eval(re.search(r'^FOOT = (\([^)]*\))', SS, re.M).group(1))),
           CARRY=[0.0], GUARD_T=[0.0], Blocked=Blocked, stop=lambda: None,
           block_report=lambda *x, **k: {}, arm_xy=lambda: [(0.35, 0.0, 0.04)],
           scan_xy=lambda raw=False: (np.array([0.0]), np.array([-0.36])))
a_ns = NS(); a_ns.sweep_margin = 0.05; env['a'] = a_ns
exec(fn_src('sweep_gap'), env); exec(fn_src('guard_turn'), env)
turn = math.radians(400)
for d, sg in (('right', -1), ('left', 1)):
    done = sg * math.radians(310)          # 남은 90°
    remain = math.degrees(sg * turn - done)  # search_cont 식 그대로
    env['GUARD_T'][0] = 0.0
    try:
        env['guard_turn'](remain, done); blocked = False
    except Blocked:
        blocked = True
    g = env['sweep_gap'](remain)[0]
    check(f'S7 {d}: 남은 {remain:+.0f}° 오른쪽 점 → {"Blocked" if sg < 0 else "안 막힘"} (gap {g:.3f})', blocked == (sg < 0), (blocked, g))

print('ALL PASS' if not FAILS else f'FAIL {FAILS}')
raise SystemExit(1 if FAILS else 0)
