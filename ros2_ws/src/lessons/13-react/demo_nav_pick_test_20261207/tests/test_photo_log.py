#!/usr/bin/env python3
"""12-10 사용자 요청 '중간중간 로그처럼 사진' 가짜 시험(ROS·실물 없음, python3로 실행).
P1 search_spin에 사진 지점(start·binlook·suspect·found·reject·notfound·binseen·remeasure·finalmeasure·prepick·grasp·carry·carrywp·
   blocked·binalign·binputback·bindrop·binafter·end)이 모두 있다
P2 finally: RUNLOG를 먼저 쓰고 end 사진은 그 뒤(사진에서 멈춰도 기록은 남음, Lv3 K2 유지)
P3 search_cont: 한 바퀴 못 찾으면 바퀴마다 notfound 사진 1장
P4 wait_clear: 막힘 사진 blocked는 한 번 실행에 3장까지
P5 _Tee: 화면·파일 두 곳에 쓰고, 파일 쓰기 실패는 무시, fileno는 화면 것
P6 실제 프로세스: 시작 거부(--hold 범위 밖)도 reports/console_<run>.log에 남고 --no-console-log면 안 남음, --help는 파일 안 만듦
"""
import ast
import io
import math
import os
import shutil
import subprocess
import sys
import tempfile
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
PI = HERE.parents[1] / 'pi'
SRC = PI / 'search_spin.py'
REPO = HERE.parents[4]
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
CONST = {}
for n in tree.body:
    if isinstance(n, ast.Assign):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), {'math': math}, CONST)
        except Exception:
            pass
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


class Abort(Exception):
    pass


def ns(names, **env):
    g = dict(math=math, np=np, RUNLOG=[], Abort=Abort, print=lambda *x, **k: None, **CONST)
    g.update(env)
    for nm in names:
        for _k, _v in (('mono', lambda _e=g: _e['time'].monotonic()), ('guard_check', lambda: None), ('guard_tick', lambda: None), ('GATHER', [False]), ('LO_PTS', 250)):   # 12-10 16시 --guard·mono·확인 중 쉼
            g.setdefault(_k, _v)
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g


# P1
tags = set()
for node in ast.walk(main):
    if isinstance(node, ast.Call) and getattr(node.func, 'id', None) == 'save_photo' and node.args and isinstance(node.args[0], ast.Constant):
        tags.add(node.args[0].value)
want = {'start', 'binlook', 'suspect', 'found', 'reject', 'notfound', 'binseen', 'remeasure', 'finalmeasure', 'prepick', 'grasp',
        'carry', 'carrywp', 'blocked', 'binalign', 'binputback', 'bindrop', 'binafter', 'end'}
check('P1 사진 지점 모두 있음', want <= tags, sorted(want - tags))

# P2 finally 순서
fin = text[text.index('    finally:\n        try:\n            stop()'):]
i_write = fin.index("open(fn, 'w').write"); i_end = fin.index("save_photo('end'")
check('P2 RUNLOG 먼저 쓰고 end 사진은 그 뒤', i_write < i_end)
check('P2 RUNLOG 이름은 run id(pick_<run>.json)·console_log 칸', "f'pick_{RUN_ID[0]}.json'" in fin and 'console_log=CONSOLE[0]' in fin)

# P3 notfound per round
clock = [0.0]; yaw = [0.0]; wz = [0.0]


def spin(dt):
    clock[0] += dt; yaw[0] = math.remainder(yaw[0] + wz[0] * dt, 2 * math.pi)


PH = []
g = ns(['search_cont', 'Turn'], time=types.SimpleNamespace(monotonic=lambda: clock[0]), spin=spin,
       send=lambda v, w: wz.__setitem__(0, w), stop=lambda: wz.__setitem__(0, 0.0), pose=lambda: (0.0, 0.0, yaw[0]),
       check=lambda: None, guard_turn=lambda r, d: None, with_limits=lambda k, fn: fn(), one_frame=lambda last: (dict(candidates=[], cam_xy=(0, 0)), 1),
       confirm=lambda kind, **k: (None, 'x', []), forward=lambda d: True, front=lambda: 2.0,
       relocate=lambda d: True,
       save_photo=lambda tag, kind='item', extra=None: PH.append((tag, kind, extra)), target_of=lambda r: None,
       a=types.SimpleNamespace(rounds=2, search_wz=0.15, fwd=0.3, search_turn_deg=CONST['SEARCH_TURN_DEG']))
r = g['search_cont']('bin')
nf = [p for p in PH if p[0] == 'notfound']
check('P3 두 바퀴 못 찾음 → notfound 사진 2장(수거함, 바퀴 번호·odom)', r is None and len(nf) == 2 and nf[0][1] == 'bin'
      and nf[1][2]['round'] == 2 and nf[0][2]['odom_turn_deg'] >= 400, [(p[0], p[2]) for p in nf])

# P4 blocked ≤ 3
PH.clear()
g = ns(['wait_clear'], stop=lambda: None, spin=lambda t: None, check_wheels=lambda: None, carry_watch=lambda: None, front=lambda: 0.2,
       corridor_hits=lambda *_a: 4, time=types.SimpleNamespace(monotonic=lambda: 0.0), a=types.SimpleNamespace(bin_wait=0.0), BLOCK_N=[0],
       save_photo=lambda tag, kind='item', extra=None: PH.append(tag))
for _ in range(5):
    try:
        g['wait_clear']('막힘')
    except Abort:
        pass
check('P4 막힘 사진은 한 번 실행에 3장까지', PH == ['blocked'] * 3, PH)

# P5 _Tee
cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == '_Tee')
tg = {}
exec(compile(ast.Module([cls], []), str(SRC), 'exec'), tg)
scr, fh = io.StringIO(), io.StringIO()
t = tg['_Tee'](scr, fh)
print('가', 1, file=t); t.flush()
check('P5 화면·파일 두 곳에 같은 글', scr.getvalue() == fh.getvalue() == '가 1\n', (scr.getvalue(), fh.getvalue()))


class Bad:
    def write(self, s):
        raise OSError('disk')

    def flush(self):
        raise OSError('disk')


scr2 = io.StringIO()
t2 = tg['_Tee'](scr2, Bad())
t2.write('나\n'); t2.flush()
check('P5 파일 쓰기 실패는 무시(화면은 계속)', scr2.getvalue() == '나\n')


class Scr(io.StringIO):
    def fileno(self):
        return 77


check('P5 fileno는 화면 것', tg['_Tee'](Scr(), io.StringIO()).fileno() == 77)

# P6 실제 프로세스(HOME 모의, v13l 모듈은 d8ca79a9 사본)
tmp = Path(tempfile.mkdtemp(prefix='photo_log_'))
try:
    rt = tmp / 'p3_capture_runtime_v13l'; rt.mkdir()
    for f in ('orbit_auto_roi.py', 'orbit_simple_ctl.py', 'orbit_simple_v2.py'):
        shutil.copy(REPO / 'artifacts' / 'camera_c2' / 'before_src' / f, rt / f)
    env = dict(os.environ, HOME=str(tmp))
    rep = tmp / 'p3_demo_search' / 'reports'

    def run(*args):
        return subprocess.run([sys.executable, '-B', str(SRC), *args], env=env, capture_output=True, text=True, timeout=60)

    p = run('--help')
    check('P6 --help는 화면 글 파일을 만들지 않음', p.returncode == 0 and not list(rep.glob('console_*.log')) if rep.exists() else p.returncode == 0)
    p = run('--hold', '--hold-max', '5')
    logs = sorted(rep.glob('console_*.log'))
    body = logs[-1].read_text() if logs else ''
    check('P6 시작 거부(종료 2)도 console_<run>.log에 남음(argv·거부 문구)', p.returncode == 2 and len(logs) == 1
          and '--hold-max 10..120' in body and 'argv: --hold --hold-max 5' in body and '--hold-max 10..120' in p.stdout, (p.returncode, body[-200:]))
    p = run('--hold', '--hold-max', '5', '--no-console-log')
    check('P6 --no-console-log면 파일 안 늘어남', p.returncode == 2 and len(list(rep.glob('console_*.log'))) == 1)
finally:
    shutil.rmtree(tmp, ignore_errors=True)

print(f'\n{"FAIL " + str(len(FAILS)) if FAILS else "모두 통과"}')
sys.exit(1 if FAILS else 0)
