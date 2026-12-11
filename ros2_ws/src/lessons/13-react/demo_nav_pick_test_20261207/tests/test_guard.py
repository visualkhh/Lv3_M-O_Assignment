# -*- coding: utf-8 -*-
"""12-10 16시 시험(ROS·실물 없음): 자동 교사 안전 장치 --guard(처음 보는 가까운 물체 → 바퀴 정지, 몇 초 안에 비키면 계속)·
멈춘 시간을 뺀 mono()·후진 뒤 띠 검사·확인 3장·정지 확인 중 LO/본 바닥 쉼.  python3 tests/test_guard.py"""
import ast
import sys
import types
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
import nav_seen as NS   # noqa: E402

SRC = HERE.parent / 'pi' / 'search_spin.py'
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, ast.FunctionDef)}
FAILS = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name, info if not ok else '')
    if not ok:
        FAILS.append(name)


# ---------------- GuardMap(순수)
LID = (-0.024, 0.0)
wall = np.c_[np.full(60, 1.0), np.linspace(-0.6, 0.6, 60)]          # 앞 1 m 벽(먼 점)
near_obj = np.c_[np.full(8, 0.30), np.linspace(-0.04, 0.04, 8)]     # 앞 .30 m 가까운 물체
g = NS.GuardMap(r=0.45, learn_s=1.0, dwell=2.0)
n0 = g.update(np.r_[wall, near_obj], NS.se2(0, 0, 0), LID, 0.0)
n1 = g.update(np.r_[wall, near_obj], NS.se2(0, 0, 0), LID, 0.5)
check('시작 1 s 안(정지): 가까운 것도 처음부터 있던 것으로 배움 → 0', n0 == 0 and n1 == 0, (n0, n1))
n2 = g.update(np.r_[wall, near_obj], NS.se2(0, 0, 0), LID, 2.0)
check('시작 때 있던 가까운 물체는 그 뒤에도 0', n2 == 0, n2)
person = np.c_[np.full(6, 0.30), np.linspace(0.10, 0.20, 6)]       # 라이다에서 .34~.38 m
n3 = g.update(np.r_[wall, person], NS.se2(0, 0, 0), LID, 2.5)
check('시작 뒤 .45 m 안에 새로 나타난 점 6개 → 6', n3 == 6, n3)
n4 = g.update(np.r_[wall, person], NS.se2(0, 0, 0), LID, 6.0)
check('가까운 점은 오래 있어도 배우지 않음(그대로 6)', n4 == 6, n4)
# 걸어오는 사람: 먼 곳에서 칸을 바꾸며 다가옴(한 scan .10 m) → 안 배워짐 → 가까이 오면 잡힘
gw = NS.GuardMap(r=0.45, learn_s=1.0, dwell=2.0)
gw.update(wall, NS.se2(0, 0, 0), LID, 0.0)
leg = np.c_[np.zeros(4), np.linspace(-0.04, 0.04, 4)]
hits = []
for i, x in enumerate(np.arange(0.95, 0.25, -0.05)):   # .05 m/scan(느리게, 칸 하나씩)
    hits.append(gw.update(np.r_[wall, leg + [x, 0.0]], NS.se2(0, 0, 0), LID, 1.5 + 0.2 * i))
check('천천히(.05 m/scan) 걸어와도 .45 m 안에 들면 잡힘(먼 곳에서 칸이 dwell 못 채움)', max(hits[-4:]) >= 3, hits)
gs = NS.GuardMap(r=0.45, learn_s=1.0, dwell=2.0)
gs.update(wall, NS.se2(0, 0, 0), LID, 0.0)
for i in range(15):   # .60 m에 3 s 서 있음 → 배움
    gs.update(np.r_[wall, leg + [0.60, 0]], NS.se2(0, 0, 0), LID, 1.5 + 0.2 * i)
n_s = gs.update(np.r_[wall, leg + [0.35, 0]], NS.se2(0, 0, 0), LID, 5.0)
check('멀리 서 있던 사람이 다가오면(새 칸) 잡힘', n_s >= 3, n_s)
# 멀리서 오래 본 벽은 다가가도 원래 있던 것
gm = NS.GuardMap(r=0.45, learn_s=1.0, dwell=2.0)
gm.update(np.r_[wall, near_obj], NS.se2(0, 0, 0), LID, 0.0)
for i in range(15):
    gm.update(wall, NS.se2(0, 0, 0), LID, 1.5 + 0.2 * i)
n5 = gm.update(wall - [0.70, 0], NS.se2(0.70, 0, 0), LID, 5.0)
check('멀리서(1 m) 본 벽에 다가가 .30 m가 돼도 0', n5 == 0, n5)
g2 = NS.GuardMap(r=0.45, learn_s=1.0)
g2.update(wall, NS.se2(0, 0, 0), LID, 0.0)
g2.drift(NS.se2(0.10, 0.0, 0.0))
n6 = g2.update(wall - [0.70, 0] + [0.10, 0], NS.se2(0.70, 0, 0), LID, 5.0)   # odom 어긋남 .10을 LO가 고친 뒤
check('drift(G): 배운 칸을 고친 자리로 옮김', n6 == 0 and len(g2.K) > 0, n6)
g3 = NS.GuardMap(r=0.45, learn_s=1.0)
g3.update(wall, NS.se2(0, 0, 0), LID, 0.0)
n7 = g3.update(wall - [0.70, 0] + [0.10, 0], NS.se2(0.70, 0, 0), LID, 5.0)
check('drift 없으면 .10 어긋난 벽은 처음 보는 점(±7.5 cm 넘음)', n7 > 0, n7)

# ---------------- search_spin glue: guard_check·mono
for nm in ('guard_tick', 'guard_check', 'mono', 'gather', 'seen_add'):
    check(f'search_spin에 {nm}', nm in NESTED)


class Clock:
    def __init__(self):
        self.t = 100.0

    def monotonic(self):
        return self.t


class Abort(Exception):
    pass


def make_env(n_seq, moving=True, streak=2, map_on=True, wait=5.0, clear=1.0, stale_at=None):
    clk = Clock()
    log = dict(stop=0, photos=[], seq=list(n_seq))
    S = dict(t=dict(odom=clk.t, js=clk.t, scan=clk.t))
    GUARD = dict(map=object() if map_on else None, n=0, streak=streak, last_scan=None, paused_s=0.0,
                 last_move_t=clk.t - (0.1 if moving else 5.0), pausing=False, n_pause=0)

    def spin(sec):
        clk.t += sec
        for k in S['t']:
            if stale_at is None or clk.t - 100.0 < stale_at:
                S['t'][k] = clk.t
        if log['seq']:
            GUARD['n'] = log['seq'].pop(0)

    def stop():
        log['stop'] += 1

    env = dict(time=clk, GUARD=GUARD, S=S, spin=spin, stop=stop, Abort=Abort, RUNLOG=[], print=lambda *a, **k: None,
               save_photo=lambda tag, kind='item', extra=None: log['photos'].append(tag),
               a=types.SimpleNamespace(guard_r=0.45, guard_wait=wait, guard_clear=clear))
    for nm in ('guard_check', 'mono'):
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), env)
    return env, log, clk


# 1) 사람이 2 s 있다가 비킴 → 정지·사진·기다림·계속, 멈춘 시간은 mono에서 빠짐
env, log, clk = make_env([6] * 40 + [0] * 100)
m0 = env['mono']()
env['guard_check']()
G = env['GUARD']
row = env['RUNLOG'][-1]['guard']
check('비킴: 바퀴 정지·guard 사진·RUNLOG cleared', log['stop'] == 1 and log['photos'] == ['guard'] and row['cleared'], (log, row))
check('비킴: 2 s 사람 + 1 s 빔 ≈ 3 s 멈춤, mono는 그만큼 안 흐름', 2.9 <= G['paused_s'] <= 3.2 and abs(env['mono']() - m0) < 1e-9,
      (G['paused_s'], env['mono']() - m0))
check('비킴: pausing 풀림·streak 0·n_pause 1', not G['pausing'] and G['streak'] == 0 and G['n_pause'] == 1)
# 2) 안 비킴 → Abort(바퀴 정지 상태)
env, log, clk = make_env([5] * 400)
try:
    env['guard_check']()
    ok = False
except Abort as e:
    ok = '안 비킴' in str(e)
check('5 s 동안 안 비킴 → Abort(정지)·RUNLOG cleared False', ok and log['stop'] == 1 and not env['RUNLOG'][-1]['guard']['cleared'])
check('Abort 뒤 pausing 풀림', not env['GUARD']['pausing'])
# 3) 비켰다 다시 나타남(빈 시간 .5 s < 1 s) → 계속 기다림 → 비고 1 s 지나야 계속
env, log, clk = make_env([4] * 10 + [0] * 10 + [4] * 10 + [0] * 40)
env['guard_check']()
check('잠깐 빈 것(.5 s)은 계속 기다림 → 마지막 빈 1 s 뒤 계속', 2.4 <= env['GUARD']['paused_s'] <= 2.7, env['GUARD']['paused_s'])
# 4) 바퀴가 안 움직이면(팔 동작 중 등) 멈추지 않음
env, log, clk = make_env([6] * 10, moving=False)
env['guard_check']()
check('바퀴 정지 중(마지막 명령 .5 s 넘음) → 멈추지 않음', log['stop'] == 0 and env['GUARD']['paused_s'] == 0)
# 5) 한 scan만(streak 1) → 멈추지 않음, --guard 없음 → 멈추지 않음
env, log, clk = make_env([6] * 10, streak=1)
env['guard_check']()
check('한 scan만 보임(streak 1) → 멈추지 않음', log['stop'] == 0)
env, log, clk = make_env([6] * 10, map_on=False)
env['guard_check']()
check('--guard 없음 → 아무것도 안 함·mono = monotonic', log['stop'] == 0 and env['mono']() == clk.monotonic())
# 6) 멈춘 동안 센서 끊김 → Abort
env, log, clk = make_env([6] * 400, stale_at=1.0)
try:
    env['guard_check']()
    ok = False
except Abort as e:
    ok = '끊김' in str(e)
check('멈춘 동안 센서 끊김 → Abort', ok)

# ---------------- 정적: check·check_wheels가 guard_check를 부름, send가 움직임 시각 기록, 움직임 루프는 mono()
src_check = ast.get_source_segment(text, NESTED['check'])
src_cw = ast.get_source_segment(text, NESTED['check_wheels'])
src_send = ast.get_source_segment(text, NESTED['send'])
src_spin = ast.get_source_segment(text, NESTED['spin'])
check('check·check_wheels 끝에 guard_check()', 'guard_check()' in src_check and 'guard_check()' in src_cw)
check('send: 0 아닌 명령이면 last_move_t', "GUARD['last_move_t'] = time.monotonic()" in src_send)
check('spin: guard_tick()', 'guard_tick()' in src_spin)
for nm in ('rotate', 'carry_goto', 'forward_back'):
    seg = ast.get_source_segment(text, NESTED[nm])
    check(f'{nm}: 시간 상한·안 다가감 판단이 mono()', 'mono()' in seg and 'time.monotonic()' not in seg, nm)
pk = ast.get_source_segment(text, NESTED['pick'])
i_dt = pk.find('def drive_to')
check('pick·drive_to 접근 루프가 mono()', 'best = (float(\'inf\'), mono())' in pk[i_dt:] and pk.count('mono() - best[1] > 2.0') == 2)
check('lo_apply가 GUARD 칸도 옮김', "GUARD['map'].drift(G)" in ast.get_source_segment(text, NESTED['lo_apply']))
check('--guard 기본 꺼짐·r .45·wait 120(사용자 12-10 2분)·clear 1', "ap.add_argument('--guard', action='store_true'" in text and "'--guard-r', type=float, default=0.45" in text
      and "'--guard-wait', type=float, default=120.0" in text and "'--guard-clear', type=float, default=1.0" in text)
# 2분 대기: 100 s 있다가 비킴 → 계속, 130 s → Abort
env, log, clk = make_env([6] * 2000 + [0] * 100, wait=120.0)
env['guard_check']()
check('120 s 대기: 100 s 뒤 비킴 → 계속(멈춤 ≈101 s)', 100.5 <= env['GUARD']['paused_s'] <= 101.5 and env['RUNLOG'][-1]['guard']['cleared'], env['GUARD']['paused_s'])
env, log, clk = make_env([6] * 3000, wait=120.0)
try:
    env['guard_check'](); ok = False
except Abort as e:
    ok = '120 s' in str(e)
check('120 s 지나도 안 비킴 → Abort(4)', ok and 120 <= env['RUNLOG'][-1]['guard']['waited_s'] <= 121, env['RUNLOG'][-1])

# 평소 운반 막힘: 기본 무한 대기(사용자 12-10)
check('--bin-wait 기본 무한', "'--bin-wait', type=float, default=float('inf')" in text)
def wc_env(clear_at, ma_over_at=None):
    clk = Clock(); t_start = clk.t; out = []
    def spin(sec):
        clk.t += sec
    def carry_watch():
        if ma_over_at is not None and clk.t - t_start >= ma_over_at:
            raise Abort('운반 중 팔 전류 > 900')
    def front():
        return 0.6 if clk.t - t_start >= clear_at else 0.2
    env = dict(time=clk, math=__import__('math'), stop=lambda: None, spin=spin, check_wheels=lambda: None, carry_watch=carry_watch,
               front=front, corridor_hits=lambda *_a: 0 if clk.t - t_start >= clear_at else 3, RUNLOG=[], BLOCK_N=[9],
               save_photo=lambda *x, **k: None, print=lambda *x, **k: out.append(x[0] if x else ''), Abort=Abort,
               a=types.SimpleNamespace(bin_wait=float('inf')), CORR_AHEAD=0.35)
    exec(compile(ast.Module([NESTED['wait_clear']], []), str(SRC), 'exec'), env)
    return env, out, clk, t_start
env, out, clk, t0_ = wc_env(clear_at=600.0)
env['wait_clear']('막힘')
check('운반 막힘 무한: 600 s 뒤 비면 다시 감(Abort 없음)·30 s마다 알림', env['RUNLOG'][-1]['cleared'] and 599 <= env['RUNLOG'][-1]['waited_s'] <= 601
      and sum('아직 막힘' in o for o in out) >= 19 and '최대 무한' in out[0], (env['RUNLOG'][-1], out[:2]))
env, out, clk, t0_ = wc_env(clear_at=1e9, ma_over_at=50.0)
try:
    env['wait_clear']('막힘'); ok = False
except Abort as e:
    ok = '900' in str(e)
check('무한 대기 중에도 팔 전류 900 mA → 든 채 정지', ok)

# ---------------- 후진 뒤 띠 검사(--move 음수)
i_mv = text.find('if a.move is not None:')
seg = text[i_mv:text.find('if a.bin:', i_mv)]
check('--move 음수: 시작 전 rear_gap → 5, 가는 중 rear_gap → 멈춤 5(+앞 막힘 done(5))', 'if a.move < 0 and rear_gap(-a.move) < float(\'inf\')' in seg
      and 'if a.move < 0 and rear_gap(abs(a.move) - d) < float(\'inf\')' in seg and seg.count('return done(5)') == 3)   # TIMEOUT-RC-01: 앞 막힘 거부 `return 5`도 done(5)로(Lv3 K2 종료 코드 기록) → 3곳

# ---------------- 확인 3장(사용자 12-10)·정지 확인 중 LO·본 바닥 쉼
check('--confirm-need 기본 3', "ap.add_argument('--confirm-need', type=int, default=3" in text)
LO = dict(pause=False)
GATHER = [False]
seen = []
env = dict(LO=LO, GATHER=GATHER, GATHER_C=[[]], LAST_C=[None], YOLO=[None],   # YOLO-LINK-01: --yolo 꺼짐 값
           time=types.SimpleNamespace(monotonic=iter(np.arange(0, 100, 0.5)).__next__),
           spin=lambda s: seen.append((LO['pause'], GATHER[0])), check=lambda: None,
           with_limits=lambda k, f: f(), one_frame=lambda last: ({'f': 1}, None))
exec(compile(ast.Module([NESTED['gather']], []), str(SRC), 'exec'), env)
out = env['gather']('item', n=4, timeout=8.0)
check('gather 동안 LO pause·GATHER 켬, 끝나면 원래대로', len(out) == 4 and all(p and g_ for p, g_ in seen) and LO['pause'] is False and GATHER[0] is False,
      (seen, LO, GATHER))
LO['pause'] = True
env['gather']('item', n=2)
check('gather 앞이 pause였으면 pause 그대로 둠', LO['pause'] is True)
sa = ast.get_source_segment(text, NESTED['seen_add'])
check('seen_add: GATHER 중 안 넣음', 'GATHER[0]' in sa)
check('LO 키프레임 250점·기준 scan/재고정 400점', 'LO_PTS = 250' in text and 'scan_pts(s, LO_PTS)' in text and 'def scan_pts(s, n=400)' in text)

print('결과: ' + ('ALL PASS' if not FAILS else f'FAIL {FAILS}'))
sys.exit(1 if FAILS else 0)
