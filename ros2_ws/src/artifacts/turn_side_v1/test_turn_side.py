#!/usr/bin/env python3
"""TURN-SIDE-01(12-10 밤, 「VLA 261210 1」) 시험 — ROS·실물 없음, python3로 실행.
사용자 "수거함 보고 왼쪽에서 콜라 찾았으면 우측으로 돌아야지"(run 222419: 운반 첫 경유점이 뒤 −182°/+178° → 짧은 쪽 +178° 왼쪽으로 돎)와
같은 run의 종료 5(출발 자리 회전 중 라이다 점 1개, 정지 직후 scan에는 없음)를 search_spin turn_pick·turn_pref·carry_turn으로 확인.
가짜: 바퀴 자세·라이다 회전 궤적 검사(sweep_gap)·rotate(막힘 주입)·시계. 실제: 222419 기록 수치, 정지 직후 scan 점(artifacts)."""
import ast, json, math, sys, types
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
PI = HERE.parent / 'pi'
SRC = PI / 'search_spin.py'
REPO = HERE.parents[3]
text = SRC.read_text()
tree = ast.parse(text)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, (ast.FunctionDef, ast.ClassDef))}
M = {'math': math, 'np': np}
for n in tree.body:
    if isinstance(n, (ast.Assign, ast.FunctionDef)) and not (isinstance(n, ast.FunctionDef) and n.name == 'main'):
        try:
            exec(compile(ast.Module([n], []), str(SRC), 'exec'), M)
        except Exception:
            pass
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, '' if cond else info)
    if not cond:
        FAILS.append(name)


tp = M['turn_pick']
yes = lambda d: True   # noqa: E731
# T1 순수: 180° 가까우면 목표 쪽
check('T1 222419: 짧은 쪽 +178°·목표 오른쪽(−1) → −182°(오른쪽)', abs(tp(178.0, -1.0, yes)[0] - (-182.0)) < 1e-9, tp(178.0, -1.0, yes))
check('T1 목표 왼쪽(+1)이면 짧은 쪽 +178° 그대로', tp(178.0, 1.0, yes)[0] == 178.0)
check('T1 150° 이하(+140°)는 목표가 반대여도 짧은 쪽', tp(140.0, -1.0, yes)[0] == 140.0)
check('T1 목표 모름(0)이면 짧은 쪽', tp(-170.0, 0.0, yes)[0] == -170.0)
# T2 막힌 쪽 빼기
check('T2 목표 쪽(−182) 막힘 → +178', tp(178.0, -1.0, lambda d: d > 0)[0] == 178.0)
check('T2 짧은 쪽 +60 막힘 → 반대 −300', tp(60.0, 0.0, lambda d: d < 0)[0] == -300.0)
check('T2 둘 다 막힘 → None', tp(60.0, 0.0, lambda d: False)[0] is None)
check('T2 상수 TURN_TIE_DEG 30·ROT_RECHECK_S .5·TURN_MIN_CARRY 25°', M['TURN_TIE_DEG'] == 30.0 and M['ROT_RECHECK_S'] == 0.5
      and abs(M['TURN_MIN_CARRY'] - math.radians(25)) < 1e-12)


# ---- carry_turn 가짜 환경
class Abort(Exception):
    pass


class Blocked(Abort):
    def __init__(self, msg, detail=None):
        super().__init__(msg)
        self.detail = detail


def env(pose0, blocked_fn, rotate_block=(), bin_wait=float('inf'), sweep=None):
    """blocked_fn(t, deg) → 그 시각 그 회전이 시작 전 검사에 막히는지. rotate_block: k번째 rotate 호출을 반쯤 돌고 Blocked."""
    st = dict(t=0.0, pose=list(pose0), rot=[], chk=0, watch=0)
    clock = types.SimpleNamespace(monotonic=lambda: st['t'])

    def spin(dt):
        st['t'] += dt

    def rotate(deg):
        k = len(st['rot']); st['rot'].append(round(deg, 1))
        if k in rotate_block:
            st['pose'][2] += math.radians(deg) * 0.5
            raise Blocked(f'회전 막힘 {k}', dict(extra=dict(done_deg=deg * 0.5)))
        st['pose'][2] += math.radians(deg)

    g = dict(math=math, np=np, time=clock, RUNLOG=[], print=lambda *x, **k: None, Blocked=Blocked, Abort=Abort,
             a=types.SimpleNamespace(sweep_margin=0.05, bin_wait=bin_wait), pose=lambda: tuple(st['pose']), stop=lambda: None,
             spin=spin, check_wheels=lambda: None, carry_watch=lambda: st.__setitem__('watch', st['watch'] + 1), rotate=rotate,
             sweep_gap=sweep or (lambda d: (0.01 if blocked_fn(st['t'], d) else 0.5, 0.0)),
             turn_pick=M['turn_pick'], TURN_MIN_CARRY=M['TURN_MIN_CARRY'], ROT_RECHECK_S=M['ROT_RECHECK_S'])
    for nm in ('turn_pref', 'carry_turn'):
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), g)
    return g, st


# T3 222419 실제 수치: 집은 자리 pose(cokecarry 사진 odom_xyyaw), 첫 되짚기 경유점, 정렬점(.45)
P0 = (0.0315, 0.6013, 1.679); WP = (0.041, 0.472); ALIGN = (0.211, 0.636)
g, st = env(P0, lambda t, d: False)
check('T3 turn_pref(정렬점) = 오른쪽(−1)', g['turn_pref']((lambda: ALIGN, 0.0, None)) == -1.0)
g['carry_turn'](WP, '경유 1/5', (lambda: ALIGN, 0.0, None))
check('T3 222419: 짧은 쪽 +178° 대신 오른쪽 −182°로 한 번 돎', len(st['rot']) == 1 and -184 < st['rot'][0] < -180, st['rot'])
g, st = env(P0, lambda t, d: False)
g['carry_turn'](WP, '경유 1/5', None)
check('T3 목표 없음(goal None) → 짧은 쪽 +178°(지금과 같음)', len(st['rot']) == 1 and 176 < st['rot'][0] < 180, st['rot'])
g, st = env(P0, lambda t, d: d < 0)
g['carry_turn'](WP, '경유 1/5', (lambda: ALIGN, 0.0, None))
check('T3 오른쪽이 막혀 있으면 왼쪽 +178°', len(st['rot']) == 1 and st['rot'][0] > 0, st['rot'])

# T4 도는 중 막힘(일시적 점) → 멈춘 자리에서 다시 봄 → 두 번 연속 비면 남은 만큼 이어 돎(종료 안 함)
g, st = env(P0, lambda t, d: t < 0.6, rotate_block=(0,))
g['carry_turn'](WP, '경유 1/5', (lambda: ALIGN, 0.0, None))
rec = [r['carry_turn'] for r in g['RUNLOG'] if 'carry_turn' in r]
check('T4 막힘 뒤 종료 안 하고 다시 돎(두 번째 rotate는 남은 각)', len(st['rot']) == 2 and abs(st['rot'][1] - st['rot'][0] / 2) < 3, st['rot'])
check('T4 다시 보기 중 팔 전류 감시(carry_watch)·두 번 연속 빈 뒤에만', st['watch'] >= 2 and rec[-1]['recheck'] >= 2, (st['watch'], rec))
# T5 막힌 뒤 한 번만 빈 깜박임 → 돌지 않음, 계속 막히면 반대쪽
pattern = {0.5: False, 1.0: True, 1.5: False, 2.0: True}
g, st = env((0, 0, 0.0), lambda t, d: (d > 0 and t > 0.0) and pattern.get(round(t, 1), True), rotate_block=(0,), bin_wait=3.0)
try:
    g['carry_turn']((-0.0, 1.0), '경유', None)
    out = 'returned'
except Blocked as e:
    out = 'blocked'
check('T5 왼쪽(+90)이 깜박이고 오른쪽(−270)은 빔 → 두 번 연속 빈 오른쪽으로 돎', out == 'returned' and len(st['rot']) == 2 and st['rot'][1] < 0, (out, st['rot']))
# T6 두 방향 모두 계속 막힘 → --bin-wait 넘으면 처음 막힘 그대로 다시 던짐(종료 5), 무한이면 비킬 때까지 기다림
g, st = env(P0, lambda t, d: True, bin_wait=5.0)
try:
    g['carry_turn'](WP, '경유 1/5', (lambda: ALIGN, 0.0, None))
    out = None
except Blocked as e:
    out = str(e)
check('T6 둘 다 막힘·--bin-wait 5 s → Blocked(종료 5), 회전 0번', out is not None and st['rot'] == [] and 5.0 <= st['t'] < 6.0, (out, st))
g, st = env(P0, lambda t, d: t < 30.0, bin_wait=float('inf'))
g['carry_turn'](WP, '경유 1/5', (lambda: ALIGN, 0.0, None))
check('T6 --bin-wait 무한(기본): 30 s 막힘 뒤 비면 그때 돎', len(st['rot']) == 1 and st['t'] >= 30.0, (st['rot'], st['t']))
g, st = env(P0, lambda t, d: True, rotate_block=(0,), bin_wait=2.0, sweep=None)
st_blk = []
g2, st2 = env(P0, lambda t, d: t > 0.0, rotate_block=(0,), bin_wait=2.0)
try:
    g2['carry_turn'](WP, '경유 1/5', (lambda: ALIGN, 0.0, None))
    out = None
except Blocked as e:
    out = str(e)
check('T6 도는 중 막힘 뒤 계속 막힘 → 처음 Blocked 그대로(회전 막힘 0)', out == '회전 막힘 0', out)

# T7 222419 정지 직후 scan(사진 저장 때): 막은 점(−.215,−.176)이 없음 → 다시 보기에서 비어 이어 돌았을 것
sj = REPO / 'artifacts' / 'demo_photos' / 'launch_261210222359' / 'cokeblockrot_2612102225_scan.json'
if sj.exists():
    d = json.loads(sj.read_text())
    P = np.array(d['points'])
    near_mark = int((np.hypot(P[:, 0] + 0.215, P[:, 1] + 0.176) < 0.10).sum())
    # 팔 끝 = 든 콜라 중심: 그 run B1 기록 item_scan_xy (.213, 0)(라이다 좌표) − 라이다 x .009 → 차체 기준 (.204, 0)
    gs = dict(math=math, np=np, FOOT=tuple(d['foot']), CARRY=[0.02625], arm_xy=lambda: [(0.204, 0.0, 0.04)],
              scan_xy=lambda: (P[:, 0].copy(), P[:, 1].copy()))
    exec(compile(ast.Module([NESTED['sweep_gap']], []), str(SRC), 'exec'), gs)
    gap_rest = gs['sweep_gap'](48.2)[0]
    check('T7 정지 직후 scan: 막은 점 둘레 .10 m 안 점 0개, 남은 +48° 궤적 여유 ≥ .05', near_mark == 0 and gap_rest >= 0.05, (near_mark, gap_rest))
else:
    check('T7 222419 정지 직후 scan 파일', False, str(sj))

# T8 정적: 멈추는 기준·주기는 그대로, carry_goto는 carry_turn으로·120 s 시계 다시 시작, rotate·guard_turn 본문 그대로
cg = text[text.index('    def carry_goto('):text.index('    def ik_near(')]
check('T8 carry_goto: 서서 돌기는 carry_turn(wp_of, label, goal) 한 곳, 뒤에 t0 다시 시작',
      cg.count('carry_turn(wp_of, label, goal)') == 1 and 'rotate(' not in cg.split('carry_turn(wp_of, label, goal)')[0].split('if abs(err) > math.radians(25):')[-1])
rt = text[text.index('    def rotate(deg):'):text.index('    class Turn:')]
gt = text[text.index('    def guard_turn('):text.index('    GUARD_T = [0.0]')]
check('T8 rotate: 시작 전 gap < a.sweep_margin이면 Blocked(그대로)', 'if gap < a.sweep_margin:' in rt and 'raise Blocked(msg, det)' in rt)
check('T8 guard_turn: 0.3 s마다·sweep_margin − 0.01(그대로)', 'now - GUARD_T[0] < 0.3' in gt and 'if g2 < a.sweep_margin - 0.01:' in gt)
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
