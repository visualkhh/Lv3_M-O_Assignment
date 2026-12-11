"""TIMEOUT-RC-01 가짜 시험: search_spin의 rotate·Turn·ROT_TO와 main의 --turn/--move 블록을 떼어 가짜 시계·바퀴로 돌림.
R1 정상 90° → 0 / R2 바퀴 안 돎 → 10·rotate_timeout / R3 느리게 돌다 시간 초과 → 10 / R4 시간 초과 다음 정상 회전은 0(ROT_TO 다시 False)
M1 정상 .30 m → 0 / M2 안 감 → 10·move_timeout / M3 앞 막힘 거부 → done(5)(RUNLOG 종료 코드) / M4 후진 정상 → 0
S1 정적: rotate 멈춤 기준(시작 전 sweep_margin·.03 rad)·돌려주는 값 그대로
사용: python3 test_timeout_rc.py [search_spin.py] — 인자 없으면 ../pi/search_spin.py(복사 트리 tests/ 안)"""
import ast, math, sys, textwrap
from pathlib import Path

SS = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'
SRC = SS.read_text()
mod = ast.parse(SRC)
main = next(n for n in mod.body if isinstance(n, ast.FunctionDef) and any(
    isinstance(m, ast.FunctionDef) and m.name == 'rotate' for m in n.body))
nodes = [m for m in main.body if (isinstance(m, (ast.FunctionDef, ast.ClassDef)) and m.name in ('rotate', 'Turn')) or
         (isinstance(m, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'ROT_TO' for t in m.targets))]
CODE = compile(ast.Module(nodes, []), 'search_spin', 'exec')
i0 = SRC.index('        if a.turn is not None:\n')
i1 = SRC.index('        if a.bin:\n', i0)
BLK = 'def blk():\n' + textwrap.indent(textwrap.dedent(SRC[i0:i1]), '    ')
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def env(turn=None, move=None, rot_eff=1.0, lin_eff=1.0, front_m=2.0):
    T = [0.0]; P = [0.0, 0.0, 0.0]; V = [0.0, 0.0]; log = []; codes = []

    def spin(sec):
        n = max(1, int(round(sec / 0.01)))
        for _ in range(n):
            T[0] += sec / n
            P[2] += V[1] * rot_eff * sec / n
            P[0] += V[0] * lin_eff * math.cos(P[2]) * sec / n; P[1] += V[0] * lin_eff * math.sin(P[2]) * sec / n

    def send(vx, wz):
        V[0], V[1] = vx, wz

    def stop():
        V[0] = V[1] = 0.0

    class A:
        wz = 0.4; vx = 0.08; sweep_margin = 0.05
    A.turn, A.move = turn, move

    class Blocked(Exception):
        def __init__(self, msg, detail=None):
            super().__init__(msg)

    def done(c):
        codes.append(c); return c
    g = dict(math=math, mono=lambda: T[0], spin=spin, send=send, stop=stop, pose=lambda: (P[0], P[1], P[2]), check=lambda: None,
             CARRY=[None], carry_watch=lambda: None, sweep_gap=lambda d, detail=False: (1.0, 0.0, None), guard_turn=lambda *x: None,
             fresh_wait=lambda *x, **k: None,   # O4-FRESH-01: rotate 앞 센서 새 값 확인(새 값 흉내)
             block_report=lambda *x: None, Blocked=Blocked, a=A, RUNLOG=log, print=lambda *x, **k: None, CARRY_WZ=0.15, SPD=2.0,
             front=lambda: front_m, rear_gap=lambda d: float('inf'), done=done,
             LOWOBS=dict(on=False))   # SEEN-MOVE-01(12-11): --move 전진 카메라 검사는 test_seen_move가 봄 — 여기는 꺼서 전과 같은 동작
    exec(CODE, g)
    exec(compile(BLK, 'search_spin(main --turn/--move)', 'exec'), g)
    return g, log, codes


g, log, c = env(turn=90)
rc = g['blk']()
ok(rc == 0 and g.get('ROT_TO', [False]) == [False] and not any('rotate_timeout' in x for x in log), f'R1 정상 90° → 0 (rc {rc})')
g, log, c = env(turn=90, rot_eff=0.0)
rc = g['blk']()
to = [x['rotate_timeout'] for x in log if 'rotate_timeout' in x]
ok(rc == 10 and to and to[0]['cmd_deg'] == 90 and abs(to[0]['done_deg']) < 1, f'R2 바퀴 안 돎 → 10·기록 {to}')
g, log, c = env(turn=-90, rot_eff=0.1)
rc = g['blk']()
to = [x['rotate_timeout'] for x in log if 'rotate_timeout' in x]
ok(rc == 10 and to and -90 < to[0]['done_deg'] < -5, f'R3 느리게 돌다 시간 초과 → 10 {to}')
g, log, c = env(turn=90, rot_eff=0.0)
if 'ROT_TO' not in g:
    print('FAILS', len(FAIL) + 1, '(ROT_TO 없음 — 패치 전 판)'); sys.exit(1)
g['rotate'](30)
ok(g['ROT_TO'][0] is True, 'R4 준비: 시간 초과 뒤 ROT_TO True')
g2, log2, c2 = env(turn=45)
g2['ROT_TO'][0] = True   # 앞 회전이 시간 초과였던 상태에서
rc = g2['blk']()
ok(rc == 0 and g2['ROT_TO'][0] is False, f'R4 다음 정상 회전은 0(ROT_TO 다시 False) rc {rc}')

g, log, c = env(move=0.30)
rc = g['blk']()
ok(rc == 0 and not any('move_timeout' in x for x in log), f'M1 정상 .30 m → 0 (rc {rc})')
g, log, c = env(move=0.30, lin_eff=0.0)
rc = g['blk']()
to = [x['move_timeout'] for x in log if 'move_timeout' in x]
ok(rc == 10 and to and to[0]['done_m'] < 0.01 and to[0]['cmd_m'] == 0.30, f'M2 안 감 → 10·기록 {to}')
g, log, c = env(move=0.30, front_m=0.50)
rc = g['blk']()
ok(rc == 5 and c == [5], f'M3 앞 막힘 거부 → done(5)(종료 코드 기록) rc {rc} done 호출 {c}')
g, log, c = env(move=-0.20)
rc = g['blk']()
ok(rc == 0, f'M4 후진 .20 m 정상 → 0 (rc {rc})')

rt = SRC[SRC.index('    def rotate(deg):'):SRC.index('    class Turn:')]
ok('if gap < a.sweep_margin:' in rt and 'if abs(goal - done) < 0.03:' in rt and 'return math.degrees(tr.done())' in rt,
   'S1 rotate 멈춤 기준·돌려주는 값 그대로(시간 초과 표시만 더함)')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
