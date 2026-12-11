"""SEEN-MOVE-01 가짜 시험: search_spin main의 --turn/--move 블록을 떼어(test_timeout_rc와 같은 방식) 가짜 시계·바퀴·깊이로 돌림.
진짜 lowobs_band(모듈 함수)를 써서 띠 판정은 실제 코드 그대로, 깊이 한 장(lowobs_tick)과 정지·대기(lowobs_blocked)만 가짜.
V1 빈 길 → 가기 전 깊이 ≥2장·0 / V2 깊이 안 옴 → 2(바퀴 0) / V3 가는 중 띠에 낮은 물체 → 정지·대기 → 치우면 이어 가고 기다린 시간은 시간 초과(10)에 안 셈
V4 띠 옆(.30 m)의 물체는 안 막음 / V5 처음부터 띠에 물체 → 대기 후 감 / V6 후진(자동 교사 −.25~−.50)은 카메라 안 씀·0·뒤 막힘 5 그대로
V7 --no-lowobs면 전과 같음 / V8 앞 라이다 거부 5는 카메라보다 먼저 / V9 시간 초과 10 그대로(바퀴 안 감)
사용: python3 test_seen_move.py [search_spin.py] — 인자 없으면 ../pi/search_spin.py(복사 트리 tests/ 안)"""
import ast, math, sys, textwrap
from pathlib import Path
import numpy as np

SS = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'
SRC = SS.read_text()
mod = ast.parse(SRC)
main = next(n for n in mod.body if isinstance(n, ast.FunctionDef) and any(
    isinstance(m, ast.FunctionDef) and m.name == 'rotate' for m in n.body))
nodes = [m for m in main.body if (isinstance(m, (ast.FunctionDef, ast.ClassDef)) and m.name in ('rotate', 'Turn')) or
         (isinstance(m, ast.Assign) and any(isinstance(t, ast.Name) and t.id == 'ROT_TO' for t in m.targets))]
CODE = compile(ast.Module(nodes, []), 'search_spin', 'exec')
top = [m for m in mod.body if (isinstance(m, ast.FunctionDef) and m.name == 'lowobs_band') or
       (isinstance(m, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ('FOOT', 'LOWOBS_NEED', 'LOWOBS_MARGIN', 'LOWOBS_CELL') for t in m.targets))]
TOP = compile(ast.Module(top, []), 'search_spin(top)', 'exec')
i0 = SRC.index('        if a.turn is not None:\n')
i1 = SRC.index('        if a.bin:\n', i0)
BLK = 'def blk():\n' + textwrap.indent(textwrap.dedent(SRC[i0:i1]), '    ')
FAIL = []


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def env(move, cam=True, depth=True, obst=(), clear_after=None, front_m=2.0, rear_m=float('inf'), lin_eff=1.0):
    """obst: [(odom x, y, 나타나는 이동 거리)] 낮은 물체 칸(깊이로 보면 cnt += 1). clear_after: 대기 시작 뒤 이 초에 사람이 치움(None이면 안 치움 → 대기 60 s 뒤 시험 중단)."""
    T = [0.0]; P = [0.0, 0.0, 0.0]; V = [0.0, 0.0]; log = []; codes = []; ticks = [0]; blocks = []; moved = [0.0]
    removed = [False]
    g = {}
    exec(TOP, g)
    LOWOBS = dict(on=cam, cnt={}, t=0.0, stamp=None, n=0, photos=0, tried=set(), item_r=0.10, blocks=0)

    def spin(sec):
        n = max(1, int(round(sec / 0.01)))
        for _ in range(n):
            T[0] += sec / n
            P[2] += V[1] * sec / n
            dx = V[0] * lin_eff * sec / n
            P[0] += dx * math.cos(P[2]); P[1] += dx * math.sin(P[2]); moved[0] += abs(dx)

    def send(vx, wz):
        V[0], V[1] = vx, wz

    def stop():
        V[0] = V[1] = 0.0

    def lowobs_tick():
        ticks[0] += 1
        if not depth:
            return
        LOWOBS['n'] += 1
        for (ox, oy, at) in obst:
            k = (math.floor(ox / 0.025), math.floor(oy / 0.025))
            if removed[0]:
                LOWOBS['cnt'].pop(k, None)
            elif math.hypot(P[0], P[1]) >= at:
                LOWOBS['cnt'][k] = LOWOBS['cnt'].get(k, 0) + 1

    def lowobs_blocked(hits, t_of, stop_x, label):
        stop(); LOWOBS['blocks'] += 1
        blocks.append(dict(label=label, pose=tuple(P), n=len(hits), nearest=hits[0][3], stop_x=stop_x, tgt=t_of()))
        t_w = T[0]
        while True:
            spin(0.2); lowobs_tick()
            if clear_after is not None and T[0] - t_w >= clear_after:
                removed[0] = True
            x, y, _ = P
            t = t_of()
            remain = math.hypot(t[0] - x, t[1] - y)
            if not g['lowobs_band'](LOWOBS['cnt'], x, y, t, remain, 0.0):
                return 'clear'
            if T[0] - t_w > 60:
                raise RuntimeError('시험: 대기 60 s 넘음')

    class A:
        wz = 0.4; vx = 0.08; sweep_margin = 0.05
    A.turn, A.move = None, move

    class Blocked(Exception):
        pass

    def done(c):
        codes.append(c); return c
    g.update(math=math, np=np, mono=lambda: T[0], spin=spin, send=send, stop=stop, pose=lambda: (P[0], P[1], P[2]), check=lambda: None,
             CARRY=[None], carry_watch=lambda: None, sweep_gap=lambda d, detail=False: (1.0, 0.0, None), guard_turn=lambda *x: None,
             fresh_wait=lambda *x, **k: None, block_report=lambda *x: None, Blocked=Blocked, a=A, RUNLOG=log, print=lambda *x, **k: None,
             CARRY_WZ=0.15, SPD=2.0, front=lambda: front_m, rear_gap=lambda d: rear_m, done=done,
             LOWOBS=LOWOBS, lowobs_tick=lowobs_tick, lowobs_blocked=lowobs_blocked, tf_pt=lambda *x: (0.0, 0.0, 0.0))
    exec(CODE, g)
    exec(compile(BLK, 'search_spin(main --turn/--move)', 'exec'), g)
    return g, dict(log=log, codes=codes, ticks=ticks, blocks=blocks, P=P, T=T, moved=moved, LOWOBS=LOWOBS)


def mc(r, key):
    return [x[key] for x in r['log'] if key in x]


g, r = env(0.583)
rc = g['blk']()
pre = mc(r, 'move_cam')
ok(rc == 0 and pre and pre[0]['frames_before'] >= 2 and pre[0]['hits_before'] == 0 and abs(r['P'][0] - 0.583) < 0.01 and not r['blocks'],
   f'V1 빈 길 .583 m → 0, 가기 전 깊이 {pre[0]["frames_before"] if pre else None}장·막힘 0, 간 거리 {r["P"][0]:.3f}')
g, r = env(0.583, depth=False)
rc = g['blk']()
ok(rc == 2 and r['moved'][0] == 0.0 and r['codes'] == [2] and r['T'][0] <= 3.2, f'V2 깊이 안 옴 → 2·바퀴 0(움직인 {r["moved"][0]:.3f} m, {r["T"][0]:.1f} s 기다림)')
g, r = env(0.583, obst=[(0.55, 0.0, 0.20)], clear_after=30.0)   # 누운 캔: base .55 m(범퍼 앞 .47), .20 m 간 뒤에 깊이로 보임
rc = g['blk']()
b = r['blocks']
ok(rc == 0 and len(b) == 1 and b[0]['label'] == '처음 보기 이동' and 0.18 <= b[0]['pose'][0] < 0.40 and abs(r['P'][0] - 0.583) < 0.01
   and not mc(r, 'move_timeout'), f'V3 가는 중 띠 물체 → 정지({b[0]["pose"][0]:.3f} m에서)·30 s 대기·치우면 이어 가 0, 시간 초과 아님' if b else 'V3 막힘 없음')
g, r = env(0.583, obst=[(0.40, 0.30, 0.0)])   # 띠(반폭 .185) 밖 옆 .30 m
rc = g['blk']()
ok(rc == 0 and not r['blocks'], f'V4 띠 옆 .30 m 물체는 안 막음 rc {rc}')
g, r = env(0.583, obst=[(0.30, 0.05, 0.0)], clear_after=5.0)
rc = g['blk']()
ok(rc == 0 and r['blocks'] and r['blocks'][0]['pose'][0] < 0.01 and mc(r, 'move_cam')[0]['hits_before'] >= 1,
   f'V5 처음부터 띠에 물체 → 출발 전 정지·대기 → 치우면 0 (hits_before {mc(r, "move_cam")[0]["hits_before"] if mc(r, "move_cam") else None})')
g, r = env(-0.40)
rc = g['blk']()
ok(rc == 0 and r['ticks'][0] == 0 and not mc(r, 'move_cam'), f'V6a 후진 −.40(자동 교사) → 카메라 안 씀·0 (tick {r["ticks"][0]})')
g, r = env(-0.40, rear_m=0.2)
rc = g['blk']()
ok(rc == 5 and r['ticks'][0] == 0, f'V6b 후진 뒤 막힘 → 5 그대로 rc {rc}')
g, r = env(0.583, cam=False)
rc = g['blk']()
ok(rc == 0 and r['ticks'][0] == 0 and not mc(r, 'move_cam'), f'V7 --no-lowobs → 전과 같음(tick {r["ticks"][0]}) rc {rc}')
g, r = env(0.583, front_m=0.70)
rc = g['blk']()
ok(rc == 5 and r['ticks'][0] == 0 and r['moved'][0] == 0.0, f'V8 앞 라이다 .70 < .883 → 5, 카메라·바퀴 0 rc {rc}')
g, r = env(0.30, lin_eff=0.0)
rc = g['blk']()
ok(rc == 10 and mc(r, 'move_timeout'), f'V9 바퀴 안 감 → 시간 초과 10 그대로 rc {rc}')
blk = SRC[i0:i1]
ok("mv_cam = a.move > 0 and LOWOBS['on']" in blk, 'S1 정적: 카메라 검사는 전진(move > 0)·LOWOBS 켬일 때만')
print('FAILS', len(FAIL))
sys.exit(1 if FAIL else 0)
