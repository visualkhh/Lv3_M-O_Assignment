"""O4-FRESH-01 가짜 시험(12-11 Lv3 O4 종료 조건 1): search_spin의 fresh_wait·rotate·Turn을 떼어 가짜 시계·센서로 돌림.
F1 scan·odom·js stamp가 7 s 전 → rotate가 부른 시각보다 늦은 stamp를 받기 전에는 sweep_gap을 부르지 않음, 받은 뒤 check() → sweep_gap → 회전
F2 새 scan이 끝내 안 옴(sensor_wait는 돌아옴) → Abort, 바퀴 회전 명령 0, sweep_gap 0번, RUNLOG fresh_wait ok False
F3 sensor_wait가 Abort(기존 규칙: --sensor-wait 안에 못 받음) → 그대로 Abort, 회전 0
F4 평소(센서가 계속 옴): 늘어난 시간 ≤ scan 한 주기(.2 s), RUNLOG 기록 없음(< .3 s)
F5 헤더 없는 값은 새 값으로 치지 않음
F6 정적: pick_lying에서 run_flow 뒤 fresh_wait가 첫 팔·그리퍼·바퀴·회전 명령보다 앞
사용: python3 test_o4_fresh.py [search_spin.py] — 인자 없으면 ../pi/search_spin.py(복사 트리 tests/ 안)"""
import ast, math, sys, types
from pathlib import Path

SS = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(__file__).resolve().parent.parent / 'pi' / 'search_spin.py'
SRC = SS.read_text()
mod = ast.parse(SRC)
main = next(n for n in mod.body if isinstance(n, ast.FunctionDef) and any(
    isinstance(m, ast.FunctionDef) and m.name == 'rotate' for m in n.body))
nodes = [m for m in main.body if (isinstance(m, (ast.FunctionDef, ast.ClassDef)) and m.name in ('rotate', 'Turn', 'fresh_wait')) or
         (isinstance(m, ast.Assign) and any(isinstance(t, ast.Name) and t.id in ('ROT_TO', 'FRESH_KEYS') for t in m.targets))]
CODE = compile(ast.Module(nodes, []), 'search_spin', 'exec')
FAIL = []
WALL0 = 1796952000.0


def ok(c, msg):
    print(('PASS ' if c else 'FAIL ') + msg)
    if not c:
        FAIL.append(msg)


def msg_at(t):
    s = int(t)
    return types.SimpleNamespace(header=types.SimpleNamespace(stamp=types.SimpleNamespace(sec=s, nanosec=int(round((t - s) * 1e9)))))


class Abort(Exception):
    pass


def env(old_s=7.0, scan_on=True, sw_raise=False, period=dict(scan=0.2, odom=0.033, js=0.1)):
    T = [0.0]; P = [0.0, 0.0, 0.0]; V = [0.0, 0.0]; log = []; ev = []
    S = {k: msg_at(WALL0 - old_s) for k in ('scan', 'odom', 'js')}
    S['t'] = {}
    nxt = {k: period[k] * 0.37 for k in period}   # 첫 발행은 주기 안 아무 때

    def wall():
        return WALL0 + T[0]

    def spin(sec):
        n = max(1, int(round(sec / 0.005)))
        for _ in range(n):
            T[0] += sec / n
            P[2] += V[1] * sec / n
            for k in period:
                if T[0] >= nxt[k]:
                    nxt[k] += period[k]
                    if k == 'scan' and not scan_on:
                        continue
                    S[k] = msg_at(wall() - 0.01)   # 발행 지연 10 ms
                    S['t'][k] = T[0]

    def send(vx, wz):
        V[0], V[1] = vx, wz
        ev.append(('send', round(wz, 3)))

    def stop():
        V[0] = V[1] = 0.0

    def sweep_gap(deg, detail=False):
        ev.append(('sweep_gap', S['scan'].header.stamp.sec + S['scan'].header.stamp.nanosec * 1e-9))
        return (1.0, 0.0, None)

    def sensor_wait(still):
        ev.append(('sensor_wait', tuple(still)))
        if sw_raise:
            raise Abort('scan 끊김(가짜 sensor_wait)')
        spin(0.3)

    class A:
        wz = 0.4; vx = 0.08; sweep_margin = 0.05

    class Blocked(Exception):
        def __init__(self, msg, detail=None):
            super().__init__(msg)
    g = dict(math=math, mono=lambda: T[0], spin=spin, send=send, stop=stop, pose=lambda: (P[0], P[1], P[2]),
             check=lambda: ev.append(('check', None)), CARRY=[None], carry_watch=lambda: None, sweep_gap=sweep_gap,
             guard_turn=lambda *x: None, block_report=lambda *x, **k: None, Blocked=Blocked, Abort=Abort, a=A, RUNLOG=log,
             print=lambda *x, **k: None, CARRY_WZ=0.15, SPD=2.0, S=S, sensor_wait=sensor_wait,
             stamp_s=lambda m: m.header.stamp.sec + m.header.stamp.nanosec * 1e-9,
             time=types.SimpleNamespace(time=wall, monotonic=lambda: T[0]))
    exec(CODE, g)
    return g, T, ev, log, wall


# F1
g, T, ev, log, wall = env()
t_call = wall()
g['rotate'](30)
sg = [e for e in ev if e[0] == 'sweep_gap']
first_send = next((i for i, e in enumerate(ev) if e[0] == 'send'), None)
i_sg = next(i for i, e in enumerate(ev) if e[0] == 'sweep_gap')
ok(len(sg) == 1 and sg[0][1] > t_call, f'F1 sweep_gap은 rotate 부른 뒤 stamp의 scan으로(stamp−부른 시각 {sg[0][1] - t_call:+.3f} s)')
ok(any(e[0] == 'check' for e in ev[:i_sg]), 'F1 새 값 받은 뒤 check() → sweep_gap')
ok(first_send is not None and first_send > i_sg, 'F1 회전 명령은 sweep_gap 뒤')
ok(any(e[0] == 'send' and e[1] > 0 for e in ev), 'F1 회전함(+30°)')

# F2
g, T, ev, log, wall = env(scan_on=False)
err = None
try:
    g['rotate'](30)
except Abort as e:
    err = str(e)
fw = [x['fresh_wait'] for x in log if 'fresh_wait' in x]
ok(err is not None and 'scan' in err, f'F2 새 scan 안 옴 → Abort ({err})')
ok(not any(e[0] == 'send' and e[1] != 0 for e in ev) and not any(e[0] == 'sweep_gap' for e in ev), 'F2 회전 명령 0·sweep_gap 0번')
ok(any(e[0] == 'sensor_wait' and e[1] == ('scan',) for e in ev), 'F2 기존 sensor_wait 규칙을 먼저 탐(scan)')
ok(fw and fw[-1]['ok'] is False and fw[-1]['late'] == ['scan'], f'F2 RUNLOG fresh_wait ok False {fw}')

# F3
g, T, ev, log, wall = env(scan_on=False, sw_raise=True)
err = None
try:
    g['rotate'](-45)
except Abort as e:
    err = str(e)
ok(err is not None and '가짜 sensor_wait' in err and not any(e[0] == 'send' for e in ev), f'F3 sensor_wait Abort 그대로·회전 0 ({err})')

# F4: 평소 — 센서가 이미 계속 옴(stamp 현재)
worst = 0.0
for ph in range(20):
    g, T, ev, log, wall = env(old_s=0.05)
    g['spin'](0.2 * ph / 20 + 0.5)   # 부르는 순간을 scan 주기 안 여러 곳으로
    t0 = T[0]
    g['fresh_wait']('평소')
    worst = max(worst, T[0] - t0)
    if log:
        break
ok(worst <= 0.2 + 0.03 and not log, f'F4 평소 늘어난 시간 최대 {worst:.3f} s(scan 주기 .2 s), RUNLOG {log}')

# F5
g, T, ev, log, wall = env(old_s=0.0)
g['S']['js'] = types.SimpleNamespace()   # 헤더 없음
late_seen = []
_sw = g['sensor_wait']
g['sensor_wait'] = lambda still: (late_seen.append(tuple(still)), _sw(still))
try:
    g['fresh_wait']('헤더 없음')   # js는 0.1 s마다 새로 오므로 결국 헤더 있는 값으로 바뀜
    ok(True, 'F5 헤더 없는 js는 새 값이 올 때까지 기다림(AttributeError 없이)')
except AttributeError as e:
    ok(False, f'F5 AttributeError {e}')

# F6 정적
pl = next(m for m in main.body if isinstance(m, ast.FunctionDef) and m.name == 'pick_lying')
src_pl = ast.get_source_segment(SRC, pl)
i_flow = src_pl.index("t, variant = out['t'], out['variant']")
i_fw = src_pl.find("fresh_wait(", i_flow)
first_cmd = min([j for j in (src_pl.find(k, i_flow) for k in ('arm_to(', 'grip_to(', 'grip_open', 'send(', 'rotate(', 'approach_x(')) if j >= 0])
ok(0 < i_fw < first_cmd, f'F6 pick_lying: run_flow 뒤 fresh_wait({i_fw}) < 첫 명령({first_cmd})')
rot = next(m for m in main.body if isinstance(m, ast.FunctionDef) and m.name == 'rotate')
src_r = ast.get_source_segment(SRC, rot)
ok(0 < src_r.index('fresh_wait(') < src_r.index('sweep_gap('), 'F6 rotate: fresh_wait가 sweep_gap보다 앞')

print('ALL PASS' if not FAIL else f'FAIL {FAIL}')
sys.exit(1 if FAIL else 0)
