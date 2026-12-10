#!/usr/bin/env python3
"""12-10 밤 SPEED-X2(사용자 "팔과 주행 모두 지금의 2배"): search_spin --speed(기본 2.0)·arm_to 시간 ÷배율·Pi pi_exec_cont twist 상한 .16/.40."""
import ast, math, sys, types, re
from pathlib import Path
HERE = Path(__file__).resolve().parent
SRC = HERE.parent / 'pi' / 'search_spin.py'
PEC = HERE.parent / 'pi' / 'pi_exec_cont.py'
ok = 0; n = 0
def check(name, cond, info=''):
    global ok, n
    n += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)

src = SRC.read_text()
tree = ast.parse(src)
consts = {t.targets[0].id: ast.literal_eval(t.value) for t in tree.body if isinstance(t, ast.Assign) and isinstance(t.targets[0], ast.Name)
          and t.targets[0].id in ('SPEED', 'CARRY_WZ')}
check('SPEED 2.0·CARRY_WZ .15 그대로(실제 상한은 ×SPD)', consts == dict(SPEED=2.0, CARRY_WZ=0.15), consts)
check('--speed 기본 SPEED·0.5~2.0 밖 거부·vx·wz·search_wz ×SPD',
      "ap.add_argument('--speed', type=float, default=SPEED" in src and 'if not (0.5 <= a.speed <= 2.0)' in src
      and 'a.vx *= SPD; a.wz *= SPD; a.search_wz *= SPD' in src)
lits = re.findall(r'send\(([^\n]*)\)', src)
raw = [l for l in lits if re.search(r'(?<![\w.*])0\.(04|10|12|15)\b(?! \* SPD)', l) and 'SPD' not in l]
check('바퀴 명령에 배율 안 곱한 속도 숫자 없음', not raw, raw)

# arm_to 꺼내 가짜로 돌림
fn = None
for node in ast.walk(tree):
    if isinstance(node, ast.FunctionDef) and node.name == 'main':
        fn = next(x for x in node.body if isinstance(x, ast.FunctionDef) and x.name == 'arm_to')
def run_arm(spd, dq, dur, effort_ok=True):
    st = dict(t=0.0); log = []
    env = dict(SPD=spd, ARM_GOAL=[None], OFF=[0, 0, 0, 0], ARM_J=['j1', 'j2', 'j3', 'j4'], ARM_FREE=[False], EFFORT_OK=[effort_ok],
               S=dict(t=dict(js=1e9)), RUNLOG=log, math=math, print=lambda *x, **k: None, af_stage=lambda *x: None,
               logical_now=lambda: ([0.0, dq, 0.0, 0.0] if st['t'] > 0 else [0.0, 0.0, 0.0, 0.0], 0.0),
               effort_ma=lambda: [100.0] * 4, js_period=lambda: 0.05, hold=lambda: None, Abort=Exception,
               arm_pub=types.SimpleNamespace(publish=lambda m: None), JointTrajectory=lambda **k: k, JointTrajectoryPoint=lambda **k: k,
               dmsg=lambda d: d, time=types.SimpleNamespace(monotonic=lambda: st['t']))
    def spin(dt):
        st['t'] += dt
    env['spin'] = spin
    env['S']['t']['js'] = 1e9
    exec(compile(ast.Module([fn], []), str(SRC), 'exec'), env)
    env['S'] = dict(t=type('T', (), {'get': lambda self, k, d=0: st['t']})())
    env['arm_to']([0.0, dq, 0.0, 0.0], dur, 'test', tol=0.15)
    return log[-1]['dur']
check('arm_to 배율 1: 3.0 s 그대로(옛 판과 같음)', abs(run_arm(1.0, 0.3, 3.0) - 3.0) < 1e-9)
check('arm_to 배율 2: 3.0 s → 1.5 s', abs(run_arm(2.0, 0.3, 3.0) - 1.5) < 1e-9)
check('arm_to 배율 2: 큰 이동 1.2 rad → 하한 1.5/2×… = 3.0/2×1.2 = 1.8 s', abs(run_arm(2.0, 1.2, 2.0) - 1.8) < 1e-9)
check('arm_to 배율 2: 전류 못 받으면 하한 3 s 그대로', abs(run_arm(2.0, 0.3, 3.0, effort_ok=False) - 3.0) < 1e-9)

pec = PEC.read_text()
pt = ast.parse(pec)
params = next(ast.literal_eval(t.value) for t in pt.body if isinstance(t, ast.Assign) and getattr(t.targets[0], 'id', '') == 'PARAMS')
check('Pi: twist 상한 .16/.40, cruise·turn lin_speed .08·ang_speed .20 그대로', params['twist_lin_max'] == 0.16 and params['twist_ang_max'] == 0.40
      and params['lin_speed'] == 0.08 and params['ang_speed'] == 0.20)
check('Pi: twist가 twist_lin_max·twist_ang_max로 자름·최종 출력 .16/.40', "self.p('twist_lin_max')" in pec and "self.p('twist_ang_max')" in pec
      and 'max(-.16, min(.16, vx))' in pec and 'max(-.40, min(.40, wz))' in pec and "'twist_lin_max': 0.16, 'twist_ang_max': 0.40}" in pec)
check('Pi: 안전 정지 거리·감속(stop .30·slow .70)·twist lease .6 그대로', params['stop_dist'] == 0.30 and params['slow_dist'] == 0.70 and params['twist_lease_s'] == 0.6)
print(f'{ok}/{n} passed')
sys.exit(0 if ok == n else 1)
