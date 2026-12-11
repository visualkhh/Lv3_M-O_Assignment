"""TRASH-GRASP O4 search_spin 연결 가짜 시험 — main() 안 pick_lying·pick을 ast로 떼어 가짜 차체·카메라(깊이 렌더)·본 바닥 길로 실행.
로봇·ROS 0. python3로 실행(pytest 아님).
H1 옆에서 찾은 누운 콜라 → 끝 쪽 자리 → 재기 → x_target 접근 → O2 창 안 → φ .9 IK → grasp_tail(닫는 폭·넣는 깊이·기록)
H2 접근 뒤 미끄러져 창 밖(.27) → 뒤로 .02 맞춤 → grasp_tail
H3 맞추기 후진이 막힘 → 창 밖 그대로 → 14, 팔 안 움직임
H4 끝 쪽 자리 두 곳 다 본 바닥 길 없음 → 14, 바퀴 직진 0
H5 --shape off(기본)면 누운 물품은 지금처럼 집기 안 함(7), pick_lying 안 부름
H6 정적: grasp_tail 닫는 폭·Gd G_extra·deliver 넣는 깊이·reset 다시 잡기 폭
H7~H9 Lv3 O4 F4 두 단계 내리기(lower_two_step, 가짜 팔: 명령 FK보다 실제가 낮음):
H7 처짐 1.45 cm → +.03에서 재고 보정 → 실제 패드 ≈ 목표, 손가락–바닥 여유 ≥ .002 → (None, 보정 관절)
H8 보정 목표 같은 φ IK 없음 → 닫지 않고 위로·복귀, 14
H9 도착 뒤 처짐이 더 커 여유 < .002 → 닫지 않고 위로(+.06)·복귀, 14
"""
import ast
import math
import os
import sys
import types
from collections import deque
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve()
SRC = Path(os.environ.get('SS_O4', HERE.parents[1] / 'pi' / 'search_spin.py'))   # 승인 전에는 SS_O4=artifacts/trash_grasp_o4_candidate/search_spin_336926b2.py
sys.path.insert(0, str(HERE.parents[2]))           # lessons/13-react: arm_ik, orbit_auto_roi
sys.path.insert(0, str(HERE.parents[1] / 'pi'))    # lying_grasp, lying_pick, nav_seen
sys.path.insert(0, str(HERE.parent))
import arm_ik  # noqa: E402
import lying_grasp as LG  # noqa: E402
import lying_pick as LP  # noqa: E402
import nav_seen as NS  # noqa: E402
import orbit_auto_roi as OAR  # noqa: E402
from lying_render import K, cam_T, render  # noqa: E402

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
FRESH_CALLS = []   # O4-FRESH-01: pick_lying이 fresh_wait를 부른 라벨
LX, Z1 = -0.092, 0.101          # link1 원점(base_footprint) — trash_grasp_o2_v1 L1과 같음
CAM_AHEAD, CAM_LEFT, CAM_H = 0.0415, 0.0325, 0.277   # 정면 자세 D435 컬러 광학(URDF FK, capture_pose_v2_search.fk)
CAM_DOWN = math.radians(31.7 + 4.35)                  # 모형 31.7° + 실측 보정 CAM_PITCH_FIX 4.35°


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else f'  {info}'))
    if not cond:
        FAILS.append(name)


def make_env(item='coke250', shape=('cyl', (1.0, 0.0), 0., .02625, .133), start=(1.0, -0.62, math.pi / 2),
             plan_ok=(True, True), jump=0.0, back_ok=True, arrive_err=(0.0, 0.03), near=False):
    st = dict(x=start[0], y=start[1], yaw=start[2], t=0.0, v=0.0, w=0.0, jump=jump, n_send=0, n_back=0)
    RAW = deque(maxlen=12)
    calls = []

    def pose():
        return (st['x'], st['y'], st['yaw'])

    def tf_pt(target, source, p):
        if (target, source) == ('base_footprint', 'link1'):
            return (LX + p[0], p[1], Z1 + p[2])
        if (target, source) == ('link1', 'base_footprint'):
            return (p[0] - LX, p[1], p[2] - Z1)
        assert (target, source) == ('link1', 'odom'), (target, source)
        dx, dy = p[0] - st['x'], p[1] - st['y']
        c, s_ = math.cos(st['yaw']), math.sin(st['yaw'])
        return (c * dx + s_ * dy - LX, -s_ * dx + c * dy, p[2] - Z1)

    def spin(dt):
        st['t'] += dt
        st['x'] += st['v'] * math.cos(st['yaw']) * dt; st['y'] += st['v'] * math.sin(st['yaw']) * dt
        st['yaw'] += st['w'] * dt

    def send(v, w):
        st['v'], st['w'] = v, w
        if v:
            st['n_send'] += 1

    def stop():
        st['v'] = st['w'] = 0.0
        if st['jump'] and math.dist((st['x'], st['y']), shape[1]) < 0.25:     # 집는 자리 접근 끝에 미끄러짐(한 번)
            st['x'] += st['jump'] * math.cos(st['yaw']); st['y'] += st['jump'] * math.sin(st['yaw']); st['jump'] = 0.0

    def rotate(deg):
        st['yaw'] += math.radians(deg); calls.append(('rot', round(deg, 1)))
        return deg

    def gather(kind, n=10, timeout=8.0):
        c_, s_ = math.cos(st['yaw']), math.sin(st['yaw'])
        cx, cy = st['x'] + CAM_AHEAD * c_ - CAM_LEFT * s_, st['y'] + CAM_AHEAD * s_ + CAM_LEFT * c_
        ahead = CAM_H / math.tan(CAM_DOWN)
        look = (cx + ahead * c_, cy + ahead * s_, 0.0)
        T = cam_T((cx, cy, CAM_H), look)
        for i in range(4):
            RAW.append((render(T, shape, noise=0.001, seed=i), K, T))
        return [dict(ok=True)] * 4

    def confirm(kind, near=None, near_r=0.10, allow_grip_zone=False, avoid=None):
        gather(kind)
        calls.append(('confirm', tuple(round(v, 3) for v in near)))
        return [dict(candidates=[dict(xy=near)])], '4장', None

    class Seen:
        def plan(self, s, g, **kw):
            ok = plan_ok[len([c for c in calls if c[0] == 'plan'])]
            calls.append(('plan', tuple(round(v, 3) for v in g), ok))
            return ([tuple(g)], math.dist(s, g)) if ok else (None, '도착 둘레가 본 빈 바닥이 아님(가짜)')

    def follow_route(route, label, goal):
        st['x'], st['y'] = route[-1][0] + arrive_err[0], route[-1][1] + arrive_err[1]; calls.append(('route', label))   # .04 안 도착 오차
        return 0

    def forward_back(d):
        st['n_back'] += 1
        if not back_ok:
            return False
        st['x'] -= d * math.cos(st['yaw']); st['y'] -= d * math.sin(st['yaw'])
        return True

    def grasp_tail(*args, **kw):
        calls.append(('grasp_tail', args, kw)); return 0

    a = types.SimpleNamespace(item=item, orientation='lying', shape='measured', premeasure_x=0.42, grasp_dy=0.0, vx=0.08,
                              no_photo=True, lying_j1=False)   # J1-DIAG-01: --lying-j1 기본 꺼짐(켠 경우는 test_lying_j1_hook)
    env = dict(M, a=a, LG=LG, LP=LP, NS=NS, OAR=OAR, arm_ik=arm_ik, RAW=RAW, json=__import__('json'), os=os,
               target_of=lambda res: res[0]['candidates'][0]['xy'], logical_now=lambda: ([0.0, -1.0, 0.3, 0.7], 0.0),
               home_of=lambda q: 'front', FRONT_REF=[0.0, -1.0, 0.3, 0.7], B_REF=[0.0, 0.0, 0.0, 0.0], ITEM_T=[None],
               af_begin=lambda *x, **k: None, af_end=lambda *x, **k: None, af_stage=lambda *x, **k: None, TEACH=dict(goal=None), tf_pt=tf_pt, RUNLOG=[],
               pose=pose, spin=spin, send=send, stop=stop, check=lambda: None, front=lambda: 2.0, SPD=1.0, rotate=rotate,
               gather=gather, confirm=confirm, SEEN=[Seen()], follow_route=follow_route, ROUTE=[], FAR=(1e9, 1e9),
               forward_back=forward_back, save_photo=lambda tag, kind='item', extra=None: calls.append(('photo', tag)),
               grasp_tail=grasp_tail, PICKED=[None], mono=lambda: st['t'], print=lambda *x, **k: None,
               LOWOBS=dict(on=False, cnt={}, item_r=0.12, n=0, blocks=0), lowobs_tick=lambda: None,   # O4-STRAIGHT-01: 지도 길 없으면 직선(가짜 감시 끔)
               lowobs_blocked=lambda *x: 'clear',
               fresh_wait=lambda *x, **k: FRESH_CALLS.append(x[0] if x else None))   # O4-FRESH-01: 부른 자리 기록(새 값 흉내)
    if not near and 'NEAR_D_MAX' in env:
        env['NEAR_D_MAX'] = 9.0   # O4-NEAR-01: 다가가기는 test_o4_near가 봄 — 여기 H·S 시험은 찾은 자리에서 바로 재기(이전 뜻 그대로)
    exec(compile(ast.Module([NESTED['pick_lying']], []), str(SRC), 'exec'), env)
    return env, st, calls


def first_res(env):
    return [dict(candidates=[dict(xy=(1.0, -0.02))])]


# H1
env, st, calls = make_env()
rc = env['pick_lying'](first_res(env))
gt = [c for c in calls if c[0] == 'grasp_tail']
check('H1 누운 콜라 → grasp_tail', rc == 0 and len(gt) == 1, (rc, [c for c in calls if c[0] != 'photo'], env['RUNLOG'][-2:]))
if gt:
    gx, gy, gz, phi, jg, jp, jl, q0, bf, MEAS, grip_w, extra = gt[0][1]
    r = math.hypot(gx, gy)
    check('H1 r가 O2 창 [.275, .305] 안', .275 <= r <= .305, r)
    check('H1 φ .9 그대로·IK 세 자세', phi == .9 and jg is not None and jp is not None and jl is not None, phi)
    check('H1 높이 = 바닥 + H/2 + dz(0)', abs(gz - (-Z1 + .02625)) < 1e-9, gz)
    check('H1 닫는 폭 .0525·넣는 깊이 .08·놓기 창 기록', grip_w == .0525 and extra['inside'] == .08 and extra['drop_window'] == [.0765, .1195]
          and extra['lying'] == 'coke250_lying', extra)
    check('H1 jg가 φ .9 IK와 같음', np.allclose(jg, arm_ik.ik_phi(gx, gy, gz, .9)))
plans = [c for c in calls if c[0] == 'plan']
check('H1 끝 쪽 자리는 축 선 위(y≈0)', plans and abs(plans[0][1][1]) < .03, plans)
lrec = next(r_['lying'] for r_ in env['RUNLOG'] if 'lying' in r_ and 'flow' in r_['lying'])
check('H1 기록: 잰 뒤 이동 ≤ .20·견딤 기록', lrec['moved_since_measure_m'] <= .20 and 'variant' in lrec, lrec.get('moved_since_measure_m'))
gtr = next(r_ for r_ in env['RUNLOG'] if 'grasp_target_link1' in r_)
check('H1 RUNLOG 잡기 기록에 견딤·인식 가정', 'tol_lat' in str(gtr['lying']['grasp']) or 'lat' in str(gtr['lying']['grasp']), gtr['lying'])
check('H1 PICKED 설정', env['PICKED'][0] is not None)

# H2
env, st, calls = make_env(jump=0.02)
rc = env['pick_lying'](first_res(env))
lrec = next(r_['lying'] for r_ in env['RUNLOG'] if 'lying' in r_ and 'flow' in r_['lying'])
check('H2 미끄러져 창 밖 → 뒤로 맞춤 → grasp_tail', rc == 0 and st['n_back'] == 1 and lrec['first']['ok'] is False and lrec['fix']['ok'],
      (rc, lrec.get('first'), lrec.get('fix')))
check('H2 맞춤 거리 −.02 근처', 'fix' in lrec and abs(lrec['fix']['dx'] + 0.02) < 0.006, lrec.get('fix'))

# H3
env, st, calls = make_env(jump=0.02, back_ok=False)
rc = env['pick_lying'](first_res(env))
check('H3 후진 막힘 → 창 밖 → 14, grasp_tail 없음', rc == 14 and not any(c[0] == 'grasp_tail' for c in calls)
      and any(r_.get('pick_stop') == 'lying_window' for r_ in env['RUNLOG']), (rc, env['RUNLOG'][-1]))

# H4
env, st, calls = make_env(plan_ok=(False, False))
rc = env['pick_lying'](first_res(env))
check('H4 끝 쪽 자리 길 없음 → 14, 직진 0·재기 1번만', rc == 14 and st['n_send'] == 0 and not any(c[0] == 'confirm' for c in calls), (rc, calls))

# H5 --shape off(기본): 지금처럼 세운 물품만
pk = NESTED['pick']
g = dict(M, a=types.SimpleNamespace(item='coke250', orientation='lying', shape='off'), target_of=lambda res: (1.0, 0.0),
         pick_lying=lambda *x: (_ for _ in ()).throw(AssertionError('불림')), print=lambda *x, **k: None)
exec(compile(ast.Module([pk], []), str(SRC), 'exec'), g)
check('H5 --shape off·누운 물품 → 7(지금과 같음), pick_lying 안 부름', g['pick']([dict(ok=True, candidates=[dict(top=.05)])]) == 7)
g['a'].shape = 'measured'
g['pick_lying'] = lambda res, bf: ('lying', bf)
check('H5 --shape measured·누운 물품 → pick_lying', g['pick']([], 'B') == ('lying', 'B'))
g['a'].orientation = 'standing'
g.update(logical_now=lambda: ([9.0] * 4, 0.0), home_of=lambda q: None)
check('H5 --shape measured·세운 물품 → 지금 길(팔 자세 검사까지 감 → 7)', g['pick']([dict(ok=True, candidates=[dict(top=.13)])]) == 7)

# H6 정적
gts = ast.get_source_segment(text, NESTED['grasp_tail'])
pks = ast.get_source_segment(text, pk)
dls = ast.get_source_segment(text, NESTED['deliver'])
rcs = ast.get_source_segment(text, NESTED['reset_cycle'])
check('H6 pick은 grasp_tail(…, ITEM_GRIP_W[a.item])로 넘김(세운 물품 폭 그대로)',
      'return grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, ITEM_GRIP_W[a.item])' in pks)
check('H6 grasp_tail 닫기 = grip_close_g3(grip_w)·Gd에 G_extra', 'grip_close_g3(grip_w)' in gts and '**(G_extra or {})' in gts
      and 'ITEM_GRIP_W' not in gts)
check('H6 deliver 넣는 깊이 ins_t 세 곳·기록', dls.count('ins_t') >= 4 and "G.get('inside', BIN_INSIDE)" in dls and 'BIN_INSIDE - 0.02' not in dls
      and 'in_drop_window' in dls)
check("H6 reset 다시 잡기 폭 G.get('grip_w')", "grip_close_g3(G.get('grip_w', ITEM_GRIP_W[a.item]))" in rcs)
check('H6 --shape 기본 off', "ap.add_argument('--shape', default='off', choices=['off', 'measured']" in text)
check("H6 RAW는 --shape measured일 때만 채움", "if a.shape == 'measured':\n            RAW.append(" in text)

# H7~H9 Lv3 O4 F4
def run_lower(sag_of, ik_fail=None):
    """H1과 같은 흐름으로 grasp_tail까지 간 뒤 넘겨받은 lower()를 가짜 팔(처짐)로 실행. sag_of(label) → 실제가 명령보다 낮은 m."""
    env, st, calls = make_env()
    rc = env['pick_lying'](first_res(env))
    gt = [c for c in calls if c[0] == 'grasp_tail']
    assert rc == 0 and gt and 'lower' in gt[0][2], (rc, env['RUNLOG'][-1:])
    gx, gy, gz, phi = gt[0][1][:4]
    act = dict(q=None); log = []

    def arm_to(j, t, label, tol=0.2):
        p, ph = arm_ik.fk(j)
        q = arm_ik.ik_phi(p[0], p[1], p[2] - sag_of(label), ph)
        act['q'] = q if q is not None else list(j); log.append(label)

    real = arm_ik
    if ik_fail is not None:
        env['arm_ik'] = types.SimpleNamespace(fk=real.fk, ik=real.ik, ik_phi=lambda x, y, z, ph: None if ik_fail(z, gz) else real.ik_phi(x, y, z, ph))
    env.update(arm_to=arm_to, logical_now=lambda: (act['q'], 0.0), go_home=lambda *x, **k: log.append('home'))
    out = gt[0][2]['lower']()
    rl = next(r_['lying_lower'] for r_ in env['RUNLOG'] if 'lying_lower' in r_)
    return out, rl, log, (gx, gy, gz, phi), act


out, rl, log, (gx, gy, gz, phi), act = run_lower(lambda label: 0.0145)
pf, phf = arm_ik.fk(act['q'])
check('H7 처짐 1.45 cm: +.03에서 dz_sag ≈ .0145 잼', abs(rl['stage']['dz_sag'] - 0.0145) < 0.001, rl.get('stage'))
check('H7 보정 뒤 실제 패드 높이 ≈ 목표(±1 mm)', abs(pf[2] - gz) < 0.001, (pf[2], gz))
check('H7 손가락–바닥 여유 ≥ .002(누운 콜라 명목 ≈ 9.5 mm)', rl['final']['clearance'] is not None and rl['final']['clearance'] >= 0.002
      and abs(rl['final']['clearance'] - 0.0095) < 0.0015, rl.get('final'))
check('H7 (None, 보정 관절)·위로 안 감·복귀 안 함', out[0] is None and out[1] is not None and '4x/위로(+.06)' not in log and 'home' not in log
      and log[:2] == ['4a/내리기(목표 +0.03)', '4b/내리기(처짐 보정)'], (out[0], log))
cmd_z = arm_ik.fk(out[1])[0][2]
check('H7 보정 명령은 목표보다 처짐만큼 높음', abs(cmd_z - gz - 0.0145) < 0.001, (cmd_z, gz))
out, rl, log, _, _ = run_lower(lambda label: 0.0145, ik_fail=lambda z, gz_: gz_ + 0.005 < z < gz_ + 0.025)
check('H8 보정 목표 IK 없음 → 14, 최종 내리기 없음·위로·복귀', out == (14, None) and '4b/내리기(처짐 보정)' not in log
      and log[-2:] == ['4x/위로(+.06)', 'home'] and '처짐 보정 목표' in rl.get('abort', ''), (out, log, rl.get('abort')))
out, rl, _, _, _ = run_lower(lambda label: 0.0145, ik_fail=lambda z, gz_: z > gz_ + 0.02)
check('H8b +.03 자세 IK 없음 → 14, 내리지 않음', out == (14, None) and '+0.03' in rl.get('abort', ''), rl.get('abort'))
out, rl, log, _, _ = run_lower(lambda label: 0.0145 + (0.010 if label.startswith('4b') else 0.0))
check('H9 도착 뒤 처짐 더 큼 → 여유 < .002 → 닫지 않고 위로(+.06)·복귀, 14', out == (14, None) and rl['final']['clearance'] < 0.002
      and log[-2:] == ['4x/위로(+.06)', 'home'] and '손가락–바닥 여유' in rl.get('abort', ''), (out, rl.get('final'), log))
gts2 = ast.get_source_segment(text, NESTED['grasp_tail'])
check('H9b grasp_tail: lower 있으면 lower만, 없으면 원래 내리기·처짐 보정(세운 물품 그대로)',
      'if lower is not None:' in gts2 and 'code_, jg = lower()' in gts2 and gts2.count("'4/내리기'") == 1 and gts2.count('sag_aim(') == 1)

print('ALL PASS' if not FAILS else f'FAILS {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
