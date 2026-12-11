#!/usr/bin/env python3
"""12-10 밤 BIN-RESET-01(사용자 "캔을 내려놓은뒤 다시 잡고 일정 범위의 랜덤한 곳에 놓은 뒤 출발위치로 돌아가게 하고 끝내자"):
search_spin reset_cycle·reset_pick_spot·reset_return·follow_route를 꺼내 가짜 바퀴·팔로 돌림(본 바닥 지도는 진짜 nav_seen)."""
import ast, math, random, sys, types
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / 'pi'))
import nav_seen as NS   # noqa: E402
SRC = HERE.parent / 'pi' / 'search_spin.py'
src = SRC.read_text(); tree = ast.parse(src)
main = next(n for n in tree.body if isinstance(n, ast.FunctionDef) and n.name == 'main')
NESTED = {n.name: n for n in main.body if isinstance(n, ast.FunctionDef)}
ok = 0; n = 0
def check(name, cond, info=''):
    global ok, n
    n += 1; ok += bool(cond); print('PASS' if cond else 'FAIL', name, info)

MOD = {n.name: n for n in tree.body if isinstance(n, ast.FunctionDef)}
_m = dict(math=math)
exec(compile(ast.Module([MOD['retrace_points']], []), str(SRC), 'exec'), _m)
SS_retrace_points = _m['retrace_points']
class Abort(Exception): pass
class Detour(Exception): pass

def world(F_r=1.6, code=13, put=True, bin_c=(1.3, 0.0), start=(0.0, 0.0, 0.0), here=(0.8, 0.0, 0.0), seed=7, tip=0.30):
    sm = NS.SeenFloor()
    c = sm.cell
    for ix in range(int(-F_r / c), int(F_r / c)):
        for iy in range(int(-F_r / c), int(F_r / c)):
            if math.hypot((ix + .5) * c, (iy + .5) * c) < F_r:
                sm.F.add((ix, iy))
    st = dict(x=here[0], y=here[1], yaw=here[2], back=0.15); log = []
    RT = [[tuple(start[:2])]]   # BIN-RESET-02 RTRAIL: 출발부터 지나온 길
    def pose(): return (st['x'], st['y'], st['yaw'])
    def mv(x, y):
        RT[0].append((x, y)); st['x'], st['y'] = x, y
    def forward_back(d):   # 가짜 후진: st['back'] m만 감(뒤 막힘 흉내), 0이면 시작도 안 함(False)
        if st['back'] <= 0:
            log.append(('back', 0.0)); return False
        b = min(d, st['back']); mv(st['x'] - math.cos(st['yaw']) * b, st['y'] - math.sin(st['yaw']) * b); log.append(('back', round(b, 3))); return True
    def carry_goto(wp_of, label, tol=0.04, rest_of=0.0, goal=None):
        wp = wp_of() if callable(wp_of) else wp_of
        st['yaw'] = math.atan2(wp[1] - st['y'], wp[0] - st['x']); mv(*wp)
        log.append(('go', label, (round(wp[0], 3), round(wp[1], 3))))
    def rotate(deg):
        st['yaw'] = math.remainder(st['yaw'] + math.radians(deg), 2 * math.pi); log.append(('rot', round(deg, 1)))
    RUNLOG = [dict(bin_put_back='x', code=code)] if put else []
    env = dict(np=np, math=math, random=random, time=types.SimpleNamespace(time_ns=lambda: 123), NS=NS, SEEN=[sm], START=[start],
               BREF=[dict(center=bin_c)] if bin_c else [None], ROUTE=[], RUNLOG=RUNLOG, CARRY=[None], ITEM_HALF_W={'coke250': 0.026},
               ITEM_GRIP_W={'coke250': 0.0525}, GRIP_OPEN_CMD=0.018, Detour=Detour, Abort=Abort, pose=pose, carry_goto=carry_goto, rotate=rotate,
               forward_back=forward_back, RTRAIL=RT, PLACED=[None], FOOT=(-0.205, 0.077, -0.155, 0.155), RESET_BACK=0.15,
               CORNER_R=math.hypot(0.077, 0.155), RETRACE_HW=0.12, RETRACE_TURN_R=0.26, retrace_points=SS_retrace_points, path_len=lambda pts: sum(math.dist(p, q) for p, q in zip(pts, pts[1:])),
               leave_home=lambda q0: log.append(('leave_home',)), grip_to=lambda v, label, wait=1.5: log.append(('grip', label)),
               arm_to=lambda q, d, label, tol=0.15: log.append(('arm', label)), go_home=lambda q0: log.append(('home',)),
               grip_close_g3=lambda w: (log.append(('close',)), True)[1], spin=lambda dt: None,
               tf_pt=lambda t, s_, p: [tip, 0.0, 0.05], save_photo=lambda *x, **k: log.append(('photo', x[0])),
               carry_pose=lambda ik, gx, gz, phi: (0.28, 0.08, 0.55, 'JC'), arm_ik=types.SimpleNamespace(ik_phi=None),
               print=lambda *x, **k: None, a=types.SimpleNamespace(item='coke250', reset_rmin=0.5, reset_rmax=1.0, reset_seed=seed, bin_max_carry=3.0))
    for nm in ('follow_route', 'seg_dist', 'retrace_home', 'reset_back_off', 'reset_pick_spot', 'reset_return', 'reset_cycle'):
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), env)
    env['FAR'] = (1e9, 1e9)
    return env, st, log, sm

G = dict(gx=0.30, gz=0.02, phi=0.75, jg='JG', jp='JP', jl='JL')
env, st, log, sm = world()
env['reset_cycle'](G, [0, 0, 0, 0], 13)
rec = next(r['reset'] for r in env['RUNLOG'] if 'reset' in r)
ret = next(r['reset_return'] for r in env['RUNLOG'] if 'reset_return' in r)
labels = [l[1] if len(l) > 1 else l[0] for l in log]
i = labels.index
check('R1 내려놓은 뒤: 다시 잡기 순서 열기→물품 위→내리기→닫기→들기', i('원위치/열기') < i('원위치/물품 위') < i('원위치/내리기') < labels.index('close') < i('원위치/들기'), labels[:8])
P = rec['spot']['P']
check('R1 무작위 자리: 출발점에서 .5~1.0 m·수거함 .5 m 밖', 0.5 - 1e-6 <= math.dist(P, (0, 0)) <= 1.0 + 1e-6 and math.dist(P, (1.3, 0)) >= 0.5, P)
check('R1 운반 자세 → 길 따라감 → 들기 자세 → 내려놓기 → 놓기 → 위로 → 복귀 순서',
      i('원위치/운반 자세') < i('원위치/들기 자세') < i('원위치/내려놓기') < i('원위치/놓기') < i('원위치/위로') and any(l[0] == 'go' and '무작위' in l[1] for l in log), labels)
check('R1 놓은 자리 = 고른 자리(같은 관절, 손끝 차체 앞 .30)', math.dist(rec['placed_odom'], P) < 0.03, (rec['placed_odom'], P))
check('R1 출발 자리로 돌아옴·방향 맞춤(거리·방향 차 0)', ret['err']['d'] < 1e-6 and abs(ret['err']['deg']) < 1e-6, ret['err'])
check('R1 씨앗 기록·사진 resetgrab·resetplace·resetend', rec['seed'] == 7 and [l[1] for l in log if l[0] == 'photo'] == ['resetgrab', 'resetplace', 'resetend'])
env2, st2, log2, _ = world()
env2['reset_cycle'](G, [0, 0, 0, 0], 13)
check('R1 같은 씨앗이면 같은 자리', next(r['reset'] for r in env2['RUNLOG'] if 'reset' in r)['spot']['P'] == P)
for l in log:
    if l[0] == 'go':
        k = sm._cells(sm._to_map([l[2]]))
check('R1 가는 경유점이 모두 본 바닥 칸', all(sm.free(k) for l in log if l[0] == 'go' for k in sm._cells(sm._to_map([l[2]]))))

env, st, log, _ = world(code=0, put=False)
env['reset_cycle'](G, [0, 0, 0, 0], 0)
check('R2 수거함에 넣음(0): 다시 잡지 않고 출발 자리로만', not any(l[0] in ('close',) for l in log) and (st['x'], st['y']) == (0.0, 0.0) and
      next(r['reset'] for r in env['RUNLOG'] if 'reset' in r)['regrab'] is False, log)

env, st, log, _ = world(F_r=1.6)   # 범위 2.0~2.5 m는 본 바닥 밖 → 자리 없음(처음엔 본 바닥을 .45로 줄여 흉내 냈다가 돌아갈 길까지 없어져 실패 — 시험 장면 잘못)
env['a'].reset_rmin, env['a'].reset_rmax = 2.0, 2.5
env['reset_cycle'](G, [0, 0, 0, 0], 13)
rec = next(r['reset'] for r in env['RUNLOG'] if 'reset' in r)
labels = [l[1] if len(l) > 1 else l[0] for l in log]
check('R3 자리 못 고름 → 그 자리에 다시 내려놓고(운반 없음) 출발 자리로', isinstance(rec['spot'], dict) and rec['spot'].get('fail')
      and '원위치/운반 자세' not in labels and '원위치/놓기' in labels and (st['x'], st['y']) == (0.0, 0.0), rec['spot'])

env, st, log, _ = world(F_r=1.6)
env['SEEN'][0] = None
r = env['reset_return'](9)
check('R4 본 바닥 지도 없음 → 돌아가지 않음(False)', r is False and (st['x'], st['y']) == (0.8, 0.0))

# R6: 출발 자리 둘레가 차체 끝 .257까지만 지나간 칸(R)이고 그 밖 띠는 못 본 칸 → 그래도 돌아옴(도착 회전 원 검사 안 함)
env, st, log, sm = world(F_r=1.6)
c = sm.cell
for k in list(sm.F):
    d = math.hypot((k[0] + .5) * c, (k[1] + .5) * c)
    if d < 0.40:
        sm.F.discard(k)
        if d < 0.257:
            sm.R.add(k)
        if (k[0] + .5) * c > 0 and abs((k[1] + .5) * c) < 0.30:   # 출발해서 +x로 떠난 길: 카메라가 앞을 보며 지나간 띠(처음 장면은 이것까지 지워 현실보다 엄격했음)
            sm.F.add(k)
st.update(x=0.8, y=0.0, yaw=0.0)
r = env['reset_return'](13)
check('R6 출발 자리 둘레 .257 밖이 못 본 칸이어도 돌아옴(도착 .20 면제·회전 원 검사 없음)', r is True and math.hypot(st['x'], st['y']) < 1e-6, next(x['reset_return'] for x in env['RUNLOG'] if 'reset_return' in x).get('len'))
# R7: 출발 자리 둘레에 장애물 칸(O)이 있으면 면제 안 됨
env, st, log, sm = world(F_r=1.6)
sm.O.add((0, 0)); sm.F.discard((0, 0))
r = env['reset_return'](13)
check('R7 출발 자리 칸이 장애물이면 돌아가지 않음', r is False and st['x'] == 0.8)

# ---- BIN-RESET-02 (run 211025: 무작위 자리에 놓은 뒤 출발 자리까지 본 바닥 길 없음 → 그 자리에서 끝) ----
import json
D = json.load(open(HERE / 'data' / 'reset_211025_trail.json'))
z = np.load(HERE / 'data' / 'seenmap_reset_211025.npz')
def real_map():
    sm = NS.SeenFloor(cell=float(z['cell']))
    sm.F = set(map(tuple, z['F'].tolist())); sm.O = set(map(tuple, z['O'].tolist())); sm.R = set(map(tuple, z['R'].tolist())); sm.M = z['M']
    return sm
def real_world(seed=None):
    env, st, log, _ = world(start=tuple(D['start']), here=tuple(D['here']), bin_c=tuple(D['bin_center']), seed=seed or D['seed'], tip=D['off'][0])
    sm = real_map(); env['SEEN'][0] = sm
    tr = [tuple(D['start'][:2])]
    for q in D['odom']:
        env['trail_add'](tr, q)
    env['RTRAIL'][0][:] = tr
    env['a'].bin_max_carry = 1.5
    return env, st, log, sm
_t = dict(math=math, TRAIL_STEP=0.05)
exec(compile(ast.Module([MOD['trail_add']], []), str(SRC), 'exec'), _t)
_orig_world = world
def world(*a_, **k_):
    env, st, log, sm = _orig_world(*a_, **k_); env['trail_add'] = _t['trail_add']; return env, st, log, sm

env, st, log, sm = real_world()
r = env['reset_return'](13, avoid=tuple(D['placed']))
rr = next(x['reset_return'] for x in env['RUNLOG'] if 'reset_return' in x)
check('R8a 재생 211025: 본 바닥 길은 그때처럼 없음(출발 둘레 .26~.6 m 카메라 22~26%만 봄)', rr.get('seen_why') == '본 빈 바닥 안에 길 없음', rr.get('seen_why'))
check('R8b 재생 211025: 그때 놓은 자리(0.79,0.20)면 되짚는 길이 콜라 옆을 지나 안 감(돌지도 않음)', r is False and '놓은 물품에서' in str(rr.get('len'))
      and not any(l[0] == 'rot' for l in log), rr.get('len'))
env, st, log, sm = real_world()
env['reset_cycle'](dict(gx=0.30, gz=0.02, phi=0.75, jg='JG', jp='JP', jl='JL'), [0, 0, 0, 0], 13)
rec = next(x['reset'] for x in env['RUNLOG'] if 'reset' in x)
rr = next(x['reset_return'] for x in env['RUNLOG'] if 'reset_return' in x)
check('R8c 재생 211025 같은 씨앗: 돌아갈 길이 콜라와 떨어진 자리를 고름 → 출발 자리 도착·방향 맞춤',
      isinstance(rec.get('spot'), dict) and not rec['spot'].get('fail') and rr.get('kind') == 'retrace' and rr.get('err', {}).get('d', 9) < 1e-6
      and abs(rr['err']['deg']) < 1e-6, (rec.get('spot'), rr.get('kind'), rr.get('len')))
pl = rec['placed_odom']
gos = [l[2] for l in log if l[0] == 'go' and '출발' in l[1]]
pts = [tuple(rr['here'][:2])] + gos
dmin = min(env['seg_dist'](pl, a_, b_) for a_, b_ in zip(pts, pts[1:]))
check('R8d 돌아가는 길 모든 구간이 놓은 콜라에서 .25+반폭 이상', dmin >= 0.25 + 0.026 - 1e-9, round(dmin, 3))
labels = [l[1] if len(l) > 1 else l[0] for l in log]
ip = labels.index('resetplace'); ib = next(i_ for i_, l in enumerate(log) if l[0] == 'back')
check('R9 놓은 뒤 먼저 곧장 후진 .15(돌기 전)·놓은 물품까지 ≥ 앞 모서리 .173+반폭+.03', ip < ib and log[ib][1] == 0.15 and not any(l[0] == 'rot' for l in log[ip:ib])
      and rec['back_d'] >= math.hypot(0.077, 0.155) + 0.026 + 0.03, (rec.get('back_d'), log[ip:ib + 2]))
check('R9b 놓은 물품을 본 바닥 지도 장애물 칸으로 넣음', any(math.dist(((k[0] + .5) * sm.cell, (k[1] + .5) * sm.cell) @ sm.M[:2, :2].T + sm.M[:2, 2], pl) < 0.02 for k in sm.O))
for back, nm in ((0.0, 'R10 뒤 막혀 후진 못 함'), (0.02, 'R11 덜 후진(.02, 손끝 .198이면 .218 < .229)')):
    env, st, log, sm = world(tip=0.198)
    st['back'] = back
    r = env['reset_cycle'](dict(gx=0.30, gz=0.02, phi=0.75, jg='JG', jp='JP', jl='JL'), [0, 0, 0, 0], 13)
    labels = [l[1] if len(l) > 1 else l[0] for l in log]
    ip = labels.index('resetplace')
    check(nm + ' → 돌지 않고 여기서 끝(False)', r is False and not any(l[0] in ('rot', 'go') for l in log[ip:])
          and not any('reset_return' in x for x in env['RUNLOG']), log[ip:])
# R12 본 바닥이 지나간 띠뿐(원 .25 못 들어감) → 지나온 길 되짚기로 돌아옴
env, st, log, sm = world()
c = sm.cell
sm.F = {k for k in sm.F if abs((k[1] + .5) * c) < 0.10 and -0.1 < (k[0] + .5) * c < 0.9}
env['RTRAIL'][0][:] = [(0.0, 0.0), (0.4, 0.0), (0.8, 0.0)]
r = env['reset_return'](9)
rr = next(x['reset_return'] for x in env['RUNLOG'] if 'reset_return' in x)
check('R12 본 바닥 길 없음 → 지나온 길 되짚기로 출발 자리 도착', r is True and rr['kind'] == 'retrace' and math.hypot(st['x'], st['y']) < 1e-6, rr)
# R13 지나간 뒤 그 길 띠에 새 장애물 칸 → 되짚지 않음
env, st, log, sm = world()
sm.F = {k for k in sm.F if abs((k[1] + .5) * c) < 0.10 and -0.1 < (k[0] + .5) * c < 0.9}
env['RTRAIL'][0][:] = [(0.0, 0.0), (0.4, 0.0), (0.8, 0.0)]
sm.O.add((int(0.6 / c), 0))
r = env['reset_return'](9)
rr = next(x['reset_return'] for x in env['RUNLOG'] if 'reset_return' in x)
check('R13 되짚는 길 띠 안 새 장애물 칸 → 돌아가지 않음', r is False and st['x'] == 0.8 and '띠 안 장애물' in str(rr.get('len')), rr.get('len'))
check('R14 RTRAIL: --reset일 때 출발 자세부터 기록·spin마다 trail_add·LO가 고침', 'RTRAIL[0] = [START[0][:2]] if a.reset else None' in src
      and 'trail_add(RTRAIL[0], pose()[:2])' in src and 'RTRAIL[0][:] = [NS.apply_pt(G, p) for p in RTRAIL[0]]' in src)
check('R5 인자·호출: --reset·rmin .5·rmax 1.0·seed, deliver 뒤 reset_cycle·빈손 9 뒤 reset_return, START LO 고침',
      "ap.add_argument('--reset', action='store_true'" in src and "'--reset-rmin', type=float, default=0.5" in src and "'--reset-rmax', type=float, default=1.0" in src
      and 'reset_cycle(Gd, q0, rc)' in src and 'reset_return(9)' in src and 'START[0] = (sx, sy, START[0][2] + math.atan2(G[1][0], G[0][0]))' in src)
print(f'{ok}/{n} passed')
sys.exit(0 if ok == n else 1)
