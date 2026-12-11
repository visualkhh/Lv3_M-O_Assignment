"""O4-NEAR-01 가짜 시험 — 누운 물품을 찾은 거리가 NEAR_D_MAX보다 멀면 NEAR_D_GOAL까지 다가가 다시 찾은 뒤 O1 재기.
test_lying_hook의 가짜 차체·카메라를 그대로 씀. 로봇·ROS 0. python3로 실행.
N1 .80 m에서 찾음 → 다가가(.45) → confirm 다시 찾기 → 그다음 끝 쪽 자리·재기·grasp_tail
N2 .47 m에서 찾음 → 다가가지 않음(지금과 같음)
N3 다가간 뒤 다시 못 찾음 → 14, 팔·끝 쪽 자리 0
N4 다가가는 길 낮은 장애물 → lowobs_blocked('누운 물품 가까이', stop_x = .45 − link1) → 비면 계속
N5 바퀴가 안 나감(Pi 안전 정지 흉내) → 2 s 뒤 그 자리에서 다시 찾음(end stall)
N6 정적: 상수 .50/.45가 시야 검증 범위 안, 다가가기가 run_flow 앞
N7 (Lv3 O4-NEAR-01 조건 1, FAR-LOOK-01 합침 대비) 1.40 m에서 찾음 → .45까지 직선 접근(vx 기본 .06)이 40 s 상한 안에 arrive → 다시 찾기
N8 같은 1.40 m 접근: 멈출 자리 바로 앞(차체가 마지막에 덮는 곳) 낮은 장애물 칸을 출발 자리에서 바로 잡음 = 띠가 접근 거리 전체를 덮음
"""
import json
import math
import os
import sys
from pathlib import Path

HERE = Path(__file__).resolve()
HOOK = HERE.parent / 'test_lying_hook.py'
sys.path.insert(0, str(HOOK.parent))
src = HOOK.read_text().split('\n# H1\n')[0]
G = {'__file__': str(HOOK), '__name__': 'hook'}
exec(compile(src, str(HOOK), 'exec'), G)
make_env, check, FAILS, first_res = G['make_env'], G['check'], G['FAILS'], G['first_res']
SRC = G['SRC']


def near_recs(env):
    return [r['lying_near'] for r in env['RUNLOG'] if 'lying_near' in r]


def idx(calls, kind):
    return next((i for i, c in enumerate(calls) if c[0] == kind), None)


# N1
env, st, calls = make_env(start=(1.0, -0.82, math.pi / 2), near=True)
rc = env['pick_lying'](first_res(env))
nr = near_recs(env)
check('N1 .80 m → 다가가기 기록 ok', len(nr) == 1 and nr[0]['ok'] and abs(nr[0]['d_found'] - .80) < .005, nr)
check('N1 멈춘 거리 .45 근처(.44~.456)', nr and .44 <= nr[0]['d_now'] <= .456, nr)
i_c, i_p = idx(calls, 'confirm'), idx(calls, 'plan')
check('N1 다시 찾기(confirm)가 끝 쪽 자리 계획보다 먼저', i_c is not None and i_p is not None and i_c < i_p, calls[:8])
check('N1 이어서 grasp_tail', rc == 0 and any(c[0] == 'grasp_tail' for c in calls), (rc, env['RUNLOG'][-1]))
lrec = next(r_['lying'] for r_ in env['RUNLOG'] if 'lying' in r_ and 'flow' in r_['lying'])
check('N1 lying 기록에 odom_near', 'odom_near' in lrec, list(lrec))

# N2
env, st, calls = make_env(start=(1.0, -0.47, math.pi / 2), near=True)
rc = env['pick_lying'](first_res(env))
i_c, i_p = idx(calls, 'confirm'), idx(calls, 'plan')
check('N2 .47 m → 다가가지 않음(기록 없음·첫 confirm은 끝 쪽 자리 뒤)', not near_recs(env) and i_p is not None and (i_c is None or i_c > i_p), calls[:6])
check('N2 grasp_tail(지금과 같음)', rc == 0 and any(c[0] == 'grasp_tail' for c in calls), rc)

# N3
env, st, calls = make_env(start=(1.0, -0.82, math.pi / 2), near=True)
c0 = env['confirm']
env['confirm'] = lambda kind, near=None, near_r=0.10, allow_grip_zone=False, avoid=None: (calls.append(('confirm', 'none')), (None, '후보 없음(가짜)', None))[1]
rc = env['pick_lying'](first_res(env))
nr = near_recs(env)
check('N3 다시 못 찾음 → 14, grasp_tail·끝 쪽 자리 0', rc == 14 and not any(c[0] in ('grasp_tail', 'plan', 'route') for c in calls), (rc, calls))
check('N3 기록 ok False·pick_stop·사진', nr and nr[0]['ok'] is False and any(r.get('pick_stop') == 'lying' for r in env['RUNLOG'])
      and ('photo', 'lyingskip') in calls, (nr, calls))

# N4
env, st, calls = make_env(start=(1.0, -0.82, math.pi / 2), near=True)
CELL = G['M']['LOWOBS_CELL']; NEED = G['M']['LOWOBS_NEED']
L = dict(on=True, cnt={(math.floor(1.0 / CELL), math.floor(-0.50 / CELL)): NEED + 2}, item_r=0.1665, n=0, blocks=0, photos=0, tried=set())
env['LOWOBS'] = L
env['lowobs_tick'] = lambda: L.__setitem__('n', L['n'] + 1)
BL = []


def blocked(hits, t_of, stop_x, label):
    BL.append((label, round(stop_x, 3), round(hits[0][1], 3))); L['blocks'] += 1; L['cnt'].clear(); return 'clear'


env['lowobs_blocked'] = blocked
rc = env['pick_lying'](first_res(env))
nr = near_recs(env)
check('N4 낮은 장애물 → lowobs_blocked(누운 물품 가까이, stop_x .542)', BL and BL[0][0] == '누운 물품 가까이' and abs(BL[0][1] - (0.45 - G['LX'])) < 1e-6, BL)
check('N4 비면 계속 다가가 도착·기록(blocks 1·장 > 0)', nr and nr[0]['ok'] and nr[0]['end'] == 'arrive' and nr[0]['lowobs_blocks'] == 1 and nr[0]['lowobs_frames'] > 0, nr)

# N5
env, st, calls = make_env(start=(1.0, -0.82, math.pi / 2), near=True)
s0 = env['send']
env['send'] = lambda v, w: s0(0.0, w)   # 명령은 가지만 바퀴가 안 나감
rc = env['pick_lying'](first_res(env))
nr = near_recs(env)
check('N5 안 다가감 → 2 s 뒤 stall, 그 자리에서 다시 찾음', nr and nr[0]['end'] == 'stall' and nr[0]['ok'] and abs(nr[0]['d_now'] - .80) < .005, nr)
check('N5 시간 상한 40 s 안(가짜 시계 < 10 s)', st['t'] < 60, st['t'])

# N7 1.40 m → .45 (FAR-LOOK-01 합침 대비)
env, st, calls = make_env(start=(1.0, -1.42, math.pi / 2), near=True)
env['a'].vx = 0.06   # search_spin --vx 기본
T_C = []
c7 = env['confirm']
env['confirm'] = lambda *x, **k: (T_C.append(st['t']), c7(*x, **k))[1]
rc = env['pick_lying'](first_res(env))
nr = near_recs(env)
check('N7 1.40 m → arrive·다시 찾음·d_now .44~.456', nr and nr[0]['ok'] and nr[0]['end'] == 'arrive' and abs(nr[0]['d_found'] - 1.40) < .005
      and .44 <= nr[0]['d_now'] <= .456, nr)
check('N7 접근(회전·직진·멈춤 .8 s) 40 s 상한 안(가짜 시계)', T_C and T_C[0] < 40.0, T_C[:1])
check('N7 이어서 grasp_tail', rc == 0 and any(c[0] == 'grasp_tail' for c in calls), rc)
print(f'  N7 접근 시간(가짜 시계) {T_C[0] if T_C else None:.1f} s, 거리 {1.40 - .45:.2f} m')

# N8 띠가 접근 거리 전체를 덮음
env, st, calls = make_env(start=(1.0, -1.42, math.pi / 2), near=True)
env['a'].vx = 0.06
FRONT_E = G['M']['FOOT'][1]
y_last = -0.02 - 0.45 + FRONT_E - 0.03   # 멈춘 차체 앞 끝 바로 앞(마지막 3 cm에 덮는 곳)
L = dict(on=True, cnt={(math.floor(1.0 / CELL), math.floor(y_last / CELL)): NEED + 2}, item_r=0.1665, n=0, blocks=0, photos=0, tried=set())
env['LOWOBS'] = L
env['lowobs_tick'] = lambda: L.__setitem__('n', L['n'] + 1)
BL8 = []


def blocked8(hits, t_of, stop_x, label):
    BL8.append((round(st['y'], 3), round(hits[0][3], 3))); L['cnt'].clear(); return 'clear'


env['lowobs_blocked'] = blocked8
rc = env['pick_lying'](first_res(env))
nr = near_recs(env)
check('N8 멈출 자리 앞 장애물을 출발 자리(y −1.42)에서 바로 잡음', BL8 and abs(BL8[0][0] + 1.42) < .01, (BL8, y_last))
check('N8 그 칸은 차체 앞 끝에서 약 .9 m 앞(띠 = 접근 거리 전체)', BL8 and BL8[0][1] > .85, BL8)
check('N8 비면 계속 → arrive', nr and nr[0]['ok'] and nr[0]['end'] == 'arrive', nr)

# N6 정적
M = G['M']
check('N6 상수 .50/.45', M.get('NEAR_D_MAX') == 0.50 and M.get('NEAR_D_GOAL') == 0.45, (M.get('NEAR_D_MAX'), M.get('NEAR_D_GOAL')))
fov = HERE.parents[4] / 'artifacts' / 'o4_near_v1' / 'near_fov.json'
if fov.exists():
    rows = json.load(open(fov))['rows']
    ok_all = all(any(r['d'] == M['NEAR_D_GOAL'] and r['all_ok'] for r in rows[k]) for k in rows)
    check('N6 .45에서 누운 콜라·초코·포켓볼 모두 전체 보임(near_fov.json)', ok_all, {k: [r for r in v if r['d'] == .45] for k, v in rows.items()})
else:
    print('SKIP N6 near_fov.json 없음(artifacts 없는 clone)')
text = Path(SRC).read_text()
i_n = text.find("near_first(t)"); i_f = text.find("out = LP.run_flow(ctx, t)")
check('N6 다가가기가 run_flow 앞', 0 < i_n < i_f, (i_n, i_f))
print('ALL PASS' if not FAILS else f'FAILS {len(FAILS)}: {FAILS}')
sys.exit(1 if FAILS else 0)
