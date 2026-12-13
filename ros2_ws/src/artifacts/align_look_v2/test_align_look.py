"""ALIGN-LOOK-01 가짜 시험(로봇·ROS 0). test_lying_j1_hook의 가짜 환경(j1env: 보기 자세 카메라 그림·joint1 TF)을 그대로 쓰고
search_spin 후보(SS_O4)의 pick_lying을 돌림.
A1 다시 보기 켬·물품 그대로 → 보기(j1 0)→정면→grasp_tail(J1 없음), lying_align result grasp
A2 다시 보기에서 물품이 50° 틀어져 보임 + --lying-j1 → 정면 → J1 자리 → J1 잡기(grasp_tail), entry align, 바퀴 움직일 때 j1 0
A3 같은 경우 --lying-j1 꺼짐 → 정면으로 돌아와 14, grasp_tail 없음, pick_stop lying_align
A4 다시 보기 꺼짐(기본) → 보기 자세 팔 명령 없음(지금과 같음)
A5 중심 차 > .03 → J1(켜짐)
실행: SS_O4=<search_spin> python3 test_align_look.py  (저장소 또는 복사 트리의 tests 폴더 기준)"""
import math, os, sys
from pathlib import Path
T = Path(os.environ.get('HOOK_DIR', '/home/pa4/waffle-mpx-lyrical/lessons/13-react/demo_nav_pick_test_20261207/tests'))
HOOK = T / 'test_lying_j1_hook.py'
src = HOOK.read_text().split('\n# J0 ')[0]
G = {'__file__': str(HOOK), '__name__': 'j1hook'}
exec(compile(src, str(HOOK), 'exec'), G)
j1env, check, FAILS, first_res, SHAPE, gt_of, j1rec, LJ, WHEEL_J1 = (G[k] for k in ('j1env', 'check', 'FAILS', 'first_res', 'SHAPE', 'gt_of', 'j1rec', 'LJ', 'WHEEL_J1'))
SHAPE0 = SHAPE[0]


def alrec(env):
    return next((r['lying_align'] for r in env['RUNLOG'] if 'lying_align' in r), None)


def run(align=True, j1_on=True, turn_deg=None, shift=None, xr=None):
    SHAPE[0] = SHAPE0
    env, st, calls, ARM = j1env(plan_ok=(True,) * 60, j1_on=j1_on)
    env['a'].lying_align_look = align
    if xr is not None:
        env['ALIGN_X_RANGE'] = xr
    conf = env['confirm']
    seen = dict(n=0)

    def confirm(kind, near=None, near_r=0.10, allow_grip_zone=False, avoid=None):
        if ARM['q'][1:] == [float(v) for v in LJ.LOOK_Q[1:]] and seen['n'] == 0 and (turn_deg is not None or shift is not None):
            kind_, c, th, r, L = SHAPE0
            c2 = (c[0] + (shift or 0.0), c[1])
            SHAPE[0] = (kind_, c2, th + (turn_deg or 0.0), r, L)   # lying_render: 축은 도(deg)   # 다시 보기부터 실제 물품 = 돌아간/옮겨진 것
        if ARM['q'][1:] == [float(v) for v in LJ.LOOK_Q[1:]]:
            seen['n'] += 1
        return conf(kind, near, near_r, allow_grip_zone, avoid)
    env['confirm'] = confirm
    WHEEL_J1.clear()
    rc = env['pick_lying'](first_res(env))
    return rc, env, calls, ARM


rc, env, calls, ARM = run()
al, arms = alrec(env), [x[0] for x in ARM['log']]
i_look = next((i for i, x in enumerate(arms) if 'ALIGN-LOOK-01' in x), None)
check('A1 다시 보기 맞음 → grasp_tail(J1 없음)', rc == 0 and gt_of(calls) and al and al['result'] == 'grasp' and j1rec(env) is None, (rc, al))
check('A1 팔: 보기(j1 0) → 정면(그 뒤 grasp_tail — 가짜)', i_look is not None and arms[i_look + 1].startswith('정면(다시 보기 끝')
      and ARM['log'][i_look][1] == 0.0 and len(arms) == i_look + 2, arms)
check('A1 기록: 다시 본 잰 값·띠 폭 ≤ .06·중심 차 ≤ .03', al and al['meas'] and al['meas']['width_max'] <= 0.06 and al['shift'] <= 0.03, al)
print(f'    A1 다시 보기: 폭 {al["meas"]["width_max"]}, 중심 차 {al["shift"]}, γ {al.get("gamma_deg")}')

rc, env, calls, ARM = run(turn_deg=50.0)
al, jr, arms = alrec(env), j1rec(env), [x[0] for x in ARM['log']]
check('A2 50° 틀어짐 + --lying-j1 → J1 자리에서 잡음(grasp_tail)', rc == 0 and al and al['result'] == 'j1' and jr and jr.get('entry') == 'align' and gt_of(calls),
      (rc, al and al.get('result'), jr and jr.get('why')))
check('A2 다시 보기 띠 폭 > .06(틀어짐 잡아냄)', al and al['meas'] and al['meas']['width_max'] > 0.06, al and al['meas'])
check('A2 J1 전에 정면으로(바퀴 전)', any(x.startswith('정면(다시 보기 끝') for x in arms) and arms.index(next(x for x in arms if x.startswith('정면(다시 보기 끝'))) < arms.index(next(x for x in arms if x.startswith('J1/정면'))), arms)
check('A2 바퀴 움직일 때 j1 늘 0', all(abs(j) < 1e-9 for j in WHEEL_J1), WHEEL_J1[:5])
if gt_of(calls):
    extra = gt_of(calls)[0][2]
    check('A2 grasp_tail j1_zero=True(J1-CARRY)', extra.get('j1_zero') is True, extra)

rc, env, calls, ARM = run(turn_deg=50.0, j1_on=False)
al, arms = alrec(env), [x[0] for x in ARM['log']]
check('A3 --lying-j1 꺼짐 → 14·grasp_tail 없음·pick_stop lying_align', rc == 14 and not gt_of(calls) and al and al['result'] == 'skip'
      and any(r.get('pick_stop') == 'lying_align' for r in env['RUNLOG']), (rc, al))
check('A3 끝에 팔 정면', arms and arms[-1].startswith('정면(다시 보기 끝'), arms[-3:])

rc, env, calls, ARM = run(align=False)
check('A4 다시 보기 꺼짐 → 보기 자세 팔 명령 없음·기록 없음', rc == 0 and alrec(env) is None and not any('ALIGN-LOOK' in x[0] for x in ARM['log']), (rc,))

rc, env, calls, ARM = run(shift=0.05)
al = alrec(env)
check('A5 중심 차 .05 > .03 → J1', al and al['shift'] > 0.03 and al['result'] == 'j1', al and (al['shift'], al['result']))
for xr in ((0.30, 0.305), (0.275, 0.28)):
    rc, env, calls, ARM = run(xr=xr, turn_deg=50.0)
    al = alrec(env)
    check(f'A6 범위 {xr} 밖 → 다시 보기 생략·예전처럼 잡음', rc == 0 and gt_of(calls) and al and al['result'] == 'skip_range'
          and not any('ALIGN-LOOK' in x[0] for x in ARM['log']) and j1rec(env) is None and not (xr[0] <= al['gx'] <= xr[1]), (rc, al))
rc, env, calls, ARM = run()
al = alrec(env)
check('A6 기본 범위(.275~.305) 안이면 다시 봄', al and al['result'] == 'grasp' and al['x_range'] == [0.275, 0.305] and 0.275 <= al['gx'] <= 0.305, al)
check('A7 look_s 기록·shift_max_src Claude 제안값', al and isinstance(al.get('look_s'), float) and al.get('shift_max_src') == 'Claude 제안값', al)
print('ALL PASS' if not FAILS else f'FAILS {len(FAILS)}: {FAILS}')
