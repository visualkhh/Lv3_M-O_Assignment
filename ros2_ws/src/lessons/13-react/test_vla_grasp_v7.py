#!/usr/bin/env python3
"""vla_grasp_v7 시험(파일 안 씀, GPU 0)."""
import copy, json, math, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE / 'demo_nav_pick_test_20261207/pi')]
import vla_grasp_v7 as V7
ok = 0


def check(c, m):
    global ok
    assert c, m
    ok += 1
    print('PASS', m)


check(np.allclose(V7.to_robot((1., 1.), (1., 0., math.pi / 2)), (1., 0.)), 'V1 odom→로봇 기준(앞 +x)')
F = [dict(teacher=dict(goal_odom=[0, 0])), dict(teacher=dict(goal_odom=[1, 1])), dict(teacher=dict(goal_odom=None)), dict(teacher={})]
check(V7.precise_goal(F, 0, 3) == [1, 1], 'V2 다시 재기 확정값 = 구간 마지막 goal_odom')
check(V7.row_kind(dict(phase='approach')) == 'approach' and V7.row_kind(dict(phase='precise', stage='remeasure')) == 'p1'
      and V7.row_kind(dict(phase='precise', stage='grip:열기', arm_goal=dict(label='열기'))) == 'p1'
      and V7.row_kind(dict(phase='precise', stage='arm:3/물품 위', arm_goal=dict(label='3/물품 위'))) == 'precise_after', 'V4 행 종류(P1 = 다시 재기·열기)')
d = np.ones((480, 640), np.uint16)
d4 = V7.depth_to360(d)
check(d4.shape == (360, 640) and d4[:, :80].max() == 0 and d4[:, 560:].max() == 0 and d4[:, 80:560].min() == 1 and V7.depth_to360(np.ones((360, 640))).shape == (360, 640),
      'V5 깊이 480→360 배치(to360과 같은 띠 0)')
check(len(V7.depth_grid(np.full((360, 640), 500, np.uint16))) == 192 and V7.depth_grid(np.full((360, 640), 500, np.uint16))[0] == .5, 'V5b 깊이 16×12 칸 m')
import search_spin as SS
check(V7.ITEM_TOP['coke250'] == {k: SS.ITEM_TOP['coke250'][k] for k in V7.ITEM_TOP['coke250']}, 'V6 꼭대기 높이 = search_spin ITEM_TOP')
q = V7.above_joints([0.21, 0.0], 'coke250', 'standing')
check(q is not None and len(q) == 4 and abs(q[0]) < 1e-6, f'V7 집는 자리(차체 앞 .21) 물품 위 IK {q}')
eps, _ = V7.load_episodes()
hold = V7.v6_holdout()
check(len(hold) == 6 and set(hold) <= {E['key'] for E in eps}, 'V8 holdout = v6 6회차, 모두 자료에 있음')
rows = [r for E in eps for r in V7.make_rows(E, hold)]
E0 = next(E for E in eps if E['key'] == rows[0]['ep'])
E1 = copy.deepcopy(E0)
for f in E1['frames']:
    if f.get('teacher') and f['teacher'].get('goal_odom'):
        f['teacher']['goal_odom'] = [f['teacher']['goal_odom'][0] + .1, f['teacher']['goal_odom'][1]]
    f['cmd'] = None; f['target_odom'] = None
r0, r1 = V7.make_rows(E0, hold), V7.make_rows(E1, hold)
Z = np.zeros((10 ** 5, 64, V7.PCA_K)); dep = np.zeros((10 ** 5, 192))
for a, b in ((r0, r1),):
    for x in a: x['k'] = 0
    for x in b: x['k'] = 0
X0, X1 = V7.build_X(r0, Z, dep), V7.build_X(r1, Z, dep)
check(np.array_equal(X0, X1) and not np.allclose([x['y'] for x in r0], [x['y'] for x in r1]),
      'V3 teacher·goal·cmd·target 바꿔도 입력 같음(라벨만 바뀜, Lv3 ⑤)')
check(V7.build_X(r0[:1], Z, dep).shape[1] == 64 * V7.PCA_K + 192 + 5 + 2, 'V3b 입력 711칸')
cnt = {}
for r in rows:
    cnt.setdefault(r['role'], {}).setdefault(r['kind'], 0)
    cnt[r['role']][r['kind']] += 1
yp = np.array([r['y'] for r in rows if r['kind'] == 'p1'])
check(cnt['holdout'].get('p1', 0) > 0 and cnt['train'].get('p1', 0) > 0 and .2 < np.median(yp[:, 0]) < .5,
      f'V9 실제 자료 행 수 {cnt}, P1 라벨 앞 거리 중앙 {np.median(yp[:, 0]):.3f} m')
opens = [r for r in rows if r['is_open'] and r['role'] == 'holdout' and r['orient'] == 'standing']
check(len(opens) > 0 and all(V7.above_joints(r['y'], r['item'], 'standing') is not None for r in opens),
      f'V10 holdout 열기 장(세움) {len(opens)}개 라벨 위치 모두 IK 됨')
print(f'ALL PASS {ok}')
