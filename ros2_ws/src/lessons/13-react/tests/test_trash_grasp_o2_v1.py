#!/usr/bin/env python3
"""trash_grasp_o2_v1 순수 함수 시험(FCL 없음, 빠름). python3 tests/test_trash_grasp_o2_v1.py"""
import math, sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import trash_grasp_o2_v1 as O
import numpy as np

FAILS = 0
def ok(c, m):
    global FAILS
    print(('PASS ' if c else 'FAIL ') + m)
    FAILS += 0 if c else 1

# 물품 치수·자세: 누운 상자/원통의 세 변(x 긴 축, y 닫는 방향, z 높이)과 바닥 위
for k in O.ITEMS:
    it, H, across, L = O.item_dims(k)
    it, T = O.item_T(k, .28)
    P = O.C1.item_points(it, 48) @ T[:3, :3].T + T[:3, 3]
    e = P.max(0) - P.min(0)
    ok(abs(e[0] - L) < 1e-6 and abs(e[2] - H) < 1e-6 and abs(P[:, 2].min()) < 1e-9, f'{k} 긴 축 x={e[0]:.4f}/L {L}, 높이 {e[2]:.4f}/{H}, 바닥 위')
    ok(abs(e[1] - across) < 2e-3, f'{k} 닫는 방향 폭 {e[1]:.4f} ≈ {across}')
it, T = O.item_T('coke250_lying', .28, ey=.01, yaw_deg=90.)
P = O.C1.item_points(it, 48) @ T[:3, :3].T + T[:3, 3]
ok(abs((P.max(0) - P.min(0))[1] - .133) < 1e-6 and abs(P[:, 1].mean() - .01) < 1e-9, 'yaw 90°면 긴 축이 y, 옆 오차 ey 반영')
# 위 자세
ok(O.pre_target(.28, .0, 1.0, 'vertical') == (.28, .06), 'vertical 위 자세 = 바로 위 .06')
px, pz = O.pre_target(.28, 0., math.pi / 2, 'axial'); ok(abs(px - .28) < 1e-9 and abs(pz - .06) < 1e-9, 'axial φ=π/2 = vertical')
px, pz = O.pre_target(.28, 0., .9, 'axial'); ok(abs(math.hypot(px - .28, pz) - .06) < 1e-9 and px < .28, 'axial 도구 축 뒤 .06')
# 관절 보간
s = O.joint_lin([0, 0, 0, 0], [.12, 0, -.03, 0])
ok(len(s) == 3 and s[-1] == [.12, 0, -.03, 0] and max(abs(a - b) for a, b in zip(s[0], [0, 0, 0, 0])) <= .05 + 1e-12, '관절 직선 .05 간격, 끝 포함')
# 연속 창·대칭 견딤
ok(O.contiguous([.25, .255, .26, .3, .305]) == (.25, .26), '연속 창 가장 긴 구간')
ok(O.contiguous([]) is None, '빈 창 None')
ok(O.sym_tol({0.: True, .005: True, -.005: True, .01: True, -.01: False}) == .005, '대칭 견딤: 한쪽 실패에서 멈춤')
ok(O.sym_tol({0.: False, .005: True, -.005: True}) is None, '0 실패면 None')
# 넣기 안쪽 창
ok(O.inside_window(.170) == (.095, .101), f'포켓볼 안쪽 창 {O.inside_window(.170)}')
ok(O.inside_window(.20) is None, '수거함보다 긴 물품 None')
# 최선 고르기 규칙
c = [dict(phi=1.0, path='axial', half=.01, lat_tol=.005, phi_auto_gap=.1), dict(phi=.9, path='vertical', half=.01, lat_tol=.005, phi_auto_gap=.2),
     dict(phi=1.1, path='vertical', half=.005, lat_tol=.02, phi_auto_gap=0.)]
ok(O.choose_best(c)['path'] == 'vertical' and O.choose_best(c)['phi'] == .9, '반폭 같으면 vertical 먼저')
c.append(dict(phi=1.2, path='axial', half=-1 + .03, lat_tol=.02, phi_auto_gap=0.))
ok(O.choose_best(c)['phi'] == .9, '기하만 창(−1+반폭)은 전류 창보다 뒤')
# H_SIDE 한 줄(해석, FCL 없음)
r = O.hside_row((.30, 0.))
ok(r['H_side'] is not None and .02 <= r['H_side'] <= .2, f"H_SIDE x .30 = {r['H_side']}")
# 계획: 실물과 같은 자동 각 대체(vertical)
P, why = O.plan('coke250_lying', 1.0, 'vertical', .28)
ok(P is not None and P['pre_auto_phi'] in (True, False) and O.finger_floor(P['jg']) >= .002, f'콜라 φ1.0 x .28 계획 {why}, 손가락–바닥 ≥ 2 mm')
ok(O.plan('coke250_lying', 1.4, 'vertical', .36)[0] is None, '닿지 않는 자리는 계획 없음')
print('FAILS', FAILS)
sys.exit(1 if FAILS else 0)
