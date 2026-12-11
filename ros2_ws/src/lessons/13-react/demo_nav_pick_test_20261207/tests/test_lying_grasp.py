"""TRASH-GRASP O3 가짜 시험 — pi/lying_grasp.py (로봇·ROS 0). 실행: python3 이 파일."""
import json
import math
import os
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'pi'))
import lying_grasp as LG  # noqa: E402

LESSONS = os.path.abspath(os.path.join(HERE, '..', '..'))
REPO = os.path.abspath(os.path.join(LESSONS, '..', '..'))
FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name + ('' if cond else f'  {info}'))
    if not cond:
        FAILS.append(name)


def cylinder_points(centre, axis_deg, r, L, n=40000, seed=0):
    """누운 원통 겉면 점(바닥 위 z = 높이). 옆면 + 두 끝면."""
    rng = np.random.default_rng(seed)
    k = int(n * 0.8)
    s = rng.uniform(-L / 2, L / 2, k); a = rng.uniform(0, 2 * math.pi, k)
    side = np.stack([s, r * np.cos(a), r + r * np.sin(a)], 1)
    m = n - k
    rr = r * np.sqrt(rng.uniform(0, 1, m)); aa = rng.uniform(0, 2 * math.pi, m)
    sgn = np.where(rng.uniform(0, 1, m) < .5, -1., 1.)
    caps = np.stack([sgn * L / 2, rr * np.cos(aa), r + rr * np.sin(aa)], 1)
    P = np.vstack([side, caps])
    t = math.radians(axis_deg)
    R = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
    xy = P[:, :2] @ R.T + np.asarray(centre)
    return xy, P[:, 2]


# ---- T1 끝 쪽에서 본 누운 콜라: 띠 폭 최댓값 ≈ 지름, 축 0 ----
xy, h = cylinder_points((1.0, 0.0), 0., .02625, .133)
m = LG.measure_lying(xy, h, (0.0, 0.0))
check('T1 끝에서 본 누운 콜라 width_max≈.0525', abs(m['width_max'] - .0525) < .004, m)
check('T1 S1≈.0525·L1≈.133', abs(m['S1'] - .0525) < .004 and abs(m['L1'] - .133) < .006, m)
check('T1 접힌 각 ≈ 0', LG.fold_angle_deg(m['view'], m['th1']) < 3, m)
st = LG.next_step('end', m, 'coke250')
check('T1 end 단계 → grasp', st['action'] == 'grasp' and st['variant'] == 'coke250_lying', st)

# ---- T2 축 30°로 본 누운 콜라: 폭 > W_MAX → ±15° 돌기 ----
xy, h = cylinder_points((1.0, 0.0), 30., .02625, .133, seed=1)
m30 = LG.measure_lying(xy, h, (0.0, 0.0))
check('T2 축 30° width_max > .060', m30['width_max'] > LG.W_MAX, m30)
st = LG.next_step('end', m30, 'coke250')
check('T2 end 단계 → turn ±15°', st['action'] == 'turn' and st['deg'] == 15., st)

# ---- T3 작게 잰 경우(O1: 가운데 띠가 비어 .034) → 띠 최댓값으로 판정(Q2) ----
xy, h = cylinder_points((1.0, 0.0), 30., .02625, .133, seed=2)
mid = (np.abs(h - .02625) < .006)
hole = mid & ((xy[:, 1] - 0.0) < 0)          # 가운데 높이 띠의 한쪽 깊이가 빔
m_hole = LG.measure_lying(xy[~hole], h[~hole], (0.0, 0.0))
check('T3 가운데 띠는 작게 잼', m_hole['width_mid'] is not None and m_hole['width_mid'] < m_hole['width_max'] - .01, m_hole)
check('T3 띠 최댓값은 여전히 > W_MAX → grasp 아님', LG.next_step('end', m_hole, 'coke250')['action'] == 'turn', m_hole)
fake = dict(H=.0525, centre=[1, 0], view=0., width_max=.067, width_mid=.034, n_bands=5, L1=.13, S1=.053, th1=.5, n=999)
check('T3 가짜 값: mid .034·max .067 → turn(가운데 띠였다면 grasp였을 것)', LG.next_step('end', fake, 'coke250')['action'] == 'turn')

# ---- T4 C: 찌그러진 눕힘 짧은 변 .08 → 건너뜀(Q3), 첫 단계부터 ----
crushed = dict(fake, S1=.080, width_max=.085)
st = LG.next_step('first', crushed, 'coke250', robot_xy=(0, 0), standoff=.40)
check('T4 찌그러진 눕힘 → skip C', st['action'] == 'skip' and st.get('klass') == 'C', st)

# ---- T5 첫 단계 → 끝 쪽 자리 두 곳(가까운 것 먼저, 축 위, 물품을 봄) ----
mf = dict(fake, centre=[1.0, 0.5], th1=math.radians(60), S1=.053)
st = LG.next_step('first', mf, 'coke250', robot_xy=(0.0, 0.0), standoff=.40)
sp = st['spots']
d0 = [math.hypot(p[0] - 1.0, p[1] - .5) for p in sp]
check('T5 move_end', st['action'] == 'move_end', st)
check('T5 두 자리 모두 중심에서 .40', all(abs(d - .40) < 1e-9 for d in d0), d0)
check('T5 가까운 자리 먼저', math.hypot(*sp[0][:2]) <= math.hypot(*sp[1][:2]), sp)
on_axis = all(abs(math.remainder(math.atan2(p[1] - .5, p[0] - 1.0) - math.radians(60), math.pi)) < 1e-9 for p in sp)
check('T5 자리는 긴 축 선 위', on_axis, sp)
check('T5 heading이 물품을 봄', all(abs(math.remainder(p[2] - math.atan2(.5 - p[1], 1.0 - p[0]), 2 * math.pi)) < 1e-9 for p in sp), sp)
try:
    LG.next_step('first', mf, 'coke250'); check('T5 robot_xy 없이 first → 오류', False)
except ValueError:
    check('T5 robot_xy 없이 first → 오류', True)

# ---- T6 투명 페트·반짝임(점 모자람) ----
check('T6 measure_lying 점 모자람 → None', LG.measure_lying(np.zeros((10, 2)), np.zeros(10), (0, 0)) is None)
check('T6 end에서 None → turn', LG.next_step('end', None, 'pokeball_soda220_nolabel')['action'] == 'turn')
check('T6 turned에서 None → skip', LG.next_step('turned', None, 'pokeball_soda220_nolabel')['action'] == 'skip')
check('T6 first에서 None → skip', LG.next_step('first', None, 'coke250')['action'] == 'skip')

# ---- T7 O1 Q4 흐름 끝까지 ----
ok_m = dict(fake, width_max=.053)
bad_m = dict(fake, width_max=.070)
flow = [LG.next_step('first', ok_m, 'coke250', robot_xy=(0, 0), standoff=.4)['action'],
        LG.next_step('end', bad_m, 'coke250')['action'], LG.next_step('turned', ok_m, 'coke250')['action']]
check('T7 처음→끝 자리 실패→돌아서 성공 = move_end, turn, grasp', flow == ['move_end', 'turn', 'grasp'], flow)
check('T7 돌아서도 실패 → skip', LG.next_step('turned', bad_m, 'coke250')['action'] == 'skip')
check('T7 끝 자리에서 바로 성공 → grasp', LG.next_step('end', ok_m, 'coke250')['action'] == 'grasp')

# ---- T8 초코 면 고르기·모르는 물품 ----
check('T8 초코 H .049 → 좁은 면', LG.variant_of('chocoemong190_choco', .049) == 'choco_lying_narrow')
check('T8 초코 H .038 → 넓은 면', LG.variant_of('chocoemong190_matcha', .038) == 'choco_lying_wide')
check('T8 콜라', LG.variant_of('coke250', .05) == 'coke250_lying')
check('T8 모르는 물품 → skip', LG.next_step('end', ok_m, 'mystery')['action'] == 'skip')

# ---- T9 잡기 목표: O2 창 안만 ----
floor = -0.101
g, why = LG.grasp_params('coke250_lying', .29, 0., floor)
check('T9 콜라 .29 → dz 0·gz=바닥+H/2', g is not None and g['dz'] == 0. and abs(g['gz'] - (floor + .02625)) < 1e-9 and g['phi'] == .9, (g, why))
check('T9 콜라 .31 → 창 밖 None', LG.grasp_params('coke250_lying', .31, 0., floor)[0] is None)
check('T9 콜라 .27 → 창 밖 None', LG.grasp_params('coke250_lying', .27, 0., floor)[0] is None)
g, _ = LG.grasp_params('coke250_lying', .288, .03, floor)
check('T9 옆 .03이어도 반경 .2896이면 창 안', g is not None and abs(g['r'] - .2896) < 1e-3, g)
g, _ = LG.grasp_params('pokeball_lying', .32, 0., floor)
check('T9 포켓볼 .32 → 놓기 깊이 .098·dz .0125', g is not None and g['inside'] == .098 and g['dz'] == .0125, g)
check('T9 포켓볼 .3225 → 창 밖', LG.grasp_params('pokeball_lying', .3225, 0., floor)[0] is None)

# ---- T10 기록만: 견딤 < 인식 오차여도 grasp(Lv3 Q2·Q3) ----
st = LG.next_step('end', ok_m, 'coke250')
check('T10 콜라 tol 0 < .010 기록 True', st['records']['tol_lt_perception'] is True, st['records'])
check('T10 그래도 action grasp', st['action'] == 'grasp')

# ---- T11 돌 방향 ----
check('T11 축이 +20° 쪽이면 +1', LG.turn_sign(0., math.radians(20)) == 1.)
check('T11 축이 −20° 쪽이면 −1', LG.turn_sign(0., math.radians(-20)) == -1.)

# ---- T12 표가 O2 results.json(1a7dbf3a)과 같음 ----
rp = os.path.join(REPO, 'artifacts', 'trash_grasp_o2_v1', 'results.json')
import hashlib  # noqa: E402
raw = open(rp, 'rb').read()
check('T12 results.json SHA', hashlib.sha256(raw).hexdigest().startswith(LG.O2_RESULTS_SHA), hashlib.sha256(raw).hexdigest()[:16])
R = json.loads(raw)
summ = R['S2']['summary']
rows = [x for x in R['S2']['rows'] if x.get('geom_ok') and x['phi'] == .9 and x['path'] == 'vertical']
for k, v in LG.LYING.items():
    s = summ[f'{k}|0.9|vertical']
    want = s['window_empty_item'] if v['basis'] == 'empty_item' else s['window_geom']
    check(f'T12 {k} 창 {v["window"]}', want is not None and tuple(want) == v['window'] and (v['basis'] == 'geom_only') == (s['window_empty_item'] is None), (want, s['window_empty_item']))
    dz = {x['x']: x['dz'] for x in rows if x['key'] == k and v['window'][0] <= x['x'] <= v['window'][1]}
    check(f'T12 {k} dz 표', {round(a, 3): b for a, b in dz.items()} == {round(a, 3): b for a, b in v['dz'].items()}, (dz, v['dz']))
    i0 = [x['current_max_empty_ma'] for x in rows if x['key'] == k and v['window'][0] <= x['x'] <= v['window'][1]]
    check(f'T12 {k} 빈 물품 전류 범위', abs(min(i0) - v['lift_ma_empty'][0]) <= 1 and abs(max(i0) - v['lift_ma_empty'][1]) <= 1, (min(i0), max(i0)))
    s3 = [x for x in R['S3'] if x['key'] == k][0]
    dw = s3['drop']['window_inside']
    check(f'T12 {k} 놓기 창·깊이', tuple(dw) == v['drop_window'] and dw[0] <= v['inside'] <= dw[1], (dw, v['inside']))
    tols = [t for t in R['S2']['tol'] if t['key'] == k and t['phi'] == .9 and t['path'] == 'vertical' and t['yaw'] == 0 and t['dr'] == 0]
    okl = sorted({t['ey'] for t in tols if t['ok']})
    sym = max([e for e in okl if -e in okl] or [0.])
    check(f'T12 {k} 옆 견딤(대칭) {v["tol_lat"]}', abs(sym - v['tol_lat']) < 1e-9, okl)
    covers = [x['pad_covers_half_height'] for x in rows if x['key'] == k and x['x'] == v['x_target']]
    check(f'T12 {k} 패드가 가운데 높이 덮음 {v["pad_covers_half"]}', covers == [v['pad_covers_half']], covers)

# ---- T13 O1(trash_shape_o1)과 같은 재기 ----
sys.path.insert(0, LESSONS)
try:
    import trash_shape_o1 as O1
    rng = np.random.default_rng(5)
    Q = rng.normal(size=(500, 2)) * [.03, .01] + [1, 0]
    hh = rng.uniform(0, .06, 500)
    e, _ = LG.close_axis((0, 0), np.median(Q, 0))
    check('T13 band_widths 같음', LG.band_widths(Q, hh, e, .06, .001) == O1.band_widths(Q, hh, e, .06, .001))
    check('T13 footprint = min_rect', np.allclose(LG.footprint(Q), O1.min_rect(Q)))
except ImportError as ex:
    check('T13 trash_shape_o1 불러오기', False, ex)

print(f'{"ALL PASS" if not FAILS else "FAILS " + str(len(FAILS))}')
sys.exit(1 if FAILS else 0)
