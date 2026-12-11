#!/usr/bin/env python3
"""search_spin.py --bin v2(12-09) 시험 — ROS·실물 없음. python3로 실행(pytest 아님).
1) 순수 계산: trail_add·retrace_points·align_dist·bin_stop_front_x·carry_pose(실제 arm_ik R6)·pi_sees_item
2) 라이다 예측(B1): 운반 자세 물품(원기둥)을 라이다 68 mm(URDF)/83 mm(실측) 두 위치에서 합성 스캔 → Pi가 셀 점 수
3) deliver 전체(가짜 차체·팔·라이다): 정상 넣기 / Pi가 물품을 봄 → 내려놓기 / 너무 멂 → 내려놓기 / 운반 중 막힘 → 든 채 정지
"""
import ast, math, sys, types
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve()
SRC = HERE.parents[1] / 'pi' / 'search_spin.py'
sys.path.insert(0, str(HERE.parents[2]))          # lessons/13-react: arm_ik, orbit_simple_ctl
import arm_ik                                      # noqa: E402
from orbit_simple_ctl import pi_front              # noqa: E402

tree = ast.parse(SRC.read_text())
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


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


# ---------------------------------------------------------------- 1) 순수 계산
tr = []
for p in [(0, 0), (0.01, 0), (0.06, 0), (0.07, 0), (0.12, 0)]:
    M['trail_add'](tr, p)
check('trail_add: 5 cm 넘을 때만', tr == [(0.0, 0.0), (0.06, 0.0), (0.12, 0.0)], tr)
trail = [(0.0, 0.0)] + [(0.05 * k, 0.0) for k in range(1, 11)] + [(0.5, 0.05 * k) for k in range(1, 9)]
w = M['retrace_points'](trail, (0.5, 0.42))
check('retrace: 거꾸로·10 cm 간격·끝은 수거함 본 자리', w[-1] == (0.0, 0.0) and all(math.dist(p, q) >= 0.0999 for p, q in zip([(0.5, 0.42)] + w, w)), w)
check('retrace: 지나온 점만 씀', all(p in trail for p in w))
check('retrace: 본 자리 가까우면 빈 목록', M['retrace_points']([(0, 0), (0.03, 0)], (0.02, 0)) == [])
check('retrace: 마지막 점이 본 자리와 가까우면 본 자리로 바꿈', M['retrace_points']([(0, 0), (0.05, 0), (0.3, 0)], (0.3, 0)) == [(0.0, 0.0)] or
      M['retrace_points']([(0, 0), (0.05, 0), (0.3, 0)], (0.3, 0))[-1] == (0, 0))
check('align_dist: 투영 .8 → .45로 자름', abs(M['align_dist']((0, 0), (1, 0), (0.8, 0.1)) - 0.45) < 1e-9)
check('align_dist: 투영 .1 → .30', abs(M['align_dist']((0, 0), (1, 0), (0.1, 0)) - 0.30) < 1e-9)
check('bin_stop_front_x: .30 → .22, .26 → 하한 .20', abs(M['bin_stop_front_x'](0.30) - 0.22) < 1e-9 and abs(M['bin_stop_front_x'](0.26) - 0.20) < 1e-9)

FLOOR = -0.101          # link1 기준 바닥(base_link .091 + 차체 밑 .010)
ITEMS = {'coke250': 0.133, 'pokeball_soda220_label': 0.170, 'chocoemong190_choco': 0.118}
CP = {}
for item, top in ITEMS.items():
    gz = FLOOR + top - 0.012
    for gx in (0.30, 0.34):
        jg, phi = arm_ik.ik(gx, 0.0, gz)
        cp = M['carry_pose'](arm_ik.ik_phi, gx, gz, phi)
        CP[(item, gx)] = (gz, phi, cp)
        ok = cp is not None and cp[1] >= M['CARRY_MIN_DZ'] and abs(cp[2] - phi) <= 0.25 + 1e-9 and cp[0] <= gx + 1e-9
        if ok:
            (x, y, z), ph = arm_ik.fk(cp[3])
            ok = abs(x - cp[0]) < 1e-6 and abs(z - (gz + cp[1])) < 1e-6 and abs(y) < 1e-9
        check(f'carry_pose {item} 잡은 x {gx}: R6 해·바닥 ≥.05·각 변화 ≤.25·FK 일치', ok,
              None if cp is None else dict(x=cp[0], dz=cp[1], phi=round(cp[2], 2), grasp_phi=round(phi, 2)))
check('carry_pose: R6에서 .28보다 가까운 해 없음(라이다 쪽 한계)', all(c[2][0] >= 0.28 - 1e-9 for c in CP.values() if c[2]))


# ---------------------------------------------------------------- 2) 라이다 합성 스캔(B1 예측)
def scan_with(objs, n=360, rmax=3.5, noise=0.0, seed=0):
    """objs = [(cx, cy, r)] 라이다 프레임 원기둥들 → (ranges, angle_min, inc)."""
    rng = np.random.default_rng(seed)
    a0, inc = -math.pi, 2 * math.pi / n
    out = []
    for i in range(n):
        th = a0 + i * inc
        d = (math.cos(th), math.sin(th)); best = float('inf')
        for cx, cy, r in objs:
            b = d[0] * cx + d[1] * cy; c = cx * cx + cy * cy - r * r; disc = b * b - c
            if disc >= 0 and b - math.sqrt(disc) > 0:
                best = min(best, b - math.sqrt(disc))
        out.append(best + (rng.normal(0, noise) if math.isfinite(best) else 0.0))
    return out, a0, inc


B1 = {}
for item in ITEMS:
    cx = CP[(item, 0.30)][2][0]
    r = M['ITEM_HALF_W'][item]
    for lid in (0.068, 0.083):
        c = (cx - lid, 0.0)
        rr, a0, inc = scan_with([(c[0], c[1], r)])
        cnt, rmin, allr = M['pi_sees_item'](rr, a0, inc, 3.5, c, r)
        f = pi_front(rr, a0, inc)
        noisy = [M['pi_sees_item'](*scan_with([(c[0], c[1], r)], noise=0.01, seed=s)[:3], 3.5, c, r)[0] for s in range(50)]
        B1[(item, lid)] = dict(carry_x=cx, centre=round(c[0], 3), counted=cnt, front=round(f, 3), noisy_ge3=sum(k >= 3 for k in noisy))
        check(f'pi_sees_item = pi_front 판단 일치 {item} 라이다 {lid * 1000:.0f} mm', (cnt >= 3) == (f < M['PI_STOP_M']), B1[(item, lid)])
print('B1 예측(잡음 1 cm 50회 중 Pi가 막는 횟수 noisy_ge3):')
for k, v in B1.items():
    print('  ', k, v)


# ---------------------------------------------------------------- 3) deliver 전체(가짜 로봇)
class Abort(Exception):
    pass


def run_deliver(lidar_x=0.083, item='coke250', trail=None, sight=(0.0, 0.0), start=(0.6, 0.0, 0.0), bin_front=(-0.40, 0.0),
                n=(1.0, 0.0), max_carry=3.0, block_at=None, recheck=None):
    """가짜 차체(odom 적분)·팔(FK)·라이다(든 물품 원기둥 + 막는 물체). bin_front: 수거함 앞 끝 odom, n: 바깥(본 쪽) 방향."""
    st = dict(x=start[0], y=start[1], yaw=start[2], q=None, grip=-0.002, t=0.0, vx=0.0, wz=0.0)
    log = dict(sent=[], arm=[], grip=[], photos=[], rot=[], back=[], home=0, path=[])
    gz = FLOOR + ITEMS[item] - 0.012
    jg, phi = arm_ik.ik(0.30, 0.0, gz)
    jp = arm_ik.ik_phi(0.30, 0.0, gz + 0.06, phi) or arm_ik.ik(0.30, 0.0, gz + 0.06)[0]
    jl = arm_ik.ik_phi(0.30, 0.0, gz + 0.08, phi) or arm_ik.ik(0.30, 0.0, gz + 0.08)[0]
    st['q'] = list(jl)
    r_item = M['ITEM_HALF_W'][item]

    def spin(dt):
        k = max(1, int(round(dt / 0.05)))
        for _ in range(k):
            st['x'] += st['vx'] * math.cos(st['yaw']) * 0.05
            st['y'] += st['vx'] * math.sin(st['yaw']) * 0.05
            st['yaw'] += st['wz'] * 0.05
            st['t'] += 0.05
        log['path'].append((st['x'], st['y']))

    def send(vx, wz):
        if block_at and math.dist((st['x'], st['y']), block_at) < 0.06 and vx > 0:
            vx = 0.0
        st['vx'], st['wz'] = vx, wz
        log['sent'].append((round(vx, 3), round(wz, 3)))

    def stop():
        st['vx'] = st['wz'] = 0.0

    def pose():
        return st['x'], st['y'], st['yaw']

    def to_base(p):          # odom → base_footprint
        dx, dy = p[0] - st['x'], p[1] - st['y']
        c, s = math.cos(-st['yaw']), math.sin(-st['yaw'])
        return c * dx - s * dy, s * dx + c * dy

    def item_link1():
        (x, y, z), _ = arm_ik.fk(st['q'])
        return x, y

    def tf_pt(target, source, p):
        if target == 'link1' and source == 'odom':
            bx, by = to_base(p)
            return [bx + 0.092, by, 0.0]
        if source == 'end_effector_link' and target == 'base_footprint':
            x, y = item_link1()
            return [x - 0.092, y, 0.0]
        if source == 'end_effector_link':
            x, y = item_link1()
            return [x - lidar_x, y, 0.0]
        raise RuntimeError((target, source))

    def scan():
        objs = []
        if CARRY[0]:
            x, y = item_link1(); objs.append((x - lidar_x, y, r_item))
        if block_at and math.dist((st['x'], st['y']), block_at) < 0.06:
            objs.append((0.32, 0.0, 0.05))
        rr, a0, inc = scan_with(objs)
        return types.SimpleNamespace(ranges=rr, angle_min=a0, angle_increment=inc, range_max=3.5, range_min=0.12, header=types.SimpleNamespace(frame_id='base_scan'))

    S = dict(scan=None)

    class SProxy(dict):
        def __getitem__(self, k):
            return scan() if k == 'scan' else dict.__getitem__(self, k)

    def front():
        s = scan(); return pi_front(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)

    LID_B = -0.092 + lidar_x          # 라이다의 base_footprint x

    def scan_xy():
        s = scan(); r = np.asarray(s.ranges, float); ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r)
        return r[ok] * np.cos(ang[ok]) + LID_B, r[ok] * np.sin(ang[ok])

    def arm_to(q, dur, label, tol=0.15):
        st['q'] = list(q); log['arm'].append(label)

    def grip_to(v, label, wait=1.5):
        st['grip'] = v; log['grip'].append((label, v)); return v

    def rotate(deg):
        st['yaw'] += math.radians(deg); log['rot'].append(round(deg, 1)); return deg

    def forward_back(dist):
        st['x'] -= dist * math.cos(st['yaw']); st['y'] -= dist * math.sin(st['yaw']); log['back'].append(dist); return True

    def go_home(q0, label=''):
        log['home'] += 1

    def confirm(kind, **k):
        if recheck is None:
            return None, '10장 중 같은 자리 0장(필요 5)', []
        return [dict(ok=True, candidates=[dict(xy=recheck)], cam_xy=(0, 0))], '7/10장', []

    def save_photo(tag, kind='item', extra=None):
        log['photos'].append(tag)

    CARRY = [None]
    a = types.SimpleNamespace(item=item, bin_front_x=None, bin_max_carry=max_carry, bin_wait=1.0)
    env = dict(M, a=a, arm_ik=arm_ik, S=SProxy(S), spin=spin, send=send, stop=stop, pose=pose, tf_pt=tf_pt, front=front, arm_to=arm_to,
               grip_to=grip_to, rotate=rotate, forward_back=forward_back, go_home=go_home, confirm=confirm, save_photo=save_photo,
               check_wheels=lambda: None, effort_ma=lambda: [100.0] * 4, hold=lambda: None, logical_now=lambda: (st['q'], st['grip']),
               target_of=lambda res: res[0]['candidates'][0]['xy'], Abort=Abort, RUNLOG=[], TRAIL=[list(trail or [])], CARRY=CARRY,
               time=types.SimpleNamespace(monotonic=lambda: st['t']), print=lambda *x, **k: None)
    env['scan_xy'] = scan_xy
    for nm in ('carry_watch', 'corridor_hits', 'wait_clear', 'carry_goto', 'ik_near', 'deliver'):
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), env)
    front_pt = bin_front
    centre = (front_pt[0] - n[0] * 0.098, front_pt[1] - n[1] * 0.098)
    B = dict(front=front_pt, n=n, center=centre, sight=sight)
    G = dict(gx=0.30, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl)
    try:
        rc = env['deliver'](B, G, [0.0, -0.27303, 1.10982, -0.80752])
    except Abort as e:
        rc = f'Abort: {e}'
    p1 = tf_pt('link1', 'odom', (front_pt[0], front_pt[1], 0))
    return rc, log, env['RUNLOG'], st, p1


# 정상: 수거함을 (0,0)에서 봄 → 집으러 +x로 .6 m 감 → 되짚어 돌아와 수거함(앞 끝 −.40, 입구가 +x 쪽)에 넣기
tr = [(0.0, 0.0)] + [(0.05 * k, 0.0) for k in range(1, 13)]
rc, log, rl, st, p1 = run_deliver(trail=tr)
fin = next(r['bin_final'] for r in rl if 'bin_final' in r)
check('deliver 정상(라이다 83 mm): 0·놓기·위로·후진·복귀', rc == 0 and log['grip'][-1][0] == '넣기/놓기' and log['back'] == [0.25] and log['home'] == 1,
      dict(rc=rc, grip=log['grip'], arm=log['arm']))
check('deliver 정상: 물품 중심이 앞 끝 안쪽 ≥ .06', fin['inside'] >= 0.06, fin)
plan = next(r['carry_plan'] for r in rl if 'carry_plan' in r)
check('deliver 정상: 계획 = 지금 자리 → 지나온 점(거꾸로) → 정렬점', [tuple(p) for p in plan[1:-1]] == [tuple(round(v, 3) for v in p) for p in M['retrace_points'](tr, plan[0])] and plan[-2] == [0.0, 0.0], plan)
check('deliver 정상: 운반 속도 ≤ .04', max(v for v, _ in log['sent']) <= 0.04 + 1e-9, max(v for v, _ in log['sent']))
check('deliver 정상: 사진 carry·binalign·bindrop·binafter', all(t in log['photos'] for t in ('carry', 'binalign', 'bindrop', 'binafter')), log['photos'])

# B1: 라이다가 URDF 값(68 mm)이면 Pi가 물품을 셀 수 있음 → 그 자리 내려놓기(바퀴 0)
rc, log, rl, st, p1 = run_deliver(lidar_x=0.068, trail=tr)
b1 = next(r['b1'] for r in rl if 'b1' in r)
if b1['pi_counted'] >= 3:
    check('B1 라이다 68 mm: Pi가 물품 셈 → 11·내려놓기·바퀴 0', rc == 11 and not any(v for v, _ in log['sent']) and '되돌리기/놓기' in [g[0] for g in log['grip']], b1)
else:
    check('B1 라이다 68 mm: Pi가 안 셈 → 정상 넣기', rc == 0, b1)
print('   B1 68 mm 결과:', b1)

# 너무 멂 → 내려놓기(12)
rc, log, rl, st, p1 = run_deliver(trail=tr, max_carry=0.5)
check('운반 길이 > 상한 → 12·내려놓기·바퀴 0', rc == 12 and not any(v for v, _ in log['sent']), rc)

# 운반 중 막힘(되짚기 길 위 .3 m에 물체) → 정지 대기 1 s → 든 채 Abort(놓기 없음)
rc, log, rl, st, p1 = run_deliver(trail=tr, block_at=(0.30, 0.0))
check('운반 중 막힘(봉이 든 물품 뒤에 가려 Pi 3번째 최소로는 안 보임) → 앞 통로 점으로 정지 대기 뒤 든 채 정지(놓기 없음)',
      isinstance(rc, str) and '안 비킴' in rc and all(g[0] != '넣기/놓기' for g in log['grip']), rc)
wt = [r for r in rl if 'carry_wait' in r]
check('운반 중 막힘: 대기 이유에 앞 통로 점이 잡힘', wt and '통로 점' in wt[0]['carry_wait'] and not wt[-1]['cleared'], wt[:1])
# 같은 봉을 Pi 계산(3번째 최소)만으로 보면 못 봄 → 앞 통로 검사가 필요한 이유(기록)
_rr, _a0, _inc = scan_with([(0.197, 0.0, 0.02625), (0.32, 0.0, 0.05)])
print('   기록: 든 콜라(.197) 뒤 .32 m 봉(지름 10 cm) — Pi 앞 거리', round(pi_front(_rr, _a0, _inc), 3), '(inf = Pi 못 봄)')

# 다시 보기로 수거함 중심 3 cm 옆 → 새 값으로 넣음(가로 오차 줄어듦)
rc, log, rl, st, p1 = run_deliver(trail=tr, bin_front=(-0.40, 0.03), recheck=(-0.40 - 0.098, 0.03))
fin = next(r['bin_final'] for r in rl if 'bin_final' in r)
check('다시 보기 → 새 중심으로 접근(가로 |y| ≤ .02)', rc == 0 and abs(fin['lateral']) <= 0.02, fin)

print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
