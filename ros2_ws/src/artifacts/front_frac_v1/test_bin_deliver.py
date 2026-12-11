#!/usr/bin/env python3
"""search_spin.py --bin v2(12-09) 시험 — ROS·실물 없음. python3로 실행(pytest 아님).
1) 순수 계산: trail_add·retrace_points·align_dist·bin_stop_front_x·carry_pose(실제 arm_ik R6)·pi_sees_item
2) 라이다 예측(B1): 운반 자세 물품(원기둥)을 라이다 68 mm(URDF)/83 mm(실측) 두 위치에서 합성 스캔 → Pi가 셀 점 수
3) deliver 전체(가짜 차체·팔·라이다): 정상 넣기 / Pi가 물품을 봄 → 내려놓기 / 너무 멂 → 내려놓기 / 운반 중 막힘 → 든 채 정지
4) Lv3 BIN-V2-01 C2(놓기 전 옆 오차) · C3(든 채 회전 .15·전류)
5) 12-10 SEEN-FLOOR-V1 Q4(C1 카메라 다시 보기 대신 정렬점 라이다 재고정): 기준 scan 수거함 점 <8 → 13, ICP 실패 → 13,
   보정 > .20 m 또는 > 10° → 13, 통과 → 고친 값으로 접근. 본 바닥 길(SEEN) 선택·되짚기 대체.
"""
import ast, math, queue, sys, types
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve()
SRC = HERE.parents[1] / 'pi' / 'search_spin.py'
sys.path.insert(0, str(HERE.parents[2]))          # lessons/13-react: arm_ik, orbit_simple_ctl
sys.path.insert(0, str(HERE.parents[1] / 'pi'))   # nav_seen
import arm_ik                                      # noqa: E402
import nav_seen as NS                              # noqa: E402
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


SPD_T = [1.0]   # 12-10 SPEED-X2: 시험 틀 속도 배율(기존 시험은 1.0 = 전 속도)


def run_deliver(lidar_x=0.083, item='coke250', trail=None, sight=(0.0, 0.0), start=(0.6, 0.0, 0.0), bin_front=(-0.40, 0.0),
                n=(1.0, 0.0), max_carry=3.0, block_at=None, reloc=('ok', 0.0, 0.0, 0.0, None), ref_pts=20, ref_heading=math.pi,
                wz_off_after_recheck=False, seen=None, near_u=None, lo_on=True, shadow_deg=0.0):
    """가짜 차체(odom 적분)·팔(FK)·라이다(든 물품 원기둥 + 막는 물체). bin_front: 수거함 앞 끝 odom, n: 바깥(본 쪽) 방향.
    reloc: 정렬점 라이다 재고정 가짜 ICP 결과 — ('ok', dx, dy, 회전°, 회전 중심 또는 None=수거함 중심) = 수거함 중심을 그만큼 고치는 G,
    ('fail',) = 정합 실패. ref_pts: 수거함 본 자리 기준 scan에서 수거함 앞면 점 수. seen: NS.SeenFloor 또는 None.
    near_u: (da, db) — 12-10 밤 BIN-NEAR-FIT: 수거함 중심에서 1.0 m 안이면 scan에 진짜 수거함 ㄷ자(안쪽 뒷벽·옆벽, 1 cm 간격)를
    추정 중심 + da·n + db·옆에 넣음(None이면 안 넣음). lo_on: LO 켜짐.
    shadow_deg: 12-10 밤 BIN-NEAR-LOOK — 든 물품 라이다 그림자 흉내(차체 정면 ±shadow° 안·.25 m 넘는 점을 뺌, 0이면 없음)."""
    st = dict(x=start[0], y=start[1], yaw=start[2], q=None, grip=-0.002, t=0.0, vx=0.0, wz=0.0, rechecked=False)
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
        if wz_off_after_recheck and st['rechecked']:
            wz = 0.0                        # C2 시험: 다시 본 뒤 방향 보정 못 함(옆 오차가 그대로 남음)
        st['vx'], st['wz'] = vx, wz
        log['sent'].append((round(vx, 3), round(wz, 3)))
        if st['rechecked']:
            log.setdefault('after_recheck', []).append(round(vx, 3))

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

    def scan_xy(raw=False):   # LIDAR-CLUSTER-01(12-11): raw 인자(가짜는 거르지 않음 — 거르기는 test_lidar_cluster)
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

    def confirm(kind, **k):          # 12-10부터 deliver는 카메라 다시 보기를 안 씀(라이다 재고정) — 불리면 실패로
        raise AssertionError('deliver가 confirm을 부름')

    def save_photo(tag, kind='item', extra=None):
        log['photos'].append(tag)

    def scan_now(timeout=2.0):       # 지금 pose와 점(정렬점 ICP는 가짜라 점 내용은 기준 scan 수 세기에만 씀)
        P = NS.se2(st['x'], st['y'], st['yaw'])
        face = [(centre[0] + n[0] * 0.098 - n[1] * t, centre[1] + n[1] * 0.098 + n[0] * t) for t in np.linspace(-0.10, 0.10, max(1, ref_pts))]
        far = [(centre[0] + 3.0 * n[0] + 0.05 * k, centre[1] + 2.0) for k in range(120)]   # 수거함과 먼 벽(세지 않음)
        u = []
        if near_u is not None and math.dist((st['x'], st['y']), centre) < 1.0:   # 가까이서만 보이는 진짜 수거함 ㄷ자
            nn = np.asarray(n, float); pp = np.array([-nn[1], nn[0]])
            tc = np.asarray(centre) + nn * near_u[0] + pp * near_u[1]
            u = [tuple(tc - nn * 0.098 + pp * t) for t in np.arange(-0.12, 0.1201, 0.01)]
            u += [tuple(tc + nn * sv + pp * sg * 0.12) for sv in np.arange(-0.098, 0.0981, 0.02) for sg in (1, -1)]
            face = []          # 가까이서는 앞면 가짜 점 대신 ㄷ자
        pts = NS.se2_apply_pts(NS.se2_inv(P), np.array((face if ref_pts else []) + u + far))
        if shadow_deg > 0:
            keep = ~((np.abs(np.degrees(np.arctan2(pts[:, 1], pts[:, 0]))) < shadow_deg) & (np.hypot(pts[:, 0], pts[:, 1]) > 0.25))
            pts = pts[keep]
        return pts, P

    def fake_icp(A, Bp, init=(0.0, 0.0, 0.0), **k):
        st['rechecked'] = True
        D = NS.se2(*init)
        if reloc[0] == 'fail':
            st['icp_frac'] = 0.0
            return D, float('inf'), 0.0
        _, dx, dy, dth, piv = reloc
        c = env['BREF'][0]['center']
        pv = c if piv is None else piv
        Gd = NS.se2(pv[0] + dx, pv[1] + dy, math.radians(dth)) @ NS.se2(-pv[0], -pv[1], 0.0)
        Pr = env['REF'][0]['P']
        st['icp_frac'] = 0.95
        return NS.se2_inv(Pr) @ NS.se2_inv(Gd) @ Pr @ D, 0.005, 0.95

    FNS = types.SimpleNamespace(**{k_: getattr(NS, k_) for k_ in dir(NS) if not k_.startswith('__')})
    FNS.icp2d = fake_icp
    CARRY = [None]
    a = types.SimpleNamespace(item=item, bin_front_x=None, bin_max_carry=max_carry, bin_wait=1.0, no_photo=True, sweep_margin=0.05)   # TURN-SIDE-01 carry_turn
    env = dict(M, a=a, arm_ik=arm_ik, S=SProxy(S), spin=spin, send=send, stop=stop, pose=pose, tf_pt=tf_pt, front=front, arm_to=arm_to,
               grip_to=grip_to, rotate=rotate, forward_back=forward_back, go_home=go_home, confirm=confirm, save_photo=save_photo,
               check_wheels=lambda: None, effort_ma=lambda: [100.0] * 4, hold=lambda: None, logical_now=lambda: (st['q'], st['grip']),
               target_of=lambda res: res[0]['candidates'][0]['xy'], Abort=Abort, RUNLOG=[], TRAIL=[list(trail or [])], CARRY=CARRY,
               time=types.SimpleNamespace(monotonic=lambda: st['t']), print=lambda *x, **k: None)
    env['scan_xy'] = scan_xy
    # 12-11 FRONT-FRAC-01(「VLA 261210 4」): fake_icp는 점과 맞지 않는 T(넣은 어긋남)를 돌려주므로, bin_reloc의 정면 짝·수거함 상자 짝도
    # fake_icp가 낸 짝 값을 그대로 따르게 한다(정면 짝·상자 짝의 실제 계산은 test_front_frac이 실물 재생으로 시험).
    env['reloc_front_check'] = lambda *a_, **k_: dict(frac_front=st.get('icp_frac', 0.95), n_front=100, n_all=100,
                                                     frac_all=st.get('icp_frac', 0.95), n_bin_now=20, n_bin_ok=20)
    env['BLOCK_N'] = [0]
    env.update(RS=[None], ICPQ=queue.Queue(), ITEM_T=[None], queue=queue, GUARD=dict(map=None))
    env.update(NS=FNS, BREF=[None], REF=[None], ROUTE=[], PICKED=[None], SEEN=[seen], LT=NS.LoTracker(), scan_now=scan_now,
               LO=dict(on=lo_on, busy=False, pause=False, res=None, last_t=None, lidar=None), stamp_s=lambda m: 0.0,
               photo_dir=lambda: '/nonexistent', RUN_ID=['test'],
               lidar_xy=lambda: (-0.009, 0.0))   # 12-10 밤 BIN-WALL-FIT-01: bin_near가 빔 원점(라이다 base 좌표)을 씀
    for nm in ('Detour', 'Blocked', 'carry_watch', 'corridor_hits', 'wait_clear', 'carry_blocked', 'turn_pref', 'carry_turn', 'carry_goto', 'ik_near', 'lo_apply', 'lo_take', 'lo_quiet',
               'scan_rec', 'ref_capture', 'icp_remote', 'bin_reloc', 'bin_near', 'seen_save', 'near_closer', 'deliver'):
        for _k, _v in (('mono', lambda _e=env: _e['time'].monotonic()), ('guard_check', lambda: None), ('guard_tick', lambda: None), ('LOWOBS', dict(on=False, cnt={})), ('GATHER', [False]), ('LO_PTS', 250), ('SPD', SPD_T[0]), ('START', [None]), ('RTRAIL', [None]), ('PLACED', [None]),
                       ('TEACH', dict(goal=None, wp=None, n_wp=None, rest=None, yaw_last=None, turned=0.0)),   # 12-10 V2 교사 기록(기록 없음 흉내)
                       ('sweep_gap', lambda d, **k: (float('inf'), 0.0)),   # TURN-SIDE-01 carry_turn: 회전 궤적에 라이다 점 없음 흉내
                       ('NEAR_CLOSER_D', M['ALIGN_LO']),   # NEAR-CLOSER-01(main 안 대입문)
                       ('ROT_TO', [False]),   # TIMEOUT-RC-01(main 안 대입문, rotate가 씀)
                       ('fresh_wait', lambda *x, **k: None),   # O4-FRESH-01: rotate 앞 센서 새 값 확인(여기서는 항상 새 값 흉내)
                       ('af_end', lambda *x, **k: None), ('af_begin', lambda *x, **k: None), ('af_route', lambda *x, **k: None)):   # 12-10 16시 --guard·mono·확인 중 쉼
            env.setdefault(_k, _v)
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), env)
    front_pt = bin_front
    centre = (front_pt[0] - n[0] * 0.098, front_pt[1] - n[1] * 0.098)

    B = dict(front=front_pt, n=n, center=centre, sight=sight)
    G = dict(gx=0.30, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl)
    st0 = dict(st)
    st.update(x=sight[0], y=sight[1], yaw=ref_heading)          # 수거함 본 자리에서 기준 scan
    env['BREF'][0] = B
    env['ref_capture'](B)
    st.update(x=st0['x'], y=st0['y'], yaw=st0['yaw'])
    try:
        rc = env['deliver'](B, G, [0.0, -0.27303, 1.10982, -0.80752])
    except Abort as e:
        rc = f'Abort: {e}'
    p1 = tf_pt('link1', 'odom', (front_pt[0], front_pt[1], 0))
    return rc, log, env['RUNLOG'], st, p1


# 정상: 수거함을 (0,0)에서 봄 → 집으러 +x로 .6 m 감 → 되짚어 돌아와 수거함(앞 끝 −.40, 입구가 +x 쪽)에 넣기
tr = [(0.0, 0.0)] + [(0.05 * k, 0.0) for k in range(1, 13)]
rc, log, rl, st, p1 = run_deliver(trail=tr)
RL_NORMAL = rl
fin = next(r['bin_final'] for r in rl if 'bin_final' in r)
check('deliver 정상(라이다 83 mm): 0·놓기·위로·후진·복귀', rc == 0 and log['grip'][-1][0] == '넣기/놓기' and log['back'] == [0.25] and log['home'] == 1,
      dict(rc=rc, grip=log['grip'], arm=log['arm']))
check('deliver 정상: 물품 중심이 앞 끝 안쪽 ≥ .06', fin['inside'] >= 0.06, fin)
check('C4: 놓은 뒤 위로 +.06을 실제로 함(콜라, 도구각 ±.40)', '넣기/위로 +.06' in log['arm'], log['arm'])
for _it in ('pokeball_soda220_label', 'chocoemong190_choco'):
    _rc, _log, _rl, _st, _p1 = run_deliver(item=_it, trail=tr)
    check(f'C4: 놓은 뒤 위로 +.06을 실제로 함({_it})', _rc == 0 and '넣기/위로 +.06' in _log['arm'], dict(rc=_rc, arm=_log['arm']))
    _up = next((r['bin_up'] for r in _rl if 'bin_up' in r), None)
    check(f'C4 기록: RUNLOG bin_up 도구각 차이 |dphi| ≤ .40({_it})', _up is not None and _up['ok'] and abs(_up['dphi']) <= 0.40 + 1e-9, _up)
_up = next((r['bin_up'] for r in rl if 'bin_up' in r), None)
check('C4 기록: RUNLOG bin_up(콜라) dphi = −.25(±.20 밖이라 예전엔 해 없음)', _up is not None and _up['ok'] and abs(_up['dphi'] + 0.25) < 1e-6, _up)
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
check('운반 중 막힘: 대기 이유에 앞 통로 점이 잡힘(통로 길이 .35 — 남은 길 포함)', wt and '앞 통로(범퍼 앞 0.35 m) 점' in wt[0]['carry_wait'] and not wt[-1]['cleared'], wt[:1])
# 같은 봉을 Pi 계산(3번째 최소)만으로 보면 못 봄 → 앞 통로 검사가 필요한 이유(기록)
_rr, _a0, _inc = scan_with([(0.197, 0.0, 0.02625), (0.32, 0.0, 0.05)])
print('   기록: 든 콜라(.197) 뒤 .32 m 봉(지름 10 cm) — Pi 앞 거리', round(pi_front(_rr, _a0, _inc), 3), '(inf = Pi 못 봄)')

# ---------------- 12-10 SEEN-FLOOR-V1 Q4: 정렬점 라이다 재고정(C1 카메라 다시 보기 대체)
rc, log, rl, st, p1 = run_deliver(trail=tr, reloc=('ok', 0.0, 0.03, 0.0, None))
fin = next(r['bin_final'] for r in rl if 'bin_final' in r)
used = next(r['bin_reloc_used'] for r in rl if 'bin_reloc_used' in r)
check('Q4 통과: 재고정이 수거함 중심을 y +.03 고침 → 고친 값으로 접근(가로 |y| ≤ .02)·0',
      rc == 0 and abs(used['center'][1] - 0.03) < 1e-3 and abs(fin['lateral']) <= 0.02, dict(rc=rc, used=used, fin=fin))
check('C2 기록: 옆 차이·한계·입구 반폭 .12', fin.get('bin_half_w') == 0.12 and abs(fin['lateral_limit'] - (0.12 - 0.02625 - 0.02)) < 1e-3 and 'tip_y' in fin, fin)


def q4_13(name, **kw):
    rc, log, rl, st, p1 = run_deliver(trail=tr, **kw)
    rel = next((r['bin_reloc'] for r in rl if 'bin_reloc' in r), None)
    pb = next((r for r in rl if 'bin_put_back' in r), None)
    ok = (rc == 13 and not any(v for v in log.get('after_recheck', [])) and [g[0] for g in log['grip']] == ['되돌리기/놓기']
          and not any('bin_final' in r for r in rl) and pb is not None and pb['code'] == 13)
    check(f'Q4 {name} → 13·재고정 뒤 바퀴 0·되돌리기 놓기·넣기 없음', ok, dict(rc=rc, reloc=rel, put_back=pb and pb['bin_put_back']))
    return rc, log, rl, rel, pb


# 12-10 밤 BIN-NEAR-FIT-01(수거함 본 자리 .8 m 앞 = 하네스상 ㄷ자는 1.0 m 안에서만 보임): 기준 scan 점 부족이면 운반 전에 멈추던 것 → 운반하고 정렬점에서 수거함 ㄷ자를 직접 맞춤(못 맞추면 13)
rc, log, rl, rel, pb = q4_13('기준 scan 수거함 점 3개 + 정렬점에서도 ㄷ자 없음', ref_pts=3)
nr = next((r['bin_near'] for r in rl if 'bin_near' in r), None)
check('NEAR 기준 점 부족·가까이도 수거함 없음: 운반함(바퀴 움직임)·ICP 재고정 안 씀·가까이 맞춤 실패 사유',
      any(v for v, _ in log['sent']) and rel is None and nr is not None and not nr['ok'] and '가까이 수거함 맞춤 실패' in pb['bin_put_back']
      and any('bin_near_mode' in r and '둘레 점 3개' in r['bin_near_mode'] for r in rl), dict(near=nr and nr['why'], pb=pb and pb['bin_put_back']))
rc, log, rl, st, p1 = run_deliver(trail=tr, ref_pts=3, near_u=(0.0, 0.03), sight=(0.8, 0.0))
nr = next((r['bin_near'] for r in rl if 'bin_near' in r), None)
fin = next((r['bin_final'] for r in rl if 'bin_final' in r), None)
used = next((r['bin_reloc_used'] for r in rl if 'bin_reloc_used' in r), None)
check('NEAR 맞춤: 진짜 수거함이 옆 +.03 → 가까이 맞춤이 고친 값으로 넣기(0)·옆 |y| ≤ .02·ICP 안 씀',
      rc == 0 and nr is not None and nr['ok'] and used and used['how'] == '가까이 수거함 맞춤' and abs(used['center'][1] - 0.03) <= 0.005
      and fin and abs(fin['lateral']) <= 0.02 and not any('bin_reloc' in r for r in rl),
      dict(rc=rc, near=nr and nr['why'], used=used, fin=fin and fin['lateral']))
check('NEAR 기록: 맞춤 전후 자리·점 수·계산 시간·근처 점', nr is not None and {'before', 'after', 'n_back', 'n_left', 'n_right', 'dt', 'pts_near'} <= set(nr)
      and len(nr['pts_near']) >= 8, nr and sorted(nr))
rc, log, rl, st, p1 = run_deliver(trail=tr, ref_pts=3, near_u=(0.0, 0.28), sight=(0.8, 0.0))
nr = next((r['bin_near'] for r in rl if 'bin_near' in r), None)
pb = next((r for r in rl if 'bin_put_back' in r), None)
check('NEAR 창 밖: 진짜 수거함이 옆 .28(> .20) → 13·넣기 없음',
      rc == 13 and nr is not None and not nr['ok'] and not any('bin_final' in r for r in rl), dict(rc=rc, near=nr and nr['why']))
rc, log, rl, st, p1 = run_deliver(trail=tr, ref_pts=3, near_u=(0.0, 0.0), lo_on=False, sight=(0.8, 0.0))
pb = next((r for r in rl if 'bin_put_back' in r), None)
check('LO 꺼짐: 그대로 운반 전에 13(바퀴 0)', rc == 13 and not any(v for v, _ in log['sent']) and pb and 'LO 꺼짐' in pb['bin_put_back'], pb)
rc, log, rl, st, p1 = run_deliver(trail=tr, ref_pts=20, near_u=(0.0, 0.03), reloc=('ok', 0.0, 0.03, 0.0, None))
check('기준 scan 충분하면 그대로 ICP 재고정(가까이 맞춤 안 씀)', rc == 0 and any('bin_reloc' in r for r in rl) and not any('bin_near' in r for r in rl),
      dict(rc=rc))
# 12-10 밤 BIN-NEAR-LOOK-01(run 194612: 든 콜라 그림자가 정면 뒷벽을 가림): 20° 덜 돈 자리 scan + 정면 scan을 합쳐 맞춤
def near_case(shadow, near_u=(0.0, 0.03), **kw):
    rc, log, rl, st, p1 = run_deliver(trail=tr, ref_pts=3, near_u=near_u, sight=(0.8, 0.0), shadow_deg=shadow, **kw)
    nr = next((r['bin_near'] for r in rl if 'bin_near' in r), None)
    return rc, log, rl, nr
NEAR_ROT = []
for sh in (0.0, 14.0):
    rc, log, rl, nr = near_case(sh)
    v = nr and nr['views']
    NEAR_ROT.append((sh, log['rot'], v and (v['turn_deg'], v['first_deg'], v['rest_deg'])))
    check(f'LOOK 그림자 ±{sh:.0f}°: 두 장 합쳐 맞춤 → 넣기 0·옆 +.03 고침', rc == 0 and nr and nr['ok'] and v['merged'] and abs(nr['after']['center'][1] - 0.03) <= 0.005,
          dict(rc=rc, why=nr and nr['why'], views=v))
    turn = v['turn_deg']
    check(f'LOOK 그림자 ±{sh:.0f}°: 덜 돈 각 = turn − 부호·20, 마저 돈 각 합 = turn(|turn| ≥ 20이면 추가 회전 0)',
          abs(v['first_deg'] - (turn - math.copysign(20.0, turn if turn != 0 else 1.0))) < 0.2 and abs(v['first_deg'] + v['rest_deg'] - turn) < 0.5,
          v)
print('   기록: 정렬점 회전(그림자, rotate 기록, (turn, 덜 돈, 마저))', NEAR_ROT)
# 정면 한 장만으로는 못 맞추는 그림자인지(합치기가 필요한 경우인지) 직접 확인 — B 장만 맞춰 봄
_rc, _log, _rl, _nr = near_case(14.0)
_b = [r for r in _rl if 'bin_near' in r][0]['bin_near']
_P = np.array(_b['pts_near'])
print('   기록: 그림자 ±14° 합친 장 수거함 근처 점', len(_P), '뒷벽', _b['n_back'], '왼', _b['n_left'], '오른', _b['n_right'])
rc, log, rl, nr = near_case(14.0, near_u=None)
check('LOOK 수거함 없음(그림자 ±14°): 13·넣기 없음·두 장 시도 기록', rc == 13 and nr and not nr['ok'] and '두 장 합침' in nr['why'] + ''.join(
      r.get('bin_put_back', '') for r in rl) and not any('bin_final' in r for r in rl), dict(rc=rc, why=nr and nr['why']))
check('내려놓기 문구: "지금 자리에 내려놓고"', '지금 자리에 내려놓고 끝' in SRC.read_text())
rc, log, rl, rel, pb = q4_13('ICP 실패', reloc=('fail',))
check('Q4 ICP 실패: 사유가 정합 품질', rel is not None and not rel['ok'] and '정합 품질' in pb['bin_put_back'], pb['bin_put_back'])
rc, log, rl, rel, pb = q4_13('보정 .22 m(> .20)', reloc=('ok', 0.0, 0.22, 0.0, None), sight=(1.0, 0.0))
check('Q4 보정 .22 m: 품질 통과, 보정이 커서 거부', rel['ok'] and abs(rel['shift'] - 0.22) < 1e-3 and '보정이 큼' in pb['bin_put_back'], dict(rel=rel, why=pb['bin_put_back']))
rc, log, rl, rel, pb = q4_13('회전 12°(> 10°)', reloc=('ok', 0.0, 0.0, 12.0, (0.15, 0.0)), sight=(0.8, 0.0), ref_heading=math.pi / 2)
check('Q4 회전 12°: 품질 통과·중심 이동 ≤ .20, 회전이 커서 거부', rel['ok'] and rel['shift'] <= 0.20 and abs(rel['rot_deg'] - 12) < 0.01 and '보정이 큼' in pb['bin_put_back'],
      dict(rel=rel, why=pb['bin_put_back']))
rc, log, rl, st, p1 = run_deliver(trail=tr, reloc=('ok', 0.0, 0.18, 9.0, (0.15, 0.0)), sight=(0.8, 0.0), ref_heading=math.pi / 2)
rel = next(r['bin_reloc'] for r in rl if 'bin_reloc' in r)
check('Q4 경계: 중심 이동 ≤ .20·회전 9°(≤ 10°)는 고친 값으로 접근', rc != 13 and any('bin_reloc_used' in r for r in rl) and rel['ok'], dict(rc=rc, rel=rel))
check('Q4 상수: 보정 한계 .20 m·10°, 기준 점 ≥ 8', M['RELOC_MAX_D'] == 0.20 and abs(math.degrees(M['RELOC_MAX_TH']) - 10) < 1e-9 and M['BIN_REF_MIN'] == 8)
check('정상 실행 RUNLOG: 기준 scan·재고정·되짚기 표시', any('bin_ref' in r and r['bin_ref']['ok'] for r in RL_NORMAL)
      and any('bin_reloc' in r and r['bin_reloc']['ok'] for r in RL_NORMAL) and next(r for r in RL_NORMAL if 'carry_plan' in r)['carry_kind'] == 'retrace')

# ---------------- 12-10 SEEN-FLOOR-V1: 본 바닥 길 선택(되짚기보다 .10 m 이상 짧을 때만)
tr_u = [(0.0, 0.0)] + [(0.0, 0.05 * k) for k in range(1, 9)] + [(0.05 * k, 0.40) for k in range(1, 13)] + [(0.6, 0.40 - 0.05 * k) for k in range(1, 9)]
sf = NS.SeenFloor()
gx_, gy_ = np.meshgrid(np.arange(-0.45, 1.2, 0.01), np.arange(-0.8, 0.9, 0.01))
P_ = np.c_[gx_.ravel(), gy_.ravel(), np.zeros(gx_.size)]
sf.add_points(P_, np.zeros(len(P_)))
rc, log, rl, st, p1 = run_deliver(trail=tr_u, seen=sf)
pl = next(r for r in rl if 'carry_plan' in r)
check('SEEN: 다 본 바닥 + 지나온 길이 U자(1.4 m) → 본 바닥 직선 길(되짚기보다 짧음)로 운반·0',
      rc == 0 and pl['carry_kind'] == 'seen' and pl['seen_len'] <= pl['retrace_len'] - 0.10, dict(rc=rc, kind=pl['carry_kind'], seen=pl['seen_len'], back=pl['retrace_len']))
sf2 = NS.SeenFloor()
rc, log, rl, st, p1 = run_deliver(trail=tr_u, seen=sf2)
pl = next(r for r in rl if 'carry_plan' in r)
check('SEEN: 본 바닥 없음 → 길 없음 → 되짚기로 운반·0', rc == 0 and pl['carry_kind'] == 'retrace' and pl['seen_len'] is None and pl['seen_why'], dict(rc=rc, pl=pl['seen_why']))

# ---------------- Lv3 BIN-V2-01 C2: 놓기 직전 옆 오차 > .12 − 반폭 − .02면 놓지 않고 든 채 정지
ok, d, lim = M['drop_lateral_ok'](0.10, 0.0, 0.02625)
check('drop_lateral_ok: .10 옆 → 불가(한계 .074)', not ok and abs(lim - 0.07375) < 1e-9, (ok, d, lim))
check('drop_lateral_ok: 손끝도 .05 옆이면 차이 .05 → 가능', M['drop_lateral_ok'](0.10, 0.05, 0.02625)[0])
# 기억한 수거함은 y 0, 정렬점 라이다 재고정이 중심을 y +.10 고침(≤ .20이라 사용) → 방향 보정을 못 하면 옆 .10이 남음
rc, log, rl, st, p1 = run_deliver(trail=tr, reloc=('ok', 0.0, 0.10, 0.0, None), wz_off_after_recheck=True)
fin = next((r['bin_final'] for r in rl if 'bin_final' in r), None)
check('C2 옆 오차(방향 보정 못 해 .10 남음) → 놓지 않고 든 채 정지', isinstance(rc, str) and '옆 오차' in rc and
      all(g[0] != '넣기/놓기' for g in log['grip']) and fin and fin['lateral_diff'] > fin['lateral_limit'], dict(rc=rc, fin=fin))

# ---------------- Lv3 BIN-V2-01 C3: 든 채 회전 ≤ .15 rad/s, 회전 중 팔 전류 감시
def run_rotate(carry, effort, wz=0.20):
    st = dict(yaw=0.0, t=0.0, wz=0.0); sent = []
    def spin(dt):
        st['yaw'] += st['wz'] * dt; st['t'] += dt
    def send(vx, wz):
        st['wz'] = wz; sent.append(wz)
    env = dict(M, a=types.SimpleNamespace(wz=wz, sweep_margin=0.05), CARRY=[0.026 if carry else None], spin=spin, send=send,
               stop=lambda: st.update(wz=0.0), pose=lambda: (0.0, 0.0, st['yaw']), check=lambda: None, guard_turn=lambda *x: None,
               sweep_gap=lambda deg, detail=False, shift=0.0: (1.0, 0.0, None) if detail else (1.0, 0.0), effort_ma=lambda: effort, hold=lambda: None, Abort=Abort, RUNLOG=[],
               time=types.SimpleNamespace(monotonic=lambda: st['t']), print=lambda *x, **k: None)
    for nm in ('Turn', 'carry_watch', 'rotate'):
        for _k, _v in (('mono', lambda _e=env: _e['time'].monotonic()), ('guard_check', lambda: None), ('guard_tick', lambda: None), ('LOWOBS', dict(on=False, cnt={})), ('GATHER', [False]), ('LO_PTS', 250), ('SPD', SPD_T[0]), ('START', [None]), ('RTRAIL', [None]), ('PLACED', [None]),
                       ('TEACH', dict(goal=None, wp=None, n_wp=None, rest=None, yaw_last=None, turned=0.0)),   # 12-10 V2 교사 기록(기록 없음 흉내)
                       ('sweep_gap', lambda d, **k: (float('inf'), 0.0)),   # TURN-SIDE-01 carry_turn: 회전 궤적에 라이다 점 없음 흉내
                       ('ROT_TO', [False]),   # TIMEOUT-RC-01(main 안 대입문, rotate가 씀)
                       ('fresh_wait', lambda *x, **k: None),   # O4-FRESH-01: rotate 앞 센서 새 값 확인(여기서는 항상 새 값 흉내)
                       ('af_end', lambda *x, **k: None), ('af_begin', lambda *x, **k: None), ('af_route', lambda *x, **k: None)):   # 12-10 16시 --guard·mono·확인 중 쉼
            env.setdefault(_k, _v)
        exec(compile(ast.Module([NESTED[nm]], []), str(SRC), 'exec'), env)
    try:
        got = env['rotate'](90.0); err = None
    except Abort as e:
        got, err = None, str(e)
    return got, max(abs(w) for w in sent) if sent else 0.0, err
got, wmax, err = run_rotate(True, [100.0] * 4)
check('C3 든 채 회전: 최대 wz ≤ .15·90° 끝남', err is None and wmax <= 0.15 + 1e-9 and abs(got - 90) < 3, (got, wmax))
got, wmax, err = run_rotate(False, [100.0] * 4)
check('C3 빈손 회전은 그대로 .20', err is None and abs(wmax - 0.20) < 1e-9, wmax)
got, wmax, err = run_rotate(True, [100.0, 950.0, 100.0, 100.0])
check('C3 든 채 회전 중 전류 950 mA → 정지(Abort)', err is not None and '900' in err, err)
got, wmax, err = run_rotate(False, [100.0, 950.0, 100.0, 100.0])
check('C3 빈손 회전은 전류 감시 안 함(기존 그대로)', err is None, err)

# 12-10 SPEED-X2: 배율 2 → 든 채 회전 상한 .30, 빈손 .40(a.wz는 main에서 ×2 된 값으로 들어옴)
SPD_T[0] = 2.0
got, wmax, err = run_rotate(True, [100.0] * 4, wz=0.40)
check('X2 배율 2: 든 채 회전 최대 wz ≤ .30(.15×2)·90° 끝남', err is None and wmax <= 0.30 + 1e-9 and wmax > 0.15 + 1e-9 and abs(got - 90) < 3, (got, wmax))
got, wmax, err = run_rotate(False, [100.0] * 4, wz=0.40)
check('X2 배율 2: 빈손 회전 .40', err is None and abs(wmax - 0.40) < 1e-9, wmax)
SPD_T[0] = 1.0
print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
