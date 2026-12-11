#!/usr/bin/env python3
"""TRASH-GRASP O2 v1 (12-10 밤 늦게, Lv3 TRASH-GRASP-01 O1 보고 Q5 승인: 계산만·prereg SHA 먼저·1회·'명목 창'까지만).
로봇 0·GPU 0·ROS 0. 원본(arm_ik, gripper_model_v2, grasp_try_plan_v1, d5_drop_contract_v1, search_spin)은 import만, 안 고침.

무엇을 재나 (설계 TRASH_GRASP_DESIGN_20261210.md 3e1c882f §3·§6, O1 결과 artifacts/trash_shape_o1_v2):
  S1 H_SIDE: 지금 실물 잡기 규칙(A, 패드 가운데 = 꼭대기 −.012, 도구 각 = arm_ik.ik 자동)에서 손가락 아래끝–바닥 ≥ 2 mm가 되는
     최저 물품 높이. gripper_model_v2(c 2 mm) 해석 계산, x .26~.36 · y −.04/0/+.04.
  (실물처럼 vertical 위 자세·들기에서 같은 각 IK가 없으면 arm_ik.ik 자동 각으로 대신함 — 기록 pre_auto_phi/lift_auto_phi. axial은 대신 안 함)
  S2 B(위에서 잡기) 하강 창: 누운 콜라·포켓볼·초코 넓은 면/좁은 면, 긴 축이 팔 방향(끝 쪽 자리). 패드 가운데 = 물품 높이 절반 + dz
     (dz = 손가락–바닥 ≥ 2 mm가 되는 가장 작은 값, 0~.015). 도구 각 .9~1.4, 경로 vertical(위 +.06에서 내림) vs axial(도구 축을
     따라 .06 뒤에서 들어감). 실물처럼 시작 자세(정면) → 위 자세 → 잡기 자세를 관절 보간(단일 점 JointTrajectory)으로 움직이고,
     관절 .05 rad마다 FCL: 팔–차체·팔–라이다 함(75/83/91)·팔(손가락 제외)–바닥 ≥ .010, v2 손가락–바닥 ≥ .002,
     손가락(v2·URDF)–물품 ≥ .003, 팔–물품 ≥ .010, 중력 전류 모형 ≤ 900 mA(540 = 60 %는 참고로 기록).
     x 격자(.005)에서 다 통과한 연속 구간 = 명목 반경 창. 전류 모형은 든 물품 .25 kg(Lv3 승인 틀)로 거르고, 기하만(전류 빼고)·
     빈 물품(0 kg) 창도 따로 적는다(전류 모형 관측: 실물 A 세운 콜라 들기 실측 783 mA, 모형 706 빈손·798 잡기 자세).
     창(없으면 기하 창) 가운데에서 옆 오차·yaw·R3 표준(±10 mm·±10°) 견딤을 잰다.
  S3 B 들기·운반·넣기: 물품마다 S2 가장 좋은 조합(규칙 고정, 아래 BEST_RULE)으로 +.08 들기 → search_spin.carry_pose 운반 자세.
     든 물품–차체/라이다 함 ≥ .010, 물품 바닥 ≥ CARRY_MIN_DZ .05, 라이다 빔 높이와 겹침, 수거함 넣기 '안쪽' 창
     [L/2 + .01, 깊이 − L/2 − .01] vs 실물 BIN_INSIDE .08과 팔 뻗기 IK 한계.
모든 결과 문구는 '명목 창(계산)'까지다. 실물 성공 근거가 아니다(물품 미끄럼·처짐·깊이 오차·카펫 마찰은 모름).

    python3 lessons/13-react/trash_grasp_o2_v1.py prereg   # artifacts/trash_grasp_o2_v1/prereg.json (있으면 거부)
    python3 lessons/13-react/trash_grasp_o2_v1.py run      # prereg·입력 SHA 대조 뒤 1회, results.json (있으면 거부)
"""
import hashlib, inspect, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
PI_DIR = HERE / 'demo_nav_pick_test_20261207/pi'
for p in (str(PI_DIR), str(HERE / 'nav_cfg/real_maps'), str(HERE)):
    if p not in sys.path: sys.path.insert(0, p)
import arm_ik                       # noqa: E402
import gripper_model_v2 as GM       # noqa: E402
import grasp_try_plan_v1 as GT      # noqa: E402  FCL 도우미(finger_blocks, run_fcl, urdf_grip, floor_block, _gravity_ma)
import search_spin as SS            # noqa: E402  carry_pose, bin_stop_front_x, 상수(읽기)
C1 = GT.C1

OUT = REPO / 'artifacts/trash_grasp_o2_v1'
WORKERS = 8                                    # Lv3: 작업자 ≤ 8, MemoryMax 4G로 돌림
L1 = C1.link1_xyz()                            # link1 원점(base_footprint) (−.092, 0, .101)
FLOOR = -L1[2]                                 # link1 좌표의 바닥 z
GRIP_OPEN_CMD = SS.GRIP_OPEN_CMD               # .018
OPEN_TIP = .070                                # gripper_tip_table_v1(8a361a05)에서 .018 → 70.0 mm
TRAVEL_OPEN = (GM.TIP_GAP_OPEN - OPEN_TIP) / 2
FRONT_REF = [0.0, -0.27303, 1.10982, -0.80752]  # search_spin FRONT_REF(시작·복귀 설계 자세)
PRE_M, LIFT_M = .06, .08                       # search_spin: 위 자세 gz+.06, 들기 gz+.08(같은 도구 각)
JSTEP = .05                                    # 관절 보간 검사 간격(rad)
DZ_GRID = [round(.0025 * k, 4) for k in range(7)]          # 0~.015
PHIS = [.9, 1.0, 1.1, 1.2, 1.3, 1.4]
PATHS = ['vertical', 'axial']
X_GRID = [round(.200 + .005 * k, 3) for k in range(33)]    # .20~.36
HSIDE_X = [round(.26 + .01 * k, 2) for k in range(11)]
HSIDE_Y = [-.04, 0., .04]
HSIDE_H = [round(.020 + .0025 * k, 4) for k in range(73)]  # .020~.200
LAT_GRID = [round(-.020 + .0025 * k, 4) for k in range(17)]
YAW_GRID = [-20., -15., -10., -5., 0., 5., 10., 15., 20.]
R3_STD = [(dr, dl, yw) for dr in (-.01, 0., .01) for dl in (-.01, 0., .01) for yw in (-10., 0., 10.)]
TOL_TAIL = 6                                   # 옆 오차 검사: 시작→위 자세 마지막 6장 + 내리기 전부 + 잡기 자세
HELD_KG = .25                                  # 든 물품 질량 명목(grasp_try_plan_v1과 같음)
GATES = dict(arm_body=.010, lidar=.010, arm_floor=.010, finger_floor_v2=.002, finger_item_v2=.003, finger_item_urdf=.003,
             arm_item=.010, held_item_robot=.010, held_item_lidar=.010)
CURRENT_MAX, CURRENT_REF = 900., 540.
BIN_DEPTH = 2 * SS.BIN_HALF_DEPTH              # .196(튜터값)
END_MARGIN = .01
ITEMS = {   # 누운 물품. base = d5_drop_contract_v1 PREREG items 키. 포켓볼은 외접 원통(r .0292, 보수적)
    'coke250_lying': dict(base='coke250', L=.133),
    'pokeball_lying': dict(base='pokeball_soda220', L=.170),
    'choco_lying_wide': dict(base='chocoemong190_50y', L=.118),
    'choco_lying_narrow': dict(base='chocoemong190_37y', L=.118),
}
BEST_RULE = ('S3에 쓸 조합(물품마다): 전류(.25 kg)까지 통과한 창이 있는 조합 먼저(없으면 기하 창) → 반폭 최대 → 같으면 옆 오차 견딤 최대 '
             '→ 같으면 vertical(실물과 같은 경로) → 같으면 도구 각이 실물 arm_ik.ik 자동 선택에 가까운 것')


# ---------------------------------------------------------------- 순수 기하
def item_dims(key):
    """(it, H 높이, across 닫는 방향 폭, L 긴 축)."""
    it = C1.PREREG['items'][ITEMS[key]['base']]
    if it['kind'] == 'cyl':
        return it, 2 * it['r'], 2 * it['r'], it['h']
    return it, it['b'], it['a'], it['h']          # 누이면 b가 세로, a가 닫는 방향, h가 긴 축


def item_T(key, x, ey=0., yaw_deg=0., dr=0.):
    """누운 물품(긴 축 = link1 x 방향을 yaw만큼 돌림)의 base_footprint 자세. x·ey·dr은 link1 좌표(m)."""
    it, H, _, _ = item_dims(key)
    R = C1.rot_z(math.radians(yaw_deg)) @ C1.rot_y(math.pi / 2)
    T = np.eye(4); T[:3, :3] = R
    T[:3, 3] = [x + dr + L1[0], ey + L1[1], H / 2]
    return it, T


def pre_target(x, z, phi, path):
    """위 자세 패드 가운데(link1 x, z). vertical: 바로 위 +.06, axial: 도구 축 방향으로 .06 뒤."""
    if path == 'vertical':
        return x, z + PRE_M
    return x - PRE_M * math.cos(phi), z + PRE_M * math.sin(phi)


def joint_lin(qa, qb, step=JSTEP):
    """qa→qb 관절 직선(단일 점 궤적) 표본, qa 빼고 qb 포함."""
    n = max(1, math.ceil(max(abs(a - b) for a, b in zip(qa, qb)) / step))
    return [[a + (b - a) * i / n for a, b in zip(qa, qb)] for i in range(1, n + 1)]


def contiguous(xs, step=.005):
    """통과한 x의 가장 긴 연속 구간 (lo, hi) 또는 None. 같은 길이면 앞쪽."""
    v = sorted(round(x, 4) for x in xs); best, cur = None, []
    for x in v:
        if cur and abs(x - cur[-1] - step) > 1e-6: cur = []
        cur.append(x)
        if best is None or len(cur) > len(best): best = list(cur)
    return None if not best else (best[0], best[-1])


def sym_tol(passed_by_v):
    """{오차값: 통과} → 0을 포함해 대칭으로 다 통과하는 최대 |오차|. 0이 실패면 None."""
    if not passed_by_v.get(0., False) and not passed_by_v.get(0, False): return None
    best = 0.
    for v in sorted({abs(k) for k in passed_by_v}):
        if passed_by_v.get(v, False) and passed_by_v.get(-v, False): best = v
        else: break
    return best


def inside_window(L, depth=BIN_DEPTH, m=END_MARGIN):
    """수거함 앞 끝에서 물품 중심까지 '안쪽' 허용 [L/2 + m, 깊이 − L/2 − m] (긴 축이 앞뒤 방향). 없으면 None."""
    lo, hi = L / 2 + m, depth - L / 2 - m
    return (round(lo, 4), round(hi, 4)) if lo <= hi else None


def link5_T(q, grip=None):
    return C1.tree().transform('link5', C1.pos(q, GT.urdf_grip(OPEN_TIP) if grip is None else grip), root='base_footprint')


def finger_floor(q, travel=TRAVEL_OPEN):
    return GM.tip_lowest_z(link5_T(q), travel, GM.C_Z2)


def ik_pad(x, z, phi, y=0.):
    return arm_ik.ik_phi(x, y, z, phi)


# ---------------------------------------------------------------- FCL (grasp_try_plan_v1 도우미, 분류만 여기서)
ARMN = {'link2', 'link3', 'link4', 'link5', 'wrist_bracket', 'camera_link'}
UFING = {'gripper_left_link', 'gripper_right_link'}
V2F = {'v2_finger_left', 'v2_finger_right'}


def fcl(q, travel, item=None, held=False, with_body=True):
    """한 자세의 거리(분류별 최소). URDF 손가락–바닥은 v2 모형이 대신하므로 urdf_finger_floor로 따로 기록만(gripper_model_v2 머리말)."""
    from capture_limits_fcl import relevant
    tip_gap = GM.TIP_GAP_OPEN - 2 * travel
    keep = C1.robot_text(q, GT.urdf_grip(tip_gap))
    names = [keep[i].split()[0] for i in range(0, len(keep), 2)]
    blocks = ['\n'.join(keep[i:i + 2]) + '\n' for i in range(0, len(keep), 2)
              if with_body or names[i // 2] in ARMN | UFING]
    if with_body:
        blocks += list(C1.lidar_blocks().values()) + [GT.floor_block()[1]]
    blocks += [b for _, b in GT.finger_blocks(q, travel)]
    if item is not None: blocks.append(C1.item_block('item', item[0], item[1]))
    cat = {}
    def put(k, d, pr):
        if k not in cat or d < cat[k][0]: cat[k] = (d, pr)
    for a, b, d in GT.run_fcl(blocks):
        s = {a, b}; pr = f'{a}~{b}'
        lid = [n for n in s if n.startswith('lidar')]
        if lid:
            o = next(iter((s - set(lid)) or {lid[0]}))
            if o in ARMN | UFING | V2F or o == 'link1': put('lidar', d, pr)
            elif o == 'item': put('held_item_lidar' if held else 'lidar_item', d, pr)
            continue
        if 'floor' in s:
            o = next(iter(s - {'floor'}))
            if o in V2F: put('finger_floor_v2', d, pr)
            elif o in UFING: put('urdf_finger_floor', d, pr)
            elif o in ARMN or o == 'link1': put('arm_floor', d, pr)
            elif o == 'item': put('item_floor', d, pr)
            continue
        if 'item' in s:
            o = next(iter(s - {'item'}))
            if held:
                if o not in UFING | V2F: put('held_item_robot', d, pr)
            elif o in V2F: put('finger_item_v2', d, pr)
            elif o in UFING: put('finger_item_urdf', d, pr)
            elif o in ARMN: put('arm_item', d, pr)
            continue
        if s & V2F: continue
        if relevant(a, b): put('arm_body', d, pr)
    return {k: (round(v[0], 5), v[1]) for k, v in cat.items()}


def gate_fails(r):
    return sorted(k for k, lim in GATES.items() if k in r and r[k][0] < lim)


# ---------------------------------------------------------------- S1 H_SIDE
def hside_row(xy):
    x, y = xy; res = []
    for H in HSIDE_H:
        z = max(FLOOR + H - .012, FLOOR + .012)            # search_spin gz 규칙
        j, phi = arm_ik.ik(x, y, z)
        if j is None: res.append(dict(H=H, ik=False)); continue
        ff = finger_floor(j) - 0.                          # base_footprint z = 바닥 0
        res.append(dict(H=H, ik=True, phi=round(phi, 2), finger_floor=round(float(ff), 5), ok=bool(ff >= GATES['finger_floor_v2'])))
    ok_ik = [r for r in res if r['ik']]
    hs = None
    for k in range(len(ok_ik)):
        if all(r['ok'] for r in ok_ik[k:]): hs = ok_ik[k]['H']; break
    return dict(x=x, y=y, H_side=hs, ik_H=[ok_ik[0]['H'], ok_ik[-1]['H']] if ok_ik else None, rows=res)


# ---------------------------------------------------------------- S2 B 하강
def plan(key, phi, path, x):
    """(계획 dict 또는 None, 이유). dz는 손가락–바닥 ≥ .002인 가장 작은 값."""
    it, H, across, L = item_dims(key)
    for dz in DZ_GRID:
        z = FLOOR + H / 2 + dz
        jg = ik_pad(x, z, phi)
        if jg is None: continue
        if finger_floor(jg) < GATES['finger_floor_v2']: continue
        px, pz = pre_target(x, z, phi, path)
        jp, fb_p = ik_pad(px, pz, phi), False
        if jp is None and path == 'vertical':          # search_spin과 같음: 같은 각이 없으면 arm_ik.ik 자동 각
            jp, fb_p = arm_ik.ik(px, 0., pz)[0], True
        if jp is None: return None, f'ik_pre(dz {dz})'
        jl, fb_l = ik_pad(x, z + LIFT_M, phi), False
        if jl is None:                                 # search_spin과 같음(들기)
            jl, fb_l = arm_ik.ik(x, 0., z + LIFT_M)[0], True
        if jl is None: return None, f'ik_lift(dz {dz})'
        return dict(key=key, phi=phi, path=path, x=x, dz=dz, z=z, jg=jg, jp=jp, jl=jl, pre_auto_phi=fb_p, lift_auto_phi=fb_l,
                    approach=joint_lin(FRONT_REF, jp), descent=joint_lin(jp, jg), lift=joint_lin(jg, jl)), 'ok'
    if all(ik_pad(x, FLOOR + H / 2 + dz, phi) is None for dz in DZ_GRID): return None, 'ik_grasp'
    return None, 'finger_floor'


def held_T(qg, T_item, q):
    return link5_T(q) @ (np.linalg.inv(link5_T(qg)) @ T_item)


def _s2_job(a):
    key, phi, path, x = a
    P, why = plan(key, phi, path, x)
    if P is None: return dict(key=key, phi=phi, path=path, x=x, passed=False, reason=why)
    it, T = item_T(key, x); _, H, across, L = item_dims(key)
    fails, worst, cur, cur0 = {}, {}, [], []
    def take(ph, r):
        for k, v in r.items():
            kk = f'{ph}:{k}'
            if kk not in worst or v[0] < worst[kk][0]: worst[kk] = v
        for k in gate_fails(r): fails[f'{ph}:{k}'] = fails.get(f'{ph}:{k}', 0) + 1
    for q in P['approach'] + P['descent']:
        take('approach' if q in P['approach'] else 'descent', fcl(q, TRAVEL_OPEN, (it, T)))
        cur.append(GT._gravity_ma(q)); cur0.append(cur[-1])
    travel_h = min(GM.TRAVEL_MAX, (GM.TIP_GAP_OPEN - across) / 2)
    for q in P['lift']:
        take('lift', fcl(q, travel_h, (it, held_T(P['jg'], T, q)), held=True))
        cur.append(GT._gravity_ma(q, HELD_KG, it, held_T(P['jg'], T, q))); cur0.append(GT._gravity_ma(q))
    cmax, cmax0 = max(cur), max(cur0)
    T5 = link5_T(P['jg']); x0, x1 = GM.pad_x_range(GM.C_Z2)
    pad_z = [float((T5 @ np.array([xx, 0., 0., 1.]))[2]) for xx in (x0, x1)]
    return dict(key=key, phi=phi, path=path, x=x, passed=bool(not fails and cmax <= CURRENT_MAX), geom_ok=not fails,
                empty_ok=bool(not fails and cmax0 <= CURRENT_MAX), reason='ok' if not fails else 'gate', dz=P['dz'],
                fails=fails, worst={k: v[0] for k, v in worst.items()}, worst_pair={k: v[1] for k, v in worst.items()},
                current_max_ma=round(cmax, 1), current_max_empty_ma=round(cmax0, 1), current_over_ref=bool(cmax > CURRENT_REF),
                finger_floor_grasp=round(finger_floor(P['jg']), 5), pad_z=[round(min(pad_z), 4), round(max(pad_z), 4)],
                pad_covers_half_height=bool(min(pad_z) <= H / 2 <= max(pad_z)), q_grasp=[round(v, 4) for v in P['jg']],
                pre_auto_phi=P['pre_auto_phi'], lift_auto_phi=P['lift_auto_phi'])


def _tol_job(a):
    """창 가운데 x에서 물품 배치 오차 하나: 손가락·팔–물품, 잡기 자세에서 손가락 사이."""
    key, phi, path, x, (dr, ey, yw) = a
    P, _ = plan(key, phi, path, x)
    it, T = item_T(key, x, ey, yw, dr); _, H, across, L = item_dims(key)
    bad = []
    for q in P['approach'][-TOL_TAIL:] + P['descent']:
        r = fcl(q, TRAVEL_OPEN, (it, T), with_body=False)
        bad += [k for k in ('finger_item_v2', 'finger_item_urdf', 'arm_item') if k in r and r[k][0] < GATES[k]]
    w_eff = across / max(math.cos(math.radians(yw)), 1e-6)
    between = abs(ey) + w_eff / 2 <= OPEN_TIP / 2
    return dict(key=key, phi=phi, path=path, x=x, dr=dr, ey=ey, yaw=yw, ok=bool((not bad) and between),
                bad=sorted(set(bad)), between=bool(between))


# ---------------------------------------------------------------- S3 들기·운반·넣기
def ik_near(x, y, z, phi, dphi=.40, step=.05):
    for o in [0.] + [s * k * step for k in range(1, int(round(dphi / step)) + 1) for s in (1, -1)]:
        j = arm_ik.ik_phi(x, y, z, phi + o)
        if j is not None: return j, phi + o
    return None, None


def s3_carry(best):
    key, phi, path, x = best['key'], best['phi'], best['path'], best['x']
    P, _ = plan(key, phi, path, x)
    it, T = item_T(key, x); _, H, across, L = item_dims(key)
    cp = SS.carry_pose(arm_ik.ik_phi, x, P['z'], phi)
    out = dict(key=key, phi=phi, path=path, x=x, dz_grip=P['dz'])
    if cp is None:
        out.update(carry=None, reason='carry_pose IK 없음'); return out
    cx, cdz, cphi, jc = cp
    travel_h = min(GM.TRAVEL_MAX, (GM.TIP_GAP_OPEN - across) / 2)
    seq = P['lift'] + joint_lin(P['jl'], jc)
    fails, worst, cur, cur0, zmin = {}, {}, [], [], []
    for q in seq:
        Th = held_T(P['jg'], T, q)
        r = fcl(q, travel_h, (it, Th), held=True)
        for k, v in r.items():
            if k not in worst or v[0] < worst[k][0]: worst[k] = v
        for k in gate_fails(r): fails[k] = fails.get(k, 0) + 1
        cur.append(GT._gravity_ma(q, HELD_KG, it, Th)); cur0.append(GT._gravity_ma(q))
        zmin.append(float((C1.item_points(it) @ Th[:3, :3].T + Th[:3, 3])[:, 2].min()))
    Tc = held_T(P['jg'], T, jc); pts = C1.item_points(it, 48) @ Tc[:3, :3].T + Tc[:3, 3]
    scan = C1.tree().transform('base_scan', C1.pos(jc, .01), root='base_footprint')[:3, 3]
    d_scan = np.hypot(pts[:, 0] - scan[0], pts[:, 1] - scan[1])
    lo_in, hi_in = SS.bin_stop_front_x(cx), None
    xmax = None
    for k in range(0, 61):
        xx = cx + .0025 * k
        if ik_near(xx, 0., P['z'] + cdz, cphi)[0] is not None: xmax = xx
        else: break
    win = inside_window(L)
    inside_stop = cx - lo_in
    inside_max = None if xmax is None else xmax - lo_in
    reach = None if win is None or inside_max is None else (win[0] <= inside_max)
    out.update(carry=dict(x=round(cx, 4), dz=cdz, phi=round(cphi, 3), q=[round(v, 4) for v in jc]),
               passed=bool(not fails and max(cur) <= CURRENT_MAX and min(pts[:, 2]) >= SS.CARRY_MIN_DZ - 1e-9),
               fails=fails, worst={k: v[0] for k, v in worst.items()}, worst_pair={k: v[1] for k, v in worst.items()},
               current_max_ma=round(max(cur), 1), current_max_empty_ma=round(max(cur0), 1),
               geom_passed=bool(not fails and min(pts[:, 2]) >= SS.CARRY_MIN_DZ - 1e-9), item_bottom_carry=round(float(pts[:, 2].min()), 4),
               item_top_carry=round(float(pts[:, 2].max()), 4), item_min_z_path=round(min(zmin), 4),
               scan_z=round(float(scan[2]), 4), item_crosses_scan_z=bool(pts[:, 2].min() <= scan[2] <= pts[:, 2].max()),
               scan_range_min=round(float(d_scan.min()), 4),
               drop=dict(window_inside=win, runtime_inside=SS.BIN_INSIDE, runtime_inside_ok=None if win is None else bool(win[0] <= SS.BIN_INSIDE <= win[1]),
                         inside_at_stop=round(inside_stop, 4), inside_max_by_arm=None if inside_max is None else round(inside_max, 4),
                         window_reachable=None if reach is None else bool(reach), front_lip_m=SS.CARRY_MIN_DZ - .025, bin_depth=BIN_DEPTH))
    return out


# ---------------------------------------------------------------- prereg·실행
INPUTS = ['lessons/13-react/arm_ik.py', 'lessons/13-react/gripper_model_v2.py', 'lessons/13-react/grasp_try_plan_v1.py',
          'lessons/13-react/d5_drop_contract_v1.py', 'lessons/13-react/capture_move_plan.py',
          'lessons/13-react/demo_nav_pick_test_20261207/pi/gripper_tip_table_v1.json',
          'artifacts/trash_shape_o1_v2/results.json']


def sha(p): return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def ss_frozen():
    """search_spin은 다른 세션이 고치는 공유 파일 → 파일 전체가 아니라 여기서 쓰는 함수·상수만 고정."""
    src = inspect.getsource(SS.carry_pose) + inspect.getsource(SS.bin_stop_front_x)
    consts = dict(BIN_INSIDE=SS.BIN_INSIDE, BIN_MIN_FRONT_X=SS.BIN_MIN_FRONT_X, CARRY_MIN_DZ=SS.CARRY_MIN_DZ,
                  BIN_HALF_DEPTH=SS.BIN_HALF_DEPTH, BIN_HALF_W=SS.BIN_HALF_W, GRIP_OPEN_CMD=SS.GRIP_OPEN_CMD)
    return dict(src_sha256=hashlib.sha256(src.encode()).hexdigest(), consts=consts)


def prereg_dict():
    return dict(schema='trash_grasp_o2_v1_prereg', approval='Lv3 TRASH-GRASP-01 O1 보고 Q1~Q5 승인(12-10 밤 늦게)',
                wording='명목 창(계산)까지. 실물 성공 근거 아님', script_sha256=sha(__file__),
                inputs={p: sha(REPO / p) for p in INPUTS}, search_spin=ss_frozen(),
                grid=dict(phis=PHIS, paths=PATHS, x=X_GRID, dz=DZ_GRID, lat=LAT_GRID, yaw=YAW_GRID, r3_std=R3_STD,
                          hside=dict(x=HSIDE_X, y=HSIDE_Y, H=[HSIDE_H[0], HSIDE_H[-1], .0025])),
                gates=GATES, current=dict(max_ma=CURRENT_MAX, ref_ma=CURRENT_REF, held_kg=HELD_KG),
                gripper=dict(model='gripper_model_v2', c=GM.C_Z2, open_cmd=GRIP_OPEN_CMD, open_tip=OPEN_TIP, travel_open=TRAVEL_OPEN),
                items={k: dict(base=v['base'], H=item_dims(k)[1], across=item_dims(k)[2], L=item_dims(k)[3]) for k, v in ITEMS.items()},
                runtime=dict(start=FRONT_REF, pre_m=PRE_M, lift_m=LIFT_M, motion='단일 점 JointTrajectory = 관절 직선', jstep=JSTEP),
                best_rule=BEST_RULE, end_margin=END_MARGIN, bin_depth=BIN_DEPTH, workers=WORKERS)


def cmd_prereg():
    OUT.mkdir(parents=True, exist_ok=True)
    p = OUT / 'prereg.json'
    if p.exists(): sys.exit(f'거부: {p} 있음')
    p.write_text(json.dumps(prereg_dict(), ensure_ascii=False, indent=1))
    print('prereg', sha(p)[:8])


def check_prereg():
    p = OUT / 'prereg.json'
    if not p.exists(): sys.exit('거부: prereg.json 없음')
    if (OUT / 'results.json').exists(): sys.exit('거부: results.json 있음(1회만)')
    old, now = json.loads(p.read_text()), json.loads(json.dumps(prereg_dict()))
    diff = [k for k in now if old.get(k) != now[k]]
    if diff: sys.exit(f'거부: prereg 뒤 바뀜 {diff}')
    return sha(p)


def choose_best(rows_ok_windows):
    """rows: [dict(phi, path, half, lat_tol, phi_auto_gap)] → BEST_RULE로 하나."""
    return sorted(rows_ok_windows, key=lambda r: (-r['half'], -(r['lat_tol'] or 0.), r['path'] != 'vertical', r['phi_auto_gap']))[0]


def cmd_run():
    psha = check_prereg(); t0 = time.time(); res = dict(schema='trash_grasp_o2_v1', prereg_sha256=psha, operational=False,
                                                         wording='명목 창(계산)까지. 실물 성공 근거 아님')
    with ProcessPoolExecutor(WORKERS) as ex:
        res['S1'] = list(ex.map(hside_row, [(x, y) for x in HSIDE_X for y in HSIDE_Y]))
        print('S1', round(time.time() - t0), 's', flush=True)
        jobs = [(k, ph, pa, x) for k in ITEMS for ph in PHIS for pa in PATHS for x in X_GRID]
        rows = list(ex.map(_s2_job, jobs, chunksize=4))
        print('S2', round(time.time() - t0), 's', flush=True)
        summ, tol_jobs = {}, []
        for k in ITEMS:
            for ph in PHIS:
                for pa in PATHS:
                    mine = [r for r in rows if r['key'] == k and r['phi'] == ph and r['path'] == pa]
                    w = contiguous([r['x'] for r in mine if r['passed']])
                    wg = contiguous([r['x'] for r in mine if r.get('geom_ok')])
                    we = contiguous([r['x'] for r in mine if r.get('empty_ok')])
                    reasons = {}
                    for r in mine:
                        fs = list(r.get('fails') or {}) if r['reason'] == 'gate' else [r['reason']]
                        if r['reason'] in ('ok', 'gate') and r['current_max_ma'] > CURRENT_MAX: fs.append('current(.25 kg)')
                        for f in fs: reasons[f] = reasons.get(f, 0) + 1
                    s = dict(window=w, half=None if w is None else round((w[1] - w[0]) / 2, 4),
                             window_geom=wg, half_geom=None if wg is None else round((wg[1] - wg[0]) / 2, 4),
                             window_empty_item=we, half_empty_item=None if we is None else round((we[1] - we[0]) / 2, 4),
                             n_pass=sum(r['passed'] for r in mine), n_geom=sum(bool(r.get('geom_ok')) for r in mine),
                             current_range=[min((r['current_max_ma'] for r in mine if 'current_max_ma' in r), default=None),
                                            max((r['current_max_ma'] for r in mine if 'current_max_ma' in r), default=None)],
                             fail_reasons=reasons)
                    w = w or wg                                  # 옆 오차 견딤은 기하 창에서도 잼(전류 모형과 따로 보고)
                    if w is not None:
                        xs = [x for x in X_GRID if w[0] - 1e-9 <= x <= w[1] + 1e-9]; xc = xs[len(xs) // 2]
                        s['x_centre'] = xc; s['includes_030'] = w[0] <= .30 <= w[1]
                        tol_jobs += [(k, ph, pa, xc, (0., e, 0.)) for e in LAT_GRID] + \
                                    [(k, ph, pa, xc, (0., 0., y)) for y in YAW_GRID if y] + \
                                    [(k, ph, pa, xc, p) for p in R3_STD]
                    summ[f'{k}|{ph}|{pa}'] = s
        tol = list(ex.map(_tol_job, tol_jobs, chunksize=4))
        print('S2 tol', round(time.time() - t0), 's', flush=True)
    for kk, s in summ.items():
        if s['window'] is None and s['window_geom'] is None: continue
        k, ph, pa = kk.split('|'); ph = float(ph)
        mine = [t for t in tol if t['key'] == k and t['phi'] == ph and t['path'] == pa]
        s['lat_tol'] = sym_tol({t['ey']: t['ok'] for t in mine if t['yaw'] == 0. and t['dr'] == 0.})
        s['yaw_tol_deg'] = sym_tol({t['yaw']: t['ok'] for t in mine if t['ey'] == 0. and t['dr'] == 0.})
        r3 = [t for t in mine if (t['dr'], t['ey'], t['yaw']) in R3_STD]
        s['r3_std_pass'] = f"{sum(t['ok'] for t in r3)}/{len(r3)}"
        s['tol_bad'] = sorted({b for t in mine for b in t['bad']} | ({'not_between'} if any(not t['between'] for t in mine) else set()))
    best = {}
    for k in ITEMS:
        cand = []
        for kk, s in summ.items():
            kk_k, ph, pa = kk.split('|')
            if kk_k != k or (s['window'] is None and s['window_geom'] is None): continue
            _, H, _, _ = item_dims(k)
            _, auto = arm_ik.ik(s['x_centre'], 0., FLOOR + H / 2)
            cand.append(dict(key=k, phi=float(ph), path=pa, x=s['x_centre'], half=s['half'] if s['half'] is not None else -1 + s['half_geom'],
                             lat_tol=s.get('lat_tol'),
                             phi_auto_gap=abs(float(ph) - (auto if auto is not None else 9.))))
        best[k] = choose_best(cand) if cand else None
        if best[k]: best[k]['window_basis'] = 'current(.25 kg)' if summ[f"{k}|{best[k]['phi']}|{best[k]['path']}"]['window'] else 'geom only'
    with ProcessPoolExecutor(min(WORKERS, len(ITEMS))) as ex:
        s3 = list(ex.map(s3_carry, [b for b in best.values() if b]))
    res.update(S2=dict(summary=summ, rows=rows, tol=tol), best=best, S3=s3, elapsed_s=round(time.time() - t0, 1))
    (OUT / 'results.json').write_text(json.dumps(res, ensure_ascii=False, indent=1))
    print('done', round(time.time() - t0), 's', sha(OUT / 'results.json')[:8])
    for kk, s in summ.items():
        if s['window_geom']: print(kk, 'win', s['window'], 'geom', s['window_geom'], 'empty', s['window_empty_item'], 'I', s['current_range'],
                                   'lat', s.get('lat_tol'), 'yaw', s.get('yaw_tol_deg'), 'r3', s.get('r3_std_pass'))
    print(json.dumps(best, ensure_ascii=False))
    for r in s3: print(json.dumps({k: r.get(k) for k in ('key', 'passed', 'fails', 'current_max_ma', 'item_bottom_carry', 'drop')}, ensure_ascii=False))


if __name__ == '__main__':
    cmd = sys.argv[1] if len(sys.argv) > 1 else ''
    {'prereg': cmd_prereg, 'run': cmd_run}.get(cmd, lambda: sys.exit(__doc__))()
