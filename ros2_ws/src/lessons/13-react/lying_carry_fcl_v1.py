#!/usr/bin/env python3
"""MISSION-LYING-OPEN Lv3 조건(12-11, 「VLA 261210 4」): 누운 채 잡은 물품을 든 운반·넣기 FCL(PC 모형만, 실물 0).

Lv3: 첫 누운 물품 --bin 전에
  (i)   운반 자세·운반 중 팔 경로 FCL(물품 포함, 차체·라이다 75/83/91·Pi 기판) ≥ 10 mm
  (ii)  든 물품이 라이다 면을 가로지르는지·가로지르면 Pi 앞 막힘(.22 < r ≤ .30, ±20°)이 생기는지
  (iii) 수거함 넣기 자세에서 물품과 수거함 앞 턱·뒷벽·옆벽 간섭
bin_carry_fcl_v1(BIN-V2-01 C4, 세운 물품)과 같은 URDF·경로·판정을 쓰고, 물품만 누운 자세로 바꾼다.
  - O4 B 방식(search_spin pick_lying → grasp_tail): φ .9(lying_grasp.LYING) 고정, 집는 점 = lying_grasp.grasp_params gz(콜라·초코 좁은 면은 중심, 포켓볼·초코 넓은 면은 중심 위),
    물품은 바닥에 누움(중심 높이 H/2, 옆 위치 = 패드 중심), 물품 축은 잡을 때 수평·집는 점 방위(반경) 방향(손가락은 옆에서 지름을 쥠 — 축 방향으로는 길이 > 최대 벌림 .0725라 못 쥠).
  - 물품은 그리퍼에 고정(미끄럼·돌아감 없음). 운반 중 기울기 = 운반 각 − 잡은 각.
  - 콜라·포켓볼 = 원통(지름 H, 길이 L), 초코에몽 = 상자(높이 H·옆 across·길이 L). 포켓볼 목은 몸통 지름으로 감쌈(보수적).
경로: A 잡기→들기(+.08, 같은 φ), B 들기→운반(carry_pose), C 운반→팔 뻗기(+.01~+.04, y 0·±.04), 정지 자세 +.05~+.12,
      D 놓은 뒤(물품 없음) +.06, E 정면 복귀. A의 손가락·물품~바닥은 잡는 중이라 참고(O4 FINGER_FLOOR_MIN이 따로 막음).
사용: systemd-run --user --scope -q -p MemoryMax=4G python3 lying_carry_fcl_v1.py <새 out_dir> --urdf old|new [--workers 8]
"""
import argparse, json, math, sys, time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207/pi'))
import bin_carry_fcl_v1 as B                      # noqa: E402  (세운 물품 C4 도구: URDF·경로·FCL·판정 그대로)
import lying_grasp as LG                          # noqa: E402
from nominal_urdf_fk import Tree, origin          # noqa: E402

R, F, arm_ik, GM = B.R, B.F, B.arm_ik, B.GM
FLOOR_Z, PAD, MIN_CLEAR = B.FLOOR_Z, B.PAD, B.MIN_CLEAR
VARIANTS = ('coke250_lying', 'pokeball_lying', 'choco_lying_narrow', 'choco_lying_wide')
ITEM_OF = {'coke250_lying': 'coke250', 'pokeball_lying': 'pokeball_soda220_label',
           'choco_lying_narrow': 'chocoemong190_choco', 'choco_lying_wide': 'chocoemong190_choco'}
BIN_DEPTH, BIN_LIP_Z = 0.196, 0.025               # 튜터값 깊이 .196(search_spin BIN_HALF_DEPTH×2)·사용자 실측 앞 턱 .025(CARRY_MIN_DZ 주석)
PI_SELF_M, PI_STOP_M, PI_HALF_DEG = 0.22, 0.30, 20.0


def rpy_of(Rm):
    p = math.asin(max(-1., min(1., -Rm[2, 0])))
    return math.atan2(Rm[2, 1], Rm[2, 2]), p, math.atan2(Rm[1, 0], Rm[0, 0])


def item_T_world(tr, q, v, gx, gy):
    """잡을 때 물품 자세(base_footprint): 중심 = 패드 중심, 축(z) = 수평 반경 방향, x = 위."""
    pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.)
    ee = tr.transform('end_effector_link', pos, root='base_footprint')
    l1 = tr.transform('link1', pos, root='base_footprint')
    pad = (ee @ np.array([PAD, 0, 0, 1]))[:3]
    az = math.atan2(gy, gx) + math.atan2(l1[1, 0], l1[0, 0])
    a = np.array([math.cos(az), math.sin(az), 0.]); up = np.array([0., 0., 1.])
    T = np.eye(4); T[:3, 0] = up; T[:3, 1] = np.cross(a, up); T[:3, 2] = a
    T[:3, 3] = (pad[0], pad[1], LG.LYING[v]['H'] / 2)   # 물품은 바닥에 누움(중심 높이 H/2). 포켓볼·초코 넓은 면은 O2 gz가 중심보다 높음(패드가 위쪽을 쥠)
    return ee, T


def item_urdf_lying(src, dst, v, ee, Tw):
    off = np.linalg.inv(ee) @ Tw
    r, p, y = rpy_of(off[:3, :3]); x, yy, z = off[:3, 3]
    if v.startswith('choco'):
        geo = f'<box size="{LG.LYING[v]["H"]} {LG.LYING[v]["across"]} {LG.LYING[v]["L"]}"/>'
    else:
        geo = f'<cylinder length="{LG.LYING[v]["L"]}" radius="{LG.LYING[v]["H"] / 2}"/>'
    s = Path(src).read_text()
    add = (f'  <joint name="carried_item_joint" type="fixed">\n    <parent link="end_effector_link"/>\n'
           f'    <child link="carried_item"/>\n    <origin rpy="0 0 0" xyz="0 0 0"/>\n  </joint>\n'
           f'  <link name="carried_item">\n    <collision>\n      <origin rpy="{r:.6f} {p:.6f} {y:.6f}" xyz="{x:.6f} {yy:.6f} {z:.6f}"/>\n'
           f'      <geometry>\n        {geo}\n      </geometry>\n    </collision>\n  </link>\n')
    assert s.count('</robot>') == 1
    Path(dst).write_text(s.replace('</robot>', add + '</robot>'))
    return dst


def item_pose(urdf, q):
    tr = Tree(str(urdf)); pos = dict(zip(('joint1', 'joint2', 'joint3', 'joint4'), q))
    pos.update(gripper_left_joint=.01, gripper_right_joint=.01, wheel_left_joint=0., wheel_right_joint=0.)
    import xml.etree.ElementTree as ET
    c = ET.parse(str(urdf)).getroot().find("link[@name='carried_item']/collision/origin")
    return tr.transform('carried_item', pos, root='base_footprint') @ origin(c), tr, pos


def item_points(v, T, n=9):
    """물품 표면·속 점(base_footprint). 원통은 원판 둘레, 상자는 격자."""
    d = LG.LYING[v]; L = d['L']; pts = []
    for s in np.linspace(-L / 2, L / 2, 2 * n + 1):
        if v.startswith('choco'):
            for u in np.linspace(-d['H'] / 2, d['H'] / 2, n):
                for w in np.linspace(-d['across'] / 2, d['across'] / 2, n):
                    pts.append((u, w, s))
        else:
            for rr in (d['H'] / 2, d['H'] / 4, 0.):
                for t in np.linspace(0, 2 * math.pi, 24, endpoint=False):
                    pts.append((rr * math.cos(t), rr * math.sin(t), s))
    P = np.array(pts)
    return (T[:3, :3] @ P.T).T + T[:3, 3]


def lidar_cross(urdf, q, v):
    """(ii) 라이다 면(base_scan z) ±2 mm 띠에 든 물품 점 → 라이다 원점 거리·각. Pi 막힘 = .22 < r ≤ .30·|각| ≤ 20° 점이 있으면."""
    T, tr, pos = item_pose(urdf, q)
    sc = tr.transform('base_scan', pos, root='base_footprint')
    P = item_points(v, T)
    zl = sc[2, 3]
    zr = (float(P[:, 2].min()), float(P[:, 2].max()))
    band = P[np.abs(P[:, 2] - zl) <= 0.002]
    if not len(band):
        return dict(crosses=False, lidar_z=round(zl, 4), item_z=[round(zr[0], 4), round(zr[1], 4)],
                    gap_to_plane=round(min(abs(zr[0] - zl), abs(zr[1] - zl)), 4))
    loc = (np.linalg.inv(sc) @ np.c_[band, np.ones(len(band))].T).T[:, :2]
    rng = np.hypot(loc[:, 0], loc[:, 1]); ang = np.degrees(np.arctan2(loc[:, 1], loc[:, 0]))
    pi = (rng > PI_SELF_M) & (rng <= PI_STOP_M) & (np.abs(ang) <= PI_HALF_DEG)
    return dict(crosses=True, lidar_z=round(zl, 4), item_z=[round(zr[0], 4), round(zr[1], 4)],
                r_min=round(float(rng.min()), 4), r_max=round(float(rng.max()), 4),
                ang=[round(float(ang.min()), 1), round(float(ang.max()), 1)], pi_block_pts=int(pi.sum()))


def bin_insert(urdf, q, v, cx, inside):
    """(iii) 넣기: 수거함 앞 끝 = link1 x (cx − inside)(search_spin bin_stop_front_x, 하한 .20). 물품 점의 link1 좌표로
    앞 끝 바깥 부분의 바닥 높이(턱 .025 위인지)·뒷벽(앞 끝 + .196)까지 여유·옆(입구 반폭 .12)까지 여유."""
    T, tr, pos = item_pose(urdf, q)
    l1 = tr.transform('link1', pos, root='base_footprint')
    P = item_points(v, T)
    loc = (np.linalg.inv(l1) @ np.c_[P, np.ones(len(P))].T).T[:, :3]
    front = max(0.20, cx - inside)
    floor_l1 = FLOOR_Z
    z_floor = loc[:, 2] - floor_l1
    near_lip = loc[:, 0] >= front - 0.01          # 앞 끝 1 cm 앞부터 안쪽 점
    return dict(front_x_link1=round(front, 4), tip_x=round(float(loc[:, 0].max()), 4),
                back_wall_margin=round(front + BIN_DEPTH - float(loc[:, 0].max()), 4),
                bottom_above_floor_at_lip=round(float(z_floor[near_lip].min()), 4) if near_lip.any() else None,
                lip_margin=round(float(z_floor[near_lip].min()) - BIN_LIP_Z, 4) if near_lip.any() else None,
                side_margin=round(0.12 - float(np.abs(loc[:, 1]).max()), 4),
                bottom_above_floor_min=round(float(z_floor.min()), 4))


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir'); ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--urdf', choices=('new', 'old'), required=True)
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    SS = B.load_ss()
    if a.urdf == 'new':
        base = R.build_new_base(out / 'robot_urdf20261209_base.urdf'); R.apply_pi_override(base, **R.PI_MEASURED)
    else:
        base = out / 'robot_r6_nominal_v1_base.urdf'; base.write_bytes(R.OLD_BASE.read_bytes())
    R.G.URDF = base
    U = R.variants(base, out, a.urdf)
    front = list(GM.FRONT_REF)
    jobs, plan, cache_keys, fk_checks = [], [], {}, []

    def job(urdf, q, grip):
        k = (str(urdf), tuple(round(x, 6) for x in q), round(grip, 5))
        if k not in cache_keys:
            cache_keys[k] = len(jobs); jobs.append((str(urdf), [float(x) for x in q], float(grip)))
        return cache_keys[k]

    tr0 = Tree(str(base))
    for v in VARIANTS:
        d = LG.LYING[v]; phi = d['phi']; grip = GM.gap_to_joint(d['across'])
        lo, hi = d['window']
        for gx in sorted({lo, d['x_target'], hi}):
            gy = 0.0
            g, why = LG.grasp_params(v, gx, gy, FLOOR_Z, tol=0.0)
            case = dict(variant=v, item=ITEM_OF[v], gx=gx, gy=gy, phi=phi, grip_joint=round(grip, 5), grasp_why=why)
            if g is None:
                case['status'] = 'no_window'; plan.append(case); continue
            gz = g['gz']; ins = g['inside']
            jg = arm_ik.ik_phi(gx, gy, gz, phi)
            jl = arm_ik.ik_phi(gx, gy, gz + .08, phi) or (arm_ik.ik(gx, gy, gz + .08)[0])
            cp = SS['carry_pose'](arm_ik.ik_phi, gx, gz, phi)
            case.update(gz=round(gz, 4), inside=ins, jg=jg and [round(x, 5) for x in jg])
            if not (jg and jl and cp):
                case['status'] = 'no_ik'; plan.append(case); continue
            cx, dz, cphi, jc = cp
            case.update(carry=dict(x=cx, dz=dz, phi=round(cphi, 4), tilt_deg=round(math.degrees(cphi - phi), 1), q=[round(x, 5) for x in jc]))
            segs = {'A_grasp_to_lift': B.lerp(jg, jl), 'B_lift_to_carry': B.lerp(jl, jc)}
            drops = {'carry': jc}
            for ey in B.EXT_YS:
                for ex in B.EXT_XS:
                    j, ph = B.ik_near(cx + ex, ey, gz + dz, cphi)
                    if j is not None:
                        segs[f'C_ext_x+{ex:.2f}_y{ey:+.2f}'] = B.lerp(jc, j, 6)
                        if ex == B.EXT_XS[-1]:
                            drops[f'ext_x+{ex:.2f}_y{ey:+.2f}'] = j
            static = {}
            for ex in B.EXT_STATIC:
                j, ph = B.ik_near(cx + ex, 0., gz + dz, cphi)
                static[f'S_ext_x+{ex:.2f}'] = [j] if j is not None else None
            after = {}
            for dk, dq in drops.items():
                (ex_, ey_, ez_), eph = arm_ik.fk(dq)
                ju, _ = B.ik_near(ex_, ey_, ez_ + .06, eph, dphi=.4)
                if ju is None:
                    after[f'D_{dk}_up'] = None; continue
                after[f'D_{dk}_up'] = B.lerp(dq, ju, 6)
                after[f'E_{dk}_home'] = B.lerp(ju, front, 8)
            ee, Tw = item_T_world(tr0, jg, v, gx, gy)
            case['lidar'] = {}; case['lidar_cross'] = {}; case['insert'] = {}
            for lk, lu in U.items():
                iu = item_urdf_lying(lu, out / f'item_{v}_gx{gx:.3f}_{lk}.urdf', v, ee, Tw)
                if lk == 'lidar_83mm':
                    T, _, _ = item_pose(iu, jg)
                    ax = T[:3, 2]; P = item_points(v, T)
                    fk_checks.append(dict(variant=v, gx=gx, axis_tilt_deg=round(math.degrees(math.asin(min(1., abs(ax[2])))), 3),
                                          bottom_z=round(float(P[:, 2].min()), 4), center_err=round(float(np.linalg.norm(T[:3, 3] - Tw[:3, 3])), 5)))
                # (ii) 운반 자세·운반 중(B 경로 모든 점)·뻗기 끝
                cr = {'carry': lidar_cross(iu, jc, v)}
                for i, q in enumerate(segs['B_lift_to_carry']):
                    cr[f'B#{i}'] = lidar_cross(iu, q, v)
                for dk, dq in drops.items():
                    cr[f'drop_{dk}'] = lidar_cross(iu, dq, v)
                case['lidar_cross'][lk] = cr
                # (iii) 넣기: 운반 자세 그대로 다가간 경우(팔 안 뻗음)와 뻗은 경우
                case['insert'][lk] = {dk: bin_insert(iu, dq, v, cx, ins) for dk, dq in drops.items()}
                L = {}
                for sk, qs in segs.items():
                    L[sk] = [(f'{sk}#{i}', q, job(iu, q, grip)) for i, q in enumerate(qs)]
                for sk, qs in static.items():
                    L[sk] = None if qs is None else [(sk, qs[0], job(iu, qs[0], grip))]
                for sk, qs in after.items():
                    L[sk] = None if qs is None else [(f'{sk}#{i}', q, job(lu, q, GM.GRIP_MAX_CMD)) for i, q in enumerate(qs)]
                case['lidar'][lk] = L
            case['status'] = 'checked'; plan.append(case)
    bad = [c for c in fk_checks if c['axis_tilt_deg'] > .5 or abs(c['bottom_z']) > .003 or c['center_err'] > .001]
    print('jobs', len(jobs), 'fk_checks', len(fk_checks), 'fk_bad', len(bad), flush=True)
    if bad:
        print('FK 검산 실패 → 중단', bad[:3]); (out / 'fk_bad.json').write_text(json.dumps(fk_checks, indent=1)); return 2
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=R.P2._init, initargs=(dict(R.P2._URDF_GEO),)) as ex:
        res = []
        for i, rr in enumerate(ex.map(B.fcl_pairs, jobs, chunksize=4)):
            res.append(rr)
            if i % 500 == 0:
                print('done', i, round(time.time() - t0, 1), flush=True)
    verdict = {}
    for case in plan:
        if case.get('status') != 'checked':
            verdict.setdefault(case['variant'], dict(n=0, fail=[], skipped=[]))['skipped'].append(dict(gx=case['gx'], status=case['status']))
            continue
        for lk, L in case['lidar'].items():
            sm = {}
            for sk, rows in L.items():
                if rows is None:
                    sm[sk] = dict(no_ik=True); continue
                ok_rows = []
                for lab, q, ji in rows:
                    crit, info = B.classify(res[ji], item_floor_check=not sk.startswith('A_'))
                    if sk.startswith('A_'):   # 잡는 중: 손가락·팔~바닥도 참고(O4 FINGER_FLOOR_MIN이 따로 막음)
                        for k in [k for k in crit if 'floor' in k.split('~')]:
                            info[k] = crit.pop(k)
                    ok_rows.append((lab, q, crit, info))
                sm[sk] = B.summarize(ok_rows)
            case['lidar'][lk] = sm
            req = [k for k in sm if not k.startswith('S_')]
            fail = [k for k in req if sm[k].get('no_ik') is not True and sm[k]['n_below'] > 0]
            vv = verdict.setdefault(case['variant'], dict(n=0, fail=[], skipped=[]))
            vv['n'] += 1
            mins = [(sm[k]['min_m'], sm[k]['worst'], sm[k]['worst_at']) for k in req if sm[k].get('no_ik') is not True]
            vv.setdefault('min', []).append(dict(gx=case['gx'], lidar=lk, min=min(mins)))
            if fail:
                vv['fail'].append(dict(gx=case['gx'], lidar=lk, segs=fail, worst=min((sm[k]['min_m'], sm[k]['worst'], sm[k]['worst_at']) for k in fail)))
    result = dict(schema='lying_carry_fcl_v1', request='MISSION-LYING-OPEN Lv3 (i)(ii)(iii)', urdf_choice=a.urdf,
                  execution_allowed=False, physical_pose_certified=False,
                  source_sha256=F.sha(__file__), bin_carry_fcl_sha256=F.sha(B.__file__), search_spin_sha256=F.sha(B.SS_SRC),
                  lying_grasp_sha256=F.sha(LG.__file__), arm_ik_sha256=F.sha(arm_ik.__file__), base_urdf_sha256=F.sha(base),
                  min_clear_m=MIN_CLEAR, fk_checks=fk_checks, n_fcl=len(jobs), cases=plan, verdict=verdict,
                  limitations=['nominal URDF; Pi camera bracket not modelled (board box only)',
                               'item rigid at pad centre, axis horizontal radial at grasp (O4 B); pokeball neck enclosed by body radius',
                               'joint-space linear interpolation; no sag/slip', 'bin modelled only as front edge/lip .025/depth .196/half width .12 (iii)'],
                  elapsed_s=round(time.time() - t0, 1))
    (out / 'result.json').write_text(json.dumps(result, indent=1, ensure_ascii=False, default=float))
    for k, v in verdict.items():
        print('VERDICT', k, 'cases', v['n'], 'fail', len(v['fail']), v['fail'][:2], 'skipped', v['skipped'], flush=True)
        print('   min', [(m['gx'], m['lidar'], m['min'][0], m['min'][1]) for m in v.get('min', [])][:6], flush=True)
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
