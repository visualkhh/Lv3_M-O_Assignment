#!/usr/bin/env python3
"""BIN-LOOK-V1 (Lv3 12-10 V1~V4): 수거함 보기 자세 후보 표. PC 모형 계산만, 로봇 명령 0.

선택 기준은 BIN_LOOK_V1_CRITERIA.md(계산 전 고정, SHA를 결과에 넣음). 이 스크립트는 표만 만들고, 고르는 규칙을 그대로 적용한다.
  A. 시야(K5·V1): FK(capture_pose_v2_search, 기존 URDF 카메라) + D435 공장 K, find_roi 가장자리·높이 규칙.
  B. FCL·전류(K1·K3): 새 URDF 기준 + Pi 실측 자세 + 브래킷 보수 상자, 라이다 75/83/91, front↔보기 j4 전이(smooth 표본 모형).
  C. 라이다 가림(K4): f4_lidar_occlusion.evaluate(slab 0/5/10/15 mm).
  D. 회전 sweep: 팔 정점 최대 반경(base_footprint).
  E. 정렬점 다시 보기(C1): 운반 자세(carry_pose) 카메라로 중심 거리 .40~.55의 수거함.

    systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet nice -n 10 \
      python3 bin_look_v1_calc.py ../../artifacts/bin_look_v1 --workers 6
"""
import argparse
import json
import math
import re
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207' / 'pi'))
import capture_pose_v2_search as CPS  # noqa: E402
import arm_ik  # noqa: E402

CRITERIA = HERE / 'BIN_LOOK_V1_CRITERIA.md'
FRONT = [0.0, -0.27303, 1.10982, -0.80752]
DJ4 = (0.0, -0.10, -0.15, -0.20, -0.25, -0.30)
K360 = dict(fx=454.388, fy=454.26, cx=323.274, cy=183.854, W=640, H=360)
K480 = dict(fx=605.850769, fy=454.26 / 0.75, cx=324.365814, cy=245.139175, W=640, H=480)   # camera_scale REF(640×480 공장값); 360 = .75배+가로 80(세로 시야 같음)
TILTS = {'nominal': 0.0, 'up2.5': 2.5, 'up3': 3.0, 'down3(ref)': -3.0}
SELECT_TILTS = ('nominal', 'up2.5', 'up3')
BIN = dict(w=0.245, d=0.196, h=0.195)
H_MIN, DEPTH_MAX, DEPTH_MIN = 0.018, 1.5, 0.15
TAG = dict(size=0.048, z=0.11, back=0.08)
DISTS = [round(0.30 + 0.05 * i, 2) for i in range(25)]
YAWS = (0.0, 45.0)
NEED = (0.50, 1.20)
BRACKET = dict(x=(0.050, 0.080), y=(-0.020, 0.020), z=(0.050, 0.095))   # base_link 기준 보수 상자(사용자 사진 12-10)


def cam_pose(q, tilt_up_deg):
    """camera_color_optical_frame in base_footprint, 위로 tilt_up_deg 만큼 돌림(광학 x축 기준)."""
    T = np.array(CPS.fk(q, 'camera_color_optical_frame'), float)
    a = math.radians(tilt_up_deg)
    # 광학 프레임: x 오른쪽, y 아래, z 앞. 위로 보기 = z를 −y 쪽으로 → x축 기준 회전 −a
    c, s = math.cos(-a), math.sin(-a)
    Rx = np.array([[1, 0, 0], [0, c, -s], [0, s, c]])
    T2 = T.copy(); T2[:3, :3] = T[:3, :3] @ Rx
    return T2


def pitch_down_deg(T):
    return math.degrees(math.asin(-T[2, 2]))


def project(T, K, pts):
    Ti = np.linalg.inv(T)
    P = (Ti[:3, :3] @ np.asarray(pts, float).T).T + Ti[:3, 3]
    u = K['fx'] * P[:, 0] / P[:, 2] + K['cx']
    v = K['fy'] * P[:, 1] / P[:, 2] + K['cy']
    return u, v, P[:, 2]


def bin_corners(T, D, yaw_deg):
    """수거함 중심을 카메라 수평 방향 D(base_footprint 기준 거리)에 두고 입구가 로봇 쪽. yaw는 수거함 자체 회전."""
    head = math.atan2(T[1, 2], T[0, 2])            # 카메라 광축의 수평 방향
    cx, cy = D * math.cos(head), D * math.sin(head)
    yaw = head + math.pi + math.radians(yaw_deg)   # 입구(−n)가 로봇 쪽
    ca, sa = math.cos(yaw), math.sin(yaw)
    out = []
    for dx in (-BIN['d'] / 2, BIN['d'] / 2):
        for dy in (-BIN['w'] / 2, BIN['w'] / 2):
            for z in (H_MIN, BIN['h']):
                out.append((cx + ca * dx - sa * dy, cy + sa * dx + ca * dy, z))
    tag = []
    tx = cx + math.cos(head) * TAG['back']
    ty = cy + math.sin(head) * TAG['back']
    for s1 in (-1, 1):
        for s2 in (-1, 1):
            tag.append((tx - math.sin(head) * s1 * TAG['size'] / 2, ty + math.cos(head) * s1 * TAG['size'] / 2,
                        TAG['z'] + s2 * TAG['size'] / 2))
    return out, tag


def view(T, K, D, yaw):
    corners, tag = bin_corners(T, D, yaw)
    u, v, z = project(T, K, corners)
    W, H = K['W'], K['H']
    inside = bool(np.all(z > 0) and u.min() > 2 and v.min() > 2 and u.max() < W - 4 and v.max() < H - 4)
    depth_ok = bool(z.max() < DEPTH_MAX and z.min() > DEPTH_MIN)
    tu, tv, tz = project(T, K, tag)
    tag_in = bool(np.all(tz > 0) and tu.min() > 2 and tv.min() > 2 and tu.max() < W - 4 and tv.max() < H - 4)
    return dict(full=inside and depth_ok, inside=inside, depth_ok=depth_ok, v_min=round(float(v.min()), 1), v_max=round(float(v.max()), 1),
                tag_in=tag_in, tag_px=round(float(tu.max() - tu.min()), 1))


def ranges(ok_list):
    """DISTS 위 True 연속 구간 목록."""
    out, cur = [], None
    for d, ok in zip(DISTS, ok_list):
        if ok and cur is None:
            cur = [d, d]
        elif ok:
            cur[1] = d
        elif cur is not None:
            out.append(cur); cur = None
    if cur is not None:
        out.append(cur)
    return out


def best_range_containing(ok_list, need=NEED):
    for r in ranges(ok_list):
        if r[0] <= need[0] + 1e-9 and r[1] >= need[1] - 1e-9:
            return r
    return None


def visibility(q):
    tab, all_ok = {}, None
    for tn, td in TILTS.items():
        T = cam_pose(q, td)
        for kn, K in (('360', K360), ('480', K480)):
            for yaw in YAWS:
                rows = [view(T, K, D, yaw) for D in DISTS]
                key = f'{kn}|{tn}|yaw{int(yaw)}'
                tab[key] = dict(pitch_down_deg=round(pitch_down_deg(T), 2), ranges=ranges([r['full'] for r in rows]),
                                tag_ranges=ranges([r['tag_in'] for r in rows]),
                                tag_px={str(D): r['tag_px'] for D, r in zip(DISTS, rows) if r['tag_in']},
                                rows={str(D): r for D, r in zip(DISTS, rows)})
                if tn in SELECT_TILTS:
                    ok = [r['full'] and r['tag_in'] for r in rows]
                    all_ok = ok if all_ok is None else [x and y for x, y in zip(all_ok, ok)]
    return tab, all_ok


def carry_cases():
    """운반 자세 카메라로 정렬점에서 수거함 다시 보기(C1). 물품별 세움 집기(gx .30) → carry_pose."""
    import search_spin as SS  # 순수 함수만 씀(main 실행 안 함)
    link1_z = float(np.array(CPS.fk(FRONT, 'link1'))[2, 3])
    floor = -link1_z
    out = {}
    for item, tops in SS.ITEM_TOP.items():
        for ori, top in tops.items():
            gz = max(floor + top - 0.012, floor + 0.012)
            jg, phi = arm_ik.ik(0.30, 0.0, gz)
            if jg is None:
                out[f'{item}|{ori}'] = dict(ik=False); continue
            cp = SS.carry_pose(arm_ik.ik_phi, 0.30, gz, phi)
            if cp is None:
                out[f'{item}|{ori}'] = dict(ik=True, carry=None); continue
            cx, dz, cphi, jc = cp
            T = cam_pose(list(jc), 0.0)
            rows = {}
            for ad in (0.30, 0.35, 0.40, 0.45):
                D = ad + SS.BIN_HALF_DEPTH
                rows[str(ad)] = {tn: view(cam_pose(list(jc), td), K360, D, 0.0) for tn, td in TILTS.items()}
            # 운반 자세에서 수거함 전체가 보이는 중심 거리 구간(공칭·위로 2.5/3, 360)
            ok = [all(view(cam_pose(list(jc), TILTS[t]), K360, D, 0.0)['full'] for t in SELECT_TILTS) for D in DISTS]
            out[f'{item}|{ori}'] = dict(ik=True, carry_joints=[round(v, 4) for v in jc], carry_x=cx, dz=dz, phi=round(cphi, 3),
                                        pitch_down_deg=round(pitch_down_deg(T), 2), cam_z=round(float(T[2, 3]), 3),
                                        align_rows=rows, full_ranges_360=ranges(ok))
    return out


def add_bracket(path):
    s = path.read_text()
    (x0, x1), (y0, y1), (z0, z1) = BRACKET['x'], BRACKET['y'], BRACKET['z']
    sx, sy, sz = x1 - x0, y1 - y0, z1 - z0
    blk = (f'  <joint name="pi_bracket_joint" type="fixed">\n    <parent link="base_link"/>\n    <child link="pi_bracket"/>\n'
           f'    <origin rpy="0 0 0" xyz="{(x0 + x1) / 2:.4f} {(y0 + y1) / 2:.4f} {(z0 + z1) / 2:.4f}"/>\n  </joint>\n'
           f'  <link name="pi_bracket">\n    <collision>\n      <origin rpy="0 0 0" xyz="0 0 0"/>\n      <geometry>\n'
           f'        <box size="{sx:.4f} {sy:.4f} {sz:.4f}"/>\n      </geometry>\n    </collision>\n  </link>\n')
    assert s.count('</robot>') == 1 and 'pi_bracket' not in s
    path.write_text(s.replace('</robot>', blk + '</robot>'))


def fcl_part(out, workers):
    import urdf20261209_fcl_recheck as R
    FS, P2, F, SM = R.FS, R.P2, R.F, R.SM
    base = R.build_new_base(out / 'robot_urdf20261209_base_pimeas_bracket.urdf')
    R.apply_pi_override(base, **R.PI_MEASURED)
    add_bracket(base)
    R.G.URDF = base
    U = R.variants(base, out, 'pimeas_bracket')
    tick = lambda q: [SM.to_tick(v, o) for v, o in zip(q, R.OFF)]  # noqa: E731
    front_t = tick(FRONT)
    res = dict(base_sha256=F.sha(base), bracket_box_base_link=BRACKET, cases={})
    with ProcessPoolExecutor(workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for dj in DJ4:
            q = FRONT[:3] + [FRONT[3] + dj]
            lt = tick(q)
            row = {}
            if dj == 0.0:   # 기준: front 정지 자세 하나(전이 없음)
                br, pi, lid = [], [], {}
                for k, u in U.items():
                    rel, _ = P2.check_pose((u, [FS.P1.to_raw(x) - o for x, o in zip(front_t, R.OFF)]))
                    br += [v for kk, v in rel.items() if 'pi_bracket' in kk.split('~')]
                    pi += [v for kk, v in rel.items() if 'pi_camera_board' in kk.split('~')]
                    lid[k] = dict(ok=min(rel.values()) >= 0.010, final_min=round(min(rel.values()), 4), final_pair=min(rel, key=rel.get))
                cur = FS.P1.load_summary([('start', tuple(front_t), True)])['max_expected_current_ma']
                row['front->look'] = dict(ok=all(v['ok'] for v in lid.values()), max_expected_current_ma=cur, n_samples=1, lidar=lid,
                                          bracket_min_m=round(min(br), 4) if br else None, pi_board_min_m=round(min(pi), 4) if pi else None,
                                          target_ticks=list(front_t), static=True)
                print('FCL front static', row['front->look'], flush=True)
                res['cases']['+0.00'] = row
                continue
            for name, s, t in (('front->look', front_t, lt), ('look->front', lt, front_t)):
                r = FS.run_case(ex, U, list(s), list(t), 12, 4, False)
                samples, _ = FS.samples_of(list(s), list(t), 12, 4, False)
                qs = [[FS.P1.to_raw(x) - o for x, o in zip(ticks, R.OFF)] for _, ticks, _ in samples]
                br, pi = [], []
                for u in U.values():
                    for rel, _ in ex.map(P2.check_pose, [(u, qq) for qq in qs], chunksize=2):
                        br += [v for k, v in rel.items() if 'pi_bracket' in k.split('~')]
                        pi += [v for k, v in rel.items() if 'pi_camera_board' in k.split('~')]
                row[name] = dict(ok=r['ok'], max_expected_current_ma=r['max_expected_current_ma'], n_samples=r['n_samples'],
                                 lidar=({k: dict(ok=v['ok'], n_problems=v['n_problems'], final_min=v['final_min_clearance_m'],
                                                 final_pair=v['final_min_pair'], path_min=v['path_min_after_release_m'],
                                                 problems=v['problems'][:3]) for k, v in r['lidar_cases'].items()}),
                                 bracket_min_m=round(min(br), 4) if br else None, pi_board_min_m=round(min(pi), 4) if pi else None,
                                 target_ticks=list(t))
                print(f'FCL dj4 {dj:+.2f} {name}', 'OK' if r['ok'] else 'FAIL', r['max_expected_current_ma'], 'mA',
                      {k: (v['final_min_clearance_m'], v['path_min_after_release_m']) for k, v in r['lidar_cases'].items()},
                      'bracket', row[name]['bracket_min_m'], 'pi', row[name]['pi_board_min_m'], flush=True)
            res['cases'][f'{dj:+.2f}'] = row
    return res


def occlusion_part():
    import f4_lidar_occlusion as F4
    urdfs = {mm: HERE.parent.parent / f'artifacts/f4_lidar_occlusion_v1/robot_lidar_{mm}mm.urdf' for mm in (75, 83, 91)}
    out = {}
    for dj in DJ4:
        q = FRONT[:3] + [FRONT[3] + dj]
        row = {}
        for mm, u in urdfs.items():
            for sh in (0, 5, 10, 15):
                e = F4.evaluate(u, q, sh / 1000)
                row[f'{mm}mm|slab{sh}'] = dict(occluded_deg=e['arm']['occluded_deg'], sectors=e['arm']['sectors'],
                                               min_range_m=e['arm']['min_range_m'])
        out[f'{dj:+.2f}'] = row
    return out


def sweep_part():
    import capture_pose_v2_geometry as G
    out = {}
    for dj in DJ4:
        q = FRONT[:3] + [FRONT[3] + dj]
        V = G.arm_vertices(q)
        rmax = {k: round(float(np.hypot(v[:, 0], v[:, 1]).max()), 4) for k, v in V.items()}
        out[f'{dj:+.2f}'] = dict(max_radius_m=max(rmax.values()), per_link=rmax)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir')
    ap.add_argument('--workers', type=int, default=6)
    ap.add_argument('--skip-fcl', action='store_true')
    a = ap.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=False)
    t0 = time.time()
    import capture_limits_fcl as CLF
    res = dict(schema='bin_look_v1', execution_allowed=False, criteria_sha256=CLF.sha(CRITERIA), source_sha256=CLF.sha(Path(__file__)),
               front=FRONT, dj4=DJ4, bin=BIN, tag=TAG, tilts=TILTS, select_tilts=SELECT_TILTS, need=NEED, dists=DISTS, yaws=YAWS,
               k360=K360, k480=K480, candidates={})
    for dj in DJ4:
        q = FRONT[:3] + [FRONT[3] + dj]
        tab, all_ok = visibility(q)
        res['candidates'][f'{dj:+.2f}'] = dict(q=[round(v, 5) for v in q], vis=tab, select_ok=all_ok,
                                              select_ranges=ranges(all_ok), k5_range=best_range_containing(all_ok),
                                              k2_r6=bool(-1.30 <= q[3] <= 0.35))
        c = res['candidates'][f'{dj:+.2f}']
        print(f'VIS dj4 {dj:+.2f} j4 {q[3]:+.3f} pitch {tab["360|nominal|yaw0"]["pitch_down_deg"]}°  선택 구간 {c["select_ranges"]}  K5 {c["k5_range"]}', flush=True)
    res['carry_recheck_C1'] = carry_cases()
    for k, v in res['carry_recheck_C1'].items():
        print('C1', k, v.get('pitch_down_deg'), v.get('full_ranges_360'), flush=True)
    res['sweep'] = sweep_part()
    res['occlusion'] = occlusion_part()
    for k, v in res['occlusion'].items():
        print('OCC', k, {kk: vv['occluded_deg'] for kk, vv in v.items() if kk.startswith('83mm')}, flush=True)
    if not a.skip_fcl:
        res['fcl'] = fcl_part(out, a.workers)
    # 고르는 규칙(BIN_LOOK_V1_CRITERIA.md)
    sel = []
    f_occ = res['occlusion']['+0.00']
    for k, c in res['candidates'].items():
        if k == '+0.00':
            continue
        why = []
        if not c['k2_r6']:
            why.append('K2')
        if c['k5_range'] is None:
            why.append('K5')
        occ = res['occlusion'][k]
        if any(occ[kk]['occluded_deg'] > f_occ[kk]['occluded_deg'] + 1e-6 for kk in occ):
            why.append('K4')
        if 'fcl' in res:
            fr = res['fcl']['cases'][k]
            f0 = res['fcl']['cases']['+0.00']['front->look']['max_expected_current_ma']
            if not all(v['ok'] for v in fr.values()):
                why.append('K1')
            if any(min(x for x in (v['bracket_min_m'], v['pi_board_min_m']) if x is not None) < 0.010 for v in fr.values()):
                why.append('K1(bracket/pi)')
            cur = max(v['max_expected_current_ma'] for v in fr.values())
            if cur > 700 or cur > f0 + 100:
                why.append('K3')
        else:
            why.append('FCL 미계산')
        width = None if c['k5_range'] is None else round(c['k5_range'][1] - c['k5_range'][0], 3)
        c['pass'] = not why; c['fail_reasons'] = why; c['k5_width'] = width
        if not why:
            sel.append((width, -abs(float(k)), k))
    if sel:
        best_w = max(s[0] for s in sel)
        pool = [s for s in sel if s[0] >= best_w - 0.05 + 1e-9]
        chosen = max(pool, key=lambda s: s[1])[2]
    else:
        chosen = None
    res['chosen'] = chosen
    res['elapsed_s'] = round(time.time() - t0, 1)
    p = out / 'result.json'
    p.write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('chosen', chosen, {k: (c.get('pass'), c.get('fail_reasons'), c.get('k5_range')) for k, c in res['candidates'].items()})
    print('result', p, CLF.sha(p))
    return 0


if __name__ == '__main__':
    sys.exit(main())
