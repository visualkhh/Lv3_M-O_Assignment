#!/usr/bin/env python3
"""URDF 수정본(ref/project3_robot_model_20261209.zip, 4f86395c) 반영 FCL 재확인 (PC 모형만, 실물 0).

사용자 12-09: "지금 URDF로 확인할 것을 하고, 나중에 수정되면 바뀐 것만 반영".
새 URDF와 지금 FCL 기준(artifacts/r6_nominal_v1/robot.urdf)의 차이는 아래 넷뿐이다(팔 관절·한계·메시 14개 동일, cmp 확인).
  1) camera_joint(D435 장착)  2) camera_color_joint  3) pi_mount/pi_optical_joint  4) pi_camera_link 충돌 상자
  (scan_joint/base_scan은 새 URDF가 옛 공칭값 −.024=68 mm 그대로 → 사용자 실측 83 mm ±8 변형 75/83/91을 계속 쓴다.)
이 넷만 바꾼 기준 URDF를 만들고, 옛 기준과 새 기준으로 같은 검사를 돌려 비교한다.
  A. front_smooth_fcl 경우(접힘 시작 → front/capture, 겹침·순차, j1 전환) — 판정기는 C5와 같음(capture_move_plan_v2.evaluate)
  B. 주요 정지 자세의 최소 간격·최악 쌍(옛/새)
  C. Pi 카메라 기판 상자 ↔ 팔: 관절 한계 격자 전체의 최소 간격
camera_surface_audit.export_geometry는 'pi_camera_link'를 건너뛰므로(지금까지 FCL에 Pi 카메라 없음),
새 기준에서는 링크 이름을 'pi_camera_board'로 바꿔 충돌 검사에 넣는다. Pi 카메라를 붙든 브래킷은 URDF에 없다(제작자 확인 중).
사용: python3 urdf20261209_fcl_recheck.py <새 out_dir> [--workers 16] [--skip-grid]
"""
import argparse, itertools, json, re, sys, time
import xml.etree.ElementTree as ET
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207'))
sys.path.insert(0, str(HERE / 'demo_nav_pick_test_20261207/pi'))
import capture_limits_fcl as F                  # noqa: E402
import capture_lidar_measured as LV1            # noqa: E402
import capture_move_plan_v2 as P2               # noqa: E402
import capture_move_plan as P1                  # noqa: E402
import capture_pose_v2_geometry as G            # noqa: E402
import front_smooth_fcl as FS                   # noqa: E402
import smooth_arm_move as SM                    # noqa: E402

REPO = F.REPO
OLD_BASE = REPO / 'artifacts/r6_nominal_v1/robot.urdf'
NEW_URDF = REPO / 'artifacts/urdf_20261209_4f86395c/project3_robot_model_20261209/project3.urdf'
ZIP = REPO / 'ref/project3_robot_model_20261209.zip'
JOINTS = ('camera_joint', 'camera_color_joint', 'pi_mount_joint', 'pi_optical_joint')
STARTS = dict(FS.STARTS, fold_1209=[2716, 690, 3532, 2513])   # 12-09 15:58 smooth 시작 present(깊은 접힘)
OFF = list(P1.OFFSETS)
POSES = {'front': None, 'capture': None, 'B': list(LV1.B), 'drive_v2': [-.1112, -.7407, -.7125, 1.9293]}


def joint_origin(root, name):
    o = root.find(f"joint[@name='{name}']/origin")
    return dict(xyz=o.get('xyz', '0 0 0'), rpy=o.get('rpy', '0 0 0'))


def build_new_base(out):
    new = ET.parse(NEW_URDF).getroot()
    s = OLD_BASE.read_text()
    for j in JOINTS:
        o = joint_origin(new, j)
        m = re.search(rf'(<joint name="{j}" type="fixed">.*?)(<origin[^>]*/>)', s, re.S)
        assert m, j
        s = s[:m.start(2)] + f'<origin rpy="{o["rpy"]}" xyz="{o["xyz"]}"/>' + s[m.end(2):]
    c = new.find("link[@name='pi_camera_link']/collision")
    box = c.find('geometry/box').get('size'); cxyz = c.find('origin').get('xyz')
    m = re.search(r'(<link name="pi_camera_link">.*?<collision>\s*)(<origin[^>]*/>)(\s*<geometry>\s*<box size=")([^"]+)(")', s, re.S)
    assert m
    s = s[:m.start(2)] + f'<origin rpy="0 0 0" xyz="{cxyz}"/>' + s[m.end(2):m.start(4)] + box + s[m.end(4):]
    n0 = s.count('pi_camera_link"')
    s = s.replace('<link name="pi_camera_link">', '<link name="pi_camera_board">').replace('link="pi_camera_link"', 'link="pi_camera_board"')
    assert s.count('pi_camera_link"') == 0 and n0 >= 3, n0
    out.write_text(s)
    r = ET.parse(out).getroot()
    for j in JOINTS:                            # 새 URDF 값과 같은지 확인
        assert joint_origin(r, j) == joint_origin(new, j), j
    return out


PI_MEASURED = dict(xyz='0.065 0 0.0423', rpy='0 0.0752 0')   # 12-09 picam_blind_fit c7aa4c45: 렌즈 바닥 위 52.3 mm(base_link +.010), 아래 4.31°, 범퍼 면


def apply_pi_override(path, xyz, rpy):
    """pi_mount_joint origin만 바꾼다(기판 상자는 pi_camera_board에 붙어 함께 움직임)."""
    s = path.read_text()
    m = re.search(r'(<joint name="pi_mount_joint" type="fixed">.*?)(<origin[^>]*/>)', s, re.S)
    assert m
    s = s[:m.start(2)] + f'<origin rpy="{rpy}" xyz="{xyz}"/>' + s[m.end(2):]
    path.write_text(s)
    assert joint_origin(ET.parse(path).getroot(), 'pi_mount_joint') == dict(xyz=xyz, rpy=rpy)
    return path


def variants(base, out, tag):
    LV1.URDF = base                              # make_urdf가 읽는 기준
    urdfs = {}
    for mm in P2.LIDAR_MM:
        u = out / f'{tag}_lidar_{int(mm)}mm.urdf'
        geo = LV1.make_urdf(u, mm / 1000)
        P2._URDF_GEO[str(u)] = P2.lidar_geometry(geo)
        urdfs[f'lidar_{int(mm)}mm'] = u
    return urdfs


def pose_row(args):
    u, q = args
    rel, _ = P2.check_pose((u, q))
    k = min(rel, key=rel.get)
    pi = {a: round(v, 4) for a, v in rel.items() if 'pi_camera_board' in a}
    cam = {a: round(v, 4) for a, v in rel.items() if 'camera_link' in a.split('~')}
    return dict(min_m=round(rel[k], 4), worst=k, pi_min_m=min(pi.values()) if pi else None,
                pi_worst=min(pi, key=pi.get) if pi else None, camera_link_min_m=min(cam.values()) if cam else None,
                camera_link_worst=min(cam, key=cam.get) if cam else None)


def grid():
    lim = {}
    r = ET.parse(NEW_URDF).getroot()
    for j in ('joint2', 'joint3', 'joint4'):
        l = r.find(f"joint[@name='{j}']/limit"); lim[j] = (float(l.get('lower')), float(l.get('upper')))
    lin = lambda a, b, n: [a + (b - a) * i / (n - 1) for i in range(n)]
    return [list(q) for q in itertools.product((-.4, 0., .4), lin(*lim['joint2'], 12), lin(*lim['joint3'], 8), lin(*lim['joint4'], 8))], lim


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir')
    ap.add_argument('--workers', type=int, default=16); ap.add_argument('--skip-grid', action='store_true')
    ap.add_argument('--skip-paths', action='store_true'); ap.add_argument('--pi-measured', action='store_true')
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    new_base = build_new_base(out / 'robot_urdf20261209_base.urdf')
    if a.pi_measured:                           # 12-09 사용자: Pi 카메라는 실측값
        apply_pi_override(new_base, **PI_MEASURED)
    G.URDF = new_base                            # 라이다 관통 깊이 계산용 팔 꼭짓점(카메라 위치 포함)
    U = {'old': variants(OLD_BASE, out, 'old'), 'new': variants(new_base, out, 'new')}
    tgt = {k: [SM.to_tick(q, o) for q, o in zip(v, OFF)] for k, v in SM.TARGETS.items()}
    POSES['front'] = [P1.to_raw(t) - o for t, o in zip(tgt['front'], OFF)]
    POSES['capture'] = [P1.to_raw(t) - o for t, o in zip(tgt['capture'], OFF)]
    for k, s in STARTS.items():
        POSES[k] = [P1.to_raw(t) - o for t, o in zip(s, OFF)]
    res = dict(schema='urdf20261209_fcl_recheck_v1', execution_allowed=False, physical_pose_certified=False,
               zip_sha256=F.sha(ZIP), new_urdf_sha256=F.sha(NEW_URDF), old_base_sha256=F.sha(OLD_BASE),
               new_base_sha256=F.sha(new_base), source_sha256=F.sha(__file__), front_smooth_fcl_sha256=F.sha(FS.__file__),
               smooth_arm_move_sha256=F.sha(HERE / 'demo_nav_pick_test_20261207/pi/smooth_arm_move.py'),
               changed=list(JOINTS) + ['pi_camera_link collision (link renamed pi_camera_board to be exported)'],
               lidar='user-measured 83 mm ±8 variants (75/83/91), not the new URDF scan_joint (-.024 = 68 mm, excluded by Lv3 12-04)',
               starts=STARTS, targets_ticks=tgt, poses_logical={k: [round(x, 5) for x in v] for k, v in POSES.items()},
               limitations=['Pi camera bracket not in URDF (board box only)', 'nominal meshes; no cable/tolerance/payload',
                            'D435 mount values were fitted by the URDF author on their robot video; our robot not verified'],
               cases={}, poses={})
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for name, q in POSES.items():                                   # B. 정지 자세
            rows = list(ex.map(pose_row, [(U[m]['lidar_83mm'], q) for m in ('old', 'new')]))
            res['poses'][name] = dict(old=rows[0], new=rows[1])
            print('pose', name, 'old', rows[0]['min_m'], rows[0]['worst'], '| new', rows[1]['min_m'], rows[1]['worst'],
                  'pi', rows[1]['pi_min_m'], 'cam', rows[0]['camera_link_min_m'], '->', rows[1]['camera_link_min_m'], flush=True)
        cases = [(f'{s}->{k}|{"overlap75" if ov else "sequential"}', STARTS[s], tgt[k], ov)
                 for s in STARTS for k in ('front', 'capture') for ov in (True, False)]
        cases += [('capture->front|j1', tgt['capture'], tgt['front'], True), ('front->capture|j1', tgt['front'], tgt['capture'], True)]
        for name, s, t, ov in ([] if a.skip_paths else cases):          # A. 경로
            r = {m: FS.run_case(ex, U[m], list(s), list(t), 12, 4, ov) for m in ('old', 'new')}
            res['cases'][name] = r
            print(name, {m: ('OK' if r[m]['ok'] else 'FAIL', {k: (v['n_problems'], v['final_min_clearance_m'], v['path_min_after_release_m'])
                                                         for k, v in r[m]['lidar_cases'].items()}) for m in r}, flush=True)
        if not a.skip_grid:                                             # C. Pi 카메라 격자
            qs, lim = grid()
            rows = list(ex.map(pose_row, [(U['new']['lidar_83mm'], q) for q in qs], chunksize=4))
            pis = sorted(((r['pi_min_m'], r['pi_worst'], q) for r, q in zip(rows, qs) if r['pi_min_m'] is not None), key=lambda x: x[0])
            res['pi_grid'] = dict(n=len(qs), j1=[-.4, 0, .4], limits=lim, steps=[12, 8, 8], min_m=pis[0][0] if pis else None,
                                  worst=[dict(d=d, pair=p, q=[round(x, 4) for x in q]) for d, p, q in pis[:15]],
                                  n_below_10mm=sum(1 for d, _, _ in pis if d < .010))
            print('pi_grid n', len(qs), 'min', res['pi_grid']['min_m'], 'below10', res['pi_grid']['n_below_10mm'], flush=True)
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
