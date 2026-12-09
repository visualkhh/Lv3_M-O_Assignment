#!/usr/bin/env python3
"""URDF 수정본(4f86395c) Pi 카메라 기판 상자 ↔ 실제 집기 자세 FCL (PC 모형만, 실물 0).

search_spin 집기와 같은 IK(arm_ik.ik, R6, 패드 중심 link1 좌표)로 세운 물품 3종의 잡기(gz = 바닥 + 꼭대기 − .012),
위 .06(접근), 위 .08(들기) 자세를 만들고, 각 자세의 Pi 기판 최소 간격과 그 밖 쌍(바닥·차체 포함) 최소 간격을 잰다.
목표 격자: link1 앞 x .18~.45(.03 간격), y −.10~+.10(.05 간격). 바닥 z(link1) = −(.010 + .091).
또 urdf20261209_fcl_recheck의 Pi 격자 접촉 자세(19개)가 바닥·차체에도 닿는지 함께 본다.
사용: python3 urdf20261209_picam_grasp_fcl.py <새 out_dir> [--workers 4]
"""
import argparse, json, sys
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import urdf20261209_fcl_recheck as R             # noqa: E402

REPO = R.REPO
sys.path.insert(0, str(REPO / 'artifacts/pi_capture_release_v13i'))
import arm_ik                                    # noqa: E402  (Pi v13l과 같은 75fe011c)

FLOOR_Z = -(.010 + .091)
TOPS = {'coke250': .133, 'pokeball_soda220': .170, 'chocoemong190': .118}


def row(args):
    u, q = args
    rel, _ = R.P2.check_pose((u, q))
    pi = {k: v for k, v in rel.items() if 'pi_camera_board' in k}
    other = {k: v for k, v in rel.items() if 'pi_camera_board' not in k}
    ko = min(other, key=other.get)
    kp = min(pi, key=pi.get)
    return dict(pi_min_m=round(pi[kp], 4), pi_pair=kp, other_min_m=round(other[ko], 4), other_pair=ko)


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('out_dir'); ap.add_argument('--workers', type=int, default=4)
    ap.add_argument('--pi-measured', action='store_true')
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    base = R.build_new_base(out / 'robot_urdf20261209_base.urdf')
    if a.pi_measured:
        R.apply_pi_override(base, **R.PI_MEASURED)
    R.G.URDF = base
    U = R.variants(base, out, 'new')['lidar_83mm']
    jobs = []
    for item, top in TOPS.items():
        gz = max(FLOOR_Z + top - .012, FLOOR_Z + .012)
        for i in range(10):
            x = .18 + .03 * i
            for y in (-.10, -.05, 0., .05, .10):
                jg, phi = arm_ik.ik(x, y, gz)
                if not jg:
                    continue
                for tag, dz in (('grasp', 0.), ('pre', .06), ('lift', .08)):
                    j = jg if dz == 0 else (arm_ik.ik_phi(x, y, gz + dz, phi) or arm_ik.ik(x, y, gz + dz)[0])
                    if j:
                        jobs.append(dict(item=item, x=round(x, 3), y=y, z=round(gz + dz, 4), tag=tag, phi=round(phi, 3), q=[round(v, 5) for v in j]))
    prev = json.loads((REPO / 'artifacts/urdf20261209_fcl_recheck_v1/result.json').read_text())['pi_grid']['worst']
    for w in prev:
        jobs.append(dict(item='grid_worst', tag='grid', q=w['q']))
    with ProcessPoolExecutor(a.workers, initializer=R.P2._init, initargs=(dict(R.P2._URDF_GEO),)) as ex:
        rows = list(ex.map(row, [(U, j['q']) for j in jobs], chunksize=4))
    for j, r in zip(jobs, rows):
        j.update(r)
    grasp = [j for j in jobs if j['tag'] != 'grid']
    bad = sorted([j for j in grasp if j['pi_min_m'] < .010], key=lambda j: j['pi_min_m'])
    res = dict(schema='urdf20261209_picam_grasp_fcl_v1', execution_allowed=False, zip_sha256=R.F.sha(R.ZIP), base_sha256=R.F.sha(base),
               arm_ik_sha256=R.F.sha(Path(arm_ik.__file__)), source_sha256=R.F.sha(__file__), floor_z_link1=FLOOR_Z,
               n_grasp_poses=len(grasp), n_ik_targets=len({(j['item'], j['x'], j['y']) for j in grasp if j['tag'] == 'grasp'}),
               pi_min_over_grasp_m=min(j['pi_min_m'] for j in grasp), n_pi_below_10mm=len(bad), pi_below_10mm=bad[:20],
               min_x_reached=min(j['x'] for j in grasp if j['tag'] == 'grasp'),
               grid_worst_recheck=[j for j in jobs if j['tag'] == 'grid'], rows=grasp,
               limitations=['Pi camera bracket not in URDF (board box only)', 'IK grid only; real pose error/sag not added'])
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('grasp poses', len(grasp), 'pi_min', res['pi_min_over_grasp_m'], 'below10', len(bad), 'min_x', res['min_x_reached'])
    for j in bad[:6]:
        print(' bad', j['item'], j['tag'], j['x'], j['y'], j['pi_min_m'], j['pi_pair'])
    for j in res['grid_worst_recheck'][:6]:
        print(' grid', j['q'], 'pi', j['pi_min_m'], 'other', j['other_min_m'], j['other_pair'])
    print('result', out / 'result.json', R.F.sha(out / 'result.json'))


if __name__ == '__main__':
    main()
