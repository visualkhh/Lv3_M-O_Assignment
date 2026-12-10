#!/usr/bin/env python3
"""A7 (12-10): fold / unfold path FCL with the MEASURED Pi camera pose (12-09 picam_blind_fit c7aa4c45), PC model only.

Why: Lv3 (12-08/12-09) kept "fold 금지" because the Pi camera bracket is not in the URDF. User 12-10: the bracket hangs from
the 2nd-floor ceiling facing down, outside the arm's reach ("팔 움직임 경로 밖이 맞다"). The board box (5x30x27 mm) is in
the model; urdf20261209_fcl_pimeas_v1 ran poses + grid with the measured pose but no paths (cases {}).
This runs, on the new-URDF base with pi_mount_joint = measured pose and lidar 75/83/91 mm:
  A. unfold: 4 folded starts -> front / capture, sequential and overlap75 (16)
  B. fold direction (reverse): front / capture -> 4 folded poses, sequential and overlap75 (16), smooth_arm_move phase model
Nothing here commands the robot. execution_allowed False.

    systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet nice -n 10 \
      python3 urdf20261210_fold_fcl.py artifacts/urdf20261210_fold_fcl_v1 --workers 6
"""
import argparse
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import urdf20261209_fcl_recheck as R  # noqa: E402

FS, P2, F, SM = R.FS, R.P2, R.F, R.SM


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir')
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=False)
    base = R.build_new_base(out / 'robot_urdf20261209_base_pimeas.urdf')
    R.apply_pi_override(base, **R.PI_MEASURED)
    R.G.URDF = base
    U = R.variants(base, out, 'pimeas')
    tgt = {k: [SM.to_tick(q, o) for q, o in zip(v, R.OFF)] for k, v in SM.TARGETS.items()}
    starts = dict(R.STARTS)
    res = dict(schema='urdf20261210_fold_fcl_v1', execution_allowed=False, physical_pose_certified=False,
               source_sha256=F.sha(__file__), recheck_source_sha256=F.sha(R.__file__), base_sha256=F.sha(base),
               pi_measured=R.PI_MEASURED, starts=starts, targets_ticks=tgt,
               bracket='not modelled: user 12-10 confirms it hangs from the 2nd-floor ceiling, outside the arm path',
               limitations=['nominal meshes, no cable / tolerance / payload / sag', 'fold direction uses the smooth_arm_move phase model;'
                            ' smooth_arm_move has no fold target today (new target needs Lv3)', 'Pi board box from URDF 20261209, measured mount pose'],
               cases={})
    cases = []
    for s in starts:
        for k in ('front', 'capture'):
            for ov in (False, True):
                m = 'overlap75' if ov else 'sequential'
                cases.append((f'unfold {s}->{k}|{m}', starts[s], tgt[k], ov))
                cases.append((f'fold {k}->{s}|{m}', tgt[k], starts[s], ov))
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for name, s, t, ov in cases:
            r = FS.run_case(ex, U, list(s), list(t), 12, 4, ov)
            pi_min = None
            res['cases'][name] = r
            print(name, 'OK' if r['ok'] else 'FAIL', {k: (v['n_problems'], v['final_min_clearance_m'], v['path_min_after_release_m'])
                                                      for k, v in r['lidar_cases'].items()}, f'{r["max_expected_current_ma"]} mA', flush=True)
        # Pi board minimum along every sampled configuration of every case (83 mm lidar)
        pis = {}
        for name, s, t, ov in cases:
            samples, _ = FS.samples_of(list(s), list(t), 12, 4, ov)
            qs = [[FS.P1.to_raw(x) - o for x, o in zip(ticks, R.OFF)] for _, ticks, _ in samples]
            rows = list(ex.map(R.pose_row, [(U['lidar_83mm'], q) for q in qs], chunksize=4))
            v = [(r['pi_min_m'], r['pi_worst']) for r in rows if r['pi_min_m'] is not None]
            pis[name] = dict(pi_min_m=min(v)[0] if v else None, pi_worst=min(v)[1] if v else None, n=len(rows))
        res['pi_board_along_paths'] = pis
    res['summary'] = dict(n_cases=len(cases), n_ok=sum(1 for c in res['cases'].values() if c['ok']),
                          failed=[k for k, c in res['cases'].items() if not c['ok']],
                          pi_board_min_m=min((v['pi_min_m'] for v in pis.values() if v['pi_min_m'] is not None), default=None))
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', res['summary'])
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
