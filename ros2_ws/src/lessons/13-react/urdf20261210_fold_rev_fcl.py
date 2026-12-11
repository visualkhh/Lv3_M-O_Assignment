#!/usr/bin/env python3
"""A7 (12-10) part 2: fold direction as the TIME-REVERSE of the verified unfold phases, PC model only.

Why: urdf20261210_fold_fcl_v1 ran the fold direction through smooth_arm_move.phases_from, whose order is the UNFOLD order
(j4 -> j3 -> j2 -> j1). Folding in that order rotates joint1 LAST, i.e. next to the lidar with the arm already folded, and
capture_move_plan_v2.evaluate (written for unfold: contacts allowed only at the start) also counts the folded END contacts
as problems. Both make every fold case FAIL; neither says anything about a reversed path.

This script:
  1. fold phases = reverse of the unfold phases (j1 -> j2 -> [q3 to PRE] -> j4 -> j3), sequential only (each joint alone);
  2. judges the fold path with the SAME criteria as unfold by evaluating the reversed sample list (start = folded pose);
  3. reports the stop-short point: the last fold sample where every pair (all 3 lidar heights) is >= MIN_CLEAR, i.e. where a
     commanded fold would have to stop; the remaining segment (stop-short -> folded) is the contact approach the user does today
     by supporting the arm and powering off;
  4. Pi camera board minimum (measured mount pose) along every fold sample.
Nothing here commands the robot. execution_allowed False.

    systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet nice -n 10 \
      python3 urdf20261210_fold_rev_fcl.py ../../artifacts/urdf20261210_fold_rev_fcl_v1 --workers 6
"""
import argparse
import json
import math
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import urdf20261209_fcl_recheck as R  # noqa: E402

FS, P2, F, SM, P1 = R.FS, R.P2, R.F, R.SM, R.P1
CLEAR = P2.CL.MIN_CLEAR_M
_UNFOLD_PHASES = SM.phases_from   # original; main() patches SM.phases_from while sampling


def fold_phases(present, target, off):
    """Reverse of SM.phases_from(target -> present): each unfold phase undone in reverse order."""
    unf = _UNFOLD_PHASES(list(target) + [0], list(present), off)     # unfold: folded(target) -> present(front/capture)
    cur = list(target[:4]); before = []
    for j, t in unf:
        before.append((j, cur[j])); cur[j] = t
    return list(reversed(before))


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
    orig = SM.phases_from
    res = dict(schema='urdf20261210_fold_rev_fcl_v1', execution_allowed=False, physical_pose_certified=False,
               source_sha256=F.sha(__file__), recheck_source_sha256=F.sha(R.__file__), front_smooth_fcl_sha256=F.sha(FS.__file__),
               base_sha256=F.sha(base), pi_measured=R.PI_MEASURED, starts=starts, targets_ticks=tgt, min_clear_m=CLEAR,
               fold_model='reverse of the unfold phases, sequential (12-tick settle), vel 12 acc 4',
               bracket='not modelled: user 12-10 confirms it hangs from the 2nd-floor ceiling, outside the arm path',
               limitations=['nominal meshes, no cable / tolerance / payload / sag',
                            'smooth_arm_move has no fold target today: this is a model of a proposed fold order, not of an existing tool',
                            'stop-short -> folded segment is in contact by definition (folded pose rests on motor 2 / lidar overlap)'],
               cases={})
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for s in starts:
            for k in ('front', 'capture'):
                name = f'fold {k}->{s}|reverse_sequential'
                SM.phases_from = fold_phases
                try:
                    samples, info = FS.samples_of(list(tgt[k]), list(starts[s]), 12, 4, False)
                finally:
                    SM.phases_from = orig
                qs = [[P1.to_raw(x) - o for x, o in zip(ticks, R.OFF)] for _, ticks, _ in samples]
                rev = list(reversed(samples))
                fold_start = list(starts[s])
                first_j1_rev = next((i for i, (_, t, _) in enumerate(rev) if i and t[0] != rev[0][1][0]), len(rev))
                per = {}; clear_idx = []
                for lname, u in U.items():
                    rows = list(ex.map(P2.check_pose, [(u, q) for q in qs], chunksize=2))
                    c0, eng, problems = P2.evaluate(rev, list(reversed(rows)), first_j1_rev)
                    mins = [min(r.values()) for r, _ in rows]
                    last_clear = max((i for i, m in enumerate(mins) if m >= CLEAR), default=None)
                    clear_idx.append(last_clear if last_clear is not None else -1)
                    pi = [min((d for kk, d in r.items() if 'pi_camera_board' in kk), default=None) for r, _ in rows]
                    pi = [v for v in pi if v is not None]
                    per[lname] = dict(ok=not problems, n_problems=len(problems), problems=problems[:10], folded_contacts=c0,
                                      folded_engaged=eng, path_min_before_stop_m=round(min(mins[:last_clear + 1]), 4) if last_clear is not None else None,
                                      stop_short_index=last_clear, stop_short_clear_m=round(mins[last_clear], 4) if last_clear is not None else None,
                                      pi_board_min_m=round(min(pi), 4) if pi else None)
                stop = min(clear_idx)
                stop_ticks = list(samples[stop][1]) if stop >= 0 else None
                load = P1.load_summary(samples)
                ok = all(v['ok'] for v in per.values())
                res['cases'][name] = dict(ok=ok, n_samples=len(samples), first_joint1_sample_reversed=first_j1_rev,
                                          stop_short_index_all_lidar=stop, stop_short_ticks=stop_ticks,
                                          stop_short_rad=[round(P1.to_raw(x) - o, 4) for x, o in zip(stop_ticks, R.OFF)] if stop_ticks else None,
                                          remaining_to_folded_ticks=[f - x for f, x in zip(fold_start, stop_ticks)] if stop_ticks else None,
                                          max_expected_current_ma=load['max_expected_current_ma'], lidar_cases=per, **info)
                print(name, 'OK' if ok else 'FAIL', {kk: (v['n_problems'], v['path_min_before_stop_m'], v['stop_short_index'], v['pi_board_min_m'])
                                                     for kk, v in per.items()}, 'stop', stop, stop_ticks, f'{load["max_expected_current_ma"]} mA', flush=True)
    res['summary'] = dict(n_cases=len(res['cases']), n_ok=sum(1 for c in res['cases'].values() if c['ok']),
                          failed=[k for k, c in res['cases'].items() if not c['ok']],
                          pi_board_min_m=min((v['pi_board_min_m'] for c in res['cases'].values() for v in c['lidar_cases'].values()
                                              if v['pi_board_min_m'] is not None), default=None),
                          path_min_before_stop_m=min((v['path_min_before_stop_m'] for c in res['cases'].values() for v in c['lidar_cases'].values()
                                                      if v['path_min_before_stop_m'] is not None), default=None))
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', res['summary'])
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
