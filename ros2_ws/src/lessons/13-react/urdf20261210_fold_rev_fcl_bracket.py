#!/usr/bin/env python3
"""A7 (12-10) part 3: urdf20261210_fold_rev_fcl.py(b1481267, 결과 0aeb2552)와 같은 역순 접기 계산에 Pi 카메라 브래킷 보수 상자를 넣는다.

왜: v1은 "브래킷은 팔 경로 밖(사용자 12-10)"이라 상자를 넣지 않았다. Lv3는 브래킷 상자를 넣은 재계산 뒤에만 접기 요청을 받는다.
상자는 BIN-LOOK-V1(bin_look_v1_calc.BRACKET, base_link x .050~.080, y ±.020, z .050~.095, 사용자 사진 12-10)과 같은 것을 쓴다.
바뀐 것은 URDF에 상자를 붙인 것과 결과에 브래킷 최소 거리를 더한 것뿐이다. 접기 순서·판정·정지 지점 정의는 v1 그대로(v1 함수 재사용).
로봇에 명령하지 않는다. execution_allowed False.

    systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet nice -n 10 \
      python3 urdf20261210_fold_rev_fcl_bracket.py ../../artifacts/urdf20261210_fold_rev_fcl_v2_bracket --workers 6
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
import urdf20261210_fold_rev_fcl as V1  # noqa: E402
import bin_look_v1_calc as BL  # noqa: E402

FS, P2, F, SM, P1 = R.FS, R.P2, R.F, R.SM, R.P1
CLEAR = P2.CL.MIN_CLEAR_M
fold_phases = V1.fold_phases

def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir')
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    out = Path(a.out_dir)
    out.mkdir(parents=True, exist_ok=False)
    base = R.build_new_base(out / 'robot_urdf20261209_base_pimeas_bracket.urdf')
    R.apply_pi_override(base, **R.PI_MEASURED)
    BL.add_bracket(base)
    R.G.URDF = base
    U = R.variants(base, out, 'pimeas_bracket')
    tgt = {k: [SM.to_tick(q, o) for q, o in zip(v, R.OFF)] for k, v in SM.TARGETS.items()}
    starts = dict(R.STARTS)
    orig = V1._UNFOLD_PHASES
    assert SM.phases_from is orig
    res = dict(schema='urdf20261210_fold_rev_fcl_v2_bracket', v1_source_sha256=F.sha(V1.__file__), bin_look_calc_sha256=F.sha(BL.__file__),
               bracket_box_base_link=BL.BRACKET, execution_allowed=False, physical_pose_certified=False,
               source_sha256=F.sha(__file__), recheck_source_sha256=F.sha(R.__file__), front_smooth_fcl_sha256=F.sha(FS.__file__),
               base_sha256=F.sha(base), pi_measured=R.PI_MEASURED, starts=starts, targets_ticks=tgt, min_clear_m=CLEAR,
               fold_model='reverse of the unfold phases, sequential (12-tick settle), vel 12 acc 4',
               bracket='conservative box from user photos 12-10 (same as BIN-LOOK-V1), fixed to base_link',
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
                    br = [min((d for kk, d in r.items() if 'pi_bracket' in kk.split('~')), default=None) for r, _ in rows]
                    br_before = [v for v in br[:last_clear + 1] if v is not None] if last_clear is not None else []
                    br = [v for v in br if v is not None]
                    per[lname] = dict(ok=not problems, n_problems=len(problems), problems=problems[:10], folded_contacts=c0,
                                      folded_engaged=eng, path_min_before_stop_m=round(min(mins[:last_clear + 1]), 4) if last_clear is not None else None,
                                      stop_short_index=last_clear, stop_short_clear_m=round(mins[last_clear], 4) if last_clear is not None else None,
                                      pi_board_min_m=round(min(pi), 4) if pi else None,
                                      bracket_min_m=round(min(br), 4) if br else None,
                                      bracket_min_before_stop_m=round(min(br_before), 4) if br_before else None)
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
                                                     for kk, v in per.items()}, 'bracket', min((v['bracket_min_m'] for v in per.values() if v['bracket_min_m'] is not None), default=None), 'stop', stop, stop_ticks, f'{load["max_expected_current_ma"]} mA', flush=True)
    res['summary'] = dict(n_cases=len(res['cases']), n_ok=sum(1 for c in res['cases'].values() if c['ok']),
                          failed=[k for k, c in res['cases'].items() if not c['ok']],
                          pi_board_min_m=min((v['pi_board_min_m'] for c in res['cases'].values() for v in c['lidar_cases'].values()
                                              if v['pi_board_min_m'] is not None), default=None),
                          bracket_min_m=min((v['bracket_min_m'] for c in res['cases'].values() for v in c['lidar_cases'].values()
                                             if v['bracket_min_m'] is not None), default=None),
                          bracket_min_before_stop_m=min((v['bracket_min_before_stop_m'] for c in res['cases'].values() for v in c['lidar_cases'].values()
                                                         if v['bracket_min_before_stop_m'] is not None), default=None),
                          v1_stop_short_same=None,
                          path_min_before_stop_m=min((v['path_min_before_stop_m'] for c in res['cases'].values() for v in c['lidar_cases'].values()
                                                      if v['path_min_before_stop_m'] is not None), default=None))
    v1p = HERE.parent.parent / 'artifacts' / 'urdf20261210_fold_rev_fcl_v1' / 'result.json'
    if v1p.exists():
        v1 = json.loads(v1p.read_text())
        res['v1_result_sha256'] = F.sha(v1p)
        res['summary']['v1_stop_short_same'] = {k: (v1['cases'][k]['stop_short_index_all_lidar'], c['stop_short_index_all_lidar'])
                                                for k, c in res['cases'].items() if k in v1['cases']}
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', res['summary'])
    print('result', out / 'result.json', F.sha(out / 'result.json'))
    return 0


if __name__ == '__main__':
    sys.exit(main())
