#!/usr/bin/env python3
"""A7 (12-10) part 5: Lv3 FOLD-A7 ② 조건 (3) — S′(마지막 단계 관절을 출발 쪽으로 12 tick 당긴 목표) FCL 확인. PC 모형만, 로봇 명령 없음.

smooth_arm_move.fold_stop_plan(지금 파일)이 만든 S′를 그대로 쓴다(같은 계산). 8경로마다:
  1. S′가 원래 역순 경로 위(잘린 단계 관절 하나만 그 단계 출발값~S 사이)인지,
  2. 잘린 단계의 출발값 → S′ 구간(6 tick 간격 + S′)의 최소 거리 ≥ v2_bracket path_min_before_stop(최소 13.7 mm)인지,
  3. S′에서 접는 쪽으로 d tick(0..52) 넘긴 자세의 최소 거리(S′+12 = S, S′+24 = S+12).
브래킷 상자 포함, 라이다 75/83/91 최소. base URDF SHA는 v2_bracket과 대조.

    systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet nice -n 10 \
      python3 urdf20261210_fold_stop_pull_fcl.py ../../artifacts/urdf20261210_fold_stop_pull_v1 --workers 6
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
import bin_look_v1_calc as BL  # noqa: E402

FS, P2, F, SM, P1 = R.FS, R.P2, R.F, R.SM, R.P1
CLEAR = P2.CL.MIN_CLEAR_M
REF = HERE.parents[1] / 'artifacts' / 'urdf20261210_fold_rev_fcl_v2_bracket' / 'result.json'
D = (0, 6, 12, 18, 24, 30, 36, 40, 52)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('out_dir')
    ap.add_argument('--workers', type=int, default=6)
    a = ap.parse_args()
    out = Path(a.out_dir); out.mkdir(parents=True, exist_ok=False)
    ref = json.loads(REF.read_text())
    base = R.build_new_base(out / 'robot_urdf20261209_base_pimeas_bracket.urdf')
    R.apply_pi_override(base, **R.PI_MEASURED)
    BL.add_bracket(base)
    assert F.sha(base) == ref['base_sha256'], 'base URDF가 v2_bracket과 다름'
    R.G.URDF = base
    U = R.variants(base, out, 'pimeas_bracket')
    res = dict(schema='urdf20261210_fold_stop_pull_v1', source_sha256=F.sha(__file__), smooth_sha256=F.sha(SM.__file__),
               ref_result_sha256=F.sha(REF), base_sha256=F.sha(base), min_clear_m=CLEAR, pull_ticks=SM.FOLD_PULL,
               overshoot_from_s_prime_ticks=D, execution_allowed=False,
               limitations=['공칭 메시, 케이블·공차·처짐 모형 없음', '넘침은 마지막 단계 관절 단독'], cases={})
    t0 = time.time()

    def mins(poses):
        per = {}
        for lname, u in U.items():
            rr = list(ex.map(P2.check_pose, [(u, [P1.to_raw(x) - o for x, o in zip(t, R.OFF)]) for t in poses], chunksize=2))
            per[lname] = [(min(r.values()), min(r, key=r.get)) for r, _ in rr]
        return [min(per[l][i] for l in per) for i in range(len(poses))]

    with ProcessPoolExecutor(a.workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for key, c in ref['cases'].items():
            kind, fref = key.split('|')[0].replace('fold ', '').split('->')
            start = SM.FOLD_NOMINAL_START[kind]
            ph, sp, k2, S = SM.fold_stop_plan(start, fref, R.OFF)
            assert k2 == kind and S == c['stop_short_ticks']
            j = ph[-1][0]
            frm = start[j]
            for jj, tt in ph[:-1]:
                if jj == j:
                    frm = tt
            d = 1 if S[j] > frm else -1
            others_same = all(sp[i] == S[i] for i in range(4) if i != j)
            on_path = others_same and (sp[j] - frm) * d >= 0 and (S[j] - sp[j]) * d == SM.FOLD_PULL
            seg = []
            v = frm
            while (sp[j] - v) * d > 0:
                t = list(sp); t[j] = v; seg.append(t); v += 6 * d
            seg.append(list(sp))
            seg_m = mins(seg)
            over = []
            for dd in D:
                t = list(sp); t[j] += d * dd; over.append(t)
            over_m = mins(over)
            lidar_path_min = min(v2['path_min_before_stop_m'] for v2 in c['lidar_cases'].values())
            row = dict(S=S, S_prime=sp, joint=j + 1, phase_from=frm, on_original_path=on_path,
                       segment_min_m=round(min(m for m, _ in seg_m), 4), segment_min_pair=min(seg_m)[1], segment_samples=len(seg),
                       at_S_prime_m=round(seg_m[-1][0], 4), ref_path_min_before_stop_m=lidar_path_min,
                       segment_ge_ref_path_min=min(m for m, _ in seg_m) >= lidar_path_min - 1e-4,
                       overshoot_from_S_prime=[dict(d=dd, min_m=round(m, 4), pair=p) for dd, (m, p) in zip(D, over_m)])
            res['cases'][key] = row
            print(key.split('|')[0], 'S', S, "S'", sp, 'on_path', on_path, 'seg_min', row['segment_min_m'], 'at_Sp', row['at_S_prime_m'],
                  'over', [(dd, round(m * 1000, 1)) for dd, (m, _) in zip(D, over_m)], flush=True)
    cs = res['cases'].values()
    res['summary'] = dict(all_on_original_path=all(r['on_original_path'] for r in cs),
                          min_segment_m=min(r['segment_min_m'] for r in cs),
                          all_segment_ge_ref_path_min=all(r['segment_ge_ref_path_min'] for r in cs),
                          min_at_S_prime_m=min(r['at_S_prime_m'] for r in cs),
                          **{f'min_over_{dd}_m': min(r['overshoot_from_S_prime'][i]['min_m'] for r in cs) for i, dd in enumerate(D)})
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', res['summary'])


if __name__ == '__main__':
    main()
