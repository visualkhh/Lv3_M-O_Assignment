#!/usr/bin/env python3
"""A7 (12-10) part 4: fold_stop 멈출 지점을 접는 방향으로 넘었을 때(중력 처짐·관성) 거리. PC 모형만, 로봇 명령 없음.

왜: 펴기 때 j3는 목표보다 접힌 쪽에 18 tick 모자란 채 섰다(12-08 실측) → 중력이 접힌 쪽으로 당김. 접을 때는 같은 처짐이
멈출 지점을 '넘는' 쪽(접촉 쪽)으로 생긴다. smooth fold_stop은 넘침 > END_TOL(12)이면 hold하지만 hold는 그 자리 유지일 뿐이라
넘친 자세 자체가 안전해야 한다. 여기서 8경로 멈출 지점에서 움직인 관절마다 접는 방향으로 d tick(0..40) 넘긴 자세의
최소 거리(브래킷 상자 포함, 라이다 75/83/91)를 잰다. 같은 URDF 생성(v2_bracket과 base SHA 대조).

    systemd-run --user --scope -p MemoryMax=4G -p CPUQuota=400% --quiet nice -n 10 \
      python3 urdf20261210_fold_stop_overshoot.py ../../artifacts/urdf20261210_fold_stop_overshoot_v1 --workers 6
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
REF = HERE.parents[1] / 'artifacts' / 'urdf20261210_fold_rev_fcl_v2_bracket' / 'result.json'
D = (0, 6, 12, 18, 24, 30, 40)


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
    res = dict(schema='urdf20261210_fold_stop_overshoot_v1', source_sha256=F.sha(__file__), ref_result_sha256=F.sha(REF),
               base_sha256=F.sha(base), min_clear_m=CLEAR, overshoot_ticks=D, execution_allowed=False,
               model='멈출 지점에서 그 경로가 움직인 관절 하나씩을 접는 방향(멈출 지점까지 움직인 방향)으로 d tick 더 간 자세',
               limitations=['공칭 메시, 케이블·공차·처짐 모형 없음', '두 관절이 동시에 넘치는 경우는 각 관절 단독 값으로 근사'],
               cases={})
    t0 = time.time()
    with ProcessPoolExecutor(a.workers, initializer=P2._init, initargs=(dict(P2._URDF_GEO),)) as ex:
        for key, c in ref['cases'].items():
            kind, fref = key.split('|')[0].replace('fold ', '').split('->')
            start = ref['targets_ticks'][kind]; stop = c['stop_short_ticks']
            rows = {}
            for j in range(4):
                if abs(stop[j] - start[j]) <= 3:
                    continue
                sgn = 1 if stop[j] > start[j] else -1
                poses = []
                for d in D:
                    t = list(stop); t[j] += sgn * d
                    poses.append([P1.to_raw(x) - o for x, o in zip(t, R.OFF)])
                per = {}
                for lname, u in U.items():
                    rr = list(ex.map(P2.check_pose, [(u, q) for q in poses]))
                    per[lname] = [(round(min(r.values()), 4), min(r, key=r.get)) for r, _ in rr]
                worst = [min(per[l][i][0] for l in per) for i in range(len(D))]
                pair = [min((per[l][i] for l in per))[1] for i in range(len(D))]
                ok_upto = max((d for d, w in zip(D, worst) if w >= CLEAR and all(x >= CLEAR for x in worst[:D.index(d) + 1])), default=None)
                rows[f'joint{j + 1}'] = dict(dir=sgn, worst_m=worst, worst_pair=pair, ge10mm_up_to_ticks=ok_upto,
                                             contact_free_up_to_ticks=max((d for d, w in zip(D, worst) if w > 0 and all(x > 0 for x in worst[:D.index(d) + 1])), default=None))
            res['cases'][key] = dict(stop=stop, joints=rows)
            print(key, {k: (v['ge10mm_up_to_ticks'], v['worst_m']) for k, v in rows.items()}, flush=True)
    res['summary'] = dict(min_ge10mm_up_to_ticks=min(v['ge10mm_up_to_ticks'] if v['ge10mm_up_to_ticks'] is not None else -1
                                                     for c in res['cases'].values() for v in c['joints'].values()),
                          min_worst_at_12_m=min(v['worst_m'][D.index(12)] for c in res['cases'].values() for v in c['joints'].values()),
                          min_worst_at_30_m=min(v['worst_m'][D.index(30)] for c in res['cases'].values() for v in c['joints'].values()))
    res['elapsed_s'] = round(time.time() - t0, 1)
    (out / 'result.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print('summary', res['summary'])


if __name__ == '__main__':
    main()
