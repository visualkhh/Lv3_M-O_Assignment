#!/usr/bin/env python3
"""CRUSHED-E3-360 M3 확정 저장(12-10 사용자 결정 "M3로 하고 …", Lv3 승인).

- 행: crushed_e3_360.run()의 M3와 같다(실물 12바퀴 + crushed1 train + 12-10 전부, {cond}_main 특징).
- 알파: results.json(47fc4e2c)의 alpha[cond_task]['M3']를 그대로 쓴다(다시 고르지 않음).
- 재현 확인만 한다: 저장한 모델로 crushed1 val을 예측해 results의 c1val M3 acc와 같은지 본다(새 평가 아님).
- M0 frozen_ridge.npz는 건드리지 않는다. 시연 경로 연결은 하지 않는다(별도 설계).
- 출력: artifacts/crushed_e3_360/frozen_ridge_m3.npz(M0와 같은 키 형식) + frozen_m3.json. 이미 있으면 멈춤(1회).
"""
import json, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crushed_e3_360 as E3            # noqa: E402
E, CE2, RV = E3.E, E3.CE2, E3.RV
sha = E3.sha
OUT_NPZ = E3.OUT / 'frozen_ridge_m3.npz'
OUT_META = E3.OUT / 'frozen_m3.json'
RESULTS_SHA = '47fc4e2c'


def main():
    if OUT_NPZ.exists() or OUT_META.exists():
        sys.exit('stop: frozen_ridge_m3 already exists (1회만)')
    pr = json.loads((E3.OUT / 'prereg.json').read_text())
    code = sha(Path(E3.__file__))
    assert code == pr['code_sha256'], f'crushed_e3_360 code changed {code[:8]} != prereg {pr["code_sha256"][:8]}'
    res_path = E3.OUT / 'results.json'
    assert sha(res_path).startswith(RESULTS_SHA), 'results.json changed'
    res = json.loads(res_path.read_text())
    R, Zr = CE2._real()
    C1 = CE2._crushed_rows()
    Zc = np.load(E3.C1_FEAT)
    assert list(Zc['keys']) == [f"{r['lap']}/{r['i']}" for r in C1], 'crushed1 rows changed'
    lab = np.array(CE2.e3_labels(C1))
    N = E3.new_rows()
    Zn = np.load(E3.OUT / 'new_features.npz')
    assert list(Zn['keys']) == [f"{r['lap']}/{r['i']}" for r in N], 'new rows changed'
    tr1, va1 = lab == 'train', lab == 'val'
    keys = [f"real:{r['lap']}/{r['i']}" for r in R] + [f"crushed1:{r['lap']}/{r['i']}" for r, t in zip(C1, tr1) if t] \
        + [f"new:{r['lap']}/{r['i']}" for r in N]
    out, models, check = {}, {}, {}
    for cond in E3.CONDS:
        for task in E3.TASKS:
            key = f'{cond}_{task}'
            yr, names = E._labels(R, task)
            yc, _ = E._labels(C1, task)
            yn, _ = E._labels(N, task)
            K = len(names)
            X = np.vstack([Zr[f'{cond}_main'], Zc[f'{cond}_main'][tr1], Zn[f'{cond}_main']]).astype(np.float64)
            y = np.r_[yr, yc[tr1], yn]
            assert len(X) == len(keys)
            a = float(res['alpha'][key]['M3'])
            m = E.fit_ridge_w(X, y, K, a)
            for k in ('mean', 'std', 'coef', 'intercept'):
                out[f'{key}_{k}'] = m[k]
            models[key] = dict(alpha=a, classes=list(names), n=int(len(y)), class_counts=np.bincount(y, minlength=K).tolist())
            for var in E3.VARS:
                kv = f'{key}_{var}'
                got = E3._acc(yc[va1], RV.predict(m, Zc[f'{cond}_{var}'].astype(np.float64)[va1]))
                want = res['c1val'][kv]['M3']['acc']
                check[kv] = dict(got=got, results=want, same=got == want)
    np.savez_compressed(OUT_NPZ, **out)
    feats = {'real_features_360': CE2.REAL_FEAT, 'crushed1_features_360': E3.C1_FEAT, 'new_features': E3.OUT / 'new_features.npz'}
    meta = dict(
        model='M3 = real 12 laps + crushed1 train + all 12-10 rows ({cond}_main features); alpha from results.json M3',
        decision='사용자 12-10 "M3로 하고 시연하면서 인식이 잘 안되면 추가학습을 하던 추가 자료를 만들어서 검사하던 하자", Lv3 승인',
        not_wired='시연 경로(search_spin --item + 깊이 크기)에 연결하지 않음. 연결은 별도 설계.',
        frozen_m0_untouched=str(E3.FROZEN), frozen_m0_sha256=sha(E3.FROZEN),
        npz=OUT_NPZ.name, npz_sha256=sha(OUT_NPZ), freeze_code_sha256=sha(Path(__file__)), e3_code_sha256=code,
        prereg_sha256=sha(E3.OUT / 'prereg.json'), results_sha256=sha(res_path),
        features_sha256={k: sha(Path(v)) for k, v in feats.items()},
        row_keys_sha256=__import__('hashlib').sha256('\n'.join(keys).encode()).hexdigest(), n_rows=len(keys),
        counts=dict(real=len(R), crushed1_train=int(tr1.sum()), new=len(N)),
        models=models, c1val_reproduce=check, reproduced=all(v['same'] for v in check.values()),
        limits=E3.LIMITS)
    OUT_META.write_text(json.dumps(meta, ensure_ascii=False, indent=1))
    print(json.dumps(dict(npz=meta['npz_sha256'][:8], meta=sha(OUT_META)[:8], reproduced=meta['reproduced'], n_rows=len(keys),
                          check={k: (v['got'], v['results']) for k, v in check.items()}), ensure_ascii=False))
    return 0 if meta['reproduced'] else 1


if __name__ == '__main__':
    sys.exit(main())
