#!/usr/bin/env python3
"""M3 머리(frozen_ridge_m3.npz) → ONNX 2개(rev·auto) + 같은지 확인 (12-10 밤 늦게, 새 세션).

- 사용자 12-10: 팀 저장소만 clone해도 돌아야 한다. 팀은 모델을 ONNX로 둔다(simulation-vla ai/vla/export_onnx.py, opset 17).
- 머리 식(orbit_ridge_v2_360.predict): scores = ((x - mean) / std) @ coef + intercept, 예측 = argmax.
  ONNX에는 같은 식을 선형 하나로 접어 넣는다: W = coef / std[:, None], b = intercept - (mean / std) @ coef (float32).
- 특징 추출(SmolVLM2-500M rev 4cde9d20 시각 부분)은 그대로다. ONNX는 머리만이다.
- 확인: new_features.npz(968행)의 {rev,auto}_{main,box_only}에서 numpy float64 식과 onnxruntime 출력의
  argmax 일치 수와 점수 최대 차이를 적는다. 일치하지 않는 행이 하나라도 있으면 종료 코드 1.
실행: ~/yolo-venv/bin/python lessons/13-react/export_m3_onnx.py --build  (onnx 1.23.2)
      ~/IsaacLab/.venv/bin/python lessons/13-react/export_m3_onnx.py  (onnxruntime로 확인)
"""
import hashlib
import json
import os
import sys

import numpy as np

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
SRC = os.path.join(ROOT, 'artifacts', 'crushed_e3_360')
NPZ = os.path.join(SRC, 'frozen_ridge_m3.npz')
NPZ_SHA = 'c20fa6d092af1280487c3532501c0eef4dd18107fdeba937eaa970645b469ddd'
FEATS = os.path.join(SRC, 'new_features.npz')   # 8 MB라 팀 저장소에는 없음 → 없으면 SUBSET으로 확인
SUBSET = os.path.join(SRC, 'onnx', 'check_rows.npz')   # new_features 앞 32행(4변형), 팀 저장소 clone 확인용
OUT = os.path.join(SRC, 'onnx')
TASKS = ('item', 'pose', 'type')
CONDS = ('rev', 'auto')


def sha(p):
    return hashlib.sha256(open(p, 'rb').read()).hexdigest()


def folded(z, cond, task):
    mean, std = z[f'{cond}_{task}_mean'], z[f'{cond}_{task}_std']
    coef, icp = z[f'{cond}_{task}_coef'], z[f'{cond}_{task}_intercept']
    return coef / std[:, None], icp - (mean / std) @ coef


def ref_scores(z, cond, task, x):
    return ((x - z[f'{cond}_{task}_mean']) / z[f'{cond}_{task}_std']) @ z[f'{cond}_{task}_coef'] + z[f'{cond}_{task}_intercept']


def build():
    """onnx.helper로 그래프를 직접 만든다(torch 내보내기는 onnx 패키지가 필요한데 IsaacLab venv에 없다 → yolo-venv의 onnx 1.23.2로 만든다)."""
    import onnx
    from onnx import TensorProto, helper, numpy_helper
    if sha(NPZ) != NPZ_SHA:
        print('npz SHA 불일치 → 중단'); return 2
    z = np.load(NPZ, allow_pickle=False)
    os.makedirs(OUT, exist_ok=True)
    for cond in CONDS:
        nodes, inits, outs = [], [], []
        for t in TASKS:
            W, b = folded(z, cond, t)
            inits += [numpy_helper.from_array(W.astype(np.float32), f'{t}_W'), numpy_helper.from_array(b.astype(np.float32), f'{t}_b')]
            nodes.append(helper.make_node('Gemm', ['feat', f'{t}_W', f'{t}_b'], [f'{t}_scores']))
            outs.append(helper.make_tensor_value_info(f'{t}_scores', TensorProto.FLOAT, ['n', W.shape[1]]))
        g = helper.make_graph(nodes, f'm3_{cond}_head', [helper.make_tensor_value_info('feat', TensorProto.FLOAT, ['n', 960])], outs, inits)
        m = helper.make_model(g, opset_imports=[helper.make_opsetid('', 17)], producer_name='export_m3_onnx')
        m.ir_version = 8
        onnx.checker.check_model(m)
        onnx.save(m, os.path.join(OUT, f'm3_{cond}.onnx'))
    print('만듦:', sorted(os.listdir(OUT)))
    return 0


def check():
    import onnxruntime as ort
    z = np.load(NPZ, allow_pickle=False)
    meta = json.load(open(os.path.join(SRC, 'frozen_m3.json'), encoding='utf-8'))
    src = FEATS if os.path.exists(FEATS) else SUBSET
    feats = np.load(src, allow_pickle=False)
    report = dict(src_npz=os.path.relpath(NPZ, ROOT), src_npz_sha256=sha(NPZ), opset=17, check_rows_from=os.path.relpath(src, ROOT),
                  formula='scores = x @ W + b, W = coef/std, b = intercept - (mean/std)@coef (float32)',
                  feature_extractor='HuggingFaceTB/SmolVLM2-500M-Video-Instruct rev 4cde9d20 vision_model (960차원, 이 파일 밖)',
                  models={}, check={})
    bad = 0
    for cond in CONDS:
        path = os.path.join(OUT, f'm3_{cond}.onnx')
        sess = ort.InferenceSession(path, providers=['CPUExecutionProvider'])
        report['models'][cond] = dict(file=os.path.relpath(path, ROOT), sha256=sha(path), bytes=os.path.getsize(path),
                                      classes={t: meta['models'][f'{cond}_{t}']['classes'] for t in TASKS})
        for var in ('main', 'box_only'):
            x = feats[f'{cond}_{var}'].astype(np.float64)
            ok = np.isfinite(x).all(1)
            outs = sess.run(None, {'feat': x[ok].astype(np.float32)})
            for t, o in zip(TASKS, outs):
                r = ref_scores(z, cond, t, x[ok])
                same = int((o.argmax(1) == r.argmax(1)).sum())
                n = int(ok.sum())
                bad += n - same
                report['check'][f'{cond}_{var}_{t}'] = dict(rows=n, argmax_same=same, max_abs_diff=float(np.abs(o - r).max()))
    report['all_argmax_same'] = bad == 0
    if src == FEATS:
        json.dump(report, open(os.path.join(OUT, 'export_check.json'), 'w', encoding='utf-8'), ensure_ascii=False, indent=1)
    print('확인 자료:', os.path.relpath(src, ROOT))
    for k, v in report['check'].items():
        print(k, v)
    print('모두 argmax 같음' if bad == 0 else f'argmax 다른 행 {bad}')
    return 0 if bad == 0 else 1


def make_subset(n=32):
    f = np.load(FEATS, allow_pickle=False)
    np.savez(SUBSET, **{k: f[k][:n].astype(np.float32) for k in ('rev_main', 'rev_box_only', 'auto_main', 'auto_box_only')})
    print('만듦', SUBSET, os.path.getsize(SUBSET))
    return 0


if __name__ == '__main__':
    a = sys.argv[1:]
    sys.exit(build() if a == ['--build'] else make_subset() if a == ['--make-subset'] else check())
