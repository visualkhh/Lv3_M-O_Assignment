#!/usr/bin/env python3
"""CRUSHED-E3-360 (12-10, Claude) — 12-10 native 640x360 crushed laps: verification + E3 + capture recommendation.

Inputs are only read. Output folder artifacts/crushed_e3_360 (new). Each mode runs once (refuses if its output exists).
    python3 lessons/13-react/crushed_e3_360.py prereg          # CPU, prereg.json (SHAs of code, deps, inputs, rules)
    HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_e3_360.py extract_new   # GPU once, 968 rows
    OPENBLAS_NUM_THREADS=8 ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_e3_360.py run   # CPU once (venv numpy = OpenBLAS; system numpy is single-thread reference BLAS)
Run each under: systemd-run --user --scope -p MemoryMax=4G -- <command> (no other GPU job; Ollama/Isaac off).

Models (ridge, crushed_eval_v1 fit_ridge_w/choose_alpha_w imported; tasks item/pose/type; conds rev/auto trained on *_main):
  M0  frozen ridge of crushed_eval_v2_360 (12 real 360 laps only) — the current model, untouched.
  M1  12 real laps + crushed1 (12-09, converted 360) train rows of split 5a374255 (val and gap rows never trained).
  M2  per held-out new shape S: M1 rows + every 12-10 row whose shape != S.  (learning curve for the capture question)
  M2c descriptive: M1 rows + only the 12-10 rows of the OTHER type (reported, not used by the rule: with random features it
      still left a false +.395 "shape effect").
  M2p rule control (primary rev/type only): exactly M2's rows and alpha, but the type labels of the added 12-10 rows shuffled
      (seeds 0..4, mean). Keeps the 12-10 domain and the label mix, removes the shape->label link. M2 - M2p = shape effect,
      M2p - M1 = domain/label-mix effect. (Fake run with random features: M2 - M1 = +.38 although features carry no shape.)
  M3  M1 rows + all 12-10 rows (candidate after this capture; scored only on crushed1 val and real LOFO).
Alpha: grouped CV inside each model's training rows, group = lap (as freeze). Scores never pick alpha or model.
Primary condition: E.PRIMARY (rev, box_only) on the type task. main and auto are reported too.
Recommendation (fixed here, before any score on 12-10 photos): rule recommend() below, thresholds E.CEIL / E.GAIN1.
Box head is not part of this run (patch features deleted 12-09; recognition only).
"""
import json, math, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import crushed_eval_v1 as E            # noqa: E402  ridge, crops, labels, thresholds
import crushed_eval_v2_360 as CE2      # noqa: E402  real 360 rows, crushed1 360 rows, E3 labels, gpu_check
import orbit_ridge_v2_360 as RV        # noqa: E402

REPO = RV.REPO
OUT = REPO / 'artifacts/crushed_e3_360'
NEW_INDEX = REPO / 'artifacts/crushed_index_v3_360/index_crushed_v3_360.jsonl'
NEW_INDEX_JSON = REPO / 'artifacts/crushed_index_v3_360/INDEX_crushed_v3_360.json'
NEW_IMG = REPO / 'artifacts/orbit_multi_360'
C1_FEAT = CE2.OUT / 'crushed_features.npz'
FROZEN = CE2.OUT / 'frozen_ridge.npz'
C1_RESULTS = CE2.OUT / 'results.json'
TASKS, CONDS, VARS = ('item', 'pose', 'type'), ('rev', 'auto'), E.VARS
CEIL, GAIN = E.CEIL, E.GAIN1
DROP = E.DROP2
LIMITS = [
    '12-10 바퀴는 12-07·12-09와 같은 바닥이다(사용자 확인). 환경 독립 검증이 아니다.',
    'coke250_crushed3 standing은 sensor_stale로 멈춘 바퀴다(I2 예외 승인, partial=true, 489°).',
    '학습 실물 12바퀴와 crushed1은 640×480을 .75 축소+회색 띠로 바꾼 것이고, 12-10 바퀴는 처음 쓰는 실제 640×360이다.',
    '그리퍼 벌림이 날마다 다르다: 12-07 −.0048(닫힘), 12-09 +.0145(열림), 12-10 약 +.0044.',
    '모양 수: 캔 3개(crushed1 눕힘 / crushed2 세움·눕힘 / crushed3 세움), 팩(초코) 2개(crushed1 눕힘·세움 / crushed2 세움·눕힘). 페트는 찌그러짐 없음.',
    '팩은 새 모양이 1개라 "모양을 더 넣으면 나아지나"를 잴 수 없다(M2가 더하는 것은 캔 모양뿐).',
    '주 조건은 사용자 검토 상자(box_only)다 — 운영 경로(자동 상자) 성능을 말하는 결과가 아니다(Lv3 Q2).',
    'M1은 기존 E3 조건(분할 5a374255, 18°×2 묶음·간격)을 그대로 따른다(이전 E3를 M1로 흡수, Lv3 Q3).',
    'crushed1 val 49장은 모델마다 1회 측정하고 전부 보고한다. val로 모델·알파를 고르지 않는다(알파는 각 모델 학습 행 안 묶음 CV, Lv3 E1).']
sha = CE2.sha


def shape_of(item):
    """'coke250_crushed2' -> ('coke250', 'crushed2'); intact items -> (item, None)."""
    b = E.base_item(item)
    s = item[len(b) + 1:] if item != b else None
    return b, s


def type_of(item):
    return E.TYPE_OF_ITEM[E.base_item(item)]


def heldout_shapes(new_rows):
    return sorted({shape_of(r['item']) for r in new_rows})


def recommend(a1, a2, a2p=None, ceil=CEIL, gain=GAIN):
    """Per crushed type. a1/a2/a2p: {shape: acc} for M1 / M2 / M2p (label-shuffle control) on that held-out new shape
    (a2 None = not measurable). Fixed before any 12-10 score. Returns (code, Korean sentence)."""
    a2c = a2p or {}
    shapes = sorted(a1)
    if not shapes:
        return 'no_data', '새 모양 자료 없음'
    if all(a2.get(s) is None for s in shapes):
        if min(a1[s] for s in shapes) >= ceil:
            return 'enough', f'새 모양 정확도가 모두 {ceil} 이상 — 추가 촬영 불필요(같은 바닥·이 모양 범위)'
        return 'unmeasurable', '새 모양이 1개라 모양을 더 넣는 효과를 잴 수 없음 — 판단 근거 부족'
    lo = min(a2[s] for s in shapes)
    gs = round(float(np.mean([a2[s] - a2c.get(s, a1[s]) for s in shapes])), 6)     # same-type shape effect
    gd = round(float(np.mean([a2c.get(s, a1[s]) - a1[s] for s in shapes])), 6)     # 12-10 domain effect
    if lo >= ceil:
        return 'enough', f'다른 모양을 넣으면 새 모양 정확도가 모두 {ceil} 이상 — 추가 촬영 불필요(같은 바닥·이 모양 범위)'
    if gs >= gain:
        return 'more_shapes', f'같은 종류 모양을 더 넣으면 평균 +{gs:.3f}(≥{gain}, 도메인 효과 뺀 값) 오르지만 아직 {ceil} 미만 — 새 모양 추가 촬영 권장'
    if gd >= gain:
        return 'domain', (f'오른 몫(+{gd:.3f})은 같은 날 사진(카메라·그리퍼·날)을 넣은 효과이고 모양 효과는 {gs:+.3f}(<{gain}) — '
                          '모양보다 촬영 조건을 바꿔 찍는 것이 필요')
    return 'no_gain', f'모양 효과 {gs:+.3f}·도메인 효과 {gd:+.3f}(둘 다 <{gain}) — 촬영만으로 개선 근거 없음(특징·모델 쪽 문제)'


PERM_SEEDS = (0, 1, 2, 3, 4)


def shuffled(y, seed):
    return np.random.default_rng(seed).permutation(y)


def train_mask_m2(shapes_new, held):
    return np.array([s != held for s in shapes_new])


def train_mask_m2c(shapes_new, held):
    t = type_of(f'{held[0]}_{held[1]}')
    return np.array([type_of(f'{a}_{b}') != t for a, b in shapes_new])


# ---------------------------------------------------------------- inputs
def new_rows():
    R = [json.loads(x) for x in NEW_INDEX.read_text().splitlines()]
    R = [r for r in R if r['split'] == 'crushed_eval' and r.get('review') == 'ok']
    for r in R:
        E.base_item(r['item'])
    return R


def deps():
    return {n: Path(m.__file__) for n, m in (('crushed_eval_v1', E), ('crushed_eval_v2_360', CE2), ('orbit_ridge_v2_360', RV))}


def inputs():
    return {'real_index_360': RV.INDEX, 'real_features_360': CE2.REAL_FEAT, 'crushed1_index_360': CE2.CC.OUT_IDX / 'index_crushed_v2_360.jsonl',
            'crushed1_features_360': C1_FEAT, 'e3_split': CE2.SPLIT, 'frozen_ridge': FROZEN, 'crushed1_results': C1_RESULTS,
            'new_index': NEW_INDEX, 'new_index_json': NEW_INDEX_JSON}


def check_prereg():
    p = OUT / 'prereg.json'
    assert p.exists(), 'run prereg first'
    pr = json.loads(p.read_text())
    assert sha(Path(__file__)) == pr['code_sha256'], 'code changed after prereg'
    for k, f in {**deps(), **inputs()}.items():
        assert sha(f) == pr['sha256'][k], f'{k} changed after prereg'
    return pr


def prereg():
    OUT.mkdir(parents=True, exist_ok=True)
    for n in ('prereg.json', 'new_features.npz', 'results.json'):
        if (OUT / n).exists():
            sys.exit(f'stop: {n} exists')
    N = new_rows()
    laps = {}
    for r in N:
        d = laps.setdefault(r['lap'], dict(item=r['item'], orientation=r['orientation'], type=type_of(r['item']),
                                           shape=list(shape_of(r['item'])), rows=0, partial=bool(r.get('partial'))))
        d['rows'] += 1
    C1 = CE2._crushed_rows()
    lab = CE2.e3_labels(C1)
    pr = dict(
        version='crushed_e3_360_v1', created=time.strftime('%Y-%m-%d %H:%M:%S'), code_sha256=sha(Path(__file__)),
        sha256={k: sha(f) for k, f in {**deps(), **inputs()}.items()},
        primary=list(E.PRIMARY), tasks=TASKS, conds=CONDS, vars=VARS, ceil=CEIL, gain=GAIN, real_lofo_drop=DROP,
        models={'M0': 'frozen ridge (12 real laps)', 'M1': 'real 12 + crushed1 train', 'M2': 'M1 + 12-10 rows of other shapes',
                'M2c': 'M1 + 12-10 rows of the other type only (descriptive)',
                'M2p': 'M2 rows and alpha, added 12-10 type labels shuffled, seeds 0..4 mean (rule control, rev/type only)',
                'M3': 'M1 + all 12-10 rows'},
        heldout_shapes=[list(s) for s in heldout_shapes(N)],
        new_laps=laps, floor='12-07·12-09·12-10 같은 바닥(사용자) — 환경 독립 아님',
        crushed1_split_counts=CE2.e3_counts(C1, lab), limits=LIMITS,
        recommend_rule=('type, primary rev box_only: per crushed type, M2 min >= ceil -> enough; mean(M2-M2p) >= gain -> '
                        'more_shapes; else mean(M2p-M1) >= gain -> domain; else no_gain. Only one new shape and no other '
                        'same-type shape added -> M1 >= ceil enough, else unmeasurable.'),
        box_head='not run (patch features deleted 12-09); recognition only',
        thresholds=dict(CEIL=float(CEIL), GAIN1=float(GAIN), DROP2=float(DROP)),
        m2p=dict(seeds=list(PERM_SEEDS), rng='numpy default_rng(seed).permutation',
                 shuffle_scope='type labels of the 12-10 rows added to M2 (same rows, same alpha as M2); real 12 laps and crushed1 labels untouched',
                 used_for='primary rev/type rule only; mean over seeds'),
        verdict_per_type=['can', 'pack'],
        val_policy='crushed1 val (49) scored once per model (M0, M1, M3, every M2/M2c/M2p); never used to pick a model or alpha',
        m1_e3_conditions='split 5a374255 (18 deg x2 groups with gaps) as in the earlier E3; earlier E3 absorbed as M1')
    (OUT / 'prereg.json').write_text(json.dumps(pr, indent=1, ensure_ascii=False))
    print('prereg', sha(OUT / 'prereg.json')[:8], {k: v['rows'] for k, v in laps.items()})


def extract_new():
    check_prereg()
    from PIL import Image
    dst = OUT / 'new_features.npz'
    if dst.exists():
        sys.exit('stop: new_features.npz exists')
    apps = CE2.gpu_check()
    N = new_rows()
    torch, model, feat = E._load_vlm()
    F = {f'{c}_{v}': np.full((len(N), 960), np.nan, np.float32) for c in CONDS for v in VARS}
    t0 = time.monotonic()
    for i, r in enumerate(N):
        im = Image.open(NEW_IMG / r['rgb']).convert('RGB')
        assert im.size == (640, 360), (r['rgb'], im.size)
        for c in CONDS:
            for v, img in E.crop2(im, r[f'box_{c}']).items():
                F[f'{c}_{v}'][i] = feat(img)
        if (i + 1) % 200 == 0:
            print(f'{i + 1}/{len(N)} {time.monotonic() - t0:.0f}s', flush=True)
    np.savez_compressed(dst, keys=np.array([f"{r['lap']}/{r['i']}" for r in N]), **F)
    (OUT / 'extract_new.json').write_text(json.dumps(dict(
        n=len(N), new_features_sha256=sha(dst), gpu_apps_before=apps, seconds=round(time.monotonic() - t0),
        peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20)), indent=1))
    print('done', sha(dst)[:8])


# ---------------------------------------------------------------- run (CPU)
def _acc(y, p):
    return round(float((y == p).mean()), 3) if len(y) else None


def _per_lap(y, p, laps):
    return {l: dict(n=int((laps == l).sum()), acc=_acc(y[laps == l], p[laps == l])) for l in sorted(set(laps))}


def _fit(X, y, K, groups):
    a = E.choose_alpha_w(X, y, K, groups)
    return E.fit_ridge_w(X, y, K, a), a


def run():
    pr = check_prereg()
    if (OUT / 'results.json').exists():
        sys.exit('stop: results.json exists')
    ex = json.loads((OUT / 'extract_new.json').read_text())
    assert sha(OUT / 'new_features.npz') == ex['new_features_sha256']
    R, Zr = CE2._real()
    C1 = CE2._crushed_rows()
    Zc = np.load(C1_FEAT)
    assert list(Zc['keys']) == [f"{r['lap']}/{r['i']}" for r in C1], 'crushed1 rows changed'
    lab = np.array(CE2.e3_labels(C1))
    N = new_rows()
    Zn = np.load(OUT / 'new_features.npz')
    assert list(Zn['keys']) == [f"{r['lap']}/{r['i']}" for r in N]
    FZ = np.load(FROZEN)
    lap_r, lap_c, lap_n = (np.array([r['lap'] for r in S]) for S in (R, C1, N))
    shp_n = [shape_of(r['item']) for r in N]
    held = heldout_shapes(N)
    tr1, va1 = lab == 'train', lab == 'val'
    res = dict(prereg_sha256=sha(OUT / 'prereg.json'), limits=LIMITS, counts=dict(real=len(R), crushed1_train=int(tr1.sum()),
               crushed1_val=int(va1.sum()), crushed1_gap=int((lab == 'gap').sum()), new=len(N)), alpha={}, m0={}, m1={}, m2={}, m3={},
               c1val={}, lofo={})
    preds = []
    for cond in CONDS:
        for task in TASKS:
            yr, names = E._labels(R, task)
            yc, _ = E._labels(C1, task)
            yn, _ = E._labels(N, task)
            K = len(names)
            Xr, Xc, Xn = Zr[f'{cond}_main'].astype(np.float64), Zc[f'{cond}_main'].astype(np.float64), Zn[f'{cond}_main'].astype(np.float64)
            m0 = {k: FZ[f'{cond}_{task}_{k}'] for k in ('mean', 'std', 'coef', 'intercept')}
            X1, y1, g1 = np.vstack([Xr, Xc[tr1]]), np.r_[yr, yc[tr1]], np.r_[lap_r, lap_c[tr1]]
            m1, a1 = _fit(X1, y1, K, g1)
            X3, y3, g3 = np.vstack([X1, Xn]), np.r_[y1, yn], np.r_[g1, lap_n]
            m3, a3 = _fit(X3, y3, K, g3)
            key = f'{cond}_{task}'
            res['alpha'][key] = dict(M1=a1, M3=a3)
            for var in VARS:
                Xt = Zn[f'{cond}_{var}'].astype(np.float64)
                kv = f'{cond}_{task}_{var}'
                p0, p1 = RV.predict(m0, Xt), RV.predict(m1, Xt)
                res['m0'][kv] = dict(acc=_acc(yn, p0), per_lap=_per_lap(yn, p0, lap_n), classes=names)
                res['m1'][kv] = dict(acc=_acc(yn, p1), per_lap=_per_lap(yn, p1, lap_n))
                Xcv = Zc[f'{cond}_{var}'].astype(np.float64)[va1]
                res['c1val'][kv] = {m: dict(acc=_acc(yc[va1], RV.predict(mm, Xcv)), per_lap=_per_lap(yc[va1], RV.predict(mm, Xcv), lap_c[va1]))
                                    for m, mm in (('M0', m0), ('M1', m1), ('M3', m3))}
                for i, r in enumerate(N):
                    if cond == 'rev':
                        preds.append(dict(lap=r['lap'], i=r['i'], task=task, var=var, y=names[yn[i]], M0=names[p0[i]], M1=names[p1[i]]))
            for s in held:
                tm = train_mask_m2(shp_n, s)
                m2, a2 = _fit(np.vstack([X1, Xn[tm]]), np.r_[y1, yn[tm]], K, np.r_[g1, lap_n[tm]])
                res['alpha'][key][f'M2_{s[0]}_{s[1]}'] = a2
                tc = train_mask_m2c(shp_n, s)
                m2c, a2c = _fit(np.vstack([X1, Xn[tc]]), np.r_[y1, yn[tc]], K, np.r_[g1, lap_n[tc]])
                res['alpha'][key][f'M2c_{s[0]}_{s[1]}'] = a2c
                te = ~tm
                perm, permv = {}, {}
                Xcv_all = {var: Zc[f'{cond}_{var}'].astype(np.float64)[va1] for var in VARS}
                if cond == 'rev' and task == 'type':
                    Xa, ya = np.vstack([X1, Xn[tm]]), yn[tm]
                    for sd in PERM_SEEDS:
                        mp = E.fit_ridge_w(Xa, np.r_[y1, shuffled(ya, sd)], K, a2)
                        for var in VARS:
                            Xt = Zn[f'{cond}_{var}'].astype(np.float64)[te]
                            perm.setdefault(var, []).append(_acc(yn[te], RV.predict(mp, Xt)))
                            permv.setdefault(var, []).append(_acc(yc[va1], RV.predict(mp, Xcv_all[var])))
                sk = f'{s[0]}_{s[1]}'
                for var in VARS:   # Lv3 E1: every model's crushed1 val, once, report only
                    cv = res['c1val'][f'{cond}_{task}_{var}']
                    cv[f'M2_{sk}'] = dict(acc=_acc(yc[va1], RV.predict(m2, Xcv_all[var])))
                    cv[f'M2c_{sk}'] = dict(acc=_acc(yc[va1], RV.predict(m2c, Xcv_all[var])))
                    if permv:
                        cv[f'M2p_{sk}'] = dict(acc=round(float(np.mean(permv[var])), 3), seeds=permv[var])
                for var in VARS:
                    Xt = Zn[f'{cond}_{var}'].astype(np.float64)[te]
                    kv = f'{cond}_{task}_{var}'
                    res['m2'].setdefault(kv, {})[f'{s[0]}|{s[1]}'] = dict(
                        n=int(te.sum()), M1=_acc(yn[te], RV.predict(m1, Xt)), M2=_acc(yn[te], RV.predict(m2, Xt)),
                        M2c=_acc(yn[te], RV.predict(m2c, Xt)), M0=_acc(yn[te], RV.predict(m0, Xt)),
                        added_shapes=sorted({f'{a}|{b}' for (a, b), k in zip(shp_n, tm) if k}),
                        control_shapes=sorted({f'{a}|{b}' for (a, b), k in zip(shp_n, tc) if k}))
                    if perm:
                        res['m2'][kv][f'{s[0]}|{s[1]}'].update(M2p=round(float(np.mean(perm[var])), 3), M2p_seeds=perm[var])
            if task == 'type':      # real LOFO: alpha fixed at each model's full choice (not re-selected per fold)
                a0 = float(json.loads((CE2.OUT / 'frozen.json').read_text())['ridge'][key]['alpha'])
                lo = {}
                for L in sorted(set(lap_r)):
                    k = lap_r == L
                    row = {}
                    for nm, (Xe, ye, al) in (('M0', (np.empty((0, Xr.shape[1])), np.empty(0, int), a0)), ('M1', (Xc[tr1], yc[tr1], a1)),
                                             ('M3', (np.vstack([Xc[tr1], Xn]), np.r_[yc[tr1], yn], a3))):
                        m = E.fit_ridge_w(np.vstack([Xr[~k], Xe]), np.r_[yr[~k], ye].astype(int), K, al)
                        row[nm] = _acc(yr[k], RV.predict(m, Xr[k]))
                    lo[L] = row
                mean = {nm: round(float(np.mean([v[nm] for v in lo.values()])), 3) for nm in ('M0', 'M1', 'M3')}
                res['lofo'][cond] = dict(per_lap=lo, mean=mean, drop_M1=round(mean['M0'] - mean['M1'], 3),
                                         drop_M3=round(mean['M0'] - mean['M3'], 3),
                                         flag=[nm for nm in ('M1', 'M3') if mean['M0'] - mean[nm] > DROP])
    # recommendation (primary)
    pk = f'{E.PRIMARY[0]}_type_{E.PRIMARY[1]}'
    rec = {}
    for t in ('can', 'pack'):
        shapes = [s for s in held if type_of(f'{s[0]}_{s[1]}') == t]
        a1 = {f'{s[0]}|{s[1]}': res['m2'][pk][f'{s[0]}|{s[1]}']['M1'] for s in shapes}
        same_type_added = {f'{s[0]}|{s[1]}': any(type_of(f'{a}_{b}') == t and b for a, b in
                                                   (x.split('|') for x in res['m2'][pk][f'{s[0]}|{s[1]}']['added_shapes']))
                           for s in shapes}
        a2 = {k: (res['m2'][pk][k]['M2'] if same_type_added[k] else None) for k in a1}
        a2c = {k: res['m2'][pk][k]['M2c'] for k in a1}
        a2p = {k: res['m2'][pk][k]['M2p'] for k in a1}
        code, text = recommend(a1, a2, a2p)
        rec[t] = dict(code=code, text=text, M1=a1, M2=a2, M2p=a2p, M2c_descriptive=a2c)
    res['recommendation'] = rec
    pf = OUT / 'preds.jsonl'
    pf.write_text(''.join(json.dumps(p) + '\n' for p in preds))
    res['preds_sha256'] = sha(pf)
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps(dict(rec=rec, lofo={c: res['lofo'][c]['mean'] for c in res['lofo']},
                          m0=res['m0'][pk]['acc'], m1=res['m1'][pk]['acc']), ensure_ascii=False, indent=1))


if __name__ == '__main__':
    {'prereg': prereg, 'extract_new': extract_new, 'run': run}[sys.argv[1]]()
