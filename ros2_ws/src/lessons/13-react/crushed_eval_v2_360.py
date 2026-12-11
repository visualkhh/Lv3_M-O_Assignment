#!/usr/bin/env python3
"""CRUSHED-EVAL v2 at 640x360 (Lv3 CRUSHED-360-01 S1-S6, request CRUSHED_360_REQUEST_20261209.md). Inputs are only read.

One 640x360 run of E0', E1, E2 (no 480 E1/E2). The 480 E0 (prereg_v1 10f9040d, frozen 556a1c82 / 99dc67ab) stays as a record.
Decision rules are NOT copied: the pure functions and thresholds are imported from crushed_eval_v1.py (809b5064, byte unchanged):
c4, decide, e2_core, box_table, fit_ridge_w, choose_alpha_w, synth_weight, bprime_sample, crop2, synth_rows, base_item, _labels,
CEIL .95 / GAIN1 .05 / DROP2 .02 / GAIN3 .03, PRIMARY (rev, box_only). Only the inputs change to the 640x360 geometry.

Order (S1; every mode checks this file's SHA and every dependency SHA against the latest prereg):
    python3 lessons/13-react/crushed_eval_v2_360.py prereg            # CPU -> prereg_v2.json. refused once outputs exist
    python3 lessons/13-react/crushed_eval_v2_360.py convert           # CPU, crushed_convert_360.run() once (S2, S3)
    HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v2_360.py extract_synth   # GPU once (E0')
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v2_360.py e0ref     # CPU, E0' reference table (report only)
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v2_360.py freeze    # GPU once: ridge + box head on 12 real 360 laps
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v2_360.py extract_crushed   # GPU once, only after freeze
    ~/IsaacLab/.venv/bin/python lessons/13-react/crushed_eval_v2_360.py eval      # E1 + E2 once (CPU; box head on GPU if free)
Run each under: systemd-run --user --scope -p MemoryMax=4G -- <command>   (S6; one process, no GPU job at the same time)

640x360 inputs:
  real   artifacts/orbit_train_v1_360/index_v1c_360.jsonl (e782558c) + ridge_v2/features.npz (30f11e3e)   [C4 conversion]
  synth  ~/recycle_synth_data/v1 frames converted IN MEMORY with the orbit_convert_360 formula (BOX .75, grey 114 at x 80);
         bbox2d -> orbit_convert_360.box; row set = v1 (visible_px >= 1500 counted at 480, 8,726 crops)
  crushed artifacts/crushed_index_v2_360/index_crushed_v2_360.jsonl + artifacts/orbit_multi_v1_360 (crushed_convert_360 d7b7fcf6)
Crop: square on the box centre, side max(w,h)*1.8 >= 160 px in 360 pixels (Lv3: keep the pixel floor), black outside, 512.
Box head: orbit_box_head_v1_360 settings (466cb30c-derived 360 copy), refitted on the 12 real 360 laps (needs a fresh
patch-feature extraction: C4's file was deleted 12-09; whether the new file equals C4's f049a728 is recorded, not required).
K1 (Lv3): E1/E2 crushed scores are also split by crop floor 160 px / grey band (descriptive only).
Limits (S5): grey side bands hold real scene in a real 640x360 frame; real 640x360 validation frames = 0; one crushed shape per
item; M5 crushing and the gripper opening (12-07 closed, 12-09 open) change together.
"""
import json, math, os, re, shutil, subprocess, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import crushed_eval_v1 as E            # noqa: E402  (809b5064: decision rules, ridge, crops — imported, not copied)
import orbit_ridge_v2_360 as RV        # noqa: E402  (real 360 rows/features, crop rule)
import orbit_box_head_v1_360 as BH     # noqa: E402  (360 box head: prep, Head, settings)
import orbit_convert_360 as OC         # noqa: E402  (47af17a5: conversion formula)
import crushed_convert_360 as CC       # noqa: E402  (d7b7fcf6: crushed 521 conversion, band rule)
import crushed_e3_split_v1 as SP       # noqa: E402  (76da3b7e: E3 label rule)

REPO = RV.REPO
OUT = REPO / 'artifacts/crushed_eval_v2_360'
REQUEST = HERE / 'CRUSHED_360_REQUEST_20261209.md'
SYN = E.SYN
REAL_FEAT = RV.OUT / 'features.npz'
SPLIT = SP.SPLIT
V1_DIR = E.OUT                          # 480 folder (record only, never written)
C4_PATCH_SHA = 'f049a728acde92a5eff59953b176c758a2fc124b0e8bae824105e09a2dba487e'
V1_RECORD = {'prereg_v1.json': '10f9040d', 'frozen_ridge.npz': '556a1c82', 'frozen_box_head.pt': '99dc67ab',
             'e0_reference.json': 'c1317f3c'}
TYPES, VARS, PRIMARY = E.TYPES, E.VARS, E.PRIMARY
MIN_FREE_GIB = 10.0
LIMITS = E.LIMITS + [
    '640×480 사진을 .75로 줄이고 좌우 80 px 회색 띠를 붙인 변환본이다. 실제 640×360에는 띠 자리에 장면이 있다.',
    '실제 640×360으로 찍은 검증 사진은 0장이다(실물·찌그러짐·합성 모두 480 변환본).',
    '찌그러진 모양은 품목마다 1개뿐이다(캔 눕힘 1바퀴, 초코 눕힘·세움 각 1바퀴).',
    'M5: 찌그러짐 사진(12-09)은 그리퍼가 열려 있고(+.0145) 실물 12바퀴(12-07)는 닫혀 있다(−.0048). 두 차이가 함께 바뀐다.',
    'crop 바닥 160 px은 360 화소 그대로라 480보다 넓은 시야다(Lv3 판단 3).']
GPU_BAD = re.compile(r'isaac|kit|omni|ollama|python', re.I)


# ---------------------------------------------------------------- SHA bookkeeping (S1)
def sha(p):
    return BH.sha(p)


def deps():
    return {'crushed_eval_v1': Path(E.__file__), 'orbit_ridge_v2_360': Path(RV.__file__), 'orbit_box_head_v1_360': Path(BH.__file__),
            'orbit_convert_360': Path(OC.__file__), 'crushed_convert_360': Path(CC.__file__), 'crushed_e3_split_v1': Path(SP.__file__)}


def inputs():
    return {'real_index_360': RV.INDEX, 'real_features_360': REAL_FEAT, 'synth_labels': SYN / 'labels.jsonl',
            'crushed_index_480': CC.INDEX, 'gripper_mask_1209_480': CC.MASK, 'e3_split': SPLIT}


def outputs_after_prereg(out=None):
    """Anything that must not exist when a prereg is written (S1: prereg before conversion, synthetic features, E0')."""
    out = Path(out or OUT)
    c = [CC.OUT_IMG, CC.OUT_IDX] + [out / n for n in ('convert_done.json', 'synth_features.npz', 'frozen.json',
                                                      'real_patch_feats.npy', 'crushed_features.npz', 'results.json')]
    return [str(p) for p in c if p.exists()]


def crushed_model_outputs():
    """Any model output on crushed photos (v1 or v2). Must be empty at prereg: nobody has seen a score on crushed photos."""
    c = [V1_DIR / 'crushed_features.npz', V1_DIR / 'results.json', OUT / 'crushed_features.npz', OUT / 'results.json']
    return [str(p) for p in c if p.exists()]


def latest_prereg(out=None):
    return E.latest_prereg(out or OUT)


def check_prereg(out=None, code=None, dep_paths=None):
    pr, path = latest_prereg(out)
    assert pr is not None, 'no prereg v2: run "prereg" first (S1)'
    assert pr['code_sha256'] == sha(Path(code or __file__)), f'code changed after {path.name} (S1)'
    for k, p in (dep_paths or deps()).items():
        assert pr['deps_sha256'][k] == sha(p), f'dependency {k} changed after {path.name} (S1)'
    assert pr['crushed_model_outputs_at_prereg'] == [], 'prereg written after a crushed model output (S1)'
    return pr


def prereg():
    blocked = outputs_after_prereg() + crushed_model_outputs()
    if blocked:
        sys.exit(f'stop: outputs already exist {blocked} -> no new prereg (S1)')
    OUT.mkdir(exist_ok=True)
    pr, path = latest_prereg()
    n = 2 if pr is None else int(path.stem.split('_v')[1]) + 1     # first file = prereg_v2 (Lv3 'prereg v2'); v1 = 480 folder
    d = dict(version=n, schema='crushed_eval_v2_360_prereg', created=time.strftime('%Y-%m-%d %H:%M:%S'),
             lv3='CRUSHED-360-01 conditional approval S1-S6 (12-09)', request_sha256=sha(REQUEST),
             code_sha256=sha(Path(__file__)), deps_sha256={k: sha(p) for k, p in deps().items()},
             inputs_sha256={k: sha(p) for k, p in inputs().items()},
             c4_box_patch_feats_sha256_reference=C4_PATCH_SHA,
             v1_record=dict(folder=str(V1_DIR), files={k: sha(V1_DIR / k) for k in V1_RECORD},
                            note='480 E0 kept as a record only; v2 does not read it'),
             crushed_laps_present_at_prereg=E.crushed_laps_present(), crushed_model_outputs_at_prereg=crushed_model_outputs(),
             converted_at_prereg=False,
             criteria=dict(source='crushed_eval_v1.py functions imported unchanged', CEIL=E.CEIL, GAIN1=E.GAIN1, DROP2=E.DROP2,
                           GAIN3=E.GAIN3, primary=list(PRIMARY), alphas=list(E.RV.ALPHAS),
                           functions=['c4', 'decide', 'e2_core', 'box_table', 'fit_ridge_w', 'choose_alpha_w', 'synth_weight',
                                      'bprime_sample', 'crop2', 'synth_rows', 'base_item', '_labels'],
                           v1_conditions='C1-C7 as in prereg_v1 (b′ +.03, C3 weight, C4 lap mean + ceiling .95, C5 edited rows, '
                                         'C6 frozen models, C7 limits)'),
             geometry=dict(conversion='orbit_convert_360: colour BOX .75 on grey (114) 640x360 at x 80; box x\'=.75x+80, y\'=.75y',
                           synth='same formula in memory (syn360 == orbit_convert_360.conv_rgb, fake-tested); row set = v1 '
                                 '(visible_px >= 1500 counted at 480)',
                           crop='square centred on box, side max(w,h)*1.8 >= 160 px (360 pixels), black outside, resized 512; '
                                'box_only = outside box grey 128',
                           band='crop touches x < 80 or x >= 560 (counted and reported for real, synth, crushed)'),
             order=['prereg', 'convert (crushed_convert_360.run once)', "extract_synth (E0')", "e0ref (E0' reference, report only)",
                    'freeze (ridge item5/pose2/type3 rev+auto on 12 real 360 laps, alpha by lap CV; box head on fresh 360 patch '
                    'features; SHAs recorded) — before any crushed feature', 'extract_crushed', 'eval (E1 + E2 once)'],
             e1='frozen models on the 521 converted crushed frames, no refit: item5 (base item), pose2, type3 per lap and pooled; '
                'box head vs auto v2 vs prior_a, edited rows = conclusion (C5). Also the same frozen models on the E3 '
                'validation frames (split 5a374255) per lap = the "before" number for E3 (validation read once here).',
             e2='as prereg_v1 e2 (sets a, b, bprime, c; cond1 b-a >= .05, cond2 a_lofo-b_lofo <= .02, cond3 b-bprime >= .03, '
                'ceiling a >= .95; class with < 2 crushed laps or missing class -> 참고)',
             k1='Lv3 K1 (descriptive only, never used for verdicts): E1 and E2 crushed scores split by crop flags of the '
                'condition box in 360 pixels: floor160 = square side == 160 (max(w,h)*1.8 <= 160), band = crop x0 < 80 or '
                'x0 + side > 560; groups yes/no for each flag and the 2x2 cells; n and accuracy pooled and per lap. '
                'E2 crushed predictions are recomputed with the same fit (alpha + ridge); whether they reproduce e2_core alpha and C4 '
                'score is recorded (a mismatch is reported, never fixed after results). '
                'Per-row E1 predictions and flags saved to crushed_preds.jsonl.',
             report=['S4: E3 train/val/gap frame counts per item (must equal the split file)',
                     'S5: band-touching crop counts; "실제 640×360 검증 0장"; M5; one shape per item',
                     'alpha at grid edge (.1 or 1e4) per set; LOFO fold alphas not stored',
                     'cond2 on the class mean; per-class LOFO drop column; can drop > .05 in the conclusion sentence'],
             resources='S6: systemd-run MemoryMax=4G, one process (workers <= 8), no other GPU job, new folder '
                       'artifacts/crushed_eval_v2_360; artifacts/crushed_eval_v1 untouched',
             limits=LIMITS, changes='no change after this prereg; a new version is refused once any convert/extract/freeze output exists')
    p = OUT / f'prereg_v{n}.json'
    assert not p.exists()
    p.write_text(json.dumps(d, indent=1, ensure_ascii=False))
    print(p, sha(p)[:8])


# ---------------------------------------------------------------- GPU / disk guards (S6)
def gpu_check():
    q = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name,used_memory', '--format=csv,noheader'],
                       capture_output=True, text=True, check=True).stdout.strip().splitlines()
    bad = [x for x in q if GPU_BAD.search(x)]
    if bad:
        sys.exit(f'stop: another GPU job {bad} (S6)')
    return q


def disk_check(need_gib):
    free = shutil.disk_usage(REPO).free / 2 ** 30
    if free - need_gib < MIN_FREE_GIB:
        sys.exit(f'stop: free after write {free - need_gib:.1f} GiB < {MIN_FREE_GIB}')
    return round(free, 1)


# ---------------------------------------------------------------- 360 geometry for synthetic frames
def syn360(im):
    """PIL 640x480 -> 640x360 exactly as orbit_convert_360.conv_rgb (in memory, no file)."""
    from PIL import Image
    a = im.convert('RGB')
    assert a.size == (640, 480), a.size
    c = Image.new('RGB', (OC.W2, OC.H2), OC.GREY)
    c.paste(a.resize((480, 360), Image.BOX), (OC.OX, 0))
    return c


def synth_rows_360(labels=None):
    S = E.synth_rows(labels)
    for r in S:
        r['box480'] = r['box']
        r['box'] = OC.box(r['box'])
    return S


def band_counts(rows, key='box'):
    hit = [CC.band_hit(r[key]) for r in rows if r.get(key)]
    return dict(n=len(hit), band_hits=int(sum(hit)), band_frac=round(sum(hit) / max(1, len(hit)), 4))


# ---------------------------------------------------------------- E0'
def extract_synth():
    check_prereg()
    from PIL import Image
    apps = gpu_check()
    dst = OUT / 'synth_features.npz'
    if dst.exists():
        sys.exit('stop: synth_features.npz exists (new run -> new folder)')
    S = synth_rows_360()
    torch, model, feat = E._load_vlm()
    F = {v: np.full((len(S), 960), np.nan, np.float32) for v in VARS}
    t0 = time.monotonic()
    (OUT / 'extract_synth.pid').write_text(str(os.getpid()))
    cur, im = None, None
    for i, r in enumerate(S):
        if r['id'] != cur:
            cur, im = r['id'], syn360(Image.open(SYN / 'frames' / f"{r['id']}_rgb.jpg"))
        for v, img in E.crop2(im, r['box']).items():
            F[v][i] = feat(img)
        if (i + 1) % 500 == 0:
            print(f'{i + 1}/{len(S)} {time.monotonic() - t0:.0f}s', flush=True)
    np.savez_compressed(dst, keys=np.array([f"{r['id']}/{r['k']}" for r in S]), **F)
    with open(OUT / 'synth_rows.jsonl', 'w') as f:
        for r in S:
            f.write(json.dumps(r) + '\n')
    import transformers
    (OUT / 'extract_synth.json').write_text(json.dumps(dict(
        n=len(S), counts={f'{c}_{s}': sum(1 for r in S if r['cls'] == c and r['state'] == s) for c in TYPES for s in ('crushed', 'intact')},
        band=band_counts(S), gpu_apps_before=apps, transformers=transformers.__version__, torch=torch.__version__,
        labels_sha256=sha(SYN / 'labels.jsonl'), synth_features_sha256=sha(dst), synth_rows_sha256=sha(OUT / 'synth_rows.jsonl'),
        peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20), seconds=round(time.monotonic() - t0), pid=os.getpid()), indent=1))
    print('done', sha(dst)[:8], flush=True)


def _real():
    R = RV.rows()
    Z = np.load(REAL_FEAT)
    assert list(Z['keys']) == [f"{r['lap']}/{r['i']}" for r in R], 'real 360 index changed since C4 extraction'
    return R, Z


def _synth():
    ex = json.loads((OUT / 'extract_synth.json').read_text())
    assert sha(OUT / 'synth_features.npz') == ex['synth_features_sha256']
    S = [json.loads(x) for x in (OUT / 'synth_rows.jsonl').read_text().splitlines()]
    Zs = np.load(OUT / 'synth_features.npz')
    assert list(Zs['keys']) == [f"{r['id']}/{r['k']}" for r in S]
    return S, Zs


def e0ref():
    """Reference only. (c) synthetic 360 (crushed + intact) -> 12 real uncrushed 360 laps, 3-type, C4 metric."""
    check_prereg()
    dst = OUT / 'e0_reference.json'
    if dst.exists():
        sys.exit('stop: e0_reference.json exists')
    S, Zs = _synth()
    R, Z = _real()
    ys = np.array([TYPES.index(r['cls']) for r in S])
    gs = np.array([r['group'] for r in S])
    Xs = Zs['main'].astype(np.float64)
    al = E.choose_alpha_w(Xs, ys, 3, gs)
    m = E.fit_ridge_w(Xs, ys, 3, al)
    yr, _ = E._labels(R, 'type')
    lap = np.array([r['lap'] for r in R])
    cls = np.array([TYPES[k] for k in yr])
    out = dict(note="E0' reference only; synthetic 360 -> real uncrushed 360; same day/floor real laps", alpha=al, n_synth=len(S),
               alpha_at_grid_edge=al in (min(E.RV.ALPHAS), max(E.RV.ALPHAS)), synth_features_sha256=sha(OUT / 'synth_features.npz'),
               real_band={c: band_counts(R, f'box_{c}') for c in ('rev', 'auto')})
    for cond in ('rev', 'auto'):
        for v in VARS:
            p = E.RV.predict(m, Z[f'{cond}_{v}'].astype(np.float64))
            cm = np.zeros((3, 3), int)
            for a, b in zip(yr, p):
                cm[a, b] += 1
            out[f'{cond}_{v}'] = dict(c4=E.c4(lap, cls, p == yr), confusion=cm.tolist())
    hit = np.zeros(len(S), bool)
    for g in sorted(set(gs.tolist())):
        te = gs == g
        p, _ = E._fit_pred(Xs[~te], ys[~te], gs[~te], np.ones((~te).sum()), Xs[te])
        hit[te] = p == ys[te]
    cr = np.array([r['state'] == 'crushed' for r in S])
    out['synth_group_out'] = dict(crushed=float(hit[cr].mean()), intact=float(hit[~cr].mean()))
    dst.write_text(json.dumps(out, indent=1, ensure_ascii=False))
    print(json.dumps({k: (v['c4']['score'] if isinstance(v, dict) and 'c4' in v else v) for k, v in out.items()
                      if k != 'real_band'}, ensure_ascii=False))


# ---------------------------------------------------------------- C6 freeze (before any crushed feature)
def freeze():
    check_prereg()
    from PIL import Image
    assert not BH.AUG_SHIFT, 'ORBIT_BOX_AUG_SHIFT must be off (main condition)'
    dst = OUT / 'frozen_ridge.npz'
    if dst.exists() or (OUT / 'frozen.json').exists():
        sys.exit('stop: frozen models exist')
    if (OUT / 'crushed_features.npz').exists():
        sys.exit('stop: crushed features exist before freeze (S1)')
    R, Z = _real()
    lap = np.array([r['lap'] for r in R])
    arrays, meta = {}, {}
    for cond in ('rev', 'auto'):
        X = Z[f'{cond}_main'].astype(np.float64)
        for task in ('item', 'pose', 'type'):
            y, names = E._labels(R, task)
            al = E.choose_alpha_w(X, y, len(names), lap)
            m = E.fit_ridge_w(X, y, len(names), al)
            for k, v in m.items():
                arrays[f'{cond}_{task}_{k}'] = v
            meta[f'{cond}_{task}'] = dict(alpha=al, classes=names, n=len(y),
                                          alpha_at_grid_edge=al in (min(E.RV.ALPHAS), max(E.RV.ALPHAS)))
    np.savez(dst, **arrays)
    info = dict(ridge=meta, frozen_ridge_sha256=sha(dst), real_features_sha256=sha(REAL_FEAT),
                prior_a=np.mean([r['box_rev'] for r in R], 0).tolist())
    # box head: fresh 360 patch features of the 12 real laps (C4 file deleted 12-09), same procedure as BH.extract
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from transformers import SmolVLMModel
    info['gpu_apps_before'] = gpu_check()
    RB = BH.rows()
    assert [(r['lap'], r['i']) for r in RB] == [(r['lap'], r['i']) for r in R]
    info['free_gib_before'] = disk_check(len(RB) * BH.G * BH.G * BH.C * 2 / 2 ** 30)
    model = SmolVLMModel.from_pretrained(RV.MODEL, revision=RV.REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    vis = model.vision_model
    vis.requires_grad_(False)
    pf = OUT / 'real_patch_feats.npy'
    F = np.lib.format.open_memmap(pf, 'w+', np.float16, (len(RB), BH.G, BH.G, BH.C))
    t0 = time.monotonic()
    for s in range(0, len(RB), 16):
        x = torch.from_numpy(np.stack([BH.prep(Image.open(RV.SRC / r['rgb']).convert('RGB')) for r in RB[s:s + 16]]))
        with torch.inference_mode():
            h = vis(pixel_values=x.to('cuda', torch.float16)).last_hidden_state
        F[s:s + 16] = h.reshape(-1, BH.G, BH.G, BH.C).cpu().numpy()
        if s % 400 == 0:
            print(f'patch {s}/{len(RB)} {time.monotonic() - t0:.0f}s', flush=True)
    F.flush()
    del F, model, vis
    torch.cuda.empty_cache()
    pf_sha = sha(pf)
    Xb = np.load(pf, mmap_mode='r')
    h = BH.Head(BH.C, 'cuda').fit(Xb, np.arange(len(RB)), [r['box_rev'] for r in RB])
    torch.save({'net': h.net.state_dict(), 'bias': h.bias.detach().cpu()}, OUT / 'frozen_box_head.pt')
    info.update(box_head=dict(code_sha256=sha(Path(BH.__file__)), epochs=BH.EPOCHS, lr=BH.LR, batch=BH.BATCH, seed=BH.SEED,
                              aug_shift=BH.AUG_SHIFT, n=len(RB), patch_feats_sha256=pf_sha,
                              patch_feats_equal_c4=pf_sha == C4_PATCH_SHA, patch_seconds=round(time.monotonic() - t0)),
                frozen_box_head_sha256=sha(OUT / 'frozen_box_head.pt'),
                peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20),
                free_gib_after=round(shutil.disk_usage(REPO).free / 2 ** 30, 1))
    (OUT / 'frozen.json').write_text(json.dumps(info, indent=1))
    print('frozen', info['frozen_ridge_sha256'][:8], info['frozen_box_head_sha256'][:8], 'patch==C4', pf_sha == C4_PATCH_SHA)


# ---------------------------------------------------------------- conversion (S2, S3) and crushed features
def convert():
    check_prereg()
    info = CC.run()                               # refuses if the output folders exist; checks index/mask/OC SHAs
    idx = CC.OUT_IDX / 'index_crushed_v2_360.jsonl'
    n = sum(1 for _ in idx.read_text().splitlines())
    done = dict(convert_sha256=sha(CC.OUT_IDX / 'CONVERT.json'), index_360_sha256=sha(idx), rows=n,
                manifest_sha256=info['manifest_sha256'], sources_unchanged=info['sources_unchanged'],
                m4_360=info['m4_360'], crop_band_hits=info['crop_band_hits'], crop_band_frac=info['crop_band_frac'])
    (OUT / 'convert_done.json').write_text(json.dumps(done, indent=1))
    print(json.dumps(done, indent=1))


def _crushed_rows(idx=None):
    idx = Path(idx or CC.OUT_IDX / 'index_crushed_v2_360.jsonl')
    R = [json.loads(x) for x in idx.read_text().splitlines()]
    R = [r for r in R if r['split'] != 'excluded' and r['review'] == 'ok']
    for r in R:
        E.base_item(r['item'])
    return R


def extract_crushed():
    check_prereg()
    from PIL import Image
    if not (OUT / 'frozen.json').exists():
        sys.exit('stop: freeze first (S1: models fixed before extract)')
    cd = json.loads((OUT / 'convert_done.json').read_text())
    idx = CC.OUT_IDX / 'index_crushed_v2_360.jsonl'
    assert sha(idx) == cd['index_360_sha256'], 'converted index changed'
    apps = gpu_check()
    dst = OUT / 'crushed_features.npz'
    if dst.exists():
        sys.exit('stop: crushed_features.npz exists')
    R = _crushed_rows(idx)
    disk_check(len(R) * BH.G * BH.G * BH.C * 2 / 2 ** 30)
    torch, model, feat = E._load_vlm()
    F = {f'{c}_{v}': np.full((len(R), 960), np.nan, np.float32) for c in ('rev', 'auto') for v in VARS}
    P = np.lib.format.open_memmap(OUT / 'crushed_patch.npy', 'w+', np.float16, (len(R), BH.G, BH.G, BH.C))
    vis = model.vision_model
    t0 = time.monotonic()
    for i, r in enumerate(R):
        im = Image.open(CC.OUT_IMG / r['rgb']).convert('RGB')
        assert im.size == (640, 360), (r['rgb'], im.size)
        for c in ('rev', 'auto'):
            for v, img in E.crop2(im, r[f'box_{c}']).items():
                F[f'{c}_{v}'][i] = feat(img)
        x = torch.from_numpy(BH.prep(im)[None]).to('cuda', torch.float16)
        with torch.inference_mode():
            P[i] = vis(pixel_values=x).last_hidden_state.reshape(BH.G, BH.G, BH.C).cpu().numpy()
    P.flush()
    del P
    np.savez_compressed(dst, keys=np.array([f"{r['lap']}/{r['i']}" for r in R]), **F)
    (OUT / 'extract_crushed.json').write_text(json.dumps(dict(
        n=len(R), index=str(idx), index_sha256=sha(idx), src_root=str(CC.OUT_IMG), gpu_apps_before=apps,
        band={c: band_counts(R, f'box_{c}') for c in ('rev', 'auto')},
        crushed_features_sha256=sha(dst), crushed_patch_sha256=sha(OUT / 'crushed_patch.npy'),
        peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20), seconds=round(time.monotonic() - t0)), indent=1))
    print('done', sha(dst)[:8])


# ---------------------------------------------------------------- E3 labels (S4) and report flags (pure; fake-tested)
def e3_labels(R, split=None, multi=None):
    """'train' | 'val' | 'gap' per crushed row from the frozen split (exact lap_rad from the source frames.jsonl)."""
    sp = json.loads(Path(split or SPLIT).read_text())
    multi = Path(multi or CC.SRC)
    lap_rad = {}
    for lap in sorted({r['lap'] for r in R}):
        run = next(r['run'] for r in R if r['lap'] == lap)
        for line in (multi / run / lap / 'frames.jsonl').read_text().splitlines():
            f = json.loads(line)
            lap_rad[(lap, f['i'])] = f['lap_rad']
    return [SP.label(math.degrees(lap_rad[(r['lap'], r['i'])]), sp['laps'][r['lap']]['blocks_az_deg']) for r in R]


def e3_counts(R, labels):
    out = {}
    for r, l in zip(R, labels):
        k = f"{r['item']}|{r['orientation']}"
        out.setdefault(k, {'train': 0, 'val': 0, 'gap': 0})[l] += 1
    return out


def subset_acc(y, p, lap, keep):
    keep = np.asarray(keep, bool)
    y, p, lap = np.asarray(y)[keep], np.asarray(p)[keep], np.asarray(lap)[keep]
    return dict(n=int(keep.sum()), acc=round(float((p == y).mean()), 3) if keep.any() else None,
                per_lap={l: dict(n=int((lap == l).sum()), acc=round(float((p[lap == l] == y[lap == l]).mean()), 3))
                         for l in sorted(set(lap.tolist()))})


def report_flags(e2):
    """E2 report items from 12-08 Lv3: alpha at grid edge per set; class mean cond2 + per-class LOFO drop; can drop > .05."""
    lo, hi = min(E.RV.ALPHAS), max(E.RV.ALPHAS)
    out = {}
    for cond, r in e2.items():
        alphas = {k: v['alpha'] for k, v in r['crushed'].items()}
        drop = {c: round(r['lofo']['a']['per_class'][c]['acc'] - r['lofo']['b']['per_class'][c]['acc'], 4)
                for c in r['lofo']['a']['per_class']}
        out[cond] = dict(alphas=alphas, alpha_at_grid_edge=sorted(k for k, a in alphas.items() if a in (lo, hi)),
                         lofo_fold_alphas_stored=False, lofo_drop_per_class=drop,
                         can_drop_over_05=bool(drop.get('can', 0) > .05))
    return out


def crop_flags(rows, cond):
    """Lv3 K1: (floor160, band) per row for the box of this condition, 360 pixels, rule fixed in prereg."""
    fl = np.array([CC.square(r[f'box_{cond}'])[2] == 160 for r in rows])
    bd = np.array([CC.band_hit(r[f'box_{cond}']) for r in rows])
    return fl, bd


def k1_split(y, p, lap, floor, band):
    """Descriptive only (never used for a verdict): n and accuracy by floor160, band and the 2x2 cells."""
    floor, band = np.asarray(floor, bool), np.asarray(band, bool)
    yn = lambda b: 'yes' if b else 'no'
    return dict(floor160={yn(b): subset_acc(y, p, lap, floor == b) for b in (True, False)},
                band={yn(b): subset_acc(y, p, lap, band == b) for b in (True, False)},
                cells={f'floor_{yn(a)}_band_{yn(b)}': subset_acc(y, p, lap, (floor == a) & (band == b))
                       for a in (True, False) for b in (True, False)})


def e2_preds(Xr, yr, lapr, Xc_by_var, Xs, ys, gs, crushed_s, bprime_idx):
    """Same sets, weights, alpha rule and fit as crushed_eval_v1.e2_core; returns crushed predictions per set/variant."""
    nr = len(yr)
    sc, bpi = np.where(crushed_s)[0], np.asarray(bprime_idx)
    sets = {'a': (Xr, yr, lapr, np.ones(nr)),
            'b': (np.r_[Xr, Xs[sc]], np.r_[yr, ys[sc]], np.r_[lapr, gs[sc]],
                  np.r_[np.ones(nr), np.full(len(sc), E.synth_weight(nr, len(sc)))]),
            'bprime': (np.r_[Xr, Xs[bpi]], np.r_[yr, ys[bpi]], np.r_[lapr, gs[bpi]],
                       np.r_[np.ones(nr), np.full(len(bpi), E.synth_weight(nr, len(bpi)))]),
            'c': (Xs, ys, gs, np.ones(len(ys)))}
    out = {}
    for name, (X, y, g, w) in sets.items():
        al = E.choose_alpha_w(X, y, 3, g, w)
        m = E.fit_ridge_w(X, y, 3, al, w)
        out[name] = dict(alpha=al, pred={v: E.RV.predict(m, Xc) for v, Xc in Xc_by_var.items()})
    return out


# ---------------------------------------------------------------- E1 + E2 once
def evaluate_all():
    pr = check_prereg()
    dst = OUT / 'results.json'
    if dst.exists():
        sys.exit('stop: results.json exists (E1/E2 once)')
    fz = json.loads((OUT / 'frozen.json').read_text())
    assert sha(OUT / 'frozen_ridge.npz') == fz['frozen_ridge_sha256']
    assert sha(OUT / 'frozen_box_head.pt') == fz['frozen_box_head_sha256']
    exc = json.loads((OUT / 'extract_crushed.json').read_text())
    assert sha(OUT / 'crushed_features.npz') == exc['crushed_features_sha256']
    Rc = _crushed_rows(exc['index'])
    Zc = np.load(OUT / 'crushed_features.npz')
    assert list(Zc['keys']) == [f"{r['lap']}/{r['i']}" for r in Rc]
    FR = np.load(OUT / 'frozen_ridge.npz')
    lapc = np.array([r['lap'] for r in Rc])
    lab = e3_labels(Rc)
    val = np.array([l == 'val' for l in lab])
    res = dict(prereg_version=pr['version'], prereg_code_sha256=pr['code_sha256'], limits=LIMITS, e1={}, e1_e3val={}, e2={},
               e3_split=dict(sha256=sha(SPLIT), counts_per_item=e3_counts(Rc, lab),
                             label_meaning='같은 모양 검증(추가 학습용, 새 모양 성능 아님)'),
               band=dict(crushed=exc['band'], real=json.loads((OUT / 'e0_reference.json').read_text()).get('real_band'),
                         synth=json.loads((OUT / 'extract_synth.json').read_text())['band']),
               real_640x360_validation_frames=0, shapes_per_item=1, m5='찌그러짐+그리퍼 열림 혼동(12-09 열림 vs 12-07 닫힘)',
               k1=dict(rule='floor160 = crop side == 160; band = crop x < 80 or >= 560; 360 px; box of the condition; '
                            'descriptive only (Lv3 K1), not used for verdicts', e1={}, e2={}))
    flags = {c: crop_flags(Rc, c) for c in ('rev', 'auto')}
    res['k1']['counts'] = {c: dict(n=len(Rc), floor160=int(f.sum()), band=int(b.sum())) for c, (f, b) in flags.items()}
    preds = [dict(lap=r['lap'], i=r['i'], item=r['item'], orientation=r['orientation'], e3=l,
                  **{f'{c}_{k}': bool(flags[c][j][n]) for c in ('rev', 'auto') for j, k in enumerate(('floor160', 'band'))})
             for n, (r, l) in enumerate(zip(Rc, lab))]
    for cond in ('rev', 'auto'):
        for task in ('item', 'pose', 'type'):
            y, names = E._labels(Rc, task)
            m = {k: FR[f'{cond}_{task}_{k}'] for k in ('mean', 'std', 'coef', 'intercept')}
            for v in VARS:
                p = E.RV.predict(m, Zc[f'{cond}_{v}'].astype(np.float64))
                per_lap = {l: round(float((p[lapc == l] == y[lapc == l]).mean()), 3) for l in sorted(set(lapc.tolist()))}
                res['e1'][f'{cond}_{task}_{v}'] = dict(acc=round(float((p == y).mean()), 3), bal_acc=E.RV.bal_acc(y, p, len(names)),
                                                        per_lap=per_lap, classes=names)
                res['e1_e3val'][f'{cond}_{task}_{v}'] = subset_acc(y, p, lapc, val)
                res['k1']['e1'][f'{cond}_{task}_{v}'] = k1_split(y, p, lapc, *flags[cond])
                for n in range(len(Rc)):
                    preds[n][f'{cond}_{task}_{v}'] = names[int(p[n])]
    import torch
    h = BH.Head(BH.C, 'cuda' if torch.cuda.is_available() else 'cpu')
    st = torch.load(OUT / 'frozen_box_head.pt')
    h.net.load_state_dict(st['net'])
    h.bias.data.copy_(st['bias'].to(h.dev))
    Pc = np.load(OUT / 'crushed_patch.npy', mmap_mode='r')
    res['e1']['box'] = E.box_table(Rc, h.predict(Pc, np.arange(len(Rc))), fz['prior_a'])
    S, Zs = _synth()
    R, Z = _real()
    yr, _ = E._labels(R, 'type')
    yc, _ = E._labels(Rc, 'type')
    ys = np.array([TYPES.index(r['cls']) for r in S])
    for cond in ('rev', 'auto'):
        res['e2'][cond] = E.e2_core(Z[f'{cond}_main'].astype(np.float64), yr, np.array([r['lap'] for r in R]),
                                    {v: Zc[f'{cond}_{v}'].astype(np.float64) for v in VARS}, yc, lapc,
                                    Zs['main'].astype(np.float64), ys, np.array([r['group'] for r in S]),
                                    np.array([r['state'] == 'crushed' for r in S]), E.bprime_sample(S))
    cls_c = np.array([TYPES[k] for k in yc])
    for cond in ('rev', 'auto'):
        ep = e2_preds(Z[f'{cond}_main'].astype(np.float64), yr, np.array([r['lap'] for r in R]),
                      {v: Zc[f'{cond}_{v}'].astype(np.float64) for v in VARS}, Zs['main'].astype(np.float64), ys,
                      np.array([r['group'] for r in S]), np.array([r['state'] == 'crushed' for r in S]), E.bprime_sample(S))
        res['k1']['e2'][cond] = {}
        for name, d in ep.items():
            ref = res['e2'][cond]['crushed'][name]
            res['k1']['e2'][cond][name] = dict(refit_alpha=d['alpha'], refit_alpha_matches=d['alpha'] == ref['alpha'])
            for v, p in d['pred'].items():
                res['k1']['e2'][cond][name][v] = dict(k1_split(yc, p, lapc, *flags[cond]),
                                                      refit_score_matches=abs(E.c4(lapc, cls_c, p == yc)['score'] - ref[v]['score']) < 1e-12)
    with open(OUT / 'crushed_preds.jsonl', 'w') as f:
        for q in preds:
            f.write(json.dumps(q, ensure_ascii=False) + '\n')
    res['crushed_preds_sha256'] = sha(OUT / 'crushed_preds.jsonl')
    res['report_flags'] = report_flags(res['e2'])
    res['verdict_primary'] = res['e2'][PRIMARY[0]]['decision'][PRIMARY[1]]['verdict']
    dst.write_text(json.dumps(res, indent=1, ensure_ascii=False, default=float))
    print('verdict (rev, box_only):', res['verdict_primary'])


if __name__ == '__main__':
    mode = sys.argv[1]
    {'prereg': prereg, 'convert': convert, 'extract_synth': extract_synth, 'e0ref': e0ref, 'freeze': freeze,
     'extract_crushed': extract_crushed, 'eval': evaluate_all}[mode]()
