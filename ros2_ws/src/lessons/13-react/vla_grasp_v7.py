#!/usr/bin/env python3
"""VLA-GRASP-V7 (12-13) — 잡기 학습 A안: 사진 한 장 → 물품 위치(로봇 기준 x, y). 팔은 지금 arm_ik가 계산한다.
제안 VLA_GRASP_V7_PROPOSAL_20261212.md 3c0623b7, Lv3 GRASP-V7-01 A 조건부 승인 ①~⑥. 사용자 12-13 "기존 자료로 먼저 돌려보는데".
v6 결과(세 판정 모두 기준선 못 넘음)를 보고 정한 것 = 공간 특징(8×8 칸 그대로)·위치 출력 → '결과 뒤 변경'으로 prereg에 적는다.

순서(각 1회): status → prereg → labels → extract(GPU 단독) → fit(MemoryMax 4G).
  python3 vla_grasp_v7.py status|prereg|labels|extract|fit
자료: artifacts/auto_teach_data(교사 v2·잡기 성공 회차, v6과 같은 load_episodes), 새 폴더 artifacts/vla_grasp_v7. v5·v6 파일·결과는 읽기만.
라벨(행 = 장 하나, 이력 없음):
  - precise 장(다시 재기 ~ 잡기 끝): 그 회차 다시 재기 확정값(precise 마지막 장의 teacher.goal_odom — 다시 재기 첫 1~2장은 옛 접근값이 남아 있어 마지막 값으로 통일)
    을 그 장 odom으로 로봇 기준(앞 +x, 왼쪽 +y)으로 바꾼 값.
  - approach 장: 그 장의 teacher.goal_odom(그때까지 잰 값)을 같은 방식으로 바꾼 값.
  - teacher·goal·cmd·target 필드는 입력에 넣지 않는다(Lv3 ⑤, 시험 V3).
입력: SmolVLM2(v5와 같은 모델·판) 이미지 특징 8×8 칸 그대로 → 칸 공통 PCA 8(학습 회차 P1·precise·approach 장 토큰으로 맞춤) = 512
      + 깊이 16×12 칸 중앙값(m) 192 + 논리 관절 5 + 세움/누움 2 = 711.
판정(holdout 1회, v6 holdout 6회차 그대로, 회차 단위):
  P1(Lv3 ①②): P1 장 = precise 중 stage 'remeasure' 또는 arm_goal 라벨 '열기'. 위치 오차 p90 ≤ .010 m이면
      "P1 장에서 계산(search_spin 깊이 측정)과 같은 정도로 맞힘". .010은 Claude 제안값(합성 상한, 실물 미측정). 실제 위치 정확도라고 쓰지 않는다.
  P2: holdout 열기 장(세움)에서 예측 위치 → search_spin과 같은 식(gz = 바닥 + 꼭대기 − .012, ik → ik_phi(gz + .06))의 '물품 위' 관절 vs
      라벨 위치로 같은 식을 쓴 관절, 평균 |관절 오차|가 기준선 중 나은 쪽보다 10 % 이상 낮으면 true(동률 false).
  기준선: b1 학습 평균 위치, b2 깊이 칸만 쓴 ridge(이미지 없이).
기술 통계(판정 아님): 3/물품 위 뒤 precise 장, approach 장 거리별(<.45, .45~.70, ≥ .70)·시간별, 칸별, 학습 곡선(학습 회차 8·16·24·전부, P1 장),
  ITEM-MOVE-REC 촬영(artifacts/item_move_data, label_ok 장, Lv3 ITEM-MOVE Q2: P1 판정 아님)에 같은 모델을 그대로 쓴 오차.
"""
import glob, hashlib, json, math, os, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vla_v1_team_v5 as V5     # 순수 함수만(읽기)
import vla_grasp_v6 as G6       # load_episodes·grasp_end·arm_goal(읽기)
import arm_ik
REPO = HERE.parents[1]
OUT = REPO / ('artifacts/vla_grasp_v7' + os.environ.get('OUT_TAG', ''))
DATA = REPO / 'artifacts/auto_teach_data'
MOVE_DATA = REPO / 'artifacts/item_move_data'
V6_HOLD = REPO / 'artifacts/vla_grasp_v6/holdout.json'
PREREG_DOC = HERE / 'VLA_GRASP_V7_PREREG_20261213.md'
PHASES = ('approach', 'precise')
P1_STAGE, P1_LABEL = 'remeasure', '열기'
PCA_K, GRID_C, GRID_R = 8, 16, 12
N_TOK = 64
P1_TOL = 0.010              # Claude 제안값(합성 상한, 실물 미측정)
BETTER = .10
MIN_EP, MIN_HOLD = 20, 4
CURVE = (8, 16, 24)
DIST_BINS = (0.45, 0.70)
LINK1_X = -0.092            # URDF base_fixed: base_link → link1 (−.092, 0, .091), base_footprint → base_link z .010
FLOOR_LINK1 = -(0.010 + 0.091)
ITEM_TOP = {'coke250': {'standing': 0.133, 'lying': 0.0525}}   # search_spin ITEM_TOP과 같은 값(시험 V6)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def to_robot(xy, odom):
    """odom 점 → 로봇 기준 (앞 x, 왼쪽 y)."""
    x, y, a = odom
    dx, dy = xy[0] - x, xy[1] - y
    return [dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)]


def precise_goal(frames, s, e):
    """precise 장(s..e)의 다시 재기 확정 위치 = 그 구간 마지막 goal_odom."""
    for f in reversed(frames[s:e + 1]):
        g = (f.get('teacher') or {}).get('goal_odom')
        if g is not None:
            return list(g)
    return None


def row_kind(f):
    if f.get('phase') == 'approach':
        return 'approach'
    lab = (f.get('arm_goal') or {}).get('label')
    return 'p1' if f.get('stage') == P1_STAGE or lab == P1_LABEL else 'precise_after'


def depth_to360(d):
    """깊이(mm) 640×480 → to360과 같은 배치(.75 축소, x 80, 띠는 0=무효). 640×360은 그대로."""
    if d.shape == (360, 640):
        return d
    if d.shape != (480, 640):
        raise ValueError(f'depth {d.shape}')
    out = np.zeros((360, 640), d.dtype)
    out[:, 80:560] = d[(np.arange(360) * 4) // 3][:, (np.arange(480) * 4) // 3]
    return out


def depth_grid(d_mm):
    """16×12 칸 유효 값 중앙값(m), 없으면 0. 행 우선 192칸."""
    H, W = d_mm.shape
    out = []
    for r in range(GRID_R):
        for c in range(GRID_C):
            cell = d_mm[r * H // GRID_R:(r + 1) * H // GRID_R, c * W // GRID_C:(c + 1) * W // GRID_C]
            v = cell[cell > 0]
            out.append(round(float(np.median(v)) / 1000., 4) if v.size else 0.)
    return out


def above_joints(xy_robot, item, orient):
    """로봇 기준 물품 위치 → search_spin pick()과 같은 '3/물품 위' 관절(좌우 보정 dy 없음). IK 실패면 None."""
    top = ITEM_TOP[item][orient]
    gx, gy = xy_robot[0] - LINK1_X, xy_robot[1]
    gz = max(FLOOR_LINK1 + top - 0.012, FLOOR_LINK1 + 0.012)
    jg, phi = arm_ik.ik(gx, gy, gz)
    if not jg:
        return None
    jp = arm_ik.ik_phi(gx, gy, gz + 0.06, phi)
    if jp is None:
        jp, _ = arm_ik.ik(gx, gy, gz + 0.06)
    return None if jp is None else list(jp)


def p90(e):
    return None if len(e) == 0 else round(float(np.percentile(e, 90)), 4)


def err_stats(e):
    e = np.asarray(e, float)
    return dict(n=int(len(e))) if len(e) == 0 else dict(n=int(len(e)), mean=round(float(e.mean()), 4), p50=round(float(np.median(e)), 4),
                                                        p90=p90(e), max=round(float(e.max()), 4))


def better(model, base):
    if model is None or base is None:
        return False
    return model < base * (1 - BETTER)


# ---------------------------------------------------------------- 자료
def load_episodes():
    return G6.load_episodes(DATA)


def v6_holdout():
    return sorted(json.loads(V6_HOLD.read_text())['holdout'])


def item_move_runs():
    return sorted(p for p in glob.glob(str(MOVE_DATA / '*' / 'rec' / 'labels.jsonl')))


def status():
    eps, skipped = load_episodes()
    hold = v6_holdout()
    st = {}
    for E in eps:
        st.setdefault(E['stratum'], [0, 0])
        st[E['stratum']][0] += 1
        st[E['stratum']][1] += int(E['key'] in hold)
    print(json.dumps(dict(episodes=len(eps), strata_n_hold=st, holdout=hold, missing_holdout=[h for h in hold if h not in {E['key'] for E in eps}],
                          item_move_runs=item_move_runs(), skipped=skipped), indent=1, ensure_ascii=False))


def inputs():
    return dict(prereg_doc=PREREG_DOC, v5_code=HERE / 'vla_v1_team_v5.py', v6_code=HERE / 'vla_grasp_v6.py',
                arm_ik=HERE / 'arm_ik.py', v6_holdout=V6_HOLD)


def constants():
    return dict(phases=PHASES, p1_rows=f"precise 중 stage '{P1_STAGE}' 또는 arm_goal '{P1_LABEL}'", p1_tol_m=P1_TOL, p1_tol_origin='Claude 제안값(합성 상한, 실물 미측정)',
                pca_k=PCA_K, pca='칸 공통 PCA(학습 회차 장의 64토큰 모두로 맞춤)', grid=[GRID_C, GRID_R], n_input=N_TOK * PCA_K + GRID_C * GRID_R + 5 + 2,
                alphas=V5.ALPHAS, cv='회차 묶음 5겹(위치 x·y 따로)', better=BETTER, better_tie='false', min_ep=MIN_EP, min_hold=MIN_HOLD,
                holdout='v6 holdout.json 6회차 그대로(Lv3 ④), 그 밖 회차는 학습', curve_train_eps=CURVE, dist_bins=DIST_BINS,
                age_max_s=V5.AGE_MAX_S, label_precise='precise 마지막 goal_odom(다시 재기 확정값)을 장 odom으로 로봇 기준',
                label_approach='그 장 goal_odom을 장 odom으로 로봇 기준', p2='열기 장(세움) 물품 위 관절 = ik(gz=바닥+꼭대기−.012) → ik_phi(gz+.06), 예측 vs 라벨',
                baselines='b1 학습 평균 위치, b2 깊이 칸만 ridge', item_move='artifacts/item_move_data label_ok 장, 기술 통계만(P1 판정 아님, Lv3 ITEM-MOVE Q2)',
                after_result_changes='v6 결과 뒤 정함: 8×8 공간 특징 유지·위치 출력·이력 없음(GRASP-V7-01)',
                model=V5.MODEL, revision=V5.REV, inputs_excluded='teacher·goal_odom·cmd·target_odom·is_done·phase_done')


def check_prereg():
    pr = json.loads((OUT / 'prereg.json').read_text())
    assert sha(Path(__file__)) == pr['code_sha256'], 'code changed after prereg'
    for k, p in inputs().items():
        assert sha(p) == pr['sha256'][k], f'{k} changed after prereg'
    return pr


def prereg():
    OUT.mkdir(parents=True, exist_ok=True)
    for n in ('prereg.json', 'labels.jsonl', 'feats.npy', 'results.json'):
        if (OUT / n).exists():
            sys.exit(f'stop: {n} exists')
    pr = dict(version='vla_grasp_v7', created=time.strftime('%Y-%m-%d %H:%M:%S'), code_sha256=sha(Path(__file__)),
              sha256={k: sha(p) for k, p in inputs().items()}, constants=constants(),
              wording='이미지로 물품 위치를 계산(search_spin 깊이 측정)만큼 맞히는가만 본다. 실제 위치 정확도·실물 잡기 결과 아님. 운영 연결 0.')
    (OUT / 'prereg.json').write_text(json.dumps(pr, indent=1, ensure_ascii=False))
    print('prereg', sha(OUT / 'prereg.json')[:8])


def make_rows(E, hold):
    """한 회차 → 행 목록(장 하나씩)."""
    F, (s, e0) = E['frames'], E['unit']
    e = G6.grasp_end(F, s, e0)
    g_pre = precise_goal(F, s, e)
    rows = []
    for i, f in enumerate(F[:e + 1]):
        ph = f.get('phase')
        if ph not in PHASES or (ph == 'precise' and i < s) or not V5.frame_ok(f, E['dir']) or f.get('odom') is None:
            continue
        g = g_pre if ph == 'precise' else (f.get('teacher') or {}).get('goal_odom')
        if g is None:
            continue
        rows.append(dict(ep=E['key'], stratum=E['stratum'], orient=E['orient'], mode=E['mode'], item=E['ep'].get('item', 'coke250'),
                         i=i, fi=int(f['i']), t=f['t'], kind=row_kind(f), is_open=(f.get('arm_goal') or {}).get('label') == P1_LABEL,
                         role='holdout' if E['key'] in hold else 'train',
                         y=[round(v, 4) for v in to_robot(g, f['odom'])],
                         joints=V5.logical_joints(f.get('joints'), E['offsets']),
                         orient_onehot=[float(E['orient'] == x) for x in G6.ORIENTS]))
    return rows


def labels():
    from PIL import Image
    check_prereg()
    if (OUT / 'labels.jsonl').exists():
        sys.exit('stop: labels exist')
    eps, skipped = load_episodes()
    hold = v6_holdout()
    rows, fr = [], []
    for E in eps:
        for r in make_rows(E, hold):
            n = f"{r['fi']:06d}"
            d = depth_to360(np.asarray(Image.open(E['dir'] / 'frames' / f'{n}_depth.png')))
            r['k'] = len(fr)
            fr.append(dict(key=f"{r['ep']}/{r['i']}", rgb=str((E['dir'] / 'frames' / f'{n}.jpg').relative_to(REPO)), depth=depth_grid(d)))
            rows.append(r)
    mv = []
    for p in item_move_runs():
        d = Path(p).parent
        rows_f = {json.loads(x)['i']: json.loads(x) for x in (d / 'frames.jsonl').read_text().splitlines() if x.strip()}
        for x in (json.loads(x) for x in Path(p).read_text().splitlines() if x.strip()):
            if not x.get('label_ok'):
                continue
            f = rows_f[x['i']]
            n = f"{x['i']:06d}"
            dep = depth_to360(np.asarray(Image.open(d / 'frames' / f'{n}_depth.png')))
            mv.append(dict(run=d.parent.name, i=x['i'], y=x['robot_xy'], dist=x['dist'], k=len(fr),
                           joints=V5.logical_joints(f.get('joints'), V5.OFFSETS), orient_onehot=[1., 0.]))
            fr.append(dict(key=f"move/{d.parent.name}/{x['i']}", rgb=str((d / 'frames' / f'{n}.jpg').relative_to(REPO)), depth=depth_grid(dep)))
    for name, L in (('labels.jsonl', rows), ('item_move.jsonl', mv), ('frames.jsonl', fr)):
        with (OUT / name).open('w') as fo:
            for r in L:
                fo.write(json.dumps(r, ensure_ascii=False) + '\n')
    cnt = {}
    for r in rows:
        cnt.setdefault(r['role'], {}).setdefault(r['kind'], 0)
        cnt[r['role']][r['kind']] += 1
    n_ep = {role: len({r['ep'] for r in rows if r['role'] == role}) for role in ('train', 'holdout')}
    summ = dict(episodes=[E['key'] for E in eps], n_ep=n_ep, holdout=hold, rows=cnt, n_item_move=len(mv), n_frames=len(fr), skipped=skipped,
                holdout_frac_rows=round(sum(v for v in cnt.get('holdout', {}).values()) / max(1, len(rows)), 3),
                labels_sha256=sha(OUT / 'labels.jsonl'), item_move_sha256=sha(OUT / 'item_move.jsonl'), frames_sha256=sha(OUT / 'frames.jsonl'))
    (OUT / 'label_summary.json').write_text(json.dumps(summ, indent=1, ensure_ascii=False))
    print(json.dumps({k: summ[k] for k in ('n_ep', 'rows', 'n_item_move', 'n_frames', 'holdout_frac_rows')}, ensure_ascii=False))


def extract():
    """SmolVLM2 이미지 특징 8×8 토큰을 평균 없이 float16 (N, 64, 960)으로 저장."""
    check_prereg()
    if (OUT / 'feats.npy').exists():
        sys.exit('stop: feats exist')
    busy = V5.gpu_busy()
    if busy:
        sys.exit(f'stop: GPU in use: {busy}')
    from PIL import Image
    FR = [json.loads(x) for x in (OUT / 'frames.jsonl').read_text().splitlines()]
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from transformers import AutoProcessor, SmolVLMModel
    proc = AutoProcessor.from_pretrained(V5.MODEL, revision=V5.REV, local_files_only=True)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {'longest_edge': 512}
    model = SmolVLMModel.from_pretrained(V5.MODEL, revision=V5.REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    model.requires_grad_(False)
    T = np.lib.format.open_memmap(OUT / 'feats.npy', mode='w+', dtype=np.float16, shape=(len(FR), N_TOK, 960))
    t0, B = time.monotonic(), 16
    for s in range(0, len(FR), B):
        ims = [V5.to360(Image.open(REPO / f['rgb']).convert('RGB')) for f in FR[s:s + B]]
        b = proc.image_processor(images=[[im] for im in ims], return_tensors='pt')
        with torch.inference_mode():
            o = model.get_image_features(pixel_values=b['pixel_values'].to('cuda', torch.float16),
                                         pixel_attention_mask=b['pixel_attention_mask'].to('cuda'))
        T[s:s + B] = o.pooler_output.reshape(len(ims), N_TOK, 960).cpu().numpy()
    T.flush()
    del T
    (OUT / 'extract.json').write_text(json.dumps(dict(n=len(FR), feats_sha256=sha(OUT / 'feats.npy'),
        seconds=round(time.monotonic() - t0), peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20)), indent=1))
    print('done', sha(OUT / 'feats.npy')[:8])


def build_X(R, Z, depth, use_img=True):
    X = []
    for r in R:
        parts = ([Z[r['k']].ravel()] if use_img else []) + [depth[r['k']], r['joints'] or [0.] * 5, r['orient_onehot']]
        X.append(np.concatenate(parts))
    return np.array(X, np.float64)


def fit_xy(Xtr, Ytr, gtr):
    al = [V5.cv_alpha(Xtr, Ytr[:, j], gtr) for j in range(2)]
    return al, [V5.ridge_fit(Xtr, Ytr[:, [j]], a) for j, a in enumerate(al)]


def pred_xy(ms, X):
    return np.column_stack([V5.ridge_pred(m, X)[:, 0] for m in ms])


def pca_proj(T, train_k):
    A = T[train_k].astype(np.float64).reshape(-1, T.shape[2])
    mu = A.mean(0)
    ev, evec = np.linalg.eigh((A - mu).T @ (A - mu))
    W = evec[:, np.argsort(ev)[::-1][:PCA_K]]
    return np.stack([(T[k].astype(np.float64) - mu) @ W for k in range(len(T))])


def fit():
    pr = check_prereg()
    if (OUT / 'results.json').exists():
        sys.exit('stop: results.json exists (holdout once)')
    ex = json.loads((OUT / 'extract.json').read_text())
    assert sha(OUT / 'feats.npy') == ex['feats_sha256']
    summ = json.loads((OUT / 'label_summary.json').read_text())
    for n in ('labels', 'item_move', 'frames'):
        assert sha(OUT / f'{n}.jsonl') == summ[f'{n}_sha256'], n
    L = [json.loads(x) for x in (OUT / 'labels.jsonl').read_text().splitlines()]
    MV = [json.loads(x) for x in (OUT / 'item_move.jsonl').read_text().splitlines() if x.strip()]
    FR = [json.loads(x) for x in (OUT / 'frames.jsonl').read_text().splitlines()]
    depth = np.array([f['depth'] for f in FR])
    tr = [r for r in L if r['role'] == 'train']
    ho = [r for r in L if r['role'] == 'holdout']
    n_ep, n_hold = len({r['ep'] for r in L}), len({r['ep'] for r in ho})
    res = dict(prereg_sha256=sha(OUT / 'prereg.json'), wording=pr['wording'], n_ep=n_ep, n_hold_ep=n_hold,
               n_rows=dict(train=len(tr), holdout=len(ho), item_move=len(MV)))
    if n_ep < MIN_EP or n_hold < MIN_HOLD:
        res['verdict'] = f'자료 부족(회차 {n_ep} < {MIN_EP} 또는 holdout {n_hold} < {MIN_HOLD}) — fit 안 함'
        (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
        print(res['verdict'])
        return
    T = np.load(OUT / 'feats.npy', mmap_mode='r')
    Z = pca_proj(T, sorted({r['k'] for r in tr}))
    Ytr, Yho = np.array([r['y'] for r in tr]), np.array([r['y'] for r in ho])
    gtr = np.array([r['ep'] for r in tr])
    al_m, M = fit_xy(build_X(tr, Z, depth), Ytr, gtr)
    al_d, D = fit_xy(build_X(tr, Z, depth, False), Ytr, gtr)
    preds = dict(model=pred_xy(M, build_X(ho, Z, depth)), b1=np.tile(Ytr.mean(0), (len(ho), 1)),
                 b2=pred_xy(D, build_X(ho, Z, depth, False)))
    err = {nm: np.linalg.norm(Q - Yho, axis=1) for nm, Q in preds.items()}
    kind = np.array([r['kind'] for r in ho])
    p1 = kind == 'p1'
    P1 = {nm: err_stats(e[p1]) for nm, e in err.items()}
    # P2: 열기 장(세움) 물품 위 관절
    s2 = {nm: [] for nm in preds}
    n_ik_fail = 0
    open_idx = [n for n, r in enumerate(ho) if r['orient'] == 'standing' and r['kind'] == 'p1' and r.get('is_open')]
    for n in open_idx:
        ref = above_joints(Yho[n], ho[n]['item'], 'standing')
        if ref is None:
            n_ik_fail += 1
            continue
        for nm, Q in preds.items():
            q = above_joints(Q[n], ho[n]['item'], 'standing')
            s2[nm].append(np.abs(np.array(q) - np.array(ref)).mean() if q is not None else math.pi)
    P2 = {nm: dict(n=len(v), mean=round(float(np.mean(v)), 4) if v else None) for nm, v in s2.items()}
    b1p = [P1[x].get('p90') for x in ('b1', 'b2') if P1[x].get('p90') is not None]
    b2p = [P2[x]['mean'] for x in ('b1', 'b2') if P2[x]['mean'] is not None]
    verdict = dict(P1=dict(model_p90=P1['model'].get('p90'), tol=P1_TOL, same_as_calc=bool(P1['model'].get('p90') is not None and P1['model']['p90'] <= P1_TOL),
                           best_baseline_p90=min(b1p) if b1p else None),
                   P2=dict(model=P2['model']['mean'], best_baseline=min(b2p) if b2p else None, better=better(P2['model']['mean'], min(b2p) if b2p else None),
                           n=P2['model']['n'], ik_fail_ref=n_ik_fail))
    # 기술 통계
    desc = dict(precise_after={nm: err_stats(e[kind == 'precise_after']) for nm, e in err.items()})
    ap = kind == 'approach'
    dist = np.linalg.norm(Yho, axis=1)
    bins = [(0, DIST_BINS[0]), DIST_BINS, (DIST_BINS[1], 9)]
    desc['approach_by_dist'] = {f'{a:.2f}-{b:.2f}': {nm: err_stats(e[ap & (dist >= a) & (dist < b)]) for nm, e in err.items()} for a, b in bins}
    desc['by_stratum_p1'] = {st: {nm: err_stats(e[p1 & (np.array([r['stratum'] for r in ho]) == st)]) for nm, e in err.items()}
                             for st in sorted({r['stratum'] for r in ho})}
    curve = {}
    eps_tr = sorted({r['ep'] for r in tr})     # 키 = 세션 시각/회차 → 시간 순
    for n in [c for c in CURVE if c < len(eps_tr)] + [len(eps_tr)]:
        keep = set(eps_tr[:n])
        sub = [r for r in tr if r['ep'] in keep]
        _, Ms = fit_xy(build_X(sub, Z, depth), np.array([r['y'] for r in sub]), np.array([r['ep'] for r in sub]))
        curve[n] = err_stats(np.linalg.norm(pred_xy(Ms, build_X(ho, Z, depth)) - Yho, axis=1)[p1])
    desc['learning_curve_p1'] = curve
    if MV:
        Ym = np.array([r['y'] for r in MV])
        em = {nm: np.linalg.norm(Q - Ym, axis=1) for nm, Q in dict(model=pred_xy(M, build_X(MV, Z, depth)), b1=np.tile(Ytr.mean(0), (len(MV), 1)),
                                                                     b2=pred_xy(D, build_X(MV, Z, depth, False))).items()}
        desc['item_move'] = {nm: err_stats(e) for nm, e in em.items()}
    res.update(alphas=dict(model=al_m, b2=al_d), P1=P1, P2=P2, verdict=verdict, descriptive=desc, holdout_eps=sorted({r['ep'] for r in ho}))
    np.savez(OUT / 'holdout_preds.npz', y=Yho, **preds)
    res['holdout_preds_sha256'] = sha(OUT / 'holdout_preds.npz')
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps(verdict, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    {'status': status, 'prereg': prereg, 'labels': labels, 'extract': extract, 'fit': fit}[sys.argv[1]]()
