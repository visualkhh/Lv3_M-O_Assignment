#!/usr/bin/env python3
"""VLA-GRASP-V6 (12-12). 자동 교사 '잡기(precise)' 장면만 학습하는 오프라인 교사 모방 — 로봇 명령 0.
  사용자 12-12: "잡기에만 학습 쓰면되지 … 진행해봐", "지금 하고 나중에 추가학습할 수 없는거야?"
  v5(vla_v1_team_v5.py)는 손대지 않는다. v5는 찾기·큰 접근·운반(바퀴 twist)만 배우고 precise는 계산(MODE-SPLIT-01).
  v6은 그 precise 단계만 따로 배운다: 다시 재기 직진 → 그리퍼 열기 → 물품 위 → 내리기 → 처짐 보정 → 들기.
  라벨(장마다, 청크 5장): 다음 장들의 (vx, wz, 팔 목표 논리각 j1..j4, phase_done).
    - 팔 목표 = 그 장의 arm_goal.arm(search_spin이 그때 내린 목표, 이미 논리각 = URDF 기구각).
    - 그리퍼 닫기 명령은 frames에 라벨로 안 남아 그리퍼는 배우지 않는다(닫기·열기는 계산 그대로).
  입력(v5와 같은 꼴): 이력 10장 × SmolVLM2 이미지 특징 PCA32 + 깊이 8×6 + 현재 관절 5 + 세움/누움 2 + J1 놓기 모드 1 + 채움 비율 1.
  잡기 경계(Lv3 GRASP-V6-01 Q2): 회차 구간에 J1 놓기가 섞이면 놓기 표시 직전(없으면 들기 뒤 j1 목표가 바뀌기 직전)까지만 쓴다.
  자료: artifacts/auto_teach_data/*/ep_*/approach*/ (이 PC 로봇 r23만). episode.json success true 이고 phases에 precise ok인 회차.
  holdout: 칸(세움/누움 | 보통/J1 놓기)마다 t_start 순 마지막 20 %(올림), 칸 회차 < 2면 holdout 없음. labels 때 1회 고정.
  기준선: b1 학습 평균, b2 '지금 팔 목표 그대로'(현재 arm_goal을 5장 반복 — 계산이 다음에 바꿀 걸 모르는 기준), b3 교사 필드 ridge
          (search_spin이 잰 방위·거리 — 계산이 쓰는 정보 그 자체라 강한 기준선).
  판정(holdout 1회): step1 팔 목표 MAE(rad, j1..j4 평균)·'물품 위' 목표 오차(열기 장에서 예측한 청크 안 stage3 목표)·vx MAE를
          기준선 중 나은 쪽과 비교(10 % 이상 좋아야 낫다, 동률 false). 판정은 '교사 모방이 되는가'일 뿐 실물 잡기 근거 아님.
  추가 학습: 백본(SmolVLM2)은 고정이고 머리만 ridge라, 자료가 늘면 새 폴더(OUT_TAG)로 labels→extract→fit을 다시 돌린다(수 분).
          이번 holdout 회차 목록(holdout.json)은 다음 판에서도 holdout으로 둔다(비교 기준 유지) — 이 규칙도 prereg에 고정.
모드(각 1회, 결과 파일이 있으면 거부). 출력 artifacts/vla_grasp_v6<OUT_TAG>.
    python3 lessons/13-react/vla_grasp_v6.py status
    python3 lessons/13-react/vla_grasp_v6.py prereg
    python3 lessons/13-react/vla_grasp_v6.py labels
    HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python lessons/13-react/vla_grasp_v6.py extract   # GPU, 다른 GPU 작업 없을 때만
    ~/IsaacLab/.venv/bin/python lessons/13-react/vla_grasp_v6.py fit
각 명령은 systemd-run --user --scope -q -p MemoryMax=4G -- <명령> 으로 돌린다.
"""
import glob, hashlib, json, math, os, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import vla_v1_team_v5 as V5     # 순수 함수만 빌려 씀(파일은 읽기만)

REPO = HERE.parents[1]
OUT = REPO / ('artifacts/vla_grasp_v6' + os.environ.get('OUT_TAG', ''))
DATA = REPO / 'artifacts/auto_teach_data'
PREREG_DOC = HERE / 'VLA_GRASP_V6_PREREG_20261212.md'
V5_CODE = HERE / 'vla_v1_team_v5.py'
PHASE = 'precise'
SUBDIRS = {'approach': 'standing', 'approach_lying': 'lying'}
ORIENTS = ('standing', 'lying')
MODES = ('normal', 'j1_place')
HIST, CHUNK, PCA_K = V5.HIST, V5.CHUNK, V5.PCA_K
MIN_EP, MIN_HOLD = 20, 4
HOLD_FRAC, HOLD_MIN_N = .2, 2
ALPHAS, CV_FOLDS, BETTER, B3_ALPHA = V5.ALPHAS, V5.CV_FOLDS, V5.BETTER, 1.
STAGE3 = '3/물품 위'
N_OUT = 7          # 청크 한 장: vx, wz, j1..j4, done
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()


# ---------------------------------------------------------------- 순수 함수(가짜 시험)
def own_offsets():
    """이 PC 로봇 r23 영점(v5 robot_roots 규칙 그대로). 없으면 None."""
    for robot, root, off, why in V5.robot_roots(DATA, REPO / 'artifacts/auto_teach_data_team__none__'):
        if robot == V5.OWN_ROBOT:
            return off
    return None


def episode_mode(ep_dir):
    """회차 폴더 row.json mode가 j1_place면 'j1_place', 아니면 'normal'(--bin 회차 run_* 는 row.json 없음)."""
    p = Path(ep_dir) / 'row.json'
    if p.exists():
        try:
            return 'j1_place' if json.loads(p.read_text()).get('mode') == 'j1_place' else 'normal'
        except ValueError:
            return 'normal'
    return 'normal'


def precise_unit(ep):
    """episode.json phases 중 precise ok 구간 (start_i, end_i), 없으면 None."""
    for ph in ep.get('phases') or []:
        if ph.get('phase') == PHASE and ph.get('ok') and not ph.get('open'):
            return int(ph['start_i']), int(ph['end_i'])
    return None


def put_marker(f):
    """J1 놓기 시작 표시(라벨 '놓' 또는 stage j1_put)."""
    return '놓' in str((f.get('arm_goal') or {}).get('label')) or 'j1_put' in str(f.get('stage'))


def grasp_end(frames, s, e):
    """Lv3 GRASP-V6-01 Q2 경계: 잡기 장만 남긴 마지막 장 번호.
    ① 구간 안에 놓기 표시가 있으면 그 직전 장까지로 줄이고, ② 그 안에서 '5/들기' 첫 장 뒤로 들기 라벨이 이어지고 j1 목표가 들기 목표와
    .001 안인 장까지(들기 뒤 처음으로 j1 목표가 바뀌거나 다른 라벨이 오는 장의 직전). 들기 장이 없으면 e."""
    e = next((j - 1 for j in range(s, e + 1) if put_marker(frames[j])), e)    # ① 놓기 표시 직전(②와 함께 더 이른 쪽)
    k = next((j for j in range(s, e + 1) if str((frames[j].get('arm_goal') or {}).get('label')).startswith('5/')), None)
    if k is None or arm_goal(frames[k]) is None:
        return e
    j1 = arm_goal(frames[k])[0]
    end = k
    for j in range(k + 1, e + 1):
        g = arm_goal(frames[j])
        if not str((frames[j].get('arm_goal') or {}).get('label')).startswith('5/') or g is None or abs(g[0] - j1) > .001:
            break
        end = j
    return end


def arm_goal(f):
    g = (f.get('arm_goal') or {}).get('arm')
    return [float(x) for x in g] if g and len(g) == 4 else None


def chunk_labels(frames, i, end_i):
    """장 i..i+4의 (vx, wz, j1..j4 목표, done). 단계 끝을 넘으면 마지막 장 값 + done True."""
    out, last = [], None
    for k in range(CHUNK):
        j = i + k
        if j <= end_i and j < len(frames) and frames[j].get('phase') == PHASE and arm_goal(frames[j]):
            c = frames[j].get('cmd') or {}
            last = [float(c.get('vx') or 0.), float(c.get('wz') or 0.)] + arm_goal(frames[j]) + [float(bool(frames[j].get('phase_done')))]
            out.append(list(last))
        else:
            base = last if last is not None else [0., 0.] + (arm_goal(frames[min(i, end_i)]) or [0.] * 4) + [1.]
            out.append([0., 0.] + base[2:6] + [1.])
    return out


def stage3_target(frames, s, e):
    """그 회차 '3/물품 위' 첫 목표와 그 장 번호. 없으면 (None, None)."""
    for j in range(s, e + 1):
        if (frames[j].get('arm_goal') or {}).get('label') == STAGE3 and arm_goal(frames[j]):
            return arm_goal(frames[j]), j
    return None, None


def holdout_eps(eps):
    """eps [(key, 칸, t_start)] → 칸마다 t_start 순 마지막 20 %(올림), 칸 회차 < 2면 0."""
    hold = []
    for st in sorted({e[1] for e in eps}):
        E = sorted([e for e in eps if e[1] == st], key=lambda e: (e[2], e[0]))
        n = math.ceil(HOLD_FRAC * len(E)) if len(E) >= HOLD_MIN_N else 0
        hold += [e[0] for e in E[len(E) - n:]] if n else []
    return sorted(hold)


def arm_mae(Yt, P):
    """(n, 4) 팔 목표 → 관절별 MAE와 평균(rad)."""
    if not len(Yt):
        return None
    m = np.mean(np.abs(P - Yt), 0)
    return dict(per_joint=[round(float(x), 4) for x in m], mean=round(float(m.mean()), 4))


def better(model, base):
    """낮을수록 좋은 지표. 기준선보다 10 % 이상 낮아야 True, 동률·없음 False."""
    if model is None or base is None:
        return False
    return model < base * (1 - BETTER)


# ---------------------------------------------------------------- 자료
def load_episodes(data=DATA):
    off = own_offsets()
    eps, skipped = [], {}
    for p in sorted(glob.glob(str(Path(data) / '*' / 'ep_*' / 'approach*' / 'episode.json'))):
        d = Path(p).parent
        if d.name not in SUBDIRS:
            continue
        key = f'{d.parents[1].name}/{d.parent.name}/{SUBDIRS[d.name]}'
        ep = json.loads(Path(p).read_text())
        if off is None:
            skipped[key] = 'r23 영점 없음'; continue
        if ep.get('teach_v') != 2:
            skipped[key] = f"teach_v {ep.get('teach_v')}"; continue
        if ep.get('success') is not True:
            skipped[key] = 'success not true'; continue
        u = precise_unit(ep)
        if u is None:
            skipped[key] = 'precise ok 없음'; continue
        frames = [json.loads(x) for x in (d / 'frames.jsonl').read_text().splitlines() if x.strip()]
        mode = episode_mode(d.parent)
        orient = SUBDIRS[d.name]
        eps.append(dict(key=key, dir=d, ep=ep, frames=frames, unit=u, mode=mode, orient=orient, offsets=off,
                        stratum=f'{orient}|{mode}', t_start=str(ep.get('t_start') or ep.get('run') or '')))
    return eps, skipped


def status():
    eps, skipped = load_episodes()
    st = {}
    for E in eps:
        st[E['stratum']] = st.get(E['stratum'], 0) + 1
    hold = holdout_eps([(E['key'], E['stratum'], E['t_start']) for E in eps])
    print(json.dumps(dict(episodes=len(eps), strata=st, holdout_if_fixed_now=hold, skipped=skipped,
                          need=f'회차 ≥ {MIN_EP}, holdout ≥ {MIN_HOLD}'), indent=1, ensure_ascii=False))


def inputs():
    return dict(prereg_doc=PREREG_DOC, v5_code=V5_CODE)


def constants():
    return dict(phase=PHASE, subdirs=SUBDIRS, orients=ORIENTS, modes=MODES, hist=HIST, chunk=CHUNK, pca_k=PCA_K,
                min_ep=MIN_EP, min_hold=MIN_HOLD, hold_frac=HOLD_FRAC, hold_min_n=HOLD_MIN_N, hold_stratum='orientation|mode',
                alphas=ALPHAS, cv_folds=CV_FOLDS, better=BETTER, better_tie='false', b3_alpha=B3_ALPHA, stage3=STAGE3,
                n_out_per_step=N_OUT, labels='vx, wz, arm_goal j1..j4 (logical), phase_done', grip_learned=False,
                model=V5.MODEL, revision=V5.REV, own_robot=V5.OWN_ROBOT, n_input=10 * PCA_K + 48 + 5 + 2 + 1 + 1,
                grasp_end='놓기 표시 직전, 없으면 들기 뒤 j1 목표 변화·다른 라벨 직전(Lv3 Q2)', j1_mode_input='남김, 자른 뒤 구분은 기술 통계', later_runs='OUT_TAG 새 폴더, 이 판 holdout.json 회차는 다음 판에서도 holdout')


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
    pr = dict(version='vla_grasp_v6', created=time.strftime('%Y-%m-%d %H:%M:%S'), code_sha256=sha(Path(__file__)),
              sha256={k: sha(p) for k, p in inputs().items()}, constants=constants(),
              wording='offline teacher (search_spin precise 계산) imitation only; not a real grasp result')
    (OUT / 'prereg.json').write_text(json.dumps(pr, indent=1, ensure_ascii=False))
    print('prereg', sha(OUT / 'prereg.json')[:8])


def labels():
    from PIL import Image
    check_prereg()
    if (OUT / 'labels.jsonl').exists():
        sys.exit('stop: labels exist')
    eps, skipped = load_episodes()
    prev_hold = []
    for p in sorted(REPO.glob('artifacts/vla_grasp_v6*/holdout.json')):     # 앞 판 holdout은 계속 holdout
        if p.parent != OUT:
            prev_hold += json.loads(p.read_text())['holdout']
    hold = sorted(set(holdout_eps([(E['key'], E['stratum'], E['t_start']) for E in eps])) | set(prev_hold))
    rows, fr_tab, need, cut = [], {}, set(), {}
    for E in eps:
        F, (s, e0) = E['frames'], E['unit']
        e = grasp_end(F, s, e0)          # Lv3 Q2: 놓기 장은 라벨·입력에서 뺌
        cut[E['key']] = dict(precise_end=e0, grasp_end=e, dropped=e0 - e)
        t3, i3 = stage3_target(F, s, e)
        for i in range(s, e + 1):
            f = F[i]
            if f.get('phase') != PHASE or not V5.frame_ok(f, E['dir']) or arm_goal(f) is None:
                continue
            hidx, pad = V5.history(F, i, lambda j: V5.has_files(F[j], E['dir']) and j <= e)
            t = f.get('teacher') or {}
            rows.append(dict(ep=E['key'], stratum=E['stratum'], mode=E['mode'], orient=E['orient'], i=i, end_i=e,
                             role='holdout' if E['key'] in hold else 'train', hist=hidx, pad=pad,
                             chunk=chunk_labels(F, i, e), cur_goal=arm_goal(f),
                             joints=V5.logical_joints(f.get('joints'), E['offsets']),
                             orient_onehot=[float(E['orient'] == x) for x in ORIENTS], j1_mode=float(E['mode'] == 'j1_place'),
                             b3=[float(t.get('bearing_deg') or 0.), float(t.get('dist_m') or 0.), float(t.get('dist_m') is not None)],
                             stage=f.get('stage'), stage3=t3, stage3_i=i3,
                             open_row=(f.get('arm_goal') or {}).get('label') == '열기' and i3 is not None and i < i3 <= i + CHUNK - 1))
            need.update(f"{E['key']}/{j}" for j in hidx)
        for j, f in enumerate(F):
            k = f"{E['key']}/{j}"
            if k in need and k not in fr_tab:
                n = f"{int(f['i']):06d}"
                d = np.asarray(Image.open(E['dir'] / 'frames' / f'{n}_depth.png'))
                with Image.open(E['dir'] / 'frames' / f'{n}.jpg') as im:
                    size = list(im.size)
                fr_tab[k] = dict(key=k, rgb=str((E['dir'] / 'frames' / f'{n}.jpg').relative_to(REPO)), size=size,
                                 depth48=V5.depth_grid(d))
    with (OUT / 'labels.jsonl').open('w') as fo:
        for r in rows:
            fo.write(json.dumps(r, ensure_ascii=False) + '\n')
    with (OUT / 'frames.jsonl').open('w') as fo:
        for k in sorted(fr_tab):
            fo.write(json.dumps(fr_tab[k], ensure_ascii=False) + '\n')
    (OUT / 'holdout.json').write_text(json.dumps(dict(holdout=hold, from_previous=sorted(set(prev_hold))), indent=1, ensure_ascii=False))
    st = {}
    for E in eps:
        st.setdefault(E['stratum'], dict(n=0, hold=0))
        st[E['stratum']]['n'] += 1
        st[E['stratum']]['hold'] += int(E['key'] in hold)
    summ = dict(episodes=[E['key'] for E in eps], strata=st, skipped=skipped, holdout=hold, n_rows=len(rows), n_frames=len(fr_tab),
                n_open_rows=sum(1 for r in rows if r['open_row']), grasp_cut=cut,
                labels_sha256=sha(OUT / 'labels.jsonl'), frames_sha256=sha(OUT / 'frames.jsonl'))
    (OUT / 'label_summary.json').write_text(json.dumps(summ, indent=1, ensure_ascii=False))
    print(json.dumps(dict(n_rows=len(rows), n_frames=len(fr_tab), holdout=hold, strata=st), ensure_ascii=False))


def extract():
    """v5 extract와 같은 특징(SmolVLM2 이미지 특징 64토큰 평균 960)."""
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
    T = np.zeros((len(FR), 960), np.float32)
    t0, B = time.monotonic(), 16
    for s in range(0, len(FR), B):
        ims = [V5.to360(Image.open(REPO / f['rgb']).convert('RGB')) for f in FR[s:s + B]]
        b = proc.image_processor(images=[[im] for im in ims], return_tensors='pt')
        with torch.inference_mode():
            o = model.get_image_features(pixel_values=b['pixel_values'].to('cuda', torch.float16),
                                         pixel_attention_mask=b['pixel_attention_mask'].to('cuda'))
        T[s:s + B] = o.pooler_output.reshape(len(ims), 64, 960).float().mean(1).cpu().numpy()
    np.save(OUT / 'feats.npy', T)
    (OUT / 'extract.json').write_text(json.dumps(dict(n=len(FR), feats_sha256=sha(OUT / 'feats.npy'),
        seconds=round(time.monotonic() - t0), peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20)), indent=1))
    print('done', sha(OUT / 'feats.npy')[:8])


def build_X(R, fidx, Fz, depth):
    X = []
    for r in R:
        h = np.concatenate([Fz[fidx[f"{r['ep']}/{j}"]] for j in r['hist']])
        cur = fidx[f"{r['ep']}/{r['i']}"]
        X.append(np.concatenate([h, depth[cur], r['joints'] or [0.] * 5, r['orient_onehot'], [r['j1_mode']], [r['pad'] / (HIST - 1)]]))
    return np.array(X, np.float64)


def flatY(R):
    return np.array([[v for s in r['chunk'] for v in s] for r in R], np.float64)


def fit():
    pr = check_prereg()
    if (OUT / 'results.json').exists():
        sys.exit('stop: results.json exists (holdout once)')
    ex = json.loads((OUT / 'extract.json').read_text())
    assert sha(OUT / 'feats.npy') == ex['feats_sha256']
    summ = json.loads((OUT / 'label_summary.json').read_text())
    assert sha(OUT / 'labels.jsonl') == summ['labels_sha256'] and sha(OUT / 'frames.jsonl') == summ['frames_sha256']
    L = [json.loads(x) for x in (OUT / 'labels.jsonl').read_text().splitlines()]
    FR = [json.loads(x) for x in (OUT / 'frames.jsonl').read_text().splitlines()]
    fidx = {f['key']: k for k, f in enumerate(FR)}
    T = np.load(OUT / 'feats.npy').astype(np.float64)
    depth = np.array([f['depth48'] for f in FR])
    tr = [r for r in L if r['role'] == 'train']
    ho = [r for r in L if r['role'] == 'holdout']
    n_ep, n_hold = len({r['ep'] for r in L}), len({r['ep'] for r in ho})
    res = dict(prereg_sha256=sha(OUT / 'prereg.json'), wording=pr['wording'], n_ep=n_ep, n_hold_ep=n_hold,
               n_rows=dict(train=len(tr), holdout=len(ho)))
    if n_ep < MIN_EP or n_hold < MIN_HOLD:
        res['verdict'] = f'자료 부족(회차 {n_ep} < {MIN_EP} 또는 holdout {n_hold} < {MIN_HOLD}) — fit 안 함'
        (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
        print(res['verdict'])
        return
    used = sorted({fidx[f"{r['ep']}/{j}"] for r in tr for j in r['hist']})
    A = T[used]
    mu = A.mean(0)
    ev, evec = np.linalg.eigh((A - mu).T @ (A - mu))
    Fz = (T - mu) @ evec[:, np.argsort(ev)[::-1][:PCA_K]]
    Xtr, Xho = build_X(tr, fidx, Fz, depth), build_X(ho, fidx, Fz, depth)
    Ytr, Yho = flatY(tr), flatY(ho)
    gtr = np.array([r['ep'] for r in tr])
    P = np.zeros_like(Yho)
    alphas = []
    for j in range(Ytr.shape[1]):
        a = V5.cv_alpha(Xtr, Ytr[:, j], gtr)
        alphas.append(a)
        P[:, j] = V5.ridge_pred(V5.ridge_fit(Xtr, Ytr[:, [j]], a), Xho)[:, 0]
    B1 = np.tile(Ytr.mean(0), (len(ho), 1))
    B2 = np.array([[v for _ in range(CHUNK) for v in ([0., 0.] + r['cur_goal'] + [0.])] for r in ho])   # 지금 목표 그대로·멈춤
    Btr, Bho = np.array([r['b3'] for r in tr]), np.array([r['b3'] for r in ho])
    B3 = np.column_stack([V5.ridge_pred(V5.ridge_fit(Btr, Ytr[:, [j]], B3_ALPHA), Bho)[:, 0] for j in range(Ytr.shape[1])])
    preds = dict(model=P, b1=B1, b2=B2, b3=B3)
    steps = {}
    for k in range(CHUNK):
        o = N_OUT * k
        steps[f'step{k + 1}'] = {nm: dict(arm=arm_mae(Yho[:, o + 2:o + 6], Q[:, o + 2:o + 6]),
                                          vx_mae=round(float(np.mean(np.abs(Q[:, o] - Yho[:, o]))), 4))
                                 for nm, Q in preds.items()}
    # '물품 위' 목표 오차: 열기 장(청크 안에 stage3 장이 있는 행)에서 그 칸 예측 vs 실제 stage3 목표
    s3 = {}
    for nm, Q in preds.items():
        errs = []
        for n, r in enumerate(ho):
            if r['open_row']:
                k = r['stage3_i'] - r['i']
                errs.append(np.abs(Q[n, N_OUT * k + 2:N_OUT * k + 6] - np.array(r['stage3'])))
        s3[nm] = dict(n=len(errs), per_joint=[round(float(x), 4) for x in np.mean(errs, 0)], mean=round(float(np.mean(errs)), 4),
                      j1_deg_mean=round(math.degrees(float(np.mean([e[0] for e in errs]))), 2)) if errs else dict(n=0)
    s1 = steps['step1']
    verdict = {}
    for nm, get in (('arm_mae_step1', lambda x: (s1[x]['arm'] or {}).get('mean')),
                    ('stage3_mae', lambda x: s3[x].get('mean')),
                    ('vx_mae_step1', lambda x: s1[x]['vx_mae'])):
        b = [get(x) for x in ('b1', 'b2', 'b3') if get(x) is not None]
        best = min(b) if b else None
        verdict[nm] = dict(model=get('model'), best_baseline=best, better=better(get('model'), best))
    done = {}
    for nm, Q in preds.items():
        done[nm] = V5.done_eval([(r['ep'], r['i'], Q[n, 6] > .5, r['end_i']) for n, r in enumerate(ho)])
    by = {}
    for st in sorted({r['stratum'] for r in ho}):
        m = np.array([r['stratum'] == st for r in ho])
        by[st] = {nm: arm_mae(Yho[m][:, 2:6], Q[m][:, 2:6]) for nm, Q in preds.items()}
    res.update(alphas=alphas, steps=steps, stage3=s3, verdict=verdict, done_ref=done, by_stratum_descriptive=by,
               train_strata=sorted({r['stratum'] for r in tr}), holdout_eps=sorted({r['ep'] for r in ho}))
    np.savez(OUT / 'holdout_preds.npz', **preds)
    res['holdout_preds_sha256'] = sha(OUT / 'holdout_preds.npz')
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps(verdict, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    {'status': status, 'prereg': prereg, 'labels': labels, 'extract': extract, 'fit': fit}[sys.argv[1]]()
