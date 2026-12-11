#!/usr/bin/env python3
"""VLA-APPROACH-GRIP-V0 (12-10, Claude; Lv3 B3 V1-V7 + prereg draft d074ad62 Q1-Q3 approved). Offline teacher imitation only.

Modes (each once; refuses if its output exists). Output folder artifacts/vla_v0 (new). Inputs are only read.
    python3 lessons/13-react/vla_v0_approach.py prereg       # CPU: prereg.json (SHAs, constants, holdout laps, rules)
    python3 lessons/13-react/vla_v0_approach.py labels       # CPU: labels.jsonl + label_summary.json (teacher saturation table)
    HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python lessons/13-react/vla_v0_approach.py extract   # GPU once (~17k warped frames)
    ~/IsaacLab/.venv/bin/python lessons/13-react/vla_v0_approach.py fit      # CPU: PCA+ridge, alpha on val, holdout ONCE
Run each under: systemd-run --user --scope -p MemoryMax=4G -- <command>   (no other GPU job; Ollama/Isaac off)

Virtual robot (exact, no approximation): the orbit lap arm is capture pose B = front pose with joint1 turned (j2..j4 within .011 rad).
So each frame equals "a robot whose body heading is yaw + j1 (logical) seen with the front pose". Its link1 = joint1 axis - .012*heading.
Bearing augmentation (Lv3 Q1): the virtual robot is rotated by dpsi about the world vertical axis through the camera centre (its body
centre moves with it). The image is warped with H = K Rc(-dpsi) K^-1 (pure rotation, exact for any depth); labels x, b are recomputed
in the rotated virtual link1. Pixels outside the original view are filled with the same grey as the 360 conversion bands (114).
Teacher (V1): search_spin d4de2aa8 drive_to / grasp loop: vx = min(.06, .6*remain + .015), wz = clip(1.5*atan2(y, x), +-.12),
remain = x - stop_x, stop_x = .42 while x > .425 else .30, stopped (0, 0) when remain <= .005. Rotate-first phases are not labelled.
is_done = x <= .305 (0 positives in this data: reported as not evaluable, Lv3 Q2).
Grip (V4, item recognition): A table 8a361a05 joint value at (W + 10 mm); W = max horizontal width across the approach.
"""
import hashlib, json, math, os, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
OUT = REPO / 'artifacts/vla_v0'
SRC480 = REPO / 'artifacts/orbit_real_v1'
SRC360 = REPO / 'artifacts/orbit_real_v1_360'
INDEX = REPO / 'artifacts/orbit_train_v1_360/index_v1c_360.jsonl'
GRIP_TABLE = HERE / 'demo_nav_pick_test_20261207/pi/gripper_tip_table_v1.json'
TEACHER_SRC = HERE / 'demo_nav_pick_test_20261207/pi/search_spin.py'
TEACHER2_SRC = HERE / 'approach_r6.py'
PREREG_DRAFT = HERE / 'VLA_V0_PREREG_DRAFT_20261210.md'
MODEL, REV = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct', '4cde9d208e19519c36917aa170fffc7e381aa0ad'

# teacher constants (search_spin d4de2aa8: --vx 234, --grasp-x 241, --premeasure-x 262, loop 996/1035, stop 988/1027)
VX_MAX, WZ_MAX, K_V, V_OFF, K_W = .06, .12, .6, .015, 1.5
PREMEASURE_X, GRASP_X, STOP_TOL = .42, .30, .005
# teacher 2 (approach_r6 e302f7ab 37-56, 320-326), auxiliary report only
T2 = dict(max_vx=.08, max_wz=.20, base_front_x=.069, standoff=.10, bearing_tol=.10, link1_x=-.092)
OFF1 = .7563                                 # saved j1 offset (raw - offset = logical), AGENTS
J1_AXIS_X, L1_FROM_AXIS = -.080, .012        # base -> joint1 axis x; joint1 origin (.012, 0) from link1 (URDF)
DPSI_DEG = (-15., -7.5, 0., 7.5, 15., 22.5, 30.)
DPSI_ADDED = (22.5, 30.)                     # Lv3 F2: original b is on the + side, so widened only to + (asymmetric); basis = label distribution
MARGIN_PX = 40
GREY = (114, 114, 114)                       # orbit_convert_360 band grey
W360, H360, BAND_X = 640, 360, (80, 560)
FRONT_POSE = (0., -.273, 1.110, -.808)       # logical front pose (team export joints; joint5 = grip)
ITEM_WIDTH_MM = {('coke250', None): 52.5, ('pokeball_soda220_label', None): 52.8, ('pokeball_soda220_nolabel', None): 52.8,
                 ('chocoemong190_choco', 'standing'): 50., ('chocoemong190_matcha', 'standing'): 50.,
                 ('chocoemong190_choco', 'lying_wide'): 50., ('chocoemong190_matcha', 'lying_wide'): 50.,
                 ('chocoemong190_choco', 'lying_narrow'): 37., ('chocoemong190_matcha', 'lying_narrow'): 37.}
GRIP_MARGIN_MM = 10.
ALPHAS = (0.1, 1., 10., 100., 1000., 10000.)
PCA_K = 32
OUTPUTS = ('vx', 'wz', 'grip', 'done')
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()


# ---------------------------------------------------------------- pure geometry / labels (fake-tested)
def rot2(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s], [s, c]])


def virtual_link1(odom, j1_raw):
    """(link1 xy, heading) of the virtual front-pose robot for one orbit frame."""
    x, y, yaw = odom
    axis = np.array([x, y]) + J1_AXIS_X * np.array([math.cos(yaw), math.sin(yaw)])
    az = yaw + (j1_raw - OFF1)
    return axis - L1_FROM_AXIS * np.array([math.cos(az), math.sin(az)]), az


def rotate_about(l1, az, centre, dpsi):
    """Rotate the virtual robot by dpsi about the vertical axis through centre (camera centre)."""
    return np.asarray(centre) + rot2(dpsi) @ (np.asarray(l1) - centre), az + dpsi


def in_link1(p, l1, az):
    return rot2(-az) @ (np.asarray(p[:2]) - l1)


def teacher(x, y):
    """search_spin d4de2aa8 approach law (memoryless). Returns vx, wz, stopped, stop_x, unclipped (vx, wz)."""
    stop_x = PREMEASURE_X if x > PREMEASURE_X + STOP_TOL else GRASP_X
    remain = x - stop_x
    if remain <= STOP_TOL:
        return 0., 0., True, stop_x, (0., 0.)
    v_raw, w_raw = K_V * remain + V_OFF, K_W * math.atan2(y, x)
    return min(VX_MAX, v_raw), max(-WZ_MAX, min(WZ_MAX, w_raw)), False, stop_x, (v_raw, w_raw)


def teacher2(x, y):
    """approach_r6 e302f7ab 320-326 (auxiliary). x, y in link1; bearing from link1 equals approach_r6's bearing."""
    b = math.atan2(y, x)
    if abs(b) > T2['bearing_tol']:
        return 0., math.copysign(min(T2['max_wz'], 1.0 * abs(b)), b)
    rem = (x + T2['link1_x'] - T2['base_front_x']) - T2['standoff']
    return min(T2['max_vx'], max(.01, .5 * rem)), max(-T2['max_wz'], min(T2['max_wz'], .8 * b))


def is_done(x):
    return (x - GRASP_X) <= STOP_TOL          # same expression as the teacher's grasp-stage stop


def grip_table():
    return json.loads(GRIP_TABLE.read_text())['points']


def grip_from_mm(mm, P=None):
    P = P or grip_table()
    for (g0, w0), (g1, w1) in zip(P, P[1:]):
        if w0 <= mm <= w1:
            return g0 + (mm - w0) / (w1 - w0) * (g1 - g0)
    raise ValueError(f'{mm} mm outside A table')


def mm_from_grip(g, P=None):
    P = P or grip_table()
    g = min(max(g, P[0][0]), P[-1][0])
    for (g0, w0), (g1, w1) in zip(P, P[1:]):
        if g0 <= g <= g1:
            return w0 + (g - g0) / (g1 - g0) * (w1 - w0)
    return P[-1][1]


def item_width_mm(item, orientation):
    return ITEM_WIDTH_MM.get((item, orientation), ITEM_WIDTH_MM.get((item, None)))


def homography(K, R_cw, dpsi):
    """Image map for a camera rotated by dpsi about the world vertical axis through its centre: x' ~ K R_cw^T Rz(-dpsi) R_cw K^-1 x."""
    c, s = math.cos(-dpsi), math.sin(-dpsi)
    Rz = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.]])
    return K @ R_cw.T @ Rz @ R_cw @ np.linalg.inv(K)


def apply_h(H, uv):
    p = H @ np.array([uv[0], uv[1], 1.])
    return p[:2] / p[2]


def _edge_dist(quad, p):
    """Signed distance of p inside a convex quad (positive inside)."""
    q = np.asarray(quad)
    area = sum(q[i][0] * q[(i + 1) % 4][1] - q[(i + 1) % 4][0] * q[i][1] for i in range(4))
    sgn = 1. if area > 0 else -1.
    d = []
    for i in range(4):
        a, b = q[i], q[(i + 1) % 4]
        e = b - a
        d.append(sgn * (e[0] * (p[1] - a[1]) - e[1] * (p[0] - a[0])) / max(1e-9, math.hypot(*e)))
    return min(d)


def target_visible(H, uv, margin=MARGIN_PX):
    """Target centre after warping must be >= margin px inside both the frame and the warped content (outside the grey bands)."""
    t = apply_h(H, uv)
    frame = [(0, 0), (W360, 0), (W360, H360), (0, H360)]
    content = [apply_h(H, c) for c in [(BAND_X[0], 0), (BAND_X[1], 0), (BAND_X[1], H360), (BAND_X[0], H360)]]
    return bool(_edge_dist(frame, t) >= margin and _edge_dist(content, t) >= margin), t


def warp(im, H):
    """PIL warp of a 640x360 image with H (output -> input with H^-1), grey fill (Lv3: outside view treated like a band)."""
    from PIL import Image
    Hi = np.linalg.inv(H)
    Hi = Hi / Hi[2, 2]
    return im.transform((W360, H360), Image.PERSPECTIVE, tuple(Hi.flatten()[:8]), resample=Image.BILINEAR, fillcolor=GREY)


# ---------------------------------------------------------------- split
def lap_time(lap):
    return lap.rsplit('_', 1)[1]


def holdout_laps(rows):
    """Lv3 Q3: per item, the last captured lap."""
    by = {}
    for r in rows:
        by.setdefault(r['item'], set()).add(r['lap'])
    return sorted(max(v, key=lap_time) for v in by.values())


def index_rows():
    R = [json.loads(x) for x in INDEX.read_text().splitlines()]
    return [r for r in R if r['split'] != 'excluded' and r.get('review') == 'ok']


def role(r, hold):
    if r['lap'] in hold:
        return 'holdout'
    return {'train': 'train', 'val': 'val'}.get(r['split'])   # gap -> None (unused)


# ---------------------------------------------------------------- team export / shadow (V7, code + fake tests only)
def team_chunks(preds, n=10):
    """Team format: list of chunks of n frames; each frame {twist:{vx,wz}, joints5:[front pose j1..j4, grip], is_done}."""
    frames = [dict(twist=dict(vx=round(float(p['vx']), 4), wz=round(float(p['wz']), 4)),
                   joints5=[*FRONT_POSE, round(float(p['grip']), 5)], is_done=bool(p['done'])) for p in preds]
    return [frames[i:i + n] for i in range(0, len(frames), n)]


class ShadowRecorder:
    """Records V0 outputs next to the teacher. Never publishes: no /robot_task, no /cmd_vel (V7)."""
    publishes = False

    def __init__(self, path):
        self.path = Path(path)

    def record(self, t, pred, teacher_out=None):
        with self.path.open('a') as f:
            f.write(json.dumps(dict(t=t, vla=pred, teacher=teacher_out, published=False)) + '\n')


# ---------------------------------------------------------------- modes
def inputs():
    return dict(index=INDEX, grip_table=GRIP_TABLE, teacher=TEACHER_SRC, teacher2=TEACHER2_SRC, prereg_draft=PREREG_DRAFT)


def check_prereg():
    pr = json.loads((OUT / 'prereg.json').read_text())
    assert sha(Path(__file__)) == pr['code_sha256'], 'code changed after prereg'
    for k, p in inputs().items():
        assert sha(p) == pr['sha256'][k], f'{k} changed after prereg'
    return pr


def prereg():
    OUT.mkdir(parents=True, exist_ok=True)
    for n in ('prereg.json', 'labels.jsonl', 'tokens.npy', 'results.json'):
        if (OUT / n).exists():
            sys.exit(f'stop: {n} exists')
    R = index_rows()
    hold = holdout_laps(R)
    cnt = {}
    for r in R:
        k = role(r, hold)
        if k:
            cnt.setdefault(f"{r['item']}|{r['orientation']}", {}).setdefault(k, 0)
            cnt[f"{r['item']}|{r['orientation']}"][k] += 1
    pr = dict(version='vla_v0_v1', created=time.strftime('%Y-%m-%d %H:%M:%S'), code_sha256=sha(Path(__file__)),
              sha256={k: sha(p) for k, p in inputs().items()}, holdout_laps=hold, counts=cnt, dpsi_deg=DPSI_DEG,
              margin_px=MARGIN_PX, teacher=dict(vx_max=VX_MAX, wz_max=WZ_MAX, k_v=K_V, v_off=V_OFF, k_w=K_W,
                                                premeasure_x=PREMEASURE_X, grasp_x=GRASP_X, stop_tol=STOP_TOL),
              grip=dict(width_mm={f'{a}|{b}': v for (a, b), v in ITEM_WIDTH_MM.items()}, margin_mm=GRIP_MARGIN_MM),
              model=dict(name=MODEL, revision=REV, features='connector tokens 8x8x960 of the full warped 640x360 frame',
                         primary='PCA32 per token (fit on train rows) -> 2048 -> ridge', secondary='token mean 960 -> ridge',
                         alphas=ALPHAS, alpha_by='val rows (index angle blocks of training laps), per output, MSE'),
              metrics=['wz sign agreement (|teacher wz| >= .01)', '|dvx| |dwz| median p90', 'clip-before rate (vx>.06, |wz|>.12)',
                       'grip error mm (A table)', 'per item|orientation', 'dpsi=0 vs !=0', 'is_done: not evaluable (0 positives)'],
              baselines=['train mean constant', 'user box centre bearing (camera ray) -> wz law, vx = train mean'],
              primary='grid', secondary='mean', dpsi_added=DPSI_ADDED,
              dpsi_note='원래 b가 + 쪽이라 + 쪽으로만 넓힘(비대칭). 근거는 모델 결과가 아니라 라벨 분포(Lv3 F2).',
              limits=['37 mm 그리퍼 값은 학습(choco lying_narrow)에도 있다(초안 Q3 정정).',
                      'holdout coke250 lying·pokeball_soda220_label lying은 학습에 없는 품목×자세 조합(학습 회차는 세움뿐).',
                      'is_done 양성 0(x ≥ .425): 평가 불가.', '원주 거리 .43~.67 m뿐, 장애물·빈 바닥·다른 물품 장면 없음.',
                      '교사가 규칙이라 잘해도 "규칙 흉내"까지만 말할 수 있다.'],
              wording='offline teacher imitation only; not a real approach result (V6)')
    (OUT / 'prereg.json').write_text(json.dumps(pr, indent=1, ensure_ascii=False))
    print('prereg', sha(OUT / 'prereg.json')[:8], hold)


def _frames(run_lap):
    p = SRC480 / run_lap / 'frames.jsonl'
    return {f['i']: f for f in map(json.loads, p.read_text().splitlines())}


def _K360(run_lap):
    c = json.loads((SRC360 / run_lap / 'camera_info.json').read_text())
    return np.array(c['k'], float).reshape(3, 3)


def label_rows():
    R = index_rows()
    hold = holdout_laps(R)
    P = grip_table()
    out, cache = [], {}
    for r in R:
        rl = role(r, hold)
        if rl is None:
            continue
        run_lap = '/'.join(r['rgb'].split('/')[:2])
        if run_lap not in cache:
            cache[run_lap] = (_frames(run_lap), _K360(run_lap), json.loads((SRC480 / run_lap / 'summary.json').read_text()))
        F, K, S = cache[run_lap]
        f = F[r['i']]
        T = np.array(f['cam_to_odom'], float)
        tgt = np.array(f.get('target_odom') or S['target_odom'], float)
        l1, az = virtual_link1(f['odom'], f['joints'][0])
        w = item_width_mm(r['item'], r['orientation'])
        g = grip_from_mm(w + GRIP_MARGIN_MM, P)
        for dd in DPSI_DEG:
            d = math.radians(dd)
            l1d, azd = rotate_about(l1, az, T[:2, 3], d)
            x, y = in_link1(tgt, l1d, azd)
            H = homography(K, T[:3, :3], d)
            ok, t = target_visible(H, r['target_uv'])
            vx, wz, stopped, stop_x, raw = teacher(x, y)
            v2, w2 = teacher2(x, y)
            bu = (r['box_rev'][0] + r['box_rev'][2] / 2, r['box_rev'][1] + r['box_rev'][3] / 2)
            bt = apply_h(H, bu)
            ray = T[:3, :3] @ np.linalg.inv(K) @ np.array([bt[0], bt[1], 1.])
            heading_cam = math.atan2(ray[1], ray[0])
            out.append(dict(lap=r['lap'], i=r['i'], rgb=r['rgb'], item=r['item'], orientation=r['orientation'], role=rl,
                            dpsi_deg=dd, valid=ok, target_uv_warped=[round(float(t[0]), 1), round(float(t[1]), 1)],
                            x=round(float(x), 4), y=round(float(y), 4), b_deg=round(math.degrees(math.atan2(y, x)), 2),
                            vx=round(vx, 5), wz=round(wz, 5), stopped=stopped, stop_x=stop_x, vx_raw=round(raw[0], 5),
                            wz_raw=round(raw[1], 5), t2_vx=round(v2, 5), t2_wz=round(w2, 5), done=bool(is_done(x)),
                            grip=round(g, 5), width_mm=w, box_bearing_rad=round(math.remainder(heading_cam - azd, 2 * math.pi), 5),
                            H=[round(float(v), 8) for v in H.flatten()]))
    return out


def saturation_table(L):
    tab = {}
    for key in ('all', 'role', 'dpsi'):
        for l in L:
            if not l['valid']:
                continue
            k = key if key == 'all' else f"{key}={l['role'] if key == 'role' else l['dpsi_deg']}"
            d = tab.setdefault(k, dict(n=0, vx_at_max=0, wz_at_max=0, stopped=0, done=0))
            d['n'] += 1
            d['vx_at_max'] += int(l['vx'] >= VX_MAX - 1e-9)
            d['wz_at_max'] += int(abs(l['wz']) >= WZ_MAX - 1e-9)
            d['stopped'] += int(l['stopped'])
            d['done'] += int(l['done'])
    for d in tab.values():
        for k in ('vx_at_max', 'wz_at_max', 'stopped', 'done'):
            d[k + '_frac'] = round(d[k] / max(1, d['n']), 3)
    return tab


def labels():
    pr = check_prereg()
    if (OUT / 'labels.jsonl').exists():
        sys.exit('stop: labels exist')
    L = label_rows()
    (OUT / 'labels.jsonl').write_text(''.join(json.dumps(l) + '\n' for l in L))
    V = [l for l in L if l['valid']]
    xs = np.array([l['x'] for l in V])
    summ = dict(neg_wz_frac=round(float(np.mean([l['wz'] < 0 for l in V])), 3), prereg_sha256=sha(OUT / 'prereg.json'), labels_sha256=sha(OUT / 'labels.jsonl'), rows=len(L), valid=len(V),
                invalid_by_dpsi={str(d): sum(1 for l in L if l['dpsi_deg'] == d and not l['valid']) for d in DPSI_DEG},
                x_range=[round(float(xs.min()), 3), round(float(xs.max()), 3)],
                b_range_deg=[min(l['b_deg'] for l in V), max(l['b_deg'] for l in V)],
                done_positive=int(sum(l['done'] for l in V)), saturation=saturation_table(L),
                teacher_disagree_wz_gt_05=round(float(np.mean([abs(l['wz'] - l['t2_wz']) > .05 for l in V])), 3))
    (OUT / 'label_summary.json').write_text(json.dumps(summ, indent=1, ensure_ascii=False))
    print(json.dumps({k: summ[k] for k in ('rows', 'valid', 'invalid_by_dpsi', 'x_range', 'b_range_deg', 'done_positive')}))
    print(json.dumps(summ['saturation'], indent=0))


def extract():
    check_prereg()
    from PIL import Image
    import subprocess
    if (OUT / 'tokens.npy').exists():
        sys.exit('stop: tokens exist')
    q = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name', '--format=csv,noheader'],
                       capture_output=True, text=True, check=True).stdout.strip()
    if q:
        sys.exit(f'stop: GPU in use: {q}')
    L = [l for l in map(json.loads, (OUT / 'labels.jsonl').read_text().splitlines()) if l['valid']]
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from transformers import AutoProcessor, SmolVLMModel
    proc = AutoProcessor.from_pretrained(MODEL, revision=REV, local_files_only=True)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {'longest_edge': 512}
    model = SmolVLMModel.from_pretrained(MODEL, revision=REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    model.requires_grad_(False)
    T = np.lib.format.open_memmap(OUT / 'tokens.npy', 'w+', np.float16, (len(L), 64, 960))
    t0, B = time.monotonic(), 16
    for s in range(0, len(L), B):
        ims = [warp(Image.open(SRC360 / l['rgb']).convert('RGB'), np.array(l['H']).reshape(3, 3)) for l in L[s:s + B]]
        b = proc.image_processor(images=[[im] for im in ims], return_tensors='pt')
        with torch.inference_mode():
            o = model.get_image_features(pixel_values=b['pixel_values'].to('cuda', torch.float16),
                                         pixel_attention_mask=b['pixel_attention_mask'].to('cuda'))
        T[s:s + B] = o.pooler_output.reshape(len(ims), 64, 960).cpu().numpy()
        if s % 1600 == 0:
            print(f'{s}/{len(L)} {time.monotonic() - t0:.0f}s', flush=True)
    T.flush()
    (OUT / 'extract.json').write_text(json.dumps(dict(n=len(L), tokens_sha256=sha(OUT / 'tokens.npy'),
        keys_sha256=hashlib.sha256(''.join(f"{l['lap']}/{l['i']}/{l['dpsi_deg']}\n" for l in L).encode()).hexdigest(),
        seconds=round(time.monotonic() - t0), peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20)), indent=1))
    print('done', sha(OUT / 'tokens.npy')[:8])


# ---------------------------------------------------------------- fit / evaluate (holdout once)
def ridge_fit(X, Y, alpha):
    mu, sd = X.mean(0), X.std(0)
    sd = np.where(sd == 0, 1., sd)
    Z = (X - mu) / sd
    ym = Y.mean(0)
    W = np.linalg.solve(Z.T @ Z + alpha * np.eye(Z.shape[1]), Z.T @ (Y - ym))
    return dict(mu=mu, sd=sd, W=W, b=ym)


def ridge_pred(m, X):
    return ((X - m['mu']) / m['sd']) @ m['W'] + m['b']


def clip_out(P):
    Q = P.copy()
    Q[:, 0] = np.clip(Q[:, 0], 0., VX_MAX)
    Q[:, 1] = np.clip(Q[:, 1], -WZ_MAX, WZ_MAX)
    return Q


def metrics(Yt, Pr, Praw, grip_P=None):
    """Yt teacher (vx, wz, grip, done), Pr clipped predictions, Praw before clip."""
    out = dict(n=int(len(Yt)))
    if not len(Yt):
        return out
    dv, dw = np.abs(Pr[:, 0] - Yt[:, 0]), np.abs(Pr[:, 1] - Yt[:, 1])
    s = np.abs(Yt[:, 1]) >= .01
    out.update(wz_sign=round(float((np.sign(Pr[s, 1]) == np.sign(Yt[s, 1])).mean()), 3) if s.any() else None,
               dvx_med=round(float(np.median(dv)), 4), dvx_p90=round(float(np.percentile(dv, 90)), 4),
               dwz_med=round(float(np.median(dw)), 4), dwz_p90=round(float(np.percentile(dw, 90)), 4),
               over_limit_after_clip=int(((Pr[:, 0] > VX_MAX + 1e-9) | (np.abs(Pr[:, 1]) > WZ_MAX + 1e-9)).sum()),
               clip_before_rate=round(float(((Praw[:, 0] > VX_MAX) | (Praw[:, 0] < 0) | (np.abs(Praw[:, 1]) > WZ_MAX)).mean()), 3),
               done_eval='not evaluable (0 positives)' if not Yt[:, 3].any() else None)
    gm = np.array([mm_from_grip(g, grip_P) for g in Pr[:, 2]]) - np.array([mm_from_grip(g, grip_P) for g in Yt[:, 2]])
    out.update(grip_mm_abs_med=round(float(np.median(np.abs(gm))), 2), grip_mm_abs_p90=round(float(np.percentile(np.abs(gm), 90)), 2))
    return out


def _Y(L):
    return np.array([[l['vx'], l['wz'], l['grip'], float(l['done'])] for l in L])


def fit():
    pr = check_prereg()
    if (OUT / 'results.json').exists():
        sys.exit('stop: results.json exists (holdout once)')
    ex = json.loads((OUT / 'extract.json').read_text())
    assert sha(OUT / 'tokens.npy') == ex['tokens_sha256']
    L = [l for l in map(json.loads, (OUT / 'labels.jsonl').read_text().splitlines()) if l['valid']]
    T = np.load(OUT / 'tokens.npy', mmap_mode='r')
    role_ = np.array([l['role'] for l in L])
    tr, va, ho = role_ == 'train', role_ == 'val', role_ == 'holdout'
    Y = _Y(L)
    # PCA on training tokens (subsample rows for memory), applied per token
    rng = np.random.default_rng(0)
    idx = np.sort(rng.choice(np.where(tr)[0], size=min(3000, int(tr.sum())), replace=False))
    A = np.asarray(T[idx], np.float32).reshape(-1, 960)
    mu = A.mean(0)
    A -= mu
    ev, evec = np.linalg.eigh(A.T.astype(np.float64) @ A)          # covariance eigenvectors (same span as SVD, less memory)
    Pc = evec[:, np.argsort(ev)[::-1][:PCA_K]].astype(np.float32)
    del A
    def feats(mask, kind):
        rows = np.where(mask)[0]
        out = []
        for s in range(0, len(rows), 1000):
            t = np.asarray(T[rows[s:s + 1000]], np.float32)
            out.append(((t - mu) @ Pc).reshape(len(t), -1) if kind == 'grid' else t.mean(1))
        return np.vstack(out).astype(np.float64)
    res = dict(primary=pr['primary'], secondary=pr['secondary'], limits=pr['limits'], dpsi_note=pr['dpsi_note'],
               prereg_sha256=sha(OUT / 'prereg.json'), n=dict(train=int(tr.sum()), val=int(va.sum()), holdout=int(ho.sum())),
               wording=pr['wording'], features={})
    P = grip_table()
    preds = {}
    for kind in ('grid', 'mean'):
        Xtr, Xva, Xho = feats(tr, kind), feats(va, kind), feats(ho, kind)
        alpha, Pho_raw = {}, np.zeros((int(ho.sum()), 4))
        for j, nm in enumerate(OUTPUTS):
            best = None
            for a in ALPHAS:
                m = ridge_fit(Xtr, Y[tr][:, [j]], a)
                e = float(np.mean((ridge_pred(m, Xva)[:, 0] - Y[va][:, j]) ** 2))
                if best is None or e < best[1]:
                    best = (a, e)
            alpha[nm] = best[0]
            m = ridge_fit(np.vstack([Xtr, Xva]), np.r_[Y[tr][:, j], Y[va][:, j]][:, None], best[0])
            Pho_raw[:, j] = ridge_pred(m, Xho)[:, 0]
        Pho = clip_out(Pho_raw)
        Pho[:, 3] = Pho_raw[:, 3] >= .5
        preds[kind] = Pho
        Lh = [l for l in L if l['role'] == 'holdout']
        Yh = Y[ho]
        dps = np.array([l['dpsi_deg'] for l in Lh])
        grp = {'all': np.ones(len(Lh), bool), 'dpsi=0': dps == 0,
               'dpsi_approved_nonzero': (dps != 0) & ~np.isin(dps, DPSI_ADDED), 'dpsi_added_plus': np.isin(dps, DPSI_ADDED)}
        for k in sorted({f"{l['item']}|{l['orientation']}" for l in Lh}):
            grp[k] = np.array([f"{l['item']}|{l['orientation']}" == k for l in Lh])
        res['features'][kind] = dict(alpha=alpha, **{g: metrics(Yh[m], Pho[m], Pho_raw[m], P) for g, m in grp.items()})
    # baselines (same holdout rows)
    Lh = [l for l in L if l['role'] == 'holdout']
    Yh = Y[ho]
    const = np.tile(np.r_[Y[tr | va][:, :3].mean(0), 0.], (len(Lh), 1))
    box = const.copy()
    box[:, 1] = np.clip(K_W * np.array([l['box_bearing_rad'] for l in Lh]), -WZ_MAX, WZ_MAX)
    dps = np.array([l['dpsi_deg'] for l in Lh])
    gb = {'all': np.ones(len(Lh), bool), 'dpsi=0': dps == 0, 'dpsi_approved_nonzero': (dps != 0) & ~np.isin(dps, DPSI_ADDED),
          'dpsi_added_plus': np.isin(dps, DPSI_ADDED)}
    res['baselines'] = {nm: {g: metrics(Yh[m], clip_out(B)[m], B[m], P) for g, m in gb.items()}
                        for nm, B in (('const', const), ('box_bearing', box))}
    res['teacher_saturation_holdout'] = saturation_table(Lh)
    np.savez(OUT / 'holdout_preds.npz', keys=np.array([f"{l['lap']}/{l['i']}/{l['dpsi_deg']}" for l in Lh]), **preds, teacher=Yh)
    res['holdout_preds_sha256'] = sha(OUT / 'holdout_preds.npz')
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps({k: res['features'][k]['all'] for k in res['features']}, indent=1))
    print(json.dumps({k: v['all'] for k, v in res['baselines'].items()}, indent=1))


if __name__ == '__main__':
    {'prereg': prereg, 'labels': labels, 'extract': extract, 'fit': fit}[sys.argv[1]]()
