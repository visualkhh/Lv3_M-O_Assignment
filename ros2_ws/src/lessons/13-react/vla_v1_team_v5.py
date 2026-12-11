#!/usr/bin/env python3
"""VLA-V1-TEAM v5 (12-11 저녁). v4(vla_v1_team_v4.py dce93f4d, prereg 5b83ee2a)에서 자료 범위만 넓힘 — 오프라인 교사 모방 학습만, 로봇 명령 0.
  사용자 12-11: "내 로봇과 정책이 팀 정책으로 채택 … 캔 교사는 내가 하고 다른 두개는 다른 팀원이 하나씩", "세운 거 누운거", "학습계획 새로하고".
  ① 여러 로봇: 이 PC 자료(artifacts/auto_teach_data = 로봇 r23) + 팀원 자료 artifacts/auto_teach_data_team/<로봇>/(그 로봇 Pi의
     capture_profile.json에서 팔 영점 offsets를 읽어 그 로봇 관절만 그 값으로 논리각 변환. 파일이 없거나 틀리면 그 로봇 회차 전부 안 씀).
  ② 누운 물품: 회차의 approach_lying/(자동 교사 누운 집기 장면)도 읽음. 입력에 세움/누움 2칸 추가(397 → 399).
  ③ holdout: (로봇, 물품, 세움/누움) 칸마다 회차 시각 순 마지막 20 %(올림). 그 칸 회차가 1개면 holdout 없음(학습).
  ④ 보고: 판정은 v4와 같은 규칙(단계마다 전체 holdout 1회). 칸별(로봇·물품·세움/누움) step1 지표는 기술 통계만(판정 아님).
  그 밖의 상수·단계·라벨·기준선·지표·판정은 v4 그대로. v4 파일·폴더(artifacts/vla_v1_team_v4)는 손대지 않음(v4는 실행 안 하고 v5로 대체).

prereg: lessons/13-react/VLA_V1_TEAM_PREREG_v5_20261211.md (v4 문서 위 변경 ①~④).
VLA가 맡는 단계(MODE-SPLIT-01): search·bin_search(찾기 회전), approach(큰 접근, .42 m 다시 재기 자리까지), carry·drive(경로 따라가기).
계산이 맡는 precise·drop·팔 자세는 학습하지 않는다. VLA 출력은 바퀴 twist(vx, wz)와 phase_done뿐이고, 팀 형식의 joints5는
그 단계에서 계산이 잡은 팔 목표를 그대로 넣는다(팔을 새로 움직이지 않음).

모드(각 1회, 결과 파일이 있으면 거부). 출력 폴더 artifacts/vla_v1_team_v5(새 폴더). 입력은 읽기만.
    python3 lessons/13-react/vla_v1_team_v5.py status    # CPU: 지금 모인 자료 수 vs 최소 조건(파일 안 씀, holdout 안 정함)
    python3 lessons/13-react/vla_v1_team_v5.py prereg    # CPU: prereg.json(코드·문서 SHA, 상수, 규칙)
    python3 lessons/13-react/vla_v1_team_v5.py labels    # CPU: 회차 고정·holdout 회차 고정·labels.jsonl·frames.jsonl(깊이 요약)
    HF_HUB_OFFLINE=1 ~/IsaacLab/.venv/bin/python lessons/13-react/vla_v1_team_v5.py extract   # GPU 1회(다른 GPU 작업 없을 때만)
    ~/IsaacLab/.venv/bin/python lessons/13-react/vla_v1_team_v5.py fit   # CPU: 단계별 최소 조건을 채운 단계만 ridge, holdout 1회
각 명령은 systemd-run --user --scope -q -p MemoryMax=4G -- <명령> 으로 돌린다.
"""
import glob, hashlib, json, math, os, sys, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
OUT = REPO / 'artifacts/vla_v1_team_v5'
DATA = REPO / 'artifacts/auto_teach_data'          # 이 PC 로봇(OWN_ROBOT) 자료
TEAM_DATA = REPO / 'artifacts/auto_teach_data_team'  # v5 ①: 팀원 로봇 자료 <로봇>/<세션>/ep_*/ + <로봇>/capture_profile.json
OWN_ROBOT = 'r23'
PREREG_DOC = HERE / 'VLA_V1_TEAM_PREREG_v5_20261211.md'
BASE_V4 = HERE / 'VLA_V1_TEAM_PREREG_v4_20261211.md'   # v5 문서가 기대는 v4 본문(SHA 고정)
BASE_V3 = HERE / 'VLA_V1_TEAM_PREREG_v3_20261210.md'   # v4 문서가 기대는 v3 본문(SHA 고정)
MODE_SPLIT = HERE / 'MODE_SPLIT_DESIGN_20261210.md'
MODEL, REV = 'HuggingFaceTB/SmolVLM2-500M-Video-Instruct', '4cde9d208e19519c36917aa170fffc7e381aa0ad'

PHASES = ('search', 'approach', 'bin_search', 'carry', 'drive')      # VLA 단계(MODE-SPLIT §2). precise·drop은 계산
ODOM_LABEL_PHASES = ('search', 'bin_search')   # 교사가 짧게 돌고 멈춘 뒤 장을 남겨 cmd가 0 → 라벨은 다음 장까지 odom 차분
PATH_PHASES = ('carry', 'drive')                # 경로 정보 입력은 이 두 단계만(나머지 0, MODE-SPLIT §4)
ITEMS = ('coke250', 'pokeball_soda220_label', 'pokeball_soda220_nolabel', 'chocoemong190_choco', 'chocoemong190_matcha')
OFFSETS = (.7563, .0245, .6243, .0276)          # raw − offsets = 논리각(AGENTS, 영점 그대로)
HIST, CHUNK, PCA_K = 10, 5, 32
GRID_C, GRID_R = 8, 6                           # 깊이 요약 8열×6행 칸 중앙값(m)
GAP_MAX_S = 1.5        # 이웃 장 간격이 이보다 크면 그 앞 장은 이력에서 끊고 뒤 첫 장으로 채움(채움 칸 표시)
AGE_MAX_S = .5         # 컬러·깊이 나이 > .5 s 장은 행으로 안 씀(이력 채움에는 가까운 앞 장을 그대로 씀)
N_WP = 3               # 경로 입력: 다음 경유점 3개(로봇 기준 거리·방위) + 남은 길
PI_CAP = (.16, .40)    # Pi pi_exec_cont b3a135a2 twist 상한(SPEED-X2)
MIN_EP, MIN_HOLD = 20, 4
SUCCESS_ONLY = True    # v4 ①: 잡기 성공 회차만(episode.json success true)
ORIENTS = ('standing', 'lying')   # v5 ②
SUBDIRS = {'approach': 'standing', 'approach_lying': 'lying'}   # 회차 안 장면 폴더 → 세움/누움
HOLD_MIN_N = 2         # v5 ③: holdout 칸 회차가 이보다 적으면 holdout 없음
HOLD_FRAC = .2
ALPHAS = (0.1, 1., 10., 100., 1000., 10000.)
CV_FOLDS = 5
BETTER = .10           # 기준선 중 나은 쪽보다 10 % 이상 좋아야 "낫다"
B2_ALPHA = 1.
WZ_SIGN_MIN = .02
SPEEDX2_CUTOFF = '20261210T2033'   # SPEED-X2 Pi 설치(install_speed_x2_to_pi.sh 20:33) 전 회차는 speed 1.0
FRONT_HALF_DEG, NEAR_M = 20, .30   # 안전 참고 지표(판정에 안 씀)
GREY = (114, 114, 114)
sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()


# ---------------------------------------------------------------- 순수 함수(가짜 시험)
def logical_joints(js, offsets=OFFSETS):
    """joint_states(raw) → [j1..j4 논리각, gripper_left]. 없으면 None. v5 ①: 로봇마다 offsets."""
    try:
        raw = [js['joint1'], js['joint2'], js['joint3'], js['joint4']]
        return [round(r - o, 5) for r, o in zip(raw, offsets)] + [float(js['gripper_left_joint'])]
    except (KeyError, TypeError):
        return None


def episode_speed(ep, argv):
    """교사 속도 배율. episode.json speed → argv --speed → 회차가 SPEED-X2 설치 전이면 1.0 → 모름(None, 회차 안 씀)."""
    if ep.get('speed') is not None:
        return float(ep['speed'])
    argv = list(argv or [])
    if '--speed' in argv and argv.index('--speed') + 1 < len(argv):
        return float(argv[argv.index('--speed') + 1])
    run = str(ep.get('run') or '')
    if run and run < SPEEDX2_CUTOFF:
        return 1.0
    return None


def odom_twist(f0, f1):
    """f0→f1 실제 움직임(odom 차분): (vx 앞 방향, wz). 시간이 거꾸로면 None."""
    dt = f1['t'] - f0['t']
    if dt <= 1e-3:
        return None
    (x0, y0, a0), (x1, y1, a1) = f0['odom'], f1['odom']
    vx = ((x1 - x0) * math.cos(a0) + (y1 - y0) * math.sin(a0)) / dt
    return vx, math.remainder(a1 - a0, 2 * math.pi) / dt


def in_robot(p, odom):
    """odom 좌표 점 → 로봇 기준 (거리, 방위 rad, 왼쪽 +)."""
    x, y, a = odom
    dx, dy = p[0] - x, p[1] - y
    lx, ly = dx * math.cos(a) + dy * math.sin(a), -dx * math.sin(a) + dy * math.cos(a)
    return math.hypot(lx, ly), math.atan2(ly, lx)


def path_feats(frame, phase, route=None):
    """경로 입력 13칸 = 경유점 3개 × (있음, 거리, sin 방위, cos 방위) + 남은 길(m).
    경유점: 단계 기록의 route_odom(있으면, 지금 경유점 번호부터 3개) — 없으면 teacher.goal_odom 하나(지금 기록 형식).
    PATH_PHASES 밖이거나 odom이 없으면 0."""
    v = [0.] * (4 * N_WP + 1)
    if phase not in PATH_PHASES or not frame.get('odom'):
        return v
    t = frame.get('teacher') or {}
    wps = []
    if route and t.get('wp') is not None:
        wps = [tuple(p) for p in route[int(t['wp']):int(t['wp']) + N_WP]]
    elif t.get('goal_odom'):
        wps = [tuple(t['goal_odom'])]
    for k, p in enumerate(wps[:N_WP]):
        d, b = in_robot(p, frame['odom'])
        v[4 * k:4 * k + 4] = [1., d, math.sin(b), math.cos(b)]
    if t.get('rest_m') is not None:
        v[-1] = float(t['rest_m'])
    return v


def label_twist(frames, i, phase, end_i):
    """한 장의 라벨 (vx, wz). ODOM_LABEL_PHASES: 다음 장(같은 단계 안)까지 odom 차분, 단계 끝 장이면 0.
    나머지: 기록 cmd(search_spin이 0.5 s 넘은 명령을 이미 0으로 적음)."""
    f = frames[i]
    if phase in ODOM_LABEL_PHASES:
        if i >= end_i or i + 1 >= len(frames) or frames[i + 1].get('phase') != phase:
            return 0., 0.
        tw = odom_twist(f, frames[i + 1])
        return (0., 0.) if tw is None else tw
    c = f.get('cmd') or {}
    return float(c.get('vx') or 0.), float(c.get('wz') or 0.)


def chunk_labels(frames, i, phase, end_i):
    """청크 N=5: 장 i..i+4의 (vx, wz, done). 단계 끝을 넘으면 (0, 0, True)(성공 단계만 행으로 씀)."""
    out = []
    for k in range(CHUNK):
        j = i + k
        if j <= end_i and j < len(frames) and frames[j].get('phase') == phase:
            vx, wz = label_twist(frames, j, phase, end_i)
            out.append((vx, wz, bool(frames[j].get('phase_done'))))
        else:
            out.append((0., 0., True))
    return out


def history(frames, i, has_files=lambda j: True):
    """이력 10장(오래된 것 → i). 간격 > GAP_MAX_S이거나 회차 시작이거나 앞 장 파일이 없으면 거기서 끊고,
    남은 앞 칸을 끊긴 뒤 첫 장으로 채움. 반환 (장 번호 10개, 채운 칸 수)."""
    idx = [i]
    j = i
    while len(idx) < HIST and j > 0 and frames[j]['t'] - frames[j - 1]['t'] <= GAP_MAX_S and has_files(j - 1):
        j -= 1
        idx.append(j)
    pad = HIST - len(idx)
    idx = idx[::-1]
    return [idx[0]] * pad + idx, pad


def has_files(fr, ep_dir):
    n = f"{int(fr['i']):06d}"
    return (ep_dir / 'frames' / f'{n}.jpg').exists() and (ep_dir / 'frames' / f'{n}_depth.png').exists()


def frame_ok(fr, ep_dir):
    a = fr.get('age_s') or {}
    if a.get('color') is None or a.get('depth') is None or a['color'] > AGE_MAX_S or a['depth'] > AGE_MAX_S:
        return False
    return has_files(fr, ep_dir)


def holdout_eps(eps):
    """eps: [(key, 칸, run)] — v5 ③ 칸(로봇|물품|세움/누움)별 회차 시각 순 마지막 20 %(올림). 칸 회차 < HOLD_MIN_N이면 0."""
    hold = []
    for it in sorted({e[1] for e in eps}):
        E = sorted([e for e in eps if e[1] == it], key=lambda e: (e[2], e[0]))
        n = math.ceil(HOLD_FRAC * len(E)) if len(E) >= HOLD_MIN_N else 0
        hold += [e[0] for e in E[len(E) - n:]] if n else []
    return sorted(hold)


def choose_group(counts):
    """counts {(teacher_kind, speed): 끝까지 간 회차 수} → 학습할 묶음 하나. 회차 수 최대, 같으면 nav2_rpp 먼저, 그다음 speed 큰 쪽."""
    if not counts:
        return None
    return max(counts, key=lambda g: (counts[g], g[0] == 'nav2_rpp', g[1]))


def depth_grid(d_mm):
    """깊이(mm, 0=무효) → 8×6 칸 유효 값 중앙값(m), 칸에 유효 값 없으면 0. 행 우선 48칸."""
    H, W = d_mm.shape
    out = []
    for r in range(GRID_R):
        for c in range(GRID_C):
            cell = d_mm[r * H // GRID_R:(r + 1) * H // GRID_R, c * W // GRID_C:(c + 1) * W // GRID_C]
            v = cell[cell > 0]
            out.append(round(float(np.median(v)) / 1000., 4) if v.size else 0.)
    return out


def to360(im):
    """640×480 → BOX .75 축소를 회색 640×360의 x 80에 붙임(orbit_convert_360 규칙). 640×360은 그대로. 그 밖은 거부."""
    from PIL import Image
    if im.size == (640, 360):
        return im
    if im.size != (640, 480):
        raise ValueError(f'size {im.size}')
    c = Image.new('RGB', (640, 360), GREY)
    c.paste(im.resize((480, 360), Image.BOX), (80, 0))
    return c


def front_min(scan72):
    """라이다 앞 ±20° 최소 거리(칸 0..3, 68..71). 값 없으면 None."""
    if not scan72:
        return None
    k = FRONT_HALF_DEG // 5
    v = [x for x in list(scan72[:k]) + list(scan72[72 - k:]) if x is not None]
    return min(v) if v else None


def clip_caps(labels_abs_max):
    """단계 자르기 = min(학습 라벨 |최대|, Pi 상한)."""
    return min(labels_abs_max[0], PI_CAP[0]), min(labels_abs_max[1], PI_CAP[1])


def ridge_fit(X, Y, alpha):
    mu, sd = X.mean(0), X.std(0)
    sd = np.where(sd == 0, 1., sd)
    Z = (X - mu) / sd
    ym = Y.mean(0)
    W = np.linalg.solve(Z.T @ Z + alpha * np.eye(Z.shape[1]), Z.T @ (Y - ym))
    return dict(mu=mu, sd=sd, W=W, b=ym)


def ridge_pred(m, X):
    return ((X - m['mu']) / m['sd']) @ m['W'] + m['b']


def group_folds(groups, k):
    """회차(묶음) 단위 k겹. groups: 행별 회차 키."""
    u = sorted(set(groups))
    k = max(2, min(k, len(u)))
    return [np.isin(groups, u[f::k]) for f in range(k)]


def cv_alpha(X, y, groups):
    best = None
    for a in ALPHAS:
        e = 0.
        for va in group_folds(groups, CV_FOLDS):
            m = ridge_fit(X[~va], y[~va, None], a)
            e += float(np.sum((ridge_pred(m, X[va])[:, 0] - y[va]) ** 2))
        if best is None or e < best[1]:
            best = (a, e)
    return best[0]


def done_eval(seq):
    """seq: [(회차키, 장 번호, 예측 done, 실제 끝 장)] → |첫 예측 − 실제 끝| ≤ 1 비율, 일찍(< −1), 끝내 안 냄."""
    by = {}
    for key, i, p, end in seq:
        by.setdefault(key, []).append((i, p, end))
    n = within = early = never = 0
    for key, L in by.items():
        L.sort()
        n += 1
        first = next((i for i, p, _ in L if p), None)
        end = L[0][2]
        if first is None:
            never += 1
        elif abs(first - end) <= 1:
            within += 1
        elif first < end - 1:
            early += 1
    return dict(n_ep=n, within1=round(within / n, 3) if n else None, early=early, never=never)


def twist_metrics(Yt, P):
    """Yt, P: (n, 2) vx, wz. vx MAE, |Δwz| p90, wz 부호 일치(|교사 wz| > .02)."""
    if not len(Yt):
        return dict(n=0)
    s = np.abs(Yt[:, 1]) > WZ_SIGN_MIN
    return dict(n=int(len(Yt)), vx_mae=round(float(np.mean(np.abs(P[:, 0] - Yt[:, 0]))), 4),
                dwz_p90=round(float(np.percentile(np.abs(P[:, 1] - Yt[:, 1]), 90)), 4),
                wz_sign=round(float(np.mean(np.sign(P[s, 1]) == np.sign(Yt[s, 1]))), 3) if s.any() else None,
                n_sign=int(s.sum()))


def better(model, base, lower_is_better):
    """기준선 중 나은 쪽보다 10 % 이상 좋은가. 비율 지표는 '틀린 비율'로 바꿔 비교."""
    if model is None or base is None:
        return None
    if model == base:          # v4 ②: 동률은 '같음'(v3는 1.0/1.0·0/0 MAE에서 거짓 true)
        return False
    if lower_is_better:
        return model <= (1 - BETTER) * base
    return (1 - model) <= (1 - BETTER) * (1 - base)


def team_chunk_json(pred_chunk, joints5, meta):
    """팀 형식: {meta, chunk:[{twist{vx,wz}, joints5, is_done}×N]}. joints5는 계산이 잡은 그 단계 팔 목표(VLA가 바꾸지 않음)."""
    return dict(meta=dict(meta, interval_s=1. / 2., interval_note='자료 2 Hz(팀 .1 s와 다름)', pi_camera_present=False,
                          joints5_source='계산(그 단계 팔 목표) — VLA 출력 아님'),
                chunk=[dict(twist=dict(vx=round(float(v), 4), wz=round(float(w), 4)),
                            joints5=[round(float(j), 5) for j in joints5], is_done=bool(d)) for v, w, d in pred_chunk])


class ShadowRecorder:
    """그림자 기록기: VLA 예측을 교사 옆에 적기만 한다. 발행 0(/robot_task·/cmd_vel 없음, rclpy 안 씀)."""
    publishes = False

    def __init__(self, path):
        self.path = Path(path)

    def record(self, t, phase, pred_chunk, teacher_twist=None, joints5=None):
        row = dict(t=t, phase=phase, vla=team_chunk_json(pred_chunk, joints5 or [0.] * 5, dict(phase=phase)),
                   teacher=teacher_twist, published=False)
        with self.path.open('a') as f:
            f.write(json.dumps(row, ensure_ascii=False) + '\n')


# ---------------------------------------------------------------- 자료 읽기
def zero_measured(d):
    """Lv3 V5-01 Q3: 팀원 로봇 폴더 zero_check.json = {"measured_on_this_robot": true, "date": "YYYY-MM-DD"}이면 참."""
    try:
        z = json.loads((Path(d) / 'zero_check.json').read_text())
        return z.get('measured_on_this_robot') is True and bool(time.strptime(str(z.get('date')), '%Y-%m-%d'))
    except (OSError, ValueError, AttributeError):
        return False


def _offsets_ok(o):
    return isinstance(o, list) and len(o) == 4 and all(isinstance(x, (int, float)) and not isinstance(x, bool)
                                                       and math.isfinite(x) and abs(x) < 2 * math.pi for x in o)


def team_offsets(d):
    """팀원 로봇 폴더의 영점 (offsets 또는 None, 사유).
    원본 = Pi ~/arm_poses.json({_j1_front, _offsets[3]}) — launch·search_spin·smooth가 실제로 읽는 파일.
    capture_profile.json offsets는 그것으로 만든 사본(저장소 스냅숏은 로봇 23 값)이라 arm_poses.json이 없을 때만 씀.
    둘 다 있는데 다르면 어느 쪽이 맞는지 모르므로 안 씀."""
    ap, cp = None, None
    if (d / 'arm_poses.json').exists():
        try:
            a = json.loads((d / 'arm_poses.json').read_text())
            o = [a.get('_j1_front'), *(a.get('_offsets') or [])]
        except (OSError, ValueError, AttributeError, TypeError) as e:
            return None, f'arm_poses.json 읽기 실패: {type(e).__name__}'
        if not _offsets_ok(o):
            return None, f'arm_poses.json _j1_front·_offsets 형식 틀림: {o!r}'
        ap = tuple(float(x) for x in o)
    if (d / 'capture_profile.json').exists():
        try:
            o = json.loads((d / 'capture_profile.json').read_text()).get('offsets')
        except (OSError, ValueError, AttributeError) as e:
            return None, f'capture_profile.json 읽기 실패: {type(e).__name__}'
        if not _offsets_ok(o):
            return None, f'capture_profile.json offsets 형식 틀림: {o!r}'
        cp = tuple(float(x) for x in o)
    if ap is None and cp is None:
        return None, 'arm_poses.json·capture_profile.json 둘 다 없음'
    if ap is not None and cp is not None and max(abs(x - y) for x, y in zip(ap, cp)) > 1e-9:
        return None, f'arm_poses.json {ap}와 capture_profile.json {cp} 영점이 다름 — 어느 쪽이 맞는지 모름'
    return (ap if ap is not None else cp), None


def robot_roots(data=None, team=None):
    """v5 ①: [(로봇, 자료 폴더, offsets 또는 None, 사유)]. 이 PC = OWN_ROBOT·OFFSETS. 팀원 = TEAM_DATA/<로봇>/arm_poses.json(없으면 capture_profile.json)."""
    out = [(OWN_ROBOT, Path(data or DATA), tuple(OFFSETS), None)]
    team = Path(team or TEAM_DATA)
    for d in sorted(p for p in team.glob('*') if p.is_dir()) if team.exists() else []:
        off, why = None, None
        if d.name == OWN_ROBOT:
            why = f'로봇 이름 {OWN_ROBOT}는 이 PC 로봇 — 팀원 폴더 이름으로 못 씀'
        else:
            off, why = team_offsets(d)
            if off is not None and off == tuple(OFFSETS) and not zero_measured(d):   # Lv3 V5-01 Q3
                off, why = None, f'영점이 {OWN_ROBOT}와 같고 zero_check.json(직접 쟀음·날짜) 없음'
        out.append((d.name, d, off, why))
    return out


def load_episodes(data=None, team=None):
    """approach/·approach_lying/ episode.json(teach_v 2)이 있는 회차. 반환 [dict(key, dir, ep, frames, argv, robot, offsets, orient)], 안 쓰는 회차 사유 표.
    키 = <로봇>/<세션>/<ep>/<세움|누움>."""
    eps, skipped = [], {}
    for robot, root, off, why in robot_roots(data, team):
        for p in sorted(glob.glob(str(root / '*' / 'ep_*' / 'approach*' / 'episode.json'))):
            d = Path(p).parent
            if d.name not in SUBDIRS:
                continue
            orient = SUBDIRS[d.name]
            key = f'{robot}/{d.parents[1].name}/{d.parent.name}/{orient}'
            if off is None:
                skipped[key] = why
                continue
            ep = json.loads(Path(p).read_text())
            if ep.get('teach_v') != 2:
                skipped[key] = f"teach_v {ep.get('teach_v')}"
                continue
            if (ep.get('orientation') or orient) != orient:
                skipped[key] = f"orientation {ep.get('orientation')} ≠ 폴더 {d.name}"
                continue
            if ep.get('item') not in ITEMS:
                skipped[key] = f"item {ep.get('item')} 모름"
                continue
            if SUCCESS_ONLY and ep.get('success') is not True:      # v4 ①
                skipped[key] = 'success not true'
                continue
            argv = None
            for rp in [d.parent / 'report.json'] + sorted(d.parent.glob('reports/pick_*.json')):
                if rp.exists():
                    argv = json.loads(rp.read_text()).get('argv')
                    if argv and '--approach-frames' in argv and str(argv[argv.index('--approach-frames') + 1]).rstrip('/').endswith(d.name):
                        break
            frames = [json.loads(x) for x in (d / 'frames.jsonl').read_text().splitlines() if x.strip()]
            eps.append(dict(key=key, dir=d, ep=ep, frames=frames, argv=argv, robot=robot, offsets=off, orient=orient))
    return eps, skipped


def stratum(E):
    """v5 ③ holdout·보고 칸."""
    return f"{E['robot']}|{E['ep'].get('item')}|{E['orient']}"


def phase_units(E):
    """한 회차의 VLA 단계 표: [dict(phase, ok, start_i, end_i, n, teacher_kind, route, why)]."""
    out = []
    for ph in E['ep'].get('phases') or []:
        if ph.get('phase') not in PHASES:
            continue
        n = sum(1 for f in E['frames'][ph['start_i']:ph['end_i'] + 1] if f.get('phase') == ph['phase'])
        kind = ph.get('teacher_kind') or ('search_spin_retrace' if ph['phase'] == 'carry' else
                                          'search_spin' if ph['phase'] != 'drive' else 'unknown')
        out.append(dict(phase=ph['phase'], ok=bool(ph.get('ok')) and not ph.get('open'), start_i=ph['start_i'], end_i=ph['end_i'],
                        n=n, teacher_kind=kind, route=ph.get('route_odom'), why=ph.get('why')))
    return out


def census(eps):
    """단계·(교사 종류, 속도)별: 끝까지 간 회차(장 ≥ 2), 짧아서 뺀 회차, 실패 회차, 속도 모름."""
    C = {p: dict(ok={}, short=0, failed=0, speed_unknown=0) for p in PHASES}
    for E in eps:
        spd = episode_speed(E['ep'], E['argv'])
        for u in phase_units(E):
            c = C[u['phase']]
            if not u['ok']:
                c['failed'] += 1
            elif u['n'] < 2:
                c['short'] += 1
            elif spd is None:
                c['speed_unknown'] += 1
            else:
                g = f"{u['teacher_kind']}|{spd:g}"
                c['ok'][g] = c['ok'].get(g, 0) + 1
    return C


# ---------------------------------------------------------------- 모드
def inputs():
    return dict(prereg_doc=PREREG_DOC, prereg_v4_doc=BASE_V4, prereg_v3_doc=BASE_V3, mode_split=MODE_SPLIT)


def constants():
    return dict(phases=PHASES, odom_label_phases=ODOM_LABEL_PHASES, path_phases=PATH_PHASES, items=ITEMS, offsets=OFFSETS,
                hist=HIST, chunk=CHUNK, pca_k=PCA_K, grid=[GRID_C, GRID_R], gap_max_s=GAP_MAX_S, age_max_s=AGE_MAX_S, n_wp=N_WP,
                pi_cap=PI_CAP, min_ep=MIN_EP, min_hold=MIN_HOLD, hold_frac=HOLD_FRAC, alphas=ALPHAS, cv_folds=CV_FOLDS,
                better=BETTER, b2_alpha=B2_ALPHA, wz_sign_min=WZ_SIGN_MIN, speedx2_cutoff=SPEEDX2_CUTOFF,
                front_half_deg=FRONT_HALF_DEG, near_m=NEAR_M, model=MODEL, revision=REV,
                success_only=SUCCESS_ONLY, better_tie='false', base_v3_code_sha256='53dff02291e4c2e90bdee33f76128cd8429d9c78f54f0e88ab35f8d7d5786365',
                base_v4_code_sha256='dce93f4dd8f16a16460b37391e496c23265d33dffe7aa5a853712b2ac66b2c6b', own_robot=OWN_ROBOT,
                team_data='artifacts/auto_teach_data_team/<로봇>/(capture_profile.json offsets)', orients=ORIENTS, subdirs=SUBDIRS,
                hold_stratum='robot|item|orientation', hold_min_n=HOLD_MIN_N, n_input=399,
                same_zero_rule='팀원 offsets == r23이면 zero_check.json(measured_on_this_robot true·date) 있을 때만 씀',
                zero_source='arm_poses.json(_j1_front+_offsets) 우선, 없으면 capture_profile.json offsets, 둘이 다르면 안 씀')


def check_prereg():
    pr = json.loads((OUT / 'prereg.json').read_text())
    assert sha(Path(__file__)) == pr['code_sha256'], 'code changed after prereg'
    for k, p in inputs().items():
        assert sha(p) == pr['sha256'][k], f'{k} changed after prereg'
    return pr


def status():
    eps, skipped = load_episodes()
    C = census(eps)
    st = {}
    for E in eps:
        st[stratum(E)] = st.get(stratum(E), 0) + 1
    roots = [dict(robot=r, root=str(p), offsets=o, why=w) for r, p, o, w in robot_roots()]
    print(json.dumps(dict(episodes=len(eps), strata=st, robots=roots, skipped=skipped,
                          need=f'단계별 같은 묶음 끝까지 간 회차 ≥ {MIN_EP}, holdout ≥ {MIN_HOLD}', phases=C), indent=1, ensure_ascii=False))


# 12-11 저녁 Lv3 VLA-V5-ZERO-SRC-01 Q1: 결과 전(labels 0회) 재고정. 옛 판은 OUT/prereg_8ae3e64e_superseded.json으로 보관.
SUPERSEDES = dict(prereg_sha256='8ae3e64e', file='prereg_8ae3e64e_superseded.json',
                  why='영점 원본 파일 정정: capture_profile.json → arm_poses.json(Pi가 실제로 읽는 영점), labels 전 변경')


def prereg():
    OUT.mkdir(parents=True, exist_ok=True)
    for n in ('prereg.json', 'labels.jsonl', 'feats.npy', 'results.json'):
        if (OUT / n).exists():
            sys.exit(f'stop: {n} exists')
    pr = dict(version='vla_v1_team_v5', created=time.strftime('%Y-%m-%d %H:%M:%S'), code_sha256=sha(Path(__file__)),
              sha256={k: sha(p) for k, p in inputs().items()}, constants=constants(),
              wording="offline teacher (search_spin 계산) imitation only; not a real VLA driving result",
              supersedes=SUPERSEDES)
    (OUT / 'prereg.json').write_text(json.dumps(pr, indent=1, ensure_ascii=False))
    print('prereg', sha(OUT / 'prereg.json')[:8])


def labels():
    """회차·holdout 고정(1회), 행 라벨·이력·청크·경로 입력, 장별 깊이 요약."""
    from PIL import Image
    check_prereg()
    if (OUT / 'labels.jsonl').exists():
        sys.exit('stop: labels exist')
    eps, skipped = load_episodes()
    C = census(eps)
    usable = [(E['key'], stratum(E), str(E['ep'].get('run'))) for E in eps
              if any(u['ok'] and u['n'] >= 2 for u in phase_units(E)) and episode_speed(E['ep'], E['argv']) is not None]
    hold = holdout_eps(usable)
    rows, fr_tab, need = [], {}, set()
    for E in eps:
        spd = episode_speed(E['ep'], E['argv'])
        if spd is None or E['key'] not in {u[0] for u in usable}:
            continue
        F = E['frames']
        item = E['ep'].get('item')
        for u in phase_units(E):
            if not (u['ok'] and u['n'] >= 2):
                continue
            for i in range(u['start_i'], u['end_i'] + 1):
                f = F[i]
                if f.get('phase') != u['phase'] or not frame_ok(f, E['dir']):
                    continue
                hidx, pad = history(F, i, lambda j: has_files(F[j], E['dir']))
                ch = chunk_labels(F, i, u['phase'], u['end_i'])
                odom_tw = odom_twist(f, F[i + 1]) if i + 1 < len(F) else None
                t = f.get('teacher') or {}
                tb = None if t.get('goal_odom') is None or not f.get('odom') else in_robot(t['goal_odom'], f['odom'])
                rows.append(dict(ep=E['key'], item=item, robot=E['robot'], orient=E['orient'], stratum=stratum(E), phase=u['phase'], group=f"{u['teacher_kind']}|{spd:g}", i=i, end_i=u['end_i'],
                                 role='holdout' if E['key'] in hold else 'train', hist=hidx, pad=pad, chunk=ch,
                                 path=path_feats(f, u['phase'], u['route']),
                                 joints=logical_joints(f.get('joints'), E['offsets']), item_onehot=[float(item == x) for x in ITEMS],
                                 orient_onehot=[float(E['orient'] == x) for x in ORIENTS],
                                 phase_onehot=[float(u['phase'] == x) for x in PHASES],
                                 b2=[0. if tb is None else tb[1], 0. if tb is None else tb[0],
                                     float(t.get('rest_m') or 0.), float(tb is not None)],
                                 odom_twist=None if odom_tw is None else [round(odom_tw[0], 4), round(odom_tw[1], 4)],
                                 front_min=front_min(f.get('scan72')), done=bool(f.get('phase_done'))))
                need.update(f"{E['key']}/{j}" for j in hidx)
        for j, f in enumerate(F):
            k = f"{E['key']}/{j}"
            if k in need and k not in fr_tab:
                n = f"{int(f['i']):06d}"
                d = np.asarray(Image.open(E['dir'] / 'frames' / f'{n}_depth.png'))
                with Image.open(E['dir'] / 'frames' / f'{n}.jpg') as im:
                    size = list(im.size)
                fr_tab[k] = dict(key=k, rgb=str((E['dir'] / 'frames' / f'{n}.jpg').relative_to(REPO)), size=size,
                                 depth48=depth_grid(d))
    with (OUT / 'labels.jsonl').open('w') as fo:
        for r in rows:
            fo.write(json.dumps(r, ensure_ascii=False) + '\n')
    with (OUT / 'frames.jsonl').open('w') as fo:
        for k in sorted(fr_tab):
            fo.write(json.dumps(fr_tab[k], ensure_ascii=False) + '\n')
    summ = dict(census=C, skipped=skipped, holdout_eps=hold,
                robots=[dict(robot=r, offsets=o, why=w, offsets_same_as_own=(o == tuple(OFFSETS)) if o else None) for r, _, o, w in robot_roots()],
                strata={k: sum(1 for x in usable if x[1] == k) for k in sorted({x[1] for x in usable})}, n_rows=len(rows), n_frames=len(fr_tab),
                labels_sha256=sha(OUT / 'labels.jsonl'), frames_sha256=sha(OUT / 'frames.jsonl'),
                cmd_vs_odom=_cmd_vs_odom(rows))
    (OUT / 'label_summary.json').write_text(json.dumps(summ, indent=1, ensure_ascii=False))
    print(json.dumps(dict(n_rows=len(rows), n_frames=len(fr_tab), holdout=hold), ensure_ascii=False))


def _cmd_vs_odom(rows):
    """단계별 라벨 1단계 vs odom 차분 중앙값 차(보고용, 라벨 정의 점검)."""
    out = {}
    for p in PHASES:
        R = [r for r in rows if r['phase'] == p and r['odom_twist'] is not None]
        if R:
            out[p] = dict(n=len(R), dvx_med=round(float(np.median([abs(r['chunk'][0][0] - r['odom_twist'][0]) for r in R])), 4),
                          dwz_med=round(float(np.median([abs(r['chunk'][0][1] - r['odom_twist'][1]) for r in R])), 4))
    return out


def gpu_busy():
    import subprocess
    q = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name', '--format=csv,noheader'],
                       capture_output=True, text=True, check=True).stdout.strip().splitlines()
    return [x for x in q if x.strip() and 'rustdesk' not in x]     # 원격 화면(rustdesk)은 계산 아님


def extract():
    check_prereg()
    if (OUT / 'feats.npy').exists():
        sys.exit('stop: feats exist')
    busy = gpu_busy()
    if busy:
        sys.exit(f'stop: GPU in use: {busy}')
    from PIL import Image
    FR = [json.loads(x) for x in (OUT / 'frames.jsonl').read_text().splitlines()]
    os.environ.update(HF_HUB_OFFLINE='1', TRANSFORMERS_OFFLINE='1')
    import torch
    from transformers import AutoProcessor, SmolVLMModel
    proc = AutoProcessor.from_pretrained(MODEL, revision=REV, local_files_only=True)
    proc.image_processor.do_image_splitting = False
    proc.image_processor.size = {'longest_edge': 512}
    model = SmolVLMModel.from_pretrained(MODEL, revision=REV, local_files_only=True, dtype=torch.float16).to('cuda').eval()
    model.requires_grad_(False)
    T = np.zeros((len(FR), 960), np.float32)
    t0, B = time.monotonic(), 16
    for s in range(0, len(FR), B):
        ims = [to360(Image.open(REPO / f['rgb']).convert('RGB')) for f in FR[s:s + B]]
        b = proc.image_processor(images=[[im] for im in ims], return_tensors='pt')
        with torch.inference_mode():
            o = model.get_image_features(pixel_values=b['pixel_values'].to('cuda', torch.float16),
                                         pixel_attention_mask=b['pixel_attention_mask'].to('cuda'))
        T[s:s + B] = o.pooler_output.reshape(len(ims), 64, 960).float().mean(1).cpu().numpy()
    np.save(OUT / 'feats.npy', T)
    (OUT / 'extract.json').write_text(json.dumps(dict(n=len(FR), feats_sha256=sha(OUT / 'feats.npy'),
        keys_sha256=hashlib.sha256(''.join(f['key'] + '\n' for f in FR).encode()).hexdigest(),
        seconds=round(time.monotonic() - t0), peak_mib=round(torch.cuda.max_memory_allocated() / 2 ** 20)), indent=1))
    print('done', sha(OUT / 'feats.npy')[:8])


def build_X(R, fidx, Fz, depth):
    """행 → 입력 399 = 이력 10×PCA32 + 깊이 48 + 관절 5 + item 5 + 세움/누움 2(v5 ②) + phase 5 + 경로 13 + 채움 비율 1."""
    X = []
    for r in R:
        key = r['ep']
        h = np.concatenate([Fz[fidx[f'{key}/{j}']] for j in r['hist']])
        cur = fidx[f"{key}/{r['i']}"]
        X.append(np.concatenate([h, depth[cur], r['joints'] or [0.] * 5, r['item_onehot'], r['orient_onehot'], r['phase_onehot'], r['path'],
                                 [r['pad'] / (HIST - 1)]]))
    return np.array(X, np.float64)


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
    res = dict(prereg_sha256=sha(OUT / 'prereg.json'), wording=pr['wording'], phases={},
               generalization_note='holdout 회차는 학습 회차와 같은 로봇에서 나옴 → 다른 로봇으로의 일반화는 평가하지 않음(Lv3 V5-01 Q2)')
    preds_out = {}
    for ph in PHASES:
        R = [r for r in L if r['phase'] == ph]
        cnt = {}
        for r in R:
            g = tuple(r['group'].split('|'))
            cnt.setdefault((g[0], float(g[1])), set()).add((r['ep'], r['role']))
        counts = {g: len(v) for g, v in cnt.items()}
        g = choose_group(counts)
        info = dict(groups={f'{a}|{b:g}': n for (a, b), n in counts.items()}, chosen=None)
        if g is None:
            res['phases'][ph] = dict(info, verdict='자료 없음')
            continue
        info['chosen'] = f'{g[0]}|{g[1]:g}'
        R = [r for r in R if r['group'] == f'{g[0]}|{g[1]:g}']
        n_ep = len({r['ep'] for r in R})
        n_hold = len({r['ep'] for r in R if r['role'] == 'holdout'})
        info.update(n_ep=n_ep, n_hold_ep=n_hold)
        if n_ep < MIN_EP or n_hold < MIN_HOLD:
            res['phases'][ph] = dict(info, verdict=f'자료 부족(끝까지 간 회차 {n_ep} < {MIN_EP} 또는 holdout {n_hold} < {MIN_HOLD}) — fit 안 함')
            continue
        tr = [r for r in R if r['role'] == 'train']
        ho = [r for r in R if r['role'] == 'holdout']
        # PCA32: 학습 행이 쓰는 장들로만
        used = sorted({fidx[f"{r['ep']}/{j}"] for r in tr for j in r['hist']})
        A = T[used]
        mu = A.mean(0)
        ev, evec = np.linalg.eigh((A - mu).T @ (A - mu))
        Pc = evec[:, np.argsort(ev)[::-1][:PCA_K]]
        Fz = (T - mu) @ Pc
        Xtr, Xho = build_X(tr, fidx, Fz, depth), build_X(ho, fidx, Fz, depth)
        Ytr = np.array([[v for s in r['chunk'] for v in (s[0], s[1], float(s[2]))] for r in tr])
        Yho = np.array([[v for s in r['chunk'] for v in (s[0], s[1], float(s[2]))] for r in ho])
        gtr = np.array([r['ep'] for r in tr])
        caps = clip_caps(np.abs(Ytr[:, :2]).max(0))
        P = np.zeros_like(Yho)
        alphas = []
        for j in range(Ytr.shape[1]):
            a = cv_alpha(Xtr, Ytr[:, j], gtr)
            alphas.append(a)
            P[:, j] = ridge_pred(ridge_fit(Xtr, Ytr[:, [j]], a), Xho)[:, 0]
        for k in range(CHUNK):
            P[:, 3 * k] = np.clip(P[:, 3 * k], 0., caps[0])
            P[:, 3 * k + 1] = np.clip(P[:, 3 * k + 1], -caps[1], caps[1])
        # 기준선: b1 학습 평균 상수, b2 교사 필드(방위·거리·남은 길·있음) ridge(유리한 기준선)
        B1 = np.tile(Ytr.mean(0), (len(ho), 1))
        Btr = np.array([r['b2'] for r in tr]); Bho = np.array([r['b2'] for r in ho])
        b2_used = bool(Btr[:, 3].any())
        B2 = np.column_stack([ridge_pred(ridge_fit(Btr, Ytr[:, [j]], B2_ALPHA), Bho)[:, 0] for j in range(Ytr.shape[1])]) if b2_used else B1.copy()
        steps = {}
        for k in range(CHUNK):
            sl = slice(3 * k, 3 * k + 2)
            m = dict(model=twist_metrics(Yho[:, sl], P[:, sl]), b1=twist_metrics(Yho[:, sl], B1[:, sl]),
                     b2=twist_metrics(Yho[:, sl], B2[:, sl]))
            if k == 0:
                for nm, Q in (('model', P), ('b1', B1), ('b2', B2)):
                    m[nm]['done'] = done_eval([(r['ep'], r['i'], Q[n, 2] > .5, r['end_i']) for n, r in enumerate(ho)])
            steps[f'step{k + 1}'] = m
        s1 = steps['step1']
        verdict = {}
        for nm, lo in (('vx_mae', True), ('dwz_p90', True), ('wz_sign', False)):
            b = [s1[x][nm] for x in ('b1', 'b2') if s1[x].get(nm) is not None]
            best = (min(b) if lo else max(b)) if b else None
            verdict[nm] = dict(model=s1['model'].get(nm), best_baseline=best, better=better(s1['model'].get(nm), best, lo))
        bd = [s1[x]['done']['within1'] for x in ('b1', 'b2') if s1[x]['done']['within1'] is not None]
        verdict['done_within1'] = dict(model=s1['model']['done']['within1'], best_baseline=max(bd) if bd else None,
                                       better=better(s1['model']['done']['within1'], max(bd) if bd else None, False),
                                       early=s1['model']['done']['early'])
        safety = dict(rows_front_lt_030=int(sum(1 for r in ho if r['front_min'] is not None and r['front_min'] < NEAR_M)),
                      model_vx_pos=int(sum(1 for n, r in enumerate(ho) if r['front_min'] is not None and r['front_min'] < NEAR_M and P[n, 0] > 0)),
                      teacher_vx_pos=int(sum(1 for r in ho if r['front_min'] is not None and r['front_min'] < NEAR_M and r['chunk'][0][0] > 0)))
        by_stratum = {}   # v5 ④: 칸별 step1 기술 통계(판정 아님)
        for st in sorted({r['stratum'] for r in ho}):
            m = np.array([r['stratum'] == st for r in ho])
            by_stratum[st] = dict(n_ep=len({r['ep'] for r in ho if r['stratum'] == st}),
                                  model=twist_metrics(Yho[m][:, 0:2], P[m][:, 0:2]), b1=twist_metrics(Yho[m][:, 0:2], B1[m][:, 0:2]),
                                  b2=twist_metrics(Yho[m][:, 0:2], B2[m][:, 0:2]))
        res['phases'][ph] = dict(info, n_rows=dict(train=len(tr), holdout=len(ho)), caps=caps, alphas=alphas, b2_used=b2_used,
                                 steps=steps, verdict=verdict, safety_ref=safety, by_stratum_descriptive=by_stratum,
                                 train_strata=sorted({r['stratum'] for r in tr}))
        preds_out[ph] = P
    if preds_out:
        np.savez(OUT / 'holdout_preds.npz', **preds_out)
        res['holdout_preds_sha256'] = sha(OUT / 'holdout_preds.npz')
    (OUT / 'results.json').write_text(json.dumps(res, indent=1, ensure_ascii=False))
    print(json.dumps({p: v.get('verdict') for p, v in res['phases'].items()}, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    {'status': status, 'prereg': prereg, 'labels': labels, 'extract': extract, 'fit': fit}[sys.argv[1]]()
