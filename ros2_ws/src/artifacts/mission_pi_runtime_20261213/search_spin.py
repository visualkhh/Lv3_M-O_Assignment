#!/usr/bin/env python3
"""시연용 물품 찾기·집기(Pi에서 실행, 집기용 launch가 떠 있을 때). 바퀴는 /robot_task twist만.
팔은 정면 자세(front = 촬영 B 모양에서 j1만 0, 카메라가 앞 바닥을 봄) 또는 촬영 자세 B(왼쪽)에서 시작.
제자리에서 STEP씩 돌며 멈춘 상태로 10장 자동 찾기(--item/--orientation이면 물품 높이로 거름) → 찾으면 정지·종료 0.
한 바퀴 돌아도 없으면 앞이 비었을 때 FWD m 전진 후 다시 한 바퀴(최대 ROUNDS번). 못 찾으면 종료 3.
제자리 회전은 차체 바닥 사각형(+팔 끝)이 그 각도만큼 돌 때 라이다 점과 3 cm 넘게 떨어질 때만(아니면 종료 5).
--turn DEG / --move M 은 그 동작 하나만 하고 끝. 팔이 움직이거나 센서가 끊기면 정지·종료 4. Ctrl+C=정지.
--bin(12-09 v2, 실물 미시험): 수거함 먼저 찾기 → 물품 집기 → 운반 자세(라이다 쪽으로 당김) → 서서 라이다 확인 → 지나온 길 되짚기
→ 수거함 정면·다시 보기 → 앞 입구로 넣기 → 위로·후진·복귀. 종료 0 넣음, 9 빈손, 11 Pi가 든 물품을 봄/운반 자세 없음(내려놓음),
12 운반 길이 상한 넘음(내려놓음), 15 미끄러짐(바퀴 회전 대비 라이다 회전 모자람 — 선 걸림·끼임·바퀴 문제, 그 자리 정지·팔 그대로, SLIP-GUARD-01), 14 집기 전 측정 실패(다시 재기·집는 자리 마지막 재기, 팔 안 내림, 12-10 B1), 13 정렬점에서 수거함 다시 보기 실패·20 cm 넘게 다름(내려놓음, Lv3 C1),
4 운반 중 막힘·전류·센서·놓기 전 옆 오차(Lv3 C2)(든 채 정지 — 팔 아래 받치기). 든 채 회전 ≤ .15 rad/s·전류 감시(Lv3 C3).
"""
import argparse, bisect, hashlib, json, math, os, queue, random, signal, sys, time
from pathlib import Path


def hangup_to_interrupt(signum, frame, report_dir='~/p3_demo_search/reports'):
    """12-10 Lv3 MISSION-RUN M2(a): ssh 끊김(SIGHUP)·SIGTERM = Ctrl+C와 같은 정지 경로(KeyboardInterrupt → finally stop()).
    끊긴 터미널에 쓰면 EIO로 정지 경로가 중간에 죽으므로, SIGHUP이면 먼저 stdout·stderr를 파일로 돌린다.
    Lv3 N1: 두 번째 신호가 finally의 stop()을 끊지 않게 SIGHUP·SIGTERM·SIGINT를 먼저 무시로 바꾼다(이 경로만)."""
    for sig in (signal.SIGHUP, signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, signal.SIG_IGN)
    if signum == signal.SIGHUP:
        try:
            d = os.path.expanduser(report_dir); os.makedirs(d, exist_ok=True)
            fd = os.open(os.path.join(d, time.strftime('hangup_%Y%m%dT%H%M%S.log')), os.O_WRONLY | os.O_CREAT | os.O_APPEND, 0o644)
            os.dup2(fd, 1); os.dup2(fd, 2); os.close(fd)
        except OSError:
            pass
    raise KeyboardInterrupt
from collections import deque
RT = os.path.expanduser('~/p3_capture_runtime_v13l')
sys.path.insert(0, RT)
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))   # 12-10 팀 규격 640x360: 이 폴더의 C2 orbit_auto_roi·camera_scale 먼저
import numpy as np  # noqa: E402
import orbit_auto_roi as OAR  # noqa: E402
try:
    import camera_scale as CS  # noqa: E402  Lv3 CAMERA-640x360-01 C2(640x480은 그대로, 640x360은 camera_info로 옮김)
except ImportError:   # 없으면 시작 거부(camera_check)
    CS = None
from orbit_auto_roi import combine, find_roi  # noqa: E402
import lying_grasp as LG  # noqa: E402  TRASH-GRASP O3/O4(--shape measured일 때만 씀)
import lying_pick as LP  # noqa: E402  TRASH-GRASP O4
import lying_j1 as LJ  # noqa: E402  J1-DIAG-01(12-11 Lv3 조건부 승인): 누운 물품 J1 돌려 잡기(--lying-j1일 때만)
FLOOR_ZMAX = 0.03   # 12-10 14:31 실물(cokeremeasure_2612101431·1352·1358): 패널 가까이서 바닥 후보(z<.10)에 패널 밑단이 섞여
_fit_floor0 = OAR.fit_floor   # 바닥 비율 .494 < .5 → '바닥 평면을 못 찾음'. 바닥 후보를 모형 높이 .03 아래로만(모자라면 원래대로).


def _fit_floor_low(P, rng, *a, **k):
    P2 = P[P[:, 2] < FLOOR_ZMAX]
    return _fit_floor0(P2 if len(P2) > 500 else P, rng, *a, **k)


OAR.fit_floor = _fit_floor_low   # find_roi가 모듈 전역 fit_floor를 부를 때 이것을 씀(이 프로세스 안에서만)
ITEM_DEPTH_TOL = 0.03      # 12-10 밤 WALL-SPLIT-01(run 202958): 벽·칸막이 바로 앞 콜라(.5~.65 m)가 뒤 벽 아래 띠(1.0~1.2 m)와 화면에서 맞닿아
                           # 한 덩어리(폭 .74~.99)로 거부 → 덩어리 잇기를 이웃 화소(2 px 솎음) 깊이 차 < .03 m일 때만. cut_range_edges(.06, 경계 지움)만으로는
                           # 깊이가 섞인 가장자리 화소가 다리를 놓아 못 끊었다. 물품 찾기만 씀(수거함은 태그로만, find_roi 안 부름).
                           # orbit_auto_roi.py(1d2875a6)는 원주·찌그러짐 도구가 SHA로 고정해 그대로 두고, 이 프로세스에서 label만 바꿔 끼움.
_OAR_LABEL = OAR.label


def label_split(mask, D, tol):
    """orbit_auto_roi.label과 같은 4-이웃 연결, 단 이웃 화소 깊이 차 < tol일 때만 잇는다."""
    lab = np.zeros(mask.shape, np.int32)
    n = 0
    H, W = mask.shape
    for y0, x0 in zip(*np.nonzero(mask)):
        if lab[y0, x0]:
            continue
        n += 1
        st = [(y0, x0)]
        lab[y0, x0] = n
        while st:
            y, x = st.pop()
            for yy, xx in ((y - 1, x), (y + 1, x), (y, x - 1), (y, x + 1)):
                if 0 <= yy < H and 0 <= xx < W and mask[yy, xx] and not lab[yy, xx] and abs(D[yy, xx] - D[y, x]) < tol:
                    lab[yy, xx] = n
                    st.append((yy, xx))
    return lab, n


def find_roi_split(depth_mm, K, T, base_xy):
    """물품 찾기용 find_roi: 덩어리 잇기만 깊이 끊기(label_split)로. D는 find_roi 안과 같게(STRIDE 솎음, m)."""
    D = depth_mm[::OAR.STRIDE, ::OAR.STRIDE].astype(np.float64) / 1000.0
    OAR.label = lambda m: label_split(m, D, ITEM_DEPTH_TOL)
    try:
        return find_roi(depth_mm, K, T, base_xy)
    finally:
        OAR.label = _OAR_LABEL
BIN_ACCEPT = [set((30, 31, 32))]   # 12-10 사용자 태그 표: --bin에서 받을 수거함 태그 번호(확인 전엔 전부)
BIN_TAGS = [None]
BIN_CUT = [False]          # 12-10 BIN-LOOK 실물: 수거함 찾을 때만 켬(look/with_limits)
BIN_CUT_JUMP = 0.06        # 이웃 화소 수평 거리 차가 이보다 크면 덩어리 경계로 끊음(m)
try:
    import cv2   # 12-10 BIN-TAG: 수거함 AprilTag(Pi OpenCV 4.10 aruco). 없으면 --bin·--bin-probe가 시작 거부
except Exception:   # noqa: BLE001
    cv2 = None
BIN_TAG_IDS = (30, 31, 32)   # 수거함 태그 번호(tag36h11). 번호↔종류 표는 사용자 확인 전(B2b) → 어느 번호든 수거함으로 받고 번호만 기록
BIN_EXCL_R = 0.25            # 물품 찾기: 같은 장에서 태그로 잡은 수거함 중심 이 거리 안 후보는 수거함 조각으로 뺌(반폭 .1225·반깊이 .098 → 대각 .157 + .09)
_TAG_DET = [None]
BIN_CATS = ('can', 'pet', 'pack')
BIN_TAGS_DEFAULT = dict(confirmed=False, tags={'30': 'can', '31': 'pet', '32': 'pack'},
                        item_category={'coke250': 'can', 'pokeball_soda220_label': 'pet', 'pokeball_soda220_nolabel': 'pet',
                                       'chocoemong190_choco': 'pack', 'chocoemong190_matcha': 'pack'})


def load_bin_tags(path):
    """12-10 사용자: 태그 번호↔수거함 종류 표(bin_tags.json). 없으면 기본(임의 대응, 확인 전). 모양이 틀리면 ValueError(--bin 시작 거부).
    → dict(confirmed, tags{id(int): cat}, item_category, source)."""
    import json as _j
    src = path
    try:
        with open(path) as f:
            d = _j.load(f)
    except FileNotFoundError:
        d, src = BIN_TAGS_DEFAULT, '기본값(파일 없음)'
    if not isinstance(d, dict) or not isinstance(d.get('confirmed'), bool):
        raise ValueError('confirmed가 true/false가 아님')
    tg = d.get('tags')
    if not isinstance(tg, dict) or sorted(int(k) for k in tg) != sorted(BIN_TAG_IDS):
        raise ValueError(f'tags 번호가 {list(BIN_TAG_IDS)}와 다름: {tg}')
    if sorted(tg.values()) != sorted(BIN_CATS):
        raise ValueError(f'tags 종류는 {list(BIN_CATS)} 각 1번씩이어야 함: {tg}')
    ic = d.get('item_category')
    if not isinstance(ic, dict) or any(v not in BIN_CATS for v in ic.values()):
        raise ValueError(f'item_category 종류가 {list(BIN_CATS)} 밖: {ic}')
    return dict(confirmed=d['confirmed'], tags={int(k): v for k, v in tg.items()}, item_category=dict(ic), source=src,
                provisional=d.get('provisional') is True)   # BINTAGS-PROV-01: 문구·기록에만 씀(받는 번호는 confirmed로만)


def bin_tag_accept(cfg, item):
    """--bin에서 받을 태그 번호와 설명. 확인 전(confirmed false)이면 모든 번호(지금까지와 같음), 확인 뒤면 물품 종류와 맞는 번호만.
    물품 종류를 모르면(확인 뒤) 빈 집합 → 수거함 못 찾음(fail-closed)."""
    cat = cfg['item_category'].get(item)
    want = sorted(k for k, v in cfg['tags'].items() if v == cat)
    if not cfg['confirmed']:
        return set(BIN_TAG_IDS), (f'태그 대응 확인 전(임의 표) → 모든 수거함 태그 받음, 이 물품({item}) 종류 {cat}의 표상 번호 {want}')
    head = '임시 대응표(실제 대응 아님)' if cfg.get('provisional') else '태그 대응 확인됨'   # BINTAGS-PROV-01(Lv3): 받는 번호는 같음, 문구만
    if not want:
        return set(), f'{head}, 그러나 물품 {item}의 종류를 표에서 못 찾음 → 수거함 인정 안 함'
    return set(want), f'{head}: 물품 {item} = {cat} → 태그 {want}만 수거함으로 받음'


def tag_bins(rgb, dep, K, T, base_xy, half_depth=0.098):
    """12-10 BIN-TAG: 컬러에서 수거함 태그 → [수거함 후보]. 태그는 수거함 안쪽 뒷벽에 붙어 앞(입구) 쪽에서만 보인다.
    태그 사각형 안 깊이 중앙값으로 3D 위치 → 수거함 중심 = 태그 + (태그→카메라 수평 방향)·반깊이(.098).
    크기 기준(덩어리 폭·높이)을 쓰지 않는다: 12-10 실물에서 60~70 cm 수거함이 앞턱·뒷벽·옆벽 조각으로 갈라져 폭 기준에 늘 걸림."""
    if cv2 is None:
        return []
    if _TAG_DET[0] is None:
        dic = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        if hasattr(cv2.aruco, 'ArucoDetector'):
            _TAG_DET[0] = cv2.aruco.ArucoDetector(dic, cv2.aruco.DetectorParameters()).detectMarkers
        else:
            prm = cv2.aruco.DetectorParameters_create()
            _TAG_DET[0] = lambda g: cv2.aruco.detectMarkers(g, dic, parameters=prm)
    g = cv2.cvtColor(np.ascontiguousarray(rgb), cv2.COLOR_RGB2GRAY)
    corners, ids, _ = _TAG_DET[0](g)
    out = []
    if ids is None or dep is None or dep.shape[:2] != g.shape[:2]:
        return out
    T = np.asarray(T, float)
    for cq, tid in zip(corners, np.asarray(ids).ravel()):
        if int(tid) not in BIN_TAG_IDS:
            continue
        q = np.asarray(cq, float).reshape(-1, 2)
        m = np.zeros(g.shape, np.uint8)
        cv2.fillConvexPoly(m, np.round(q).astype(np.int32), 1)
        z = dep[(m > 0) & (dep > 150) & (dep < 3000)]
        side = float(np.mean([np.linalg.norm(q[i] - q[(i + 1) % 4]) for i in range(4)]))
        if len(z) < 10:
            continue
        zm = float(np.median(z)) / 1000.0
        u, v = q.mean(0)
        p = T @ np.array([(u - K[2]) * zm / K[0], (v - K[5]) * zm / K[4], zm, 1.0])
        n = np.array([T[0, 3] - p[0], T[1, 3] - p[1]]); n = n / max(1e-6, float(np.linalg.norm(n)))
        cx, cy = float(p[0] + n[0] * half_depth), float(p[1] + n[1] * half_depth)
        x0, y0 = int(q[:, 0].min()), int(q[:, 1].min())
        face, fsrc = (float(n[0]), float(n[1])), 'sight'   # BIN-FACE-01: 앞면(입구) 방향 — PnP 법선이 되면 그것, 아니면 본 방향
        try:
            hs = 0.5   # 크기는 회전에 안 들어감(IPPE_SQUARE, 모서리 순서 aruco 기본)
            objp = np.array([[-hs, hs, 0], [hs, hs, 0], [hs, -hs, 0], [-hs, -hs, 0]], np.float64)
            Km = np.array([[K[0], 0, K[2]], [0, K[4], K[5]], [0, 0, 1]], np.float64)
            okp, rv, _tv = cv2.solvePnP(objp, q.astype(np.float64), Km, None, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if okp:
                Rm, _ = cv2.Rodrigues(rv)
                w = T[:3, :3] @ Rm[:, 2]
                hz = float(math.hypot(w[0], w[1]))
                if hz > 0.5:
                    fx, fy = float(w[0] / hz), float(w[1] / hz)
                    if fx * n[0] + fy * n[1] < 0:
                        fx, fy = -fx, -fy
                    if fx * n[0] + fy * n[1] >= math.cos(math.radians(75)):
                        face, fsrc = (fx, fy), 'pnp'
        except Exception:   # noqa: BLE001
            pass
        out.append(dict(xy=(cx, cy), face=face, face_src=fsrc, tag_id=int(tid), tag_xy=(float(p[0]), float(p[1])), tag_z=round(float(p[2]), 3),
                        side_px=round(side, 1), depth=round(zm, 3), dist=round(float(math.hypot(cx - base_xy[0], cy - base_xy[1])), 3),
                        roi=(x0, y0, int(q[:, 0].max()) - x0, int(q[:, 1].max()) - y0), width=None, top=None))
    return out


SIDE8 = ('앞', '왼앞', '왼', '왼뒤', '뒤', '오른뒤', '오른', '오른앞')


def side_of(x, y):
    """차체 기준 점(앞 +x, 왼 +y) → (8방향 이름, 방위°)."""
    b = math.degrees(math.atan2(y, x))
    return SIDE8[int(((b + 22.5) % 360) // 45)], b


def front_pt_xy(X, Y, h, back, lidar, half_deg=20.0, self_filter=0.22):
    """12-10 사용자(전진 막힘 → 후진 뒤 회전 확인): 지금 차체 기준 라이다 점 X, Y로, back m 후진하고 h rad 돈 뒤 Pi 앞 정지 계산
    (라이다에서 앞 ±half_deg°, self_filter 넘는 점의 3번째 최소 거리)을 미리 셈 → (거리, 그 점 xy 또는 None). 점 3개 미만이면 inf."""
    X = np.asarray(X, float); Y = np.asarray(Y, float)
    c, s_ = math.cos(h), math.sin(h)
    Lx, Ly = -back + c * lidar[0] - s_ * lidar[1], s_ * lidar[0] + c * lidar[1]
    dx, dy = X - Lx, Y - Ly
    r = np.hypot(dx, dy)
    ang = np.arctan2(dy, dx) - h
    ang = (ang + math.pi) % (2 * math.pi) - math.pi
    m = (np.abs(ang) <= math.radians(half_deg)) & (r > self_filter)
    if int(m.sum()) < 3:
        return float('inf'), None
    idx = np.flatnonzero(m)[np.argsort(r[m])[2]]
    return float(r[idx]), (float(X[idx]), float(Y[idx]))


def drop_near_bins(f, tags, r=BIN_EXCL_R):
    """물품 find_roi 결과에서 같은 장 태그 수거함 중심 r 안 후보를 rejected로(why '수거함 태그 근처'). ok·roi는 후보 수로 다시 정함."""
    if not tags:
        return f
    keep, near = [], []
    for c in f.get('candidates') or []:
        (near if any(math.dist(c['xy'], t['xy']) < r for t in tags) else keep).append(c)
    if near:
        f['candidates'] = keep
        f['rejected'] = list(f.get('rejected') or []) + [dict(c, why=['수거함 태그 근처']) for c in near]
        f['ok'] = len(keep) == 1
        f['roi'] = keep[0]['roi'] if len(keep) == 1 else None
        f['reason'] = '' if f['ok'] else ('물품 크기 덩어리 없음(수거함 태그 근처 제외)' if not keep else f'물품 후보가 {len(keep)}개')
    return f


ITEM_COLOR = {   # 12-10 밤 ITEM-COLOR-01(자동 교사 205910): 누운 캔 찾기가 바닥 검은 전선 조각(top .05·7 cm²)·전원 어댑터(top .035)를
    # 크기만 보고 "누운 콜라"로 잡음(사용자: "어댑터는 장애물로 확인해야"). 콜라만 후보 상자 안 빨강 화소 비율로 정체 확인.
    # 근거(PC 재생, cut+find_roi_split 후보): 진짜 누운 콜라 463장 빨강 p1 .167·p5 .202·중앙 .374, 세운 콜라 10장 .40~.47,
    # 거짓(전선·어댑터·벽 조각) 15장 모두 .000 → 문턱 .08. 다른 물품은 자료가 없어 규칙 없음(예전처럼 크기만).
    'coke250': dict(min_red=0.08),
}


def red_frac(rgb, roi):
    """RGB 영상의 roi (x, y, w, h) 안 빨강 화소 비율(HSV H≤10 또는 ≥170, S≥100, V≥50 — OpenCV H 0~179)."""
    x, y, w, h = (int(v) for v in roi)
    s = rgb[max(0, y):y + h, max(0, x):x + w]
    if s.size == 0:
        return 0.0
    hsv = cv2.cvtColor(np.ascontiguousarray(s), cv2.COLOR_RGB2HSV)
    m = ((hsv[..., 0] <= 10) | (hsv[..., 0] >= 170)) & (hsv[..., 1] >= 100) & (hsv[..., 2] >= 50)
    return float(m.mean())


def drop_wrong_color(f, rgb, item):
    """ITEM_COLOR 규칙이 있는 물품만: 후보 상자 빨강 비율 < min_red면 rejected로(why '색 …') — 물품이 아니라 바닥의 다른 물체.
    (본 바닥 지도에는 frame_result의 seen_add가 깊이로 이미 장애물 칸으로 넣음.) 영상이 없으면 정체 확인 불가 → 모두 뺌(fail-closed).
    ok·roi는 drop_near_bins처럼 남은 후보 수로 다시 정함. 남은 후보에는 'red' 값을 적음."""
    rule = ITEM_COLOR.get(item)
    if not rule or not f.get('candidates'):
        return f
    keep, bad = [], []
    for c in f['candidates']:
        fr = red_frac(rgb, c['roi']) if rgb is not None and cv2 is not None else None
        c = dict(c, red=None if fr is None else round(fr, 3))
        (keep if fr is not None and fr >= rule['min_red'] else bad).append(c)
    f['candidates'] = keep
    if bad:
        f['rejected'] = list(f.get('rejected') or []) + [
            dict(c, why=['색 확인 불가(영상 없음)' if c['red'] is None else f"색(빨강 {c['red']:.2f} < {rule['min_red']})"]) for c in bad]
        f['ok'] = len(keep) == 1
        f['roi'] = keep[0]['roi'] if len(keep) == 1 else None
        f['reason'] = '' if f['ok'] else ('물품 크기 덩어리 없음(색이 다른 덩어리 제외)' if not keep else f'물품 후보가 {len(keep)}개')
    return f

ITEM_CUT = True            # 12-10 14:00 실물(binstart_2612101400): 정면 자세에서 콜라(.63 m)가 뒤 패널(.8 m)과 한 덩어리(폭 .98)로 잡혀
                           # 물품 찾기에서 계속 놓침 → 물품 찾기에도 같은 끊기를 쓴다(끊으면 같은 사진에서 콜라 폭 .047·높이 .134·거리 .63)


def cut_range_edges(depth_mm, K, T, jump=BIN_CUT_JUMP, grow=1):
    """12-10 BIN-LOOK 실물(run 20261210T133655): 수거함 뒤 벽(1.41 m) 아래 띠가 수거함(1.0 m)과 화면에서 이어져 한 덩어리
    (폭 1.03 m)로 잡혀 '수거함 크기 아님'으로 버려졌다. 카메라에서 수평 거리가 이웃 화소와 jump 넘게 다른 경계(±grow 화소)를
    깊이 0으로 지워 덩어리를 끊는다. 수거함 찾기에만 쓴다(물품 찾기는 그대로)."""
    D = depth_mm.astype(np.float64) / 1000.0
    H, W = D.shape
    v, u = np.mgrid[0:H, 0:W]
    T = np.asarray(T, float)
    xc, yc = (u - K[2]) / K[0] * D, (v - K[5]) / K[4] * D
    rh = np.hypot(T[0, 0] * xc + T[0, 1] * yc + T[0, 2] * D, T[1, 0] * xc + T[1, 1] * yc + T[1, 2] * D)
    ok = D > 0.15
    e = np.zeros((H, W), bool)
    dy = ok[1:] & ok[:-1] & (np.abs(rh[1:] - rh[:-1]) > jump); e[1:] |= dy; e[:-1] |= dy
    dx = ok[:, 1:] & ok[:, :-1] & (np.abs(rh[:, 1:] - rh[:, :-1]) > jump); e[:, 1:] |= dx; e[:, :-1] |= dx
    for _ in range(grow):
        g = e.copy(); g[1:] |= e[:-1]; g[:-1] |= e[1:]; g[:, 1:] |= e[:, :-1]; g[:, :-1] |= e[:, 1:]; e = g
    out = depth_mm.copy()
    out[e] = 0
    return out
# [초안] 수거함 찾기: 같은 깊이 덩어리 찾기에 기준만 바꿈(흰 수거함 옆벽 높이 약 .16~.195 m, 앞면 폭 약 .245 + 벽)
# 12-10 BIN-LOOK-V1(Lv3 V4): R은 '수거함 보기 자세'에서 수거함(폭 .245·깊이 .196·높이 .195) 전체가 화면 안인 중심 거리로 정함.
#   근거 artifacts/bin_look_v1/result.json(bin_look_v1_calc 1a23e6ed, 기준 BIN_LOOK_V1_CRITERIA 90d13d36): FK + D435 공장 K
#   640×360·640×480, 기울기 공칭·위로 2.5°·3°, 수거함 yaw 0°·45° 모두에서 [.50, 1.35]. 정면 자세(아래 31.7°)는 이 범위가 없음
#   (12-10 첫 실물 4회 모두 못 찾은 원인). 찾기 거리 상수를 바꾸면 같은 계산으로 다시 검증한다.
# 12-10 14시 실물(binreject_2612101349): 정지 사진에서 수거함 뒷벽 위 끝 2~3 cm가 깊이에서 빠져 꼭대기 .119 → TOP_MIN .13→.10.
#   물품은 여전히 빠짐: 세운 물품 폭 <.06 < WIDTH_MIN .15, 누운 물품 꼭대기 ≤.053 < .10.
BIN_LIM = dict(H_MAX=0.30, TOP_MIN=0.10, TOP_MAX=0.26, WIDTH_MIN=0.15, WIDTH_MAX=0.45, R_MIN=0.50, R_MAX=1.35)
# FAR-LOOK-01(12-11): 물품 찾기 회전(정면 자세)에서 OAR R_MAX(.90)~ITEM_R_FAR 덩어리는 멈춰 보기 자세(j4 −.20)로 그 자리만 확인.
#   근거(artifacts/far_look_v1/fov.txt, FK+공장 K 640×360): 정면 자세는 세운 콜라 꼭대기가 1.0 m부터 화면 위로 잘림.
#   보기 자세는 세운 콜라·초코에몽·포켓볼이 .5~1.6 m 모두 화면 안(위 여백 ≥ 66 px) → 1.40은 여유를 둔 값.
ITEM_R_FAR = 1.40
FRONT_Q = (0.0, -0.27303, 1.10982, -0.80752)   # 정면 자세(smooth TARGETS['front'], 논리)
BIN_LOOK_DJ4 = -0.20       # 수거함 보기 자세 = 정면에서 j4만 −.20(카메라 아래 20.2°). FCL ≥14.5 mm·410 mA·라이다 가림 정면과 같음
HOME_FROM = {'운반': (0.0, 0.199, 0.121, 0.28), '들기': (0.011, 0.224, 0.022, 0.254)}   # 12-10 run 145305·144739 실제 명령값
HOME_TOL = 0.15   # --home: 현재 관절이 위 자세 중 하나에서 이 안일 때만 정면으로


def home_plan(cur, front=None, tol=HOME_TOL):
    """--home 경유점 → (가까운 자세 이름 또는 None, [(이름, 관절)…]). Lv3 8b2d3669 H1: 운반 쪽이면 들기 → 정면 두 단계
    (운반↔들기 = BIN-V2 C4 운반 전이 역순, 들기→정면 = 정상 종료 복귀), 들기 쪽이면 바로 정면. 둘 다 tol 밖이면 (None, [])."""
    front = FRONT_Q if front is None else front
    near = {k: max(abs(c - v) for c, v in zip(cur, q)) for k, q in HOME_FROM.items()}
    k = min(near, key=near.get)
    if near[k] > tol:
        return None, []
    steps = ([('들기', list(HOME_FROM['들기']))] if k == '운반' else []) + [('정면', list(front))]
    return k, steps
FRONT_TOL = 0.05           # 보기 자세로 가기 전 현재 관절이 정면에서 이 안이어야 함(아니면 시작 거부)
SEARCH_TURN_DEG = 400.0    # 12-10 사용자 관찰: odom 360°에 실제 약 330° → 한 바퀴 찾기는 odom 400°(실제 약 367°), Lv3 V3
ITEM_TOP = {   # 물품 꼭대기 높이(m) — TRACK_ITEMS_MEASURED / AGENTS 치수
    'coke250': dict(standing=0.133, lying=0.0525),
    'pokeball_soda220_label': dict(standing=0.170, lying=0.0528),
    'pokeball_soda220_nolabel': dict(standing=0.170, lying=0.0528),
    'chocoemong190_choco': dict(standing=0.118, lying=0.045),
    'chocoemong190_matcha': dict(standing=0.118, lying=0.045),
}
# CRUSHED-CAND-02(12-11 사용자: 세운 채 찌그러진 물품도 기본으로 찾음): 세움 꼭대기 하한 = min(기대−top_tol, 이 값).
# 근거 artifacts/crushed_candidate_v1/lowtop(원주 20회차를 세움 찾기로 판정): 세운 찌그러짐 꼭대기 p5 콜라2 .078·초코2 .068 → .062면 99 %
# 통과(지금 .098/.083은 0 %). 누운 정상 물품 꼭대기 p95 ≤ .059 → .062면 세움 후보 0~1.2 %(하한 .02면 70~100 %가 세움 후보가 되어
# 세움 집기 높이(꼭대기−.012 ≈ .04)로 누운 물품을 잡으려 함). 자동 교사 실제 14회차: 대상 밖 후보 장 .098 26 → .065 27 → .02 42(바닥 전선 .03~.06).
STANDING_TOP_MIN = 0.062


def item_top_lim(item, orientation, tol, standing_min=STANDING_TOP_MIN):
    """물품 꼭대기 높이 허용 (하한, 상한) 또는 None. 세움 하한만 찌그러짐을 위해 standing_min까지 내림."""
    exp = ITEM_TOP.get(item, {}).get(orientation) if item else None
    if exp is None:
        return None
    lo = exp - tol
    if orientation == 'standing':
        lo = min(lo, standing_min)
    return max(0.02, lo), exp + tol
ITEM_GRIP_W = {   # 위에서 잡는 높이(꼭대기 −.012)의 물품 폭(m): 콜라 지름, 포켓볼 뚜껑, 초코에몽 얇은 면
    'coke250': 0.0525, 'pokeball_soda220_label': 0.023, 'pokeball_soda220_nolabel': 0.023,
    'chocoemong190_choco': 0.037, 'chocoemong190_matcha': 0.037,
}
GRIP_OPEN, GRIP_CLOSED = 0.019, -0.010                 # 관절값
GRIP_OPEN_CMD = 0.018    # 12-08: 실제로 열 때는 URDF 상한 .019보다 .001 안쪽(1222 tick=.01901로 읽혀 다음 launch 활성화 거부됨)
GAP_OPEN, GAP_CLOSED = 0.0725, 0.017                   # 그 때 손끝 간격(m, 사용자 12-07 실측) — 닫기 목표 계산에만 씀
# Lv3 MEAS-GRIP-01 (1) 12-09: 잡음 판정의 그리퍼 관절→손끝 간격 환산은 고정 A표(12-09 실측 8점)를 SHA로 대조해 구간 선형 보간.
#   SHA가 다르거나 단조 증가가 아니면 시작 거부. g가 [-.010, .018]·표 범위 밖이면 환산 불가 → 잡음 판정 안 함(fail-closed).
#   잡음 창 [폭-6, 폭+2] mm와 닫기 목표(폭 -10 mm, 위 2점 직선)는 그대로.
GRIP_TABLE_FILE = 'gripper_tip_table_v1.json'
GRIP_TABLE_SHA256 = '8a361a05d759b7aca8f713090100d58a2570dbbd4f2a49bdc4daf58770360d47'
GRIP_TABLE_VALID_G = (-0.010, 0.018)


def load_grip_table(path, want_sha=GRIP_TABLE_SHA256):
    """고정 A표 → [(g, 손끝 간격 m)]. SHA 불일치·점 2개 미만·g 또는 간격이 엄격 증가가 아니면 ValueError."""
    raw = Path(path).read_bytes()
    sha = hashlib.sha256(raw).hexdigest()
    if sha != want_sha:
        raise ValueError(f'그리퍼 표 SHA 불일치 {sha[:12]} ≠ {want_sha[:12]}')
    pts = [(float(g), float(t) / 1000.0) for g, t in json.loads(raw)['points']]
    if len(pts) < 2 or not all(all(math.isfinite(v) for v in q) for q in pts):
        raise ValueError('그리퍼 표 점 부족 또는 숫자 아님')
    if any(b[0] <= a[0] or b[1] <= a[1] for a, b in zip(pts, pts[1:])):
        raise ValueError('그리퍼 표가 단조 증가가 아님')
    return pts


def table_gap(table, g):
    """그리퍼 관절 g → 손끝 간격(m), 구간 선형. None·비유한·[-.010, .018] 밖·표 범위 밖이면 None(환산 불가)."""
    if table is None or g is None or not math.isfinite(g):
        return None
    if not (GRIP_TABLE_VALID_G[0] <= g <= GRIP_TABLE_VALID_G[1]) or not (table[0][0] <= g <= table[-1][0]):
        return None
    for (g0, t0), (g1, t1) in zip(table, table[1:]):
        if g0 <= g <= g1:
            return t0 + (g - g0) / (g1 - g0) * (t1 - t0)
    return None
FOOT = (-0.205, 0.077, -0.155, 0.155)   # waffle 차체 바닥 사각형(base_footprint x 최소·최대, y 최소·최대)
ITEM_HALF_DEPTH = {'coke250': 0.02625, 'pokeball_soda220_label': 0.0264, 'pokeball_soda220_nolabel': 0.0264,
                   'chocoemong190_choco': 0.025, 'chocoemong190_matcha': 0.025}   # 카메라 쪽에서 본 물품 앞면 → 중심까지(반지름·두께 절반)
# PACK-CENTER-01(12-13 6회차): 팩은 그리퍼가 37 mm 폭(ITEM_GRIP_W)을 집는 자세 = 좁은 37 mm 면이 로봇 쪽 → 앞면→중심은 50 mm의 절반 .025
#   (옛 .0185 = 넓은 면이 로봇 쪽이라 보고 ×.8 → 14.8 mm, 실물 6회차는 좁은 면이 로봇 쪽이라 중심을 약 1 cm 가깝게 잡음)
NEAR_FACE_K = 0.8   # 보이는 앞면 점들의 중앙값은 중심보다 반지름의 약 .78배 카메라 쪽(원기둥) → 그만큼 뒤로 옮김
BIN_HALF_DEPTH = 0.098   # 튜터값 깊이 .196의 절반: 보이는 점 중앙 ≈ 수거함 중심으로 보고 앞 끝 = 중심 - 이만큼(카메라 쪽)

# ---------------- 수거함 넣기 v2 (12-09 사용자: "미리 구현만, 실물 시험 뒤 틀린 것 고침") 순수 계산 ----------------
# 운반 = 지나온 길(수거함을 본 자리 → 집은 자리)을 거꾸로 되짚기(사용자 12-09 "운반은 D435로 이미 본 경로만").
# R6 안에서는 팔을 link1 앞 .28 m보다 당길 수 없음(PC IK) → 든 물품이 라이다 .215 m 근처(Pi는 .22 안을 무시, ±20° 3번째 최소 < .30면
# 전진 막음)에 걸린다. 운반 전에 서서 라이다로 직접 확인하고, Pi가 물품을 보면 그 자리에 내려놓고 끝낸다(B1 실측).
BIN_INSIDE = 0.08          # 놓을 때 물품 중심이 수거함 앞 끝 안쪽 이만큼(수거함 깊이 .196)
BIN_MIN_FRONT_X = 0.20     # 수거함 앞 끝을 link1 앞 이보다 가깝게 하지 않음(범퍼 link1 +.169 + 3 cm)
CARRY_MIN_DZ = 0.05        # 운반 때 물품 바닥 높이 하한(사용자 실측 앞 턱 .025 + .025)
PI_SELF_M, PI_STOP_M = 0.22, 0.30   # pi_exec_cont: .22 m 안 점은 무시, 앞 ±20° 3번째 최소 < .30이면 전진 막음
TRAIL_STEP = 0.05
BIN_HALF_W = 0.12          # 수거함 입구 안쪽 반폭(사용자 실측 폭 240/245) — Lv3 C2 놓기 전 옆 오차 기준
BIN_RECHECK_MAX = 0.20     # (12-10 SEEN-FLOOR-V1부터 안 씀) 옛 C1 카메라 다시 보기 — 운반 자세 카메라는 태그를 못 봐 항상 13 → 라이다 재고정(RELOC_MAX_D)으로 바꿈
CARRY_WZ = 0.15            # Lv3 C3: 든 채 회전 속도 상한(rad/s) — 아래 SPEED배(SPEED-X2)
SPEED = 2.0               # 12-10 밤 SPEED-X2(사용자 "팔과 주행 모두 지금의 2배 정도 속도로… 실제 주행도 빠른 속도로"): 바퀴 속도 상한·기본값과
                          # 팔 이동 시간(1/SPEED)에 곱함. --speed로 바꿈(1.0 = 전 속도). Pi pi_exec_cont twist 상한도 .16/.40으로 같이 올림.
ITEM_HALF_W = {'coke250': 0.02625, 'pokeball_soda220_label': 0.0264, 'pokeball_soda220_nolabel': 0.0264,
               'chocoemong190_choco': 0.031, 'chocoemong190_matcha': 0.031}   # 라이다 높이 단면 반폭(초코에몽은 50×37 대각선 절반)


def trail_add(trail, xy, step=TRAIL_STEP):
    """지나온 길 기록: 마지막 점에서 step 넘게 움직였을 때만 추가."""
    if not trail or math.dist(trail[-1], xy) >= step:
        trail.append((float(xy[0]), float(xy[1])))
    return trail


def retrace_points(trail, here, min_sep=0.10):
    """지나온 길을 거꾸로: 지금 자리 → trail[0](수거함을 본 자리). min_sep보다 가까운 점은 건너뛰고 trail[0]은 꼭 남김."""
    if not trail:
        return []
    out, last = [], here
    for p in reversed(trail[1:]):
        if math.dist(p, last) >= min_sep:
            out.append(p)
            last = p
    if math.dist(trail[0], here) < min_sep and not out:
        return []
    if out and math.dist(out[-1], trail[0]) < min_sep:
        out[-1] = trail[0]
    else:
        out.append(trail[0])
    return out


def path_len(points):
    return sum(math.dist(p, q) for p, q in zip(points, points[1:]))


CAM_PITCH_FIX_DEG = 4.35   # 12-10 실물 53장(보기 19·정면 34) 바닥 맞춤: 모형 카메라가 실제보다 아래로 4.35°(sd .4, roll ≈ 0)
# → 바닥이 4.4° 기울어 보이고 물품이 1.3 cm 가깝게, 태그가 .1~.2 m 낮게 계산됨. 카메라 광학 x축 회전으로 보정하면 바닥 기울기 .2~.8°.


def cam_fix(T, deg=CAM_PITCH_FIX_DEG):
    """TF(카메라 광학 → odom) 4×4에 카메라 x축 회전 보정을 오른쪽에 곱함."""
    c, s_ = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return (np.asarray(T, float) @ np.array([[1, 0, 0, 0], [0, c, -s_, 0], [0, s_, c, 0], [0, 0, 0, 1.]])).tolist()


SAG_FIX_MIN = 0.005   # 집는 자세에서 실제 손끝(FK)이 목표와 수평으로 이만큼 넘게 어긋나면 그만큼 더 겨눠 한 번 다시 보냄
SAG_FIX_MAX = 0.03    # Lv3 6a74af3b S2: 보정량이 이보다 크면 보정 없이 닫음(설계상 1~2 cm)


CAP_GRIP_W_MAX = 0.03   # CAP-Z-01: 잡는 폭이 이보다 좁으면(포켓볼 뚜껑 .023) 낮아진 높이도 위로 보정 — 뚜껑 세로 창이 좁음(Claude 제안값)


def sag_aim(target, actual, phi, ik_phi_fn, lo=SAG_FIX_MIN, hi=SAG_FIX_MAX, z_up=False):
    """처짐 보정 판단 → (관절 또는 None, 사유). 같은 도구 각(ik_phi)만 쓴다(Lv3 S1: 바닥 근처 각 변경은 손가락–바닥 미검사).
    z_up(CAP-Z-01, 뚜껑 잡기만): 손끝이 목표보다 낮으면 그만큼 위로도 겨눔(높이를 올리기만 — 바닥 쪽으로는 안 감)."""
    ex, ey = target[0] - actual[0], target[1] - actual[1]
    ez = max(0.0, target[2] - actual[2]) if z_up else 0.0
    if z_up and ez > lo:
        d = math.sqrt(ex * ex + ey * ey + ez * ez)
        if d > hi:
            return None, f'손끝 차이 {d * 100:.1f} cm(높이 {ez * 100:.1f} cm 낮음) > {hi * 100:.0f} cm → 보정 없이 닫음(S2)'
        j = ik_phi_fn(target[0] + ex, target[1] + ey, target[2] + ez, phi)
        if j is None:
            return None, f'손끝이 {ez * 100:.1f} cm 낮음, 같은 도구 각 IK 없음 → 보정 없이 닫음(S1)'
        return j, f'손끝이 앞 {ex * 100:+.1f} cm·옆 {ey * 100:+.1f} cm·높이 {-ez * 100:+.1f} cm 어긋남(뚜껑 잡기) → 그만큼 더 겨눠 다시 보냄'
    d = math.hypot(ex, ey)
    if d <= lo:
        return None, f'손끝 차이 {d * 100:.1f} cm ≤ {lo * 100:.1f} cm → 보정 안 함'
    if d > hi:
        return None, f'손끝 차이 {d * 100:.1f} cm > {hi * 100:.0f} cm → 보정 없이 닫음(S2)'
    j = ik_phi_fn(target[0] + ex, target[1] + ey, target[2], phi)
    if j is None:
        return None, f'손끝 차이 {d * 100:.1f} cm, 같은 도구 각 IK 없음 → 보정 없이 닫음(S1)'
    return j, f'손끝이 앞 {ex * 100:+.1f} cm·옆 {ey * 100:+.1f} cm 어긋남 → 그만큼 더 겨눠 다시 보냄'


LIFT_REGION = (0.59, 0.97, 0.125, 0.79)   # 들어 올린 뒤 손가락 사이 물품이 보이는 화면 영역(x0,x1,y0,y1 비율, 12-10 cokegrasp·pick 사진)
LIFT_VALID_MAX = 0.5   # 그 영역 깊이 유효 비율이 이보다 작으면 물품이 카메라 바로 앞(깊이 최소 거리 안)에 들려 있음
# 12-10 실물: 빈손(144026) .86 / 잡음(144739, 따진 빈 캔이 눌려 그리퍼 45.8 mm까지 닫힘 → 접촉 False로 오판) .03


def lift_held(depth_mm, region=LIFT_REGION, thr=LIFT_VALID_MAX):
    """들어 올린 뒤 깊이 한 장 → (들려 있음?, 유효 비율). 물품이 손가락 사이에 있으면 카메라와 너무 가까워 깊이가 거의 0."""
    d = np.asarray(depth_mm)
    H, W = d.shape[:2]
    r = d[int(region[2] * H):int(region[3] * H), int(region[0] * W):int(region[1] * W)]
    frac = float((r > 0).mean()) if r.size else 1.0
    return frac < thr, round(frac, 3)


SCAN_BINS = 72          # 12-10 V2 교사 기록(「VLA 261210 2」 제안): 라이다 5° 칸
FRAMES_MIN_FREE_MB = 300.0   # 기록 폴더 여유가 이보다 적으면 기록만 안 함(동작은 계속) — auto_teach --min-data-free-mb 기본과 같음


def scan72(ranges, angle_min, inc, range_min, range_max, n=SCAN_BINS):
    """라이다 한 장 → n칸 칸별 최소 거리(m, 3자리), 유효 점 없으면 None.
    칸 k = 라이다 좌표 앞(0°)에서 반시계로 [k·360/n, (k+1)·360/n)°. 유효 = 유한·range_min 초과·range_max 미만.
    자기 몸(팔·든 물품)에 맞은 점도 그대로 둔다(가공 없음 — 학습 쪽에서 판단)."""
    r = np.asarray(ranges, float)
    if r.size == 0:
        return [None] * n
    ang = angle_min + np.arange(r.size) * inc
    ok = np.isfinite(r) & (r > max(float(range_min), 0.0)) & (r < float(range_max))
    b = np.floor(np.degrees(np.mod(ang, 2 * np.pi)) / (360.0 / n) + 1e-9).astype(int) % n
    m = np.full(n, np.inf)
    np.minimum.at(m, b[ok], r[ok])
    return [None if not np.isfinite(v) else round(float(v), 3) for v in m]


def teach_row(p, goal=None, **extra):
    """교사 값: 지금 차체 odom 자세 p=(x, y, yaw) → 목표 odom 점까지 방위(°, 왼쪽 +)·거리(m). 목표·자세 없으면 None."""
    d = dict(goal_odom=None, bearing_deg=None, dist_m=None)
    if p is not None and goal is not None:
        dx, dy = float(goal[0]) - p[0], float(goal[1]) - p[1]
        d.update(goal_odom=[round(float(goal[0]), 4), round(float(goal[1]), 4)],
                 bearing_deg=round(math.degrees(math.remainder(math.atan2(dy, dx) - p[2], 2 * math.pi)), 2),
                 dist_m=round(math.hypot(dx, dy), 4))
    d.update(extra)
    return d


def frames_ready(frames_dir, report_fn):
    """--frames-ready(12-10 V2): 회차 폴더(frames_dir의 윗폴더)에 실행 기록 사본 report.json을 두고 auto_teach.write_manifest로
    manifest.json·READY → (파일 수, 바이트, manifest sha). PC auto_teach_pull.py가 sha256을 맞춰 가져간 뒤 목록 파일만 지움."""
    import shutil
    import auto_teach as AT
    ep = Path(frames_dir).expanduser().parent
    shutil.copyfile(report_fn, ep / 'report.json')
    return AT.write_manifest(ep)


def camera_check(info, oar, cs):
    """12-10 팀 규격(D435 16:9 화면): 시작 때 camera_info 확인 → (됨?, 설명). C2(camera_scale·grip_box) 판이 아니면 거부(fail-closed),
    camera_scale이 아는 두 화면(기준 4:3·팀 16:9, cs.KNOWN)과 fx·주점이 맞아야 함."""
    if cs is None or not hasattr(oar, 'grip_box'):
        return False, 'orbit_auto_roi C2·camera_scale이 이 폴더에 없음(설치 묶음 확인) → 화면 크기를 못 다룸'
    W, H = int(info.width), int(info.height)
    try:
        s = cs.scale(list(info.k), W, H)
    except cs.CameraScaleError as e:
        return False, f'camera_info 거부: {e}'
    return True, f'{W}x{H} fx {float(info.k[0]):.1f} 배율 {s:.3f}'


def lift_region_for(K, W, H, cs, region=LIFT_REGION):
    """LIFT_REGION(기준 4:3 화면 비율, 12-10 실물로 정함) → 지금 화면 비율. 같은 실제 시야 영역을 camera_scale.box로 옮김."""
    rw, rh = next(sz for sz, sc in cs.KNOWN.items() if sc == 1.0)
    b = cs.box((region[0] * rw, region[2] * rh, region[1] * rw, region[3] * rh), list(K), W, H)
    return (b[0] / W, b[2] / W, b[1] / H, b[3] / H)


def fresh_after(frames, t_ref, stamp_fn):
    """Lv3 4faf1179 L1: t_ref보다 늦은 스탬프의 가장 새 프레임, 없으면 None(끊긴·오래된 깊이로 '들림' 오판 방지)."""
    new = [f for f in frames if stamp_fn(f) > t_ref]
    return max(new, key=stamp_fn) if new else None


def held_after_lift(grip_held, lh):
    """들기 확인이 True일 때만 잡음으로 바꿈. None(unknown)·False면 그리퍼 판정 그대로."""
    return True if lh is True else grip_held


# HELD-LIFT-01(12-11, 사용자 "네, 고쳐줘"): 잡은 직후(들기 전)와 들기 뒤 같은 영역의 깊이 유효 비율을 비교한다.
#   12-10~11 실물 12회(480·360): 잡음 10회의 변화는 −.02~+.01이었고, 빈손 2회(144026·205911)는 +.73·+.79였다.
#   093130(360, 캔이 화면 아래쪽): 들기 뒤 유효 .72라 옛 기준(< .5)으로는 빈손 오판이었지만, 변화는 −.02라 잡음이다.
#   그리퍼(콜라): 목표 관절 .0033(A표 44.1 mm). 빈손 2회는 .0036(목표 도착 — 닫기 루프가 |g−목표| < .0005에서 멈춤)이었고,
#   잡음 10회는 .0039 이상이었다. 손가락 사이가 비면 목표까지 닫히므로, 이 조건으로 '허공을 쥔 채 화면이 안 바뀜'을 거른다.
LIFT_DV_MAX = 0.25         # 들기 전→뒤 유효 비율 변화가 이보다 작으면 화면이 그대로(물품이 카메라와 같이 올라감)
GRIP_REACHED_TOL = 0.0005  # grip_close_g3가 '목표 도착'으로 멈추는 관절 차이와 같음(이만큼 못 미쳐 멈춰야 손가락 사이에 뭔가 있음)
GRIP_LAST = {}             # grip_close_g3가 남기는 마지막 그리퍼 관절·목표(HELD-LIFT-01 비교용)


def region_valid_frac(depth_mm, region):
    """깊이 한 장의 영역(x0,x1,y0,y1 비율) 안 유효(>0) 비율. 영역이 비면 None."""
    d = np.asarray(depth_mm)
    H, W = d.shape[:2]
    r = d[int(region[2] * H):int(region[3] * H), int(region[0] * W):int(region[1] * W)]
    return round(float((r > 0).mean()), 3) if r.size else None


def lift_unchanged_held(frac_before, frac_after, g, tgt, dv_max=LIFT_DV_MAX, tol=GRIP_REACHED_TOL):
    """HELD-LIFT-01: (들기 뒤 − 들기 전) 유효 비율 < dv_max이고 그리퍼가 목표 + tol 이상에서 멈췄으면 True(들려 있음).
    값이 하나라도 None·NaN이면 None(비교 안 함, 기존 판정 그대로)."""
    vals = (frac_before, frac_after, g, tgt)
    if any(v is None for v in vals):
        return None
    try:
        if not all(math.isfinite(float(v)) for v in vals):
            return None
    except (TypeError, ValueError):
        return None
    return bool((frac_after - frac_before) < dv_max and g >= tgt + tol)


# LIDAR-CLUSTER-01(12-11 사용자 "라이다의 어느정도 군집이 생겨야 장애물로 인식하게 하자 너무 얇은건 인식하지않게"):
#   라이다 .0157 rad(0.9°)/점(12-11 Pi /scan angle_increment) → 3점 덩어리 = 폭 ≥ 2×r×.0157(.3 m 9 mm, .5 m 1.6 cm).
#   094957: 운반 회전이 차체 뒤 모서리 점 1개(사진 때 1개·0개)로 두 번 멈춤 → 끊어 돈 동안 odom 오차가 쌓임.
LIDAR_MIN_PTS = 3      # 이웃 간격 ≤ LIDAR_LINK_D로 이어진 점이 이만큼 모여야 장애물(Pi 정지 판단도 ±20° 안 3번째 가까운 점)
LIDAR_LINK_D = 0.03    # 같은 덩어리로 볼 이웃 점 간격(m) — 1 m에서 점 간격 1.6 cm


def lidar_cluster_keep(x, y, min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D):
    """각도 순서 점(x, y) → 남길 점 표시(bool 배열). 앞뒤 이웃과 link_d 이하로 이어진 덩어리 크기 ≥ min_pts만 True.
    마지막 점과 첫 점도 이웃(한 바퀴). 점이 없으면 빈 배열, min_pts ≤ 1이면 모두 True."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    n = len(x)
    if n == 0:
        return np.zeros(0, bool)
    if min_pts <= 1:
        return np.ones(n, bool)
    link = np.hypot(np.roll(x, -1) - x, np.roll(y, -1) - y) <= link_d   # link[i]: i와 i+1(마지막은 0) 이어짐
    if n == 1:
        link[:] = False
    if link.all():
        return np.full(n, n >= min_pts)
    s = (int(np.flatnonzero(~link)[0]) + 1) % n     # 끊긴 곳 다음 점부터 한 바퀴
    order = np.roll(np.arange(n), -s)
    keep = np.zeros(n, bool)
    start = 0
    for i in range(n):
        if not link[order[i]]:
            if i - start + 1 >= min_pts:
                keep[order[start:i + 1]] = True
            start = i + 1
    return keep


THIN_NEAR_R = 1.5      # THIN-NEAR-01(12-11 사용자 "네, 넣어"): 이 안(base 원점 기준, m)에서 뺀 점은 따로 세고 위치를 남김
THIN_NEAR_KEEP = 40    # 남기는 묶음 수: 원점에 가까운 순(같은 거리는 나중 것) — 실물 scan 6장에서 1.5 m 안 뺀 묶음은 대부분 1 m 밖 잡음이라 최근 순이면 가까운 것이 밀림
THIN_CLOSE_R = 0.6     # 따로 세는 가까운 거리(m): 회전 궤적(대체로 .3 m 안)·뒤 띠(.4 m까지)보다 넉넉히


def thin_near_groups(x, y, keep, near_r=THIN_NEAR_R, link_d=LIDAR_LINK_D, foot=(-0.205, 0.077, -0.155, 0.155)):
    """LIDAR-CLUSTER로 뺀 점(keep False) 중 base 원점에서 near_r 안인 점을 각도 순서로 이어진 묶음(이웃 간격 ≤ link_d)별로
    → [dict(x, y, n, r)]: 묶음 중심 x·y(m), 점 수, 원점 거리. 기록용(판단에 안 씀).
    BIN-RELOC-02(Lv3 조건 ②, 112820 r .116~.126): 차체 바닥 foot(= FOOT, x 최소·최대·y 최소·최대) 안 점(자기 몸)은 묶음에 안 넣음. foot=None이면 전과 같음."""
    x = np.asarray(x, float)
    y = np.asarray(y, float)
    keep = np.asarray(keep, bool)
    sel = ~keep & (np.hypot(x, y) < near_r)
    if foot is not None:
        sel &= ~((x >= foot[0]) & (x <= foot[1]) & (y >= foot[2]) & (y <= foot[3]))
    idx = np.flatnonzero(sel)
    groups = []
    i = 0
    while i < len(idx):
        j = i
        while (j + 1 < len(idx) and idx[j + 1] == idx[j] + 1
               and float(np.hypot(x[idx[j + 1]] - x[idx[j]], y[idx[j + 1]] - y[idx[j]])) <= link_d):
            j += 1
        g = idx[i:j + 1]
        cx, cy = float(x[g].mean()), float(y[g].mean())
        groups.append(dict(x=round(cx, 3), y=round(cy, 3), n=int(len(g)), r=round(float(np.hypot(cx, cy)), 3)))
        i = j + 1
    return groups


CORR_AHEAD = 0.35    # 운반 중 앞 통로 검사 길이 상한(범퍼 앞, m)
CORR_MARGIN = 0.10   # 갈 거리 너머 여유(m)


def corridor_len(d, full=CORR_AHEAD, margin=CORR_MARGIN):
    """12-10 run 145305: 정렬점 10 cm 앞에서 든 캔 가장자리 혼합 점(캔 .2·수거함 .6 사이 .45 m)이 통로 끝(.427)에 걸려 20 s 정지.
    멈출 자리 너머는 가지 않으므로 통로 검사 길이 = min(상한, 남은 거리 + 여유)."""
    return min(full, max(0.0, d) + margin)


# ---------------- 12-10 밤 APPROACH-LOWOBS-01(Lv3 조건부 승인): 다시 재기 전 접근 중 낮은 장애물(라이다 .132 아래) ----------------
# 근거: artifacts/approach_lowobs_v1/cand(실제 접근 6회차를 이 함수로 재생, 회전 끝난 장부터 = 실제 코드와 같음, grid_summary_v2.txt
# + 가짜 누운 캔 상자 6.6×6.6×5.3). 회전 끝난 자리에서 상자 앞면이 범퍼 앞 ≥ .24 m면 6/6, .19 m는 왼쪽 옆 .12만 5/6, .14 m는 오른쪽 .12 6/6·
# 가운데 5/6·가운데 오른쪽 .06 3/6·왼쪽 .12 1/6, .09 m 이하는 대부분 못 봄. 왼쪽이 약한 까닭: 깊이(D435 스테레오)는 가까운 그리퍼 손가락의
# 왼쪽에 그림자(깊이 0)가 생김 — 컬러로는 바닥이 보여도 깊이가 없음(why_left_ep001.jpg). 사각 = 범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안·
# 가운데 오른쪽 일부. 높이 3 cm 미만(nav_seen OBST_H)도 못 봄.
CARRY_SELF_BOX = (0.152, 0.035)   # CARRY-SELF-01(12-13 평가 3회차 163305 운반): 운반 앞 통로 raw 점 세기에서 뺄 차체 고정 점 자리 — base_footprint x ≤ .152·|y| ≤ .035.
                                 # bag /scan: 운반 중(16:42~16:45)에만 base x .092~.146·y −.018~0에 점 1~2개가 계속 깜빡임(빈손 구간 0/5,333장) → 든 물품·그리퍼가 라이다 높이를 가로지름(B1).
                                 # 이 상자는 이번 운반 자세(물품 link1 앞 .28·바닥 위 +.06·도구 각 .90) 기준 — 운반 자세가 바뀌면 맞지 않을 수 있음. 값은 Claude 제안값.
                                 # 위험: 범퍼 앞 .075 안 가운데 7 cm 안 진짜 물체는 이 검사에서 안 셈(다가오는 동안 front()·.35 통로가 먼저 잡음)
LOWOBS_CROP_FRAC = 0.0375   # 깊이 좌우 가장자리 버림(화면 폭 비율, 폭 640이면 24 px) — 재생 거짓 막힘 2/6의 원인(222416 왼쪽 아래 모서리·211023 오른쪽 끝 잡음)
LOWOBS_NEED = 2         # 장애물 칸 확인 = 연속으로 장애물을 본 장 수 ≥ 이것(가장자리 버림과 함께 재생 6/6 거짓 막힘 0)
LOWOBS_MARGIN = 0.03    # 접근 띠 반폭 = 차체 반폭 .155 + 이것
LOWOBS_CELL = 0.025     # nav_seen 칸과 같은 크기(m)
LOWOBS_DT = 0.3         # 깊이 처리 간격(s) — Pi CPU(CPU-GUARD-01), seen_add와 같음
LOWOBS_SAY = 30.0       # 기다리는 동안 살아 있음 알림 간격(s)


def lowobs_item_r(item, orientation):
    """대상 물품 제외 반경(Lv3: 대상 깊이 덩어리를 장애물로 세지 않음) = 바닥에서 본 물품 반 길이(세움 = 반폭, 눕힘 = 높이 절반) + .10, 최소 .12.
    +.10 = 대상 자리 오차(≤ .04) + 칸 대각 .035 + 한 칸 .025. 재생(접근 6회차, 띠를 대상 중심 .03 m까지 늘린 stop_x .20)에서 세운 콜라 덩어리는
    반경 .09까지 남고 .10부터 0 → 한 칸 더. 물품 모르면 .15. (stop_x .42면 띠 끝이 대상 중심 앞 ≈ .25 m라 보통 띠에 안 닿음)"""
    t = ITEM_TOP.get(item)
    if t is None:
        return 0.15
    half = t['standing'] / 2 if orientation == 'lying' else max(ITEM_HALF_W.get(item, 0.031), ITEM_HALF_DEPTH.get(item, 0.031))
    return max(0.12, half + 0.10)


def lowobs_cells(xy, cell=LOWOBS_CELL):
    xy = np.asarray(xy, float).reshape(-1, 2)
    return set(map(tuple, np.floor(xy / cell).astype(int).tolist())) if len(xy) else set()


def lowobs_frame(cnt, dep_mm, K, T, crop_frac=LOWOBS_CROP_FRAC, step=4, cell=LOWOBS_CELL):
    """깊이 한 장 → cnt(odom 칸 → 장애물로 연속 본 장 수) 갱신. 이 장에 장애물 점(바닥 위 nav_seen.OBST_H)이 있는 칸은 +1, 바닥 점만 있는 칸은 지움
    (나중 관측이 이김 — 치운 물체·한 장 잡음). 좌우 crop_frac(폭 비율)을 버리고 그리퍼 손가락(nav_seen.finger_mask)을 뺌(재생과 같은 순서).
    반환 (장애물 칸 수, 바닥 칸 수) 또는 None(점 부족·바닥 못 맞춤 → cnt 안 바꿈)."""
    dep = np.asarray(dep_mm)
    c = int(round(crop_frac * dep.shape[1]))   # 화소 상수 없이 메시지 크기로(test_pick360 T7)
    if c > 0:
        dep = dep.copy()
        dep[:, :c] = 0
        dep[:, -c:] = 0
    P = NS.depth_to_odom(dep, K, T, step, drop=NS.finger_mask(dep, step))
    if len(P) < 200:
        return None
    h = NS.floor_heights(P)
    if h is None:
        return None
    o = (h >= NS.OBST_H[0]) & (h <= NS.OBST_H[1])
    ko = lowobs_cells(P[o, :2], cell)
    kf = lowobs_cells(P[np.abs(h) <= NS.FLOOR_H, :2], cell) - ko
    for k in ko:
        cnt[k] = cnt.get(k, 0) + 1
    for k in kf:
        cnt.pop(k, None)
    return len(ko), len(kf)


def lowobs_clear_foot(cnt, x, y, th, foot=FOOT, cell=LOWOBS_CELL):
    """차체 바닥 사각형 안(칸 중심) 칸의 수를 지움 — 지금 차체가 그 위(nav_seen.mark_rect와 같은 규칙)."""
    if not cnt:
        return 0
    c, s_ = math.cos(th), math.sin(th)
    n = 0
    for k in list(cnt):
        dx, dy = (k[0] + 0.5) * cell - x, (k[1] + 0.5) * cell - y
        bx, by = c * dx + s_ * dy, -s_ * dx + c * dy
        if foot[0] <= bx <= foot[1] and foot[2] <= by <= foot[3]:
            del cnt[k]; n += 1
    return n


def lowobs_rekey(cnt, G, cell=LOWOBS_CELL):
    """LO가 odom을 고치면(G) 칸 중심을 옮겨 다시 칸에 넣음(겹치면 큰 수)."""
    out = {}
    for k, v in cnt.items():
        p = NS.apply_pt(G, ((k[0] + 0.5) * cell, (k[1] + 0.5) * cell))
        nk = (math.floor(p[0] / cell), math.floor(p[1] / cell))
        out[nk] = max(out.get(nk, 0), v)
    return out


def lowobs_band(cnt, x, y, tgt, ahead, item_r, need=LOWOBS_NEED, margin=LOWOBS_MARGIN, front=FOOT[1], half_w=FOOT[3], cell=LOWOBS_CELL):
    """남은 접근 띠: 대상 쪽 방향으로 차체 앞 끝(front)부터 ahead m 더, 반폭 half_w+margin, 대상 원 item_r 안 표본은 뺌(재생 replay_corridor와 같음).
    → 확인된(need장 이상) 장애물 칸 [(칸 중심 odom x, y, 장 수, 앞 끝에서 앞쪽 거리)] 가까운 순."""
    if ahead <= 0 or not cnt:
        return []
    hd = math.atan2(tgt[1] - y, tgt[0] - x)
    c, s_ = math.cos(hd), math.sin(hd)
    S_, L_ = np.meshgrid(np.arange(front, front + ahead + 1e-9, cell / 2),
                         np.arange(-(half_w + margin), half_w + margin + 1e-9, cell / 2), indexing='ij')
    px, py = x + c * S_ - s_ * L_, y + s_ * S_ + c * L_
    keep = np.hypot(px - tgt[0], py - tgt[1]) >= item_r
    hits = {}
    for X_, Y_, d in zip(px[keep].tolist(), py[keep].tolist(), (S_[keep] - front).tolist()):
        k = (math.floor(X_ / cell), math.floor(Y_ / cell))
        n = cnt.get(k, 0)
        if n >= need and (k not in hits or d < hits[k][1]):
            hits[k] = (n, d)
    return sorted((((k[0] + 0.5) * cell, (k[1] + 0.5) * cell, n, d) for k, (n, d) in hits.items()), key=lambda r: r[3])


STRAIGHT_MAX = 0.60     # O4-STRAIGHT-01: 본 바닥 지도 없이 끝 쪽 자리로 직선 이동하는 최대 거리(실물 095939·100027 끝 쪽 자리 .41·.46 m; 배치 .50~.60 + standoff .328이면 가까운 끝은 ≤ .6)
NEAR_D_MAX = 0.50       # O4-NEAR-01(Claude 제안값): 누운 물품을 찾은 base 거리가 이보다 멀면 다가가 다시 찾음. 실물 처음 재기 짧은 변 오차
                        # .449 m −3 mm(103100)·.584 m +6.5(095939)·.616 m +14.5(100027)·.89 m +56(095430 → C로 잘못 건너뜀), 참값 .0525
NEAR_ALT_DEG = (15, 30, 45)   # NEAR-ALT-01(12-11 사용자 "벽 기둥이잖아. 저건 못치워"): 가까이 가기 막히면 물품 둘레 다른 접근 자리 각(Claude 제안값)
NEAR_ALT_CLEAR = 0.20         # NEAR-ALT-01: 장애물 칸 중심 ↔ 이동 선분 최소 거리 = 접근 띠 반폭 .185 + 칸 반 대각 .018 ≈ .20(Claude 제안값)
NEAR_D_GOAL = 0.45      # O4-NEAR-01: 다가가 멈출 base 거리(실물 성공 .449). 시야 검증 artifacts/o4_near_v1/near_fov_calc.py(FK FRONT·640×360
                        # 공장 K·기울기 ±4.5°·좌우 ±10°·축 0~170°·가장자리 8 px): 누운 콜라·초코 .375~.80, 포켓볼 .40~.775에서 전체 보임
SWEEP_MIN = 0.03        # O4-STRAIGHT-01 Lv3 조건 1(.03은 Claude 제안값): 시작 회전·직진·자리 회전 동안 차체 바닥 사각형(FOOT)과 누운 물품 외곽
                        # 최소 거리. 누운 물품(높이 ≤ .0525)은 라이다(.132)에 안 보여 rotate 궤적 검사로 못 봄. 정면 자세 팔·그리퍼 최저 ≈ .19 m라 차체만 봄.


SIDE_OFFS = (0.25, 0.35, 0.45, 0.55)   # SIDE-STEP-01: 막은 장애물 옆으로 비켜 설 자리, 가던 선에서 옆 거리(m) — Claude 제안값


def side_spots(here, goal, obs, rot_r, clear=None, offs=SIDE_OFFS, front=None, goal_excl=0.0):
    """SIDE-STEP-01: here→goal 선을 막은 장애물(obs = 카메라 확인 칸 중심 odom) 옆으로 비켜 설 자리 후보.
    자리 P = here + u·f + n·(±s), f ∈ {가장 가까운 장애물 앞뒤 위치, +.15}. 조건: here→P(끝은 앞 끝 front만큼 더)·P→goal 선분이
    장애물에서 ≥ clear(goal 둘레 goal_excl 안 칸은 대상 물품이라 뺌), P·here 회전 원(rot_r) 안 장애물 0.
    → [(x, y, s(+왼쪽), f, 최소 거리)] 작은 |s| 먼저. here 회전 원에 장애물이 있거나 앞을 막은 장애물이 없으면 []."""
    clear = NEAR_ALT_CLEAR if clear is None else clear
    front = FOOT[1] if front is None else front
    dx, dy = goal[0] - here[0], goal[1] - here[1]
    D = math.hypot(dx, dy)
    if D < 0.05 or any(math.hypot(o[0] - here[0], o[1] - here[1]) < rot_r for o in obs):
        return []
    u = (dx / D, dy / D); n = (-u[1], u[0])
    along = [((o[0] - here[0]) * u[0] + (o[1] - here[1]) * u[1], (o[0] - here[0]) * n[0] + (o[1] - here[1]) * n[1]) for o in obs]
    ahead = [al for al, lt in along if 0.0 < al < D and abs(lt) < clear + 0.30]
    if not ahead:
        return []
    a0 = min(ahead)
    obs2 = [o for o in obs if math.hypot(o[0] - goal[0], o[1] - goal[1]) >= goal_excl]
    out = []
    for f in sorted({round(min(max(a0, 0.15), D), 3), round(min(max(a0 + 0.15, 0.15), D), 3)}):
        for sv in offs:
            for sg in (1, -1):
                px, py = here[0] + u[0] * f + n[0] * sg * sv, here[1] + u[1] * f + n[1] * sg * sv
                L = math.hypot(px - here[0], py - here[1])
                ex, ey = px + (px - here[0]) / L * front, py + (py - here[1]) / L * front
                m1 = min((seg_dist(o, here, (ex, ey)) for o in obs), default=float('inf'))
                m2 = min((seg_dist(o, (px, py), goal) for o in obs2), default=float('inf'))
                r_end = min((math.hypot(o[0] - px, o[1] - py) for o in obs), default=float('inf'))
                if m1 >= clear and m2 >= clear and r_end >= rot_r:
                    out.append((px, py, round(sg * sv, 3), f, round(min(m1, m2, r_end), 3)))
    out.sort(key=lambda r: (abs(r[2]), r[3], -r[4]))
    return out


def seg_dist(p, a, b):
    """점 p ↔ 선분 a-b 거리."""
    ax, ay = a; bx, by = b; dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    u = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((p[0] - ax) * dx + (p[1] - ay) * dy) / L2))
    return math.hypot(p[0] - ax - u * dx, p[1] - ay - u * dy)


def near_alt_spots(cxy, here, obs, d_goal, rot_r, degs=NEAR_ALT_DEG, clear=NEAR_ALT_CLEAR, front=FOOT[1]):
    """NEAR-ALT-01: 물품 cxy 둘레 반경 d_goal 위 다른 접근 자리 후보(지금 방향에서 ±degs°). obs = 카메라 확인 장애물 칸 중심 odom 목록.
    조건: 지금 자리→자리 이동 선분(끝은 앞 끝 front만큼 더)에서 장애물 ≥ clear, 도착 자리·지금 자리 회전 원(rot_r) 안 장애물 0.
    → [(x, y, φ°, 최소 거리)] 작은 |φ| 먼저(같으면 여유 큰 것)."""
    bx, by = here[0] - cxy[0], here[1] - cxy[1]
    beta = math.atan2(by, bx)
    out = []
    if any(math.hypot(o[0] - here[0], o[1] - here[1]) < rot_r for o in obs):
        return out
    for d in degs:
        for sg in (1, -1):
            ph = math.radians(sg * d)
            sx, sy = cxy[0] + d_goal * math.cos(beta + ph), cxy[1] + d_goal * math.sin(beta + ph)
            L = math.hypot(sx - here[0], sy - here[1])
            if L < 1e-3:
                continue
            ex, ey = sx + (sx - here[0]) / L * front, sy + (sy - here[1]) / L * front
            m = min((seg_dist(o, here, (ex, ey)) for o in obs), default=float('inf'))
            r_end = min((math.hypot(o[0] - sx, o[1] - sy) for o in obs), default=float('inf'))
            if m >= clear and r_end >= rot_r:
                out.append((sx, sy, sg * d, round(min(m, r_end), 3)))
    out.sort(key=lambda r: (abs(r[2]), -r[3]))
    return out


def foot_item_dist(x, y, yaw, cxy, th, hl, hw, n=24):
    """차체 바닥 사각형 FOOT(자세 x, y, yaw)과 물품 사각형(중심 cxy, 축 th, 반길이 hl, 반폭 hw) 최소 거리(m). 겹치면 −1."""
    xs, ys = np.linspace(FOOT[0], FOOT[1], n), np.linspace(FOOT[2], FOOT[3], n)
    P = np.concatenate([np.stack([xs, np.full(n, FOOT[2])], 1), np.stack([xs, np.full(n, FOOT[3])], 1),
                        np.stack([np.full(n, FOOT[0]), ys], 1), np.stack([np.full(n, FOOT[1]), ys], 1)])
    c, s = math.cos(yaw), math.sin(yaw)
    wx, wy = x + c * P[:, 0] - s * P[:, 1], y + s * P[:, 0] + c * P[:, 1]
    ct, st_ = math.cos(th), math.sin(th)
    u, v = ct * (wx - cxy[0]) + st_ * (wy - cxy[1]), -st_ * (wx - cxy[0]) + ct * (wy - cxy[1])
    du, dv = np.maximum(np.abs(u) - hl, 0.0), np.maximum(np.abs(v) - hw, 0.0)
    if bool(((np.abs(u) <= hl) & (np.abs(v) <= hw)).any()):
        return -1.0
    cu = cxy[0] - x; cv = cxy[1] - y   # 물품이 차체 안에 통째로 들었는지(외곽 점만으로는 못 봄)
    if FOOT[0] <= c * cu + s * cv <= FOOT[1] and FOOT[2] <= -s * cu + c * cv <= FOOT[3]:
        return -1.0
    return float(np.hypot(du, dv).min())


def straight_via(here, sp_xy, cxy, need, smax, extra=(0.03, 0.08), n=16):
    """DOGLEG-01: here → W → sp_xy 두 직선이 각각 ≤ smax이고 물품 중심 cxy에서 ≥ need인 경유점 W(물품 중심 둘레 need+extra 원 위,
    here 쪽 방향에서 sp 쪽 방향까지 양쪽 호를 n등분) 중 두 다리 합이 가장 짧은 것. 없으면 None."""
    def clr(a_, b_):
        vx, vy = b_[0] - a_[0], b_[1] - a_[1]
        ll = vx * vx + vy * vy
        u = 0.0 if ll < 1e-12 else max(0.0, min(1.0, ((cxy[0] - a_[0]) * vx + (cxy[1] - a_[1]) * vy) / ll))
        return math.hypot(a_[0] + u * vx - cxy[0], a_[1] + u * vy - cxy[1])
    ah = math.atan2(here[1] - cxy[1], here[0] - cxy[0])
    asp = math.atan2(sp_xy[1] - cxy[1], sp_xy[0] - cxy[0])
    d = math.remainder(asp - ah, 2 * math.pi)
    best = None
    for ex in extra:
        r = need + ex
        for arc in (d, d - math.copysign(2 * math.pi, d)):
            for k in range(1, n):
                ang = ah + arc * k / n
                W = (cxy[0] + r * math.cos(ang), cxy[1] + r * math.sin(ang))
                l1, l2 = math.dist(here, W), math.dist(W, sp_xy)
                if l1 > smax or l2 > smax or clr(here, W) < need or clr(W, sp_xy) < need:
                    continue
                if best is None or l1 + l2 < best[2]:
                    best = (W[0], W[1], l1 + l2)
    return None if best is None else (best[0], best[1])


def straight_sweep_min(start, h_go, sp_xy, h_face, cxy, th, hl, hw, step_deg=2.0, step_m=0.01):
    """O4-STRAIGHT-01: 시작 회전(start yaw → h_go)·직진(start → sp_xy)·자리 회전(h_go → h_face) 동안 foot_item_dist 최솟값."""
    best = float('inf')
    for (px, py), y0, y1 in (((start[0], start[1]), start[2], h_go), (sp_xy, h_go, h_face)):
        dd = math.remainder(y1 - y0, 2 * math.pi)
        for k in range(int(abs(math.degrees(dd)) / step_deg) + 2):
            best = min(best, foot_item_dist(px, py, y0 + dd * min(1.0, k * step_deg / max(abs(math.degrees(dd)), 1e-9)), cxy, th, hl, hw))
    L = math.dist(start[:2], sp_xy)
    for k in range(int(L / step_m) + 2):
        f = min(1.0, k * step_m / max(L, 1e-9))
        best = min(best, foot_item_dist(start[0] + (sp_xy[0] - start[0]) * f, start[1] + (sp_xy[1] - start[1]) * f, h_go, cxy, th, hl, hw))
    return best


ALIGN_SHIFT_MAX = 0.03  # ALIGN-LOOK-01 — Claude 제안값(Lv3 조건 2: 실측 근거 아님): 내리기 전 다시 본 중심이 앞 잰 중심과 이보다 멀면 그 자리에서 안 잡음(J1 또는 14)
ALIGN_X_RANGE = (0.275, 0.305)   # ALIGN-LOOK-01 Lv3 조건 1: 다시 보기 자세 근거 j1-DIAG C2(c2.json ef22bb58) a 0 p2(정면→보기) ok인 x(.275·.29·.305)만. 밖이면 다시 보기 생략
FINAL_MOVE_MAX = 0.20   # 12-10 Lv3 d98dcc20 조건: 카메라로 마지막 잰 뒤 odom 이동이 이보다 길면 팔 안 내림(설계상 약 .12, 기하 안전 장치)


GRASP_DEEP_STEP = 0.015   # GRASP-DEEP-01(12-13 6회차 말차 3번 빈손, 사용자 "재시도시에는 궤적을 바꿔야"): 다시 잡기 n번째는
GRASP_DEEP_MAX = 0.03     #   물품을 n×.015 m(최대 .03) 더 깊이 손가락 사이로 넣음 — 차체를 그만큼 더 다가가고 팔은 같은 거리로 뻗음(Claude 제안값)
GRASP_DEEP = [0.0]        # 이번 pick()의 깊이(첫 집기 0)


def retry_deep(n, step=GRASP_DEEP_STEP, hi=GRASP_DEEP_MAX):
    """다시 잡기 n번째(0=첫 집기) → 더 넣을 깊이(m)."""
    return max(0.0, min(hi, n * step))


def grasp_ik_deep(ik, ik_phi, x, y, z, deep, step=0.005):
    """집기 IK(내리기·물품 위 +.06·들기 +.08)를 x+deep부터 step씩 줄여 0까지 시도 → (쓴 깊이, jg, jp, jl, phi).
    셋 다 되는 첫 깊이를 씀. 0에서도 안 되면 (0, jg, jp, jl, phi) 그대로(호출부가 IK 실패 8)."""
    k = int(round(max(0.0, deep) / step))
    out = None
    for i in range(k, -1, -1):
        d = i * step
        gx = x + d
        jg, phi = ik(gx, y, z)
        jp = ik_phi(gx, y, z + 0.06, phi) if jg else None
        if jp is None and jg:
            jp, _ = ik(gx, y, z + 0.06)
        jl = ik_phi(gx, y, z + 0.08, phi) if jg else None
        if jl is None and jg:
            jl, _ = ik(gx, y, z + 0.08)
        out = (d, jg, jp, jl, phi)
        if jg and jp and jl:
            return out
    return out


def face_shift(item, half_depth, k_round):
    """보이는 앞면 중앙값 → 물품 중심까지 옮길 거리(m). PACK-CENTER-01: 종이팩(평면 앞면)은 중앙값이 곧 앞면이라 ×1,
    원기둥(캔·페트)은 ×k_round(.8)."""
    hd = half_depth.get(item, 0.0)
    return hd * (1.0 if item.startswith('chocoemong') else k_round)


def final_move_ok(moved, lim=FINAL_MOVE_MAX):
    """마지막 카메라 측정(다시 재기, 건너뛰었으면 처음 정지 확인) 뒤 집는 자리까지 odom 이동 moved(m)가 lim 이하인가."""
    return moved <= lim


ALIGN_LO = 0.30          # align_dist 하한(정렬점 앞 끝 바깥 최소 거리)
ALIGN_TRY_STEP = 0.025   # 12-10 밤 ALIGN-TRY-01: 본 바닥 길이 없을 때 정렬점을 이만큼씩 수거함 쪽으로 당겨 다시 찾음(ALIGN_LO까지)
TURN_TIE_DEG = 30.0   # 12-10 밤 TURN-SIDE-01(사용자 "수거함 보고 왼쪽에서 콜라 찾았으면 우측으로 돌아야지", run 222419 +178°):
                      # 운반 중 서서 돌 각이 180°에 이만큼 가까우면(150° 넘음) 두 방향 길이가 거의 같음 → 짧은 쪽 대신 목표 쪽으로.
TURN_MIN_CARRY = math.radians(25)   # carry_goto가 서서 도는 방향 차이(기존 25°와 같음, carry_turn이 끝났는지 볼 때)
ROT_RECHECK_S = 0.5   # TURN-SIDE-01: 운반 중 회전이 라이다 점으로 막히면 멈춘 자리에서 이 간격으로 다시 봄(222419 점은 정지 직후 scan에 없었음)


def turn_pick(err_deg, pref_sign, clear):
    """TURN-SIDE-01: 운반 중 서서 돌 각 고르기. err_deg = 짧은 쪽 각(−180~180), pref_sign = 목표 쪽(+1 왼·−1 오른·0 모름),
    clear(deg) = 라이다 회전 궤적 검사 통과 여부. 짧은 쪽 먼저, 단 |err| > 180−TURN_TIE_DEG이고 목표 쪽을 알면 목표 쪽 먼저.
    먼저 고른 쪽이 막히면 반대 방향(360−|err|). → (deg, 이유) 또는 (None, 이유: 두 방향 모두 막힘)."""
    alt = err_deg - math.copysign(360.0, err_deg)
    tie = abs(err_deg) > 180.0 - TURN_TIE_DEG and pref_sign != 0
    order = [alt, err_deg] if tie and math.copysign(1.0, alt) == pref_sign else [err_deg, alt]
    for i, d in enumerate(order):
        if clear(d):
            why = ('짧은 쪽' if d == err_deg else '반대쪽') + (' — 180°에 가까워 목표 쪽' if tie and i == 0 else '') \
                + ('(먼저 고른 쪽이 라이다 점으로 막힘)' if i else '')
            return d, why
    return None, '두 방향 모두 라이다 회전 궤적 검사에 막힘'


def align_dist(front, n, sight_xy, lo=ALIGN_LO, hi=0.45):
    """정렬점 = 앞 끝 + n × 이 거리. 수거함을 본 자리를 n 방향으로 투영한 거리를 [lo, hi]로 자름(본 시선 위에 둠)."""
    proj = (sight_xy[0] - front[0]) * n[0] + (sight_xy[1] - front[1]) * n[1]
    return min(hi, max(lo, proj))


def drop_lateral_ok(lat, tip_y, r_item, half_w=BIN_HALF_W, margin=0.02):
    """Lv3 C2: 놓기 직전 손끝(물품 중심)과 입구 가운데의 옆 차이 |lat − tip_y| ≤ 입구 반폭 − 물품 반폭 − 여유. -> (ok, 차이, 한계)"""
    lim = half_w - r_item - margin
    d = abs(lat - tip_y)
    return d <= lim, d, lim


def bin_stop_front_x(carry_x, inside=BIN_INSIDE, min_front=BIN_MIN_FRONT_X):
    """다가가 멈출 때 수거함 앞 끝의 link1 x: 물품 중심이 앞 끝 안쪽 inside, 범퍼 여유 하한 min_front."""
    return max(min_front, carry_x - inside)


def carry_pose(ik_phi, gx, gz, phi, xs=(0.28, 0.29, 0.30), dzs=(0.06, 0.08), dphi=0.25, step=0.05):
    """운반 자세(link1, y 0): 라이다에 가까운 작은 x 먼저(잡은 x보다 멀리는 안 감), 물품 바닥 dz ≥ CARRY_MIN_DZ,
    잡은 각 phi에서 가까운 각 먼저(±dphi). -> (x, dz, phi_c, joints) 또는 None."""
    cand = sorted({round(min(x, gx), 4) for x in xs} | {round(gx, 4)})
    offs = [0.0] + [s * k * step for k in range(1, int(round(dphi / step)) + 1) for s in (1, -1)]
    for x in cand:
        for dz in dzs:
            if dz < CARRY_MIN_DZ:
                continue
            for o in offs:
                j = ik_phi(x, 0.0, gz + dz, phi + o)
                if j is not None:
                    return x, dz, phi + o, j
    return None


def pi_sees_item(ranges, angle_min, inc, range_max, item_xy, r_item, half_deg=20.0, pad=0.04):
    """라이다 프레임 물품 중심 item_xy 둘레(r_item + pad) 안 점 중 Pi가 세는 점(.22 < r ≤ .30, 앞 ±half_deg).
    -> (Pi가 셀 물품 점 수, 그 최소 거리, 물품 둘레 모든 점 거리 목록). 3개 이상이면 Pi가 전진을 막는다."""
    seen, allr = [], []
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r <= 0 or r > range_max:
            continue
        ang = angle_min + i * inc
        x, y = r * math.cos(ang), r * math.sin(ang)
        if math.hypot(x - item_xy[0], y - item_xy[1]) > r_item + pad:
            continue
        allr.append(round(r, 3))
        if PI_SELF_M < r < PI_STOP_M and abs(math.degrees(math.remainder(ang, 2 * math.pi))) <= half_deg:
            seen.append(r)
    return len(seen), (min(seen) if seen else None), sorted(allr)
from orbit_simple_ctl import pi_front  # noqa: E402
from orbit_simple_v2 import img_array, stamp_s, tf_to_mat, yaw_of  # noqa: E402
import yolo_check as YC  # noqa: E402  YOLO-LINK-01(--yolo일 때만 씀)
import nav_seen as NS  # noqa: E402  12-10 SEEN-FLOOR-V1(라이다 위치 보정·본 바닥 격자)
import roam_mem as RM  # noqa: E402  ROAM-SEARCH-01 (a)(12-11 Lv3 조건부 승인): 기억 표·먼 의심 다가가기(--mem일 때만)
import slip_guard as SG  # noqa: E402  SLIP-GUARD-01(12-11): 바퀴 도는데 차체 덜 돎 → 정지·종료 15(빠지면 시작 안 됨)

TRASH_TOP_MAX = 0.20    # LOWOBS-TRASH-01(12-11 사용자 "낮은 쓰레기는 치워야 하는 것"): 이 높이 이하·폭 이하 덩어리는 쓰레기 후보(Claude 제안값:
TRASH_W_MAX = 0.22      # 가장 높은 미션 물품 세운 페트 .17 + .03, 가장 긴 누운 물품 ≈ .17~.20 + 여유. 수거함 폭 .245·벽은 넘음)
MOVE_ALT_N = 30         # FIRSTVIEW-DETOUR-01: 목표 자리 대신 설 근처 자리 후보 수 상한(.10 간격 .30 안 전부 = 28; 도착 둘레가 안 비면 A* 전에 바로 거름)
MOVE_LOOK_DEG = 45      # FIRSTVIEW-DETOUR-01: 우회 길이 없을 때 좌우 둘러보기 각(Claude 제안값, 회전은 라이다 궤적 검사 그대로)
MOVE_PLAN_TOTAL_S = 6.0  # 재계획 전체 A* 계산 예산(초), 소진 시 정지 대기
MOVE_REPLAN_TOTAL_S = 30.0  # 둘러보기를 포함한 재계획 전체 경과 시간 상한
TS_TURN = 25.0          # TAG-SURVEY-01: 좌우로 더 볼 각(도) — D435 컬러 HFOV 69°의 약 1/3(Claude 제안값)
TS_LOOK_S = 2.0         # TAG-SURVEY-01: 방향마다 보는 시간(s) — Claude 제안값
BIN_GO_D = (0.90, 0.70, 1.10)   # BIN-TAG-GO-01: 태그 앞 설 거리 후보(m, BIN_LIM .50~1.35 안 — Claude 제안값)
LOWLOOK_DJ4 = 0.25         # LOWLOOK-01: 누운 물품 짝수 바퀴 보기 = 정면에서 j4만 +.25(카메라 46° 아래). artifacts/item_lowlook_v1/run1: FCL 17.9 mm·421 mA·브래킷 60 mm — Claude 제안값
LOWLOOK_R = (0.25, 0.40)   # LOWLOOK-01: 그 자세 base 거리 한계(m) = 누운 초코 link1 .35~.49 − .092(화면 여유 8 px·기울기 ±4.5°)
REGRASP_LINK1 = dict(lying=0.42, standing=0.46)   # REGRASP-LOOK-01: 다시 볼 link1 거리(낮은 보기 .35~.49 / 정면 세운 콜라 .42~.64 안) — Claude 제안값
REGRASP_BACK_MAX = 0.25    # REGRASP-LOOK-01: 그 거리까지 물러서는 최대(m) — Claude 제안값
ROT_WAIT_CLEAR_S = 1.0     # ROT-WAIT-01: 비고 이만큼 지나야 다시 돎(s) — Claude 제안값
ROT_BACK_WAIT_S = 3.0      # ROT-BACK-01(12-13 평가 3회차): 회전 막힘이 이만큼 그대로면 사람이 아니라 물체로 보고 물러섬(s) — Claude 제안값
RELOC_MIN_F = 0.10         # ROT-BLOCK-03(Claude 제안값): 옮겨 찾기·우회로 옮기는 가장 짧은 거리(m)
DETOUR_MAX_F = 0.60
DETOUR_MAX_N = 3           # ROT-BLOCK-03(Claude 제안값): 한 번 찾기(search_spin 한 실행)에서 막힘 우회 횟수 — 같은 자리 오가기 막음, 다 쓰면 기억 칸 막힘은 종료 5
WALL_BLOB_M = 0.40         # ROT-BLOCK-03(Claude 제안값): 기억 장애물 덩어리 상자 대각이 이보다 크면 벽·칸막이로 보고 회전 검사에서 뺌(라이다가 봄)        # ROT-BLOCK-03(Claude 제안값): 찾기 회전 막힘 때 우회로 옮기는 가장 먼 거리(m, 본 바닥 지도 SEEN_KEEP_R .60 안)
ROT_BACK_MAX = 0.30        # ROT-BACK-01: 회전 막힘 때 물러서는 최대(m) — Claude 제안값. ROT-FWD-01 앞으로 가는 최대도 이 값
WAIT_FACE_DEG = 20.0       # WAIT-FACE-01(12-13 5회차 181903): 낮은 장애물 대기 중 '띠가 빔'은 대상 쪽과 방향 차가 이 안일 때만(D435 가로 ±35° 안에 띠 ±.185 m) — Claude 제안값
WAIT_CLEAR_FRAMES = 3      # WAIT-FACE-01: 띠가 빈 것을 이만큼 새 깊이 장으로 이어서 봐야 다시 감(LOWOBS_DT .3 s → 약 1 s) — Claude 제안값
GRIP_OPEN_SEEN = 0.016     # END-STATE-01: 그리퍼 관절 ≥ 이면 열림(열기 명령 .018) — Claude 제안값
TF_WAIT_S = 5.0   # TF-START-01: 라이다 TF를 기다리는 최대(s) — Claude 제안값
SETASIDE_SEE_D = 0.42      # SETASIDE-NEAR-01(12-13 평가 1회차): 막은 물체가 base에서 이보다 가까우면 여기까지 물러서 confirm(인식 OAR.R_MIN .35 + 여유) — Claude 제안값
SETASIDE_BACK_MAX = 0.25   # SETASIDE-NEAR-01: 물러서는 최대(m) — Claude 제안값(REGRASP_BACK_MAX와 같음)
SEEN_KEEP_TOL = (0.03, 3.0)   # SEEN-KEEP-01 Lv3 조건 1: 앞 지도 저장 때 pose와 지금 pose가 이보다(m, °) 다르면 안 읽음(손으로 옮김·launch 다시 켬·odom 끊김) — Claude 제안값
SEEN_KEEP_R = 0.60
START_ZONE_LAYOUT = (0.100, 0.750, 0.100, 0.900)   # START-ZONE-01(12-13 사용자 "보지않아도 지나갈 수 있는 안전한 공간으로 출발지역 만들어 놓으라니까", "빈손 여부 상관없이"; 12-07 결정 (D)·설치도 그림대로 확정):
START_ZONE_START = (0.550, 0.550, 0.0)             # 설치도 출발 ▶ 자세(roam_mem START_LAYOUT·firstbin_view와 같음) — --start-odom이 이 자리라고 둠
START_ZONE_UNC = (0.05, 5.0, 0.005)                # 출발 놓기 오차 ±.05 m·±5°(Lv3 Q5 ROAM 값)·설치도 읽기 2 px — 구역을 점마다 .055+5°×(출발점 거리)만큼 줄임(L3-50 D2 방식)
REAR_TOL = 0.04   # REAR-EDGE-01(12-13 4회차 173755·3회차 163623·162321: 물러서기가 '뒤 옆 −.15가 본 빈 칸 아님'으로 거부):
                  # 지나간 칸 띠가 LO 보정·칸 크기 때문에 차체 옆 끝선과 1~3 cm 어긋남(차체 폭 .31 ≈ 띠 폭 .325) → 뒤 길 검사의 '본 빈 칸' 선을
                  # 옆 끝에서 안쪽으로 이만큼 들이고, 바깥 끝선은 '장애물 칸 아님'만 봄(뒤 라이다 검사는 그대로) — Claude 제안값
SEEN_CLEAR = (3, 2)   # SEEN-CLEAR-01(12-13 사용자 "지금 만들어서 올려"): 장애물 칸을 한 장에서 바닥 점 ≥3개·장애물 점 0개로 본 것이 연속 2장이면 장애물 표시 지움 — Claude 제안값.
                      # 깊이 최소 거리(.25 m) 안 칸은 깊이가 없어 못 지움(바로 앞 물체는 계속 기억 = 의도).   # SEEN-KEEP-01(12-13 평가 4회차 첫 시도 171039·171116): 제자리 회전 궤적 검사에 넣는 기억 장애물 칸 거리(base에서, m) — Claude 제안값(THIN-NEAR close_r와 같음)
SETASIDE_REMEASURE_S = 3.0   # SETASIDE-REMEASURE-01(12-13 평가 3회차 163740): 꼭대기를 못 잰 막은 물체를 물러서·돌아 다시 잴 때 새 깊이를 기다리는 최대 시간(s) — Claude 제안값
SEARCH_REV_MIN_DEG = 10.0  # SEARCH-REV-01(12-13 7회차 사용자 "a~d 모두"): 찾기 회전이 막히면 반대로 돌아 새로 볼 각이 이 이상일 때만 반대로 — Claude 제안값
ROT_BLOB_R = 0.12          # SETASIDE-ROT-01: 회전을 막은 점에서 이 안의 기억 칸·기억 물품을 치울 덩어리로 봄(m) — Claude 제안값(물품 반 길이 + 칸)
SUSPECT_EDGE_DEG = 10.0    # SUSPECT-CENTER-01(Lv3 제안, 7회차 누운 콜라가 화면 오른쪽 끝 손가락 뒤 → 0/10 두 번): 가로 시야 끝 이 각 안 의심은 돌려 보고 확인 — Claude 제안값(≈80 px)
SUSPECT_TARGET_DEG = 18.0  # SUSPECT-CENTER-01: 그 의심을 화면 가운데에서 ±18°(≈150 px)에 둠 — 7회차 사진의 두 손가락 사이·왼손가락 왼쪽 빈 곳, Claude 제안값
SEARCH_REACH_PAD_DEG = 6.0  # ROT-BLOCK-02 D1(12-13 8회차 210727·210928): 찾기 회전 다리 끝을 잰 reach에서 이만큼 남김(여유 경계에 딱 맞추면
                            # 도는 동안 기억 칸이 자라 guard(.04)가 다리 끝에서 막음 — 186°중 29°·117°중 18°만 돎) — Claude 제안값
SEARCH_TRIM_MIN_DEG = 3.0   # ROT-BLOCK-02 D1: 다리 중간에 막히면 다시 잰 reach − PAD가 이 이상일 때만 줄여서 계속(sweep_reach 간격과 같음)
SETASIDE_FACE_DEG = 20.0    # ROT-BLOCK-02 D4(12-13 9회차 212650): 치우기 확인 전 막은 물체가 이 각보다 옆이면 그쪽으로 돎
                            # (D435 640×360 fx 454 가로 반각 ≈35°, 손가락 가림 뺀 안쪽 여유) — Claude 제안값
ABORT_POSE_FILE = '~/p3_demo_search/reports/abort_pose.json'   # ROT-BLOCK-02 D3: 빈손 집기 접근 중 정지 자세·지나온 팔 목표(--home 되짚기용)
REMEASURE_SIDE_DEG = 14.0   # REMEASURE-SIDE-01: 정면 다시 재기 실패 시 오른쪽으로 돌 각(도) — Claude 제안값(fx 605에서 약 150 px, 손가락 왼쪽으로)
ASIDE_TURN = 90.0       # SET-ASIDE-01: 든 채 서서 돌 각(도, +왼쪽 먼저) — Claude 제안값
ASIDE_CLEAR = 0.05      # SET-ASIDE-01: 놓을 자리 둘레 본 바닥 빈 칸 여유(m) — Claude 제안값
MOVE_PLAN_S = 3.0       # FIRSTVIEW-DETOUR-01: 우회 길찾기 한 번 시간 상한(ASTAR-LIMIT-01처럼 넘으면 길 없음)


def lowobs_trash(hits, P=None, h=None, here=None, cell=LOWOBS_CELL, top_max=TRASH_TOP_MAX, w_max=TRASH_W_MAX):
    """LOWOBS-TRASH-01: 막은 낮은 장애물 칸(lowobs_band hits)을 붙은 칸끼리(8방향) 묶어 덩어리마다
    {xy, width, top, n_cells, n_pts, dist, trash}. P·h(그 장 깊이의 odom 점·바닥 위 높이)가 있으면 덩어리 칸(+1칸) 안
    장애물 높이 점으로 중심·폭·꼭대기(95 %)를 잼, 없으면 칸 중심만(top None → 쓰레기 판정 안 함).
    trash = 꼭대기 ≤ top_max 이고 폭 ≤ w_max(라이다 .132 아래이거나 물품만 한 것 — 치울 후보, 장애물로만 두지 않음)."""
    keys = {(math.floor(r[0] / cell), math.floor(r[1] / cell)) for r in hits}
    out, seen = [], set()
    for k0 in sorted(keys):
        if k0 in seen:
            continue
        grp, st = [], [k0]
        seen.add(k0)
        while st:
            k = st.pop()
            grp.append(k)
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    q = (k[0] + dx, k[1] + dy)
                    if q in keys and q not in seen:
                        seen.add(q); st.append(q)
        cen = np.array([((k[0] + 0.5) * cell, (k[1] + 0.5) * cell) for k in grp])
        xy, width, top, n_pts = cen.mean(0), float(np.ptp(cen, 0).max()) + cell, None, 0
        if P is not None and h is not None and len(P):
            P = np.asarray(P, float); h = np.asarray(h, float)
            kk = np.floor(P[:, :2] / cell).astype(int)
            near = {(k[0] + dx, k[1] + dy) for k in grp for dx in (-1, 0, 1) for dy in (-1, 0, 1)}
            m = np.array([(int(a_), int(b_)) in near for a_, b_ in kk]) & (h >= NS.OBST_H[0]) & (h <= NS.OBST_H[1])
            n_pts = int(m.sum())
            if n_pts >= 3:
                q = P[m, :2]
                xy = q.mean(0)
                width = float(np.ptp(q, 0).max())
                top = float(np.percentile(h[m], 95))
        trash = top is not None and top <= top_max and width <= w_max
        dist = None if here is None else round(math.hypot(xy[0] - here[0], xy[1] - here[1]), 3)
        out.append(dict(xy=[round(float(xy[0]), 3), round(float(xy[1]), 3)], width=round(width, 3), top=None if top is None else round(top, 3),
                        n_cells=len(grp), n_pts=n_pts, dist=dist, trash=bool(trash)))
    return sorted(out, key=lambda d: (d['dist'] if d['dist'] is not None else 0.0))


def move_alt_spots(tgt, yaw, r_max, step=0.10, n=MOVE_ALT_N):
    """FIRSTVIEW-DETOUR-01: 목표 자리 tgt(odom) 둘레 r_max 안 대신 설 자리 — 진행 방향(yaw) 옆(±)·앞뒤로 step 간격, 목표에 가까운 순 n개.
    r_max ≤ 0이면 [](목표 자리만)."""
    if r_max <= 0:
        return []
    c, s_ = math.cos(yaw), math.sin(yaw)
    k = int(round(r_max / step))
    cand = []
    for i in range(-k, k + 1):          # 앞뒤
        for j in range(-k, k + 1):      # 옆
            if i == 0 and j == 0:
                continue
            d = math.hypot(i * step, j * step)
            if d <= r_max + 1e-9:
                cand.append((d, abs(i), (tgt[0] + c * i * step - s_ * j * step, tgt[1] + s_ * i * step + c * j * step)))
    cand.sort(key=lambda t: (t[0], t[1]))
    return [p for _, _, p in cand[:n]]

LYING_PLAN_MAX_S = 6.0        # ASTAR-LIMIT-01(12-11 사용자 "제한 시간을 정해", Claude 제안값): 누운 물품 go_spot 길찾기 1번 상한.
                              # Pi 실측(12-11): 길 있음 1.5 m .66 s·3 m 2.67 s, 길 없음 6×6 m 28.5 s → 3 m 길의 2배쯤. 넘으면 길 없음처럼(직선 확인 → 다음 자리)
BIN_REF_MIN = 8               # Lv3 Q4: 수거함 본 자리 기준 scan에 수거함 외곽(+.03) 안 점이 이만큼 없으면 정렬점 재고정 불가 → 운반 안 함
RELOC_MAX_D = 0.20            # Lv3 Q4: 정렬점 라이다 재고정 보정이 수거함 중심을 이보다 많이 옮기거나
RELOC_MAX_TH = math.radians(10)   # 이보다 많이 돌리면 넣지 않음(13)
RELOC_FRONT_DEG = 90.0       # 12-11 FRONT-FRAC-01: 정렬점 재고정 짝 비율은 정면 ±이 각 안 점으로만 센다(뒤쪽 사람·선 때문에 거부되지 않게)


def reloc_front_check(A, B, T, ref_P, center, n, front_deg=RELOC_FRONT_DEG, pair_d=0.10,
                      half_depth=0.098, half_w=0.13, pad=0.03):
    """FRONT-FRAC-01: 전체 scan 정합 T(B→A)로 옮긴 지금 점의 짝(기준 점 pair_d 안) 비율을 정면 ±front_deg 점으로만 세고,
    기억한 수거함 상자(외곽+pad, NS.bin_box_count와 같은 상자) 안 지금 점 수와 그중 짝인 점 수를 센다.
    pair_d는 부르는 쪽이 NS.ICP_PAIR_D(.10)를 넘김(기본값에 NS를 쓰지 않음: 시험이 모듈 문장만 따로 실행).
    A·B: base 점(기준·지금), ref_P: 기준 자리 odom SE2(수거함 center·n과 같은 좌표). → dict."""
    A = np.asarray(A, float)
    B = np.asarray(B, float)
    T = np.asarray(T, float)
    ref_P = np.asarray(ref_P, float)
    Bt = B @ T[:2, :2].T + T[:2, 2]
    d = np.sqrt(((Bt[:, None, :] - A[None, :, :]) ** 2).sum(-1).min(1)) if len(A) and len(B) else np.full(len(B), np.inf)
    ok = d < pair_d
    front = np.abs(np.degrees(np.arctan2(B[:, 1], B[:, 0]))) <= front_deg
    nf = int(front.sum())
    P = Bt @ ref_P[:2, :2].T + ref_P[:2, 2]
    nv = np.asarray(n, float) / (np.linalg.norm(n) or 1.0)
    v = P - np.asarray(center, float)
    inb = (np.abs(v @ nv) <= half_depth + pad) & (np.abs(v @ np.array([-nv[1], nv[0]])) <= half_w + pad)
    return dict(frac_front=float(ok[front].mean()) if nf else 0.0, n_front=nf, n_all=int(len(B)),
                frac_all=float(ok.mean()) if len(B) else 0.0, n_bin_now=int(inb.sum()), n_bin_ok=int((inb & ok).sum()))


# BIN-RELOC-02(12-11 Lv3 Q1~Q3 승인, 값은 모두 Claude 제안값): 105913 정렬점 재고정 .354 m·15°는 맞는 보정이었음(재생 3 cm 짝 77 % 대 13 %,
# 시작점 40개 중 품질 통과 다른 답 0) — 그런데 한계(.20 m·10°)만 풀면 그 자리에서 53° 비스듬히 휘어 들어가 수거함 벽에 닿음(4 재생).
RELOC_BIG_D = 0.50                   # Q1: 큰 보정 상한(수거함 중심 이동 m)
RELOC_BIG_TH = math.radians(25)      # Q1: 큰 보정 상한(회전)
RELOC_MS_STARTS = ((0.0, 0.0, 10.0), (0.0, 0.0, -10.0), (0.0, 0.0, 20.0), (0.0, 0.0, -20.0),
                   (0.15, 0.0, 0.0), (-0.15, 0.0, 0.0), (0.0, 0.15, 0.0), (0.0, -0.15, 0.0))   # Q2: odom 시작값에 더하는 (dx m, dy m, dθ°) 8개
RELOC_MS_D = 0.03                    # Q2: 같은 답으로 보는 이동 차(m)
RELOC_MS_TH = math.radians(1.0)      # Q2: 같은 답으로 보는 회전 차


def se2_gap(T1, T2):
    """두 SE2(3×3)의 차 T2⁻¹·T1 → (이동 m, |회전| rad)."""
    T1 = np.asarray(T1, float)
    T2 = np.asarray(T2, float)
    R2 = T2[:2, :2]
    dR = R2.T @ T1[:2, :2]
    dt = R2.T @ (T1[:2, 2] - T2[:2, 2])
    return float(math.hypot(dt[0], dt[1])), abs(math.atan2(dR[1, 0], dR[0, 0]))


def ms_inits(D, starts=RELOC_MS_STARTS):
    """여러 시작점: odom 시작값 D(3×3)의 (x, y, θ)에 starts를 더한 목록."""
    D = np.asarray(D, float)
    x0, y0, t0 = float(D[0, 2]), float(D[1, 2]), math.atan2(D[1, 0], D[0, 0])
    return [(x0 + dx, y0 + dy, t0 + math.radians(dth)) for dx, dy, dth in starts]


def ms_others(results, T0, max_d=RELOC_MS_D, max_th=RELOC_MS_TH):
    """results = [(T, 품질 통과)] 중 통과인데 본 답 T0과 max_d·max_th 밖인 것의 번호 목록(모호함 판정)."""
    out = []
    for i, (T, ok) in enumerate(results):
        if not ok:
            continue
        dl, da = se2_gap(T, T0)
        if dl > max_d or da > max_th:
            out.append(i)
    return out
NEAR_MAX_TH = math.radians(16)    # 12-10 밤 BIN-WALL-FIT-01: 정렬점 가까이 맞춤(bin_near)만 회전 창 ±16°(중심 창은 RELOC_MAX_D 그대로).
                                  # 벽에 붙은 수거함 재생: 211025 기억 방향과 실제 수거함 방향 차 11.5°(수거함이 방 벽과 ~8° 틀어져 놓임)·194612 6.4°.
                                  # 넣기 직전 옆 오차 검사(Lv3 C2 drop_lateral_ok)는 그대로라 틀리게 맞추면 놓지 않음
NEAR_LOOK_DEG = 20.0   # 12-10 밤 BIN-NEAR-LOOK-01: 정렬점에서 수거함 정면으로 돌 때 이만큼 덜 돈 자리에서 한 번 더 잼(든 물품 라이다 그림자 비키기)
SEEN_SHORTER = 0.10           # 본 바닥 길이 되짚기보다 이만큼 이상 짧을 때만 씀


class _Tee:
    """12-10 사용자: 화면 글 로그를 사진과 별개로 파일에 남긴다. 화면과 파일 두 곳에 같은 글을 쓴다(파일 쓰기 실패는 무시).
    SIGHUP 때 hangup_to_interrupt가 fd 1·2를 hangup_*.log로 돌려도 파일 쪽은 그대로 쓴다."""

    def __init__(self, screen, fh):
        self.screen, self.fh = screen, fh

    def write(self, s):
        for f in (self.screen, self.fh):
            try:
                f.write(s)
            except Exception:  # noqa: BLE001
                pass
        return len(s)

    def flush(self):
        for f in (self.screen, self.fh):
            try:
                f.flush()
            except Exception:  # noqa: BLE001
                pass

    def fileno(self):
        return self.screen.fileno()

    def isatty(self):
        try:
            return self.screen.isatty()
        except Exception:  # noqa: BLE001
            return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--step-deg', type=float, default=30.0)
    ap.add_argument('--wz', type=float, default=0.20)
    ap.add_argument('--fwd', type=float, default=0.30)
    ap.add_argument('--vx', type=float, default=0.06)
    ap.add_argument('--rounds', type=int, default=3)
    ap.add_argument('--clear', type=float, default=0.40, help='제자리 회전 전 라이다 최소 거리(m)')
    ap.add_argument('--front-clear', type=float, default=0.75, help='전진 전 앞 거리(m)')
    ap.add_argument('--approach', action='store_true', help='찾은 뒤 물품 앞까지 다가가 물품이 왼쪽(팔 쪽)에 오게 멈춤')
    ap.add_argument('--stop-d', type=float, default=0.42, help='다가간 뒤 차체 중심~물품 거리(m)')
    ap.add_argument('--pick', action='store_true', help='찾기 → 정면 접근(link1 앞 --grasp-x) → 팔 B→앞 → IK 집기 → 들기 → 내려놓기 → B 복귀')
    ap.add_argument('--grasp-x', type=float, default=0.30, help='집기 때 물품이 link1 앞 이 거리(m)')
    ap.add_argument('--bin-tags', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'bin_tags.json'),
                    help='수거함 태그 번호↔종류 표(12-10 사용자: 지금은 임의 대응, confirmed=true로 바꾸면 물품 종류와 맞는 수거함만)')
    ap.add_argument('--bin', action='store_true', help='수거함 먼저 찾기 → 물품 집기 → 지나온 길 되짚어 운반 → 수거함 앞 입구로 넣기 → 후진 → 시작 자세(실물 미시험)')
    ap.add_argument('--bin-front-x', type=float, default=None, help='넣을 때 수거함 앞 끝이 link1 앞 이 거리(m). 없으면 운반 x − .08(하한 .20)')
    ap.add_argument('--bin-max-carry', type=float, default=3.0, help='든 채 이동 길이 상한(m, 되짚기+정렬점). 넘으면 그 자리에 내려놓고 끝')
    ap.add_argument('--bin-wait', type=float, default=float('inf'),
                    help='운반 중 앞이 막히면 기다리는 최대 시간(s), 지나면 든 채 정지. 기본 무한(사용자 12-10: 평소엔 길이 없으면 멈춰서 무한으로 기다림)')
    ap.add_argument('--keep', action='store_true', help='들어 올린 뒤 내려놓지 않고 든 채 끝냄(팔 앞에 뻗은 상태)')
    ap.add_argument('--hold', action='store_true', help='12-08: 들어 올린 채 멈춰 사진 → 엔터(또는 --hold-max 초 지나면) 그 자리에 내려놓기')
    ap.add_argument('--hold-max', type=float, default=60.0, help='든 채 기다리는 최대 시간(s), 지나면 자동으로 내려놓음(10..120)')
    ap.add_argument('--hold-ma', type=float, default=850.0, help='든 채 팔 전류가 이 값을 넘으면 바로 내려놓음')
    ap.add_argument('--no-photo', action='store_true', help='기록 사진 저장 안 함')
    ap.add_argument('--yolo', action='store_true', help='YOLO-LINK-01(Lv3 승인 73193a44): 찾기 확인 후보의 정체를 PC yolo_item_node에 확인 '
                    '(찾기 확인 단계만, 후보 빼기만, 기본 꺼짐. PC에서 lessons/13-react/yolo_item/run_node.sh 먼저)')
    ap.add_argument('--photo-dir', default=None, help='12-10 자동 교사: 기록 사진을 이 폴더에(회차 폴더, 없으면 launch 폴더)')
    ap.add_argument('--approach-frames', default=None,
                    help='12-10 사용자(모방 학습 자료): 집기 시작(찾은 뒤)부터 들기 판정까지 컬러·깊이·명령·관절을 --approach-hz로 이 폴더에')
    ap.add_argument('--approach-hz', type=float, default=2.0, help='접근 장면 저장 빈도(Hz, 0 초과 5 이하)')
    ap.add_argument('--mem', default=None,
                    help='ROAM-SEARCH-01 (a)(12-11): 기억 표 파일(같은 launch의 다음 물품 실행으로 넘김). 주면 ① 수거함 찾기(보기 자세) 회전 중 '
                         '물품 기준 덩어리(.50~2.0 m)·본 태그를 기억 ② 물품 찾기 회전 중 1.40 m 밖 먼 의심을 기억 ③ 물품 찾기 바퀴 앞·뒤에 '
                         '힌트로 본 바닥 길을 따라 다가가 다시 찾기(집기는 도착 뒤 다시 본 값·YOLO로만) ④ 기억한 수거함 태그 쪽으로 먼저 돌기. '
                         '안 주면 지금과 같음')
    ap.add_argument('--mem-kinds', default='',
                    help='ROAM-SEARCH-02(12-11): 미션 물품 목록 "이름:자세,…"(mission_run이 줌). 기억은 이 물품들 꼭대기 범위 합집합으로 넣고 '
                         '쓸 때 이 실행 물품으로 거름. 물품 없음 칸은 가장 큰 물품이 화면 안일 때만. 비면 이 실행 물품 하나(--mem일 때만)')
    ap.add_argument('--roam-views', type=int, default=RM.N_VIEW,
                    help=f'ROAM-SEARCH-02: 물품 찾기 바퀴 뒤 힌트가 없을 때 아직 안 본 칸이 많은 본 바닥 자리로 옮겨 다시 도는 횟수 상한'
                         f'(기본 {RM.N_VIEW} — Claude 제안값, --mem일 때만)')
    ap.add_argument('--frames-ready', action='store_true',
                    help='12-10 V2: 혼자 실행(--bin 등)에서 끝난 뒤 --approach-frames 윗폴더(회차)에 report.json·manifest.json·READY를 써서 '
                         'PC auto_teach_pull.py가 가져가게 함. 자동 교사(auto_teach)는 스스로 쓰므로 주지 않음. '
                         '--approach-frames는 /dev/shm/auto_teach/<세션>/<회차>/approach 꼴')
    ap.add_argument('--guard-map', default=None,
                    help='12-10 사용자: --guard 지형 칸 파일. 시작 때 읽고(저장 때 자세와 .05 m·3° 넘게 다르면 안 씀) 끝날 때 씀')
    ap.add_argument('--guard-learn-near', action='store_true', help='지형 배우기 회차: 가까운 칸도 ~2 s 보이면 원래 있던 것으로(멈춘 동안 포함)')
    ap.add_argument('--guard-freeze', action='store_true', help='지형 고정 회차: --guard-map 칸만 원래 있던 것, 새로 배우지 않음')
    ap.add_argument('--no-lo', action='store_true', help='12-10: 라이다 위치 보정(LO) 끔(odom만)')
    ap.add_argument('--no-lowobs', action='store_true', help='12-10 밤 APPROACH-LOWOBS-01 끔: 다시 재기 전 접근 중 카메라 낮은 장애물 검사(기본 켬)')
    ap.add_argument('--guard', action='store_true', help='12-10 자동 교사: 바퀴가 움직이는 중 라이다 --guard-r m 안에 처음 보는 물체가 '
                    '나타나면 바퀴 정지 → --guard-clear 초 동안 비면 계속, --guard-wait 초 안에 안 비키면 정지(종료 4)')
    ap.add_argument('--guard-r', type=float, default=0.45, help='라이다 중심에서 이 거리(m) 안(라이다는 .25 m 안 점을 안 씀)')
    ap.add_argument('--guard-wait', type=float, default=120.0, help='처음 보는 물체가 비키기를 기다리는 최대 시간(s). '
                    '사용자 12-10: 자동 집기 교사는 2분 기다리고 그 안에 비면 계속, 지나면 정지')
    ap.add_argument('--guard-clear', type=float, default=1.0, help='이만큼(s) 계속 비어야 다시 움직임')
    ap.add_argument('--sensor-wait', type=float, default=5.0,
                    help='SENSOR-WAIT-01: odom·joint_states·scan이 끊기면 바퀴를 세우고 이만큼(s) 기다림, 다시 오면 계속·안 오면 종료 4. '
                         '12-10 회복된 끊김 최대 1.48 s. inf 가능')
    ap.add_argument('--no-console-log', action='store_true', help='화면 글을 reports/console_<run>.log에 남기지 않음(기본은 남김)')
    ap.add_argument('--item', default=None, help='물품 key(높이로 후보 거름)')
    ap.add_argument('--orientation', default='standing', choices=['standing', 'lying'])
    ap.add_argument('--shape', default='off', choices=['off', 'measured'],
                    help='TRASH-GRASP O4(Lv3 승인): measured + --orientation lying이면 누운 물품을 끝 쪽 자리에서 다시 재고(O1) '
                         'O2 창 안에서만 φ .9 수직으로 집음. 기본 off(누운 물품은 집지 않음 — 지금과 같음)')
    ap.add_argument('--lying-j1', action='store_true',
                    help='J1-DIAG-01(12-11 Lv3 조건부 승인, 기본 꺼짐): 누운 물품 끝 쪽 자리 두 곳 모두 갈 길이 없을 때만, 물품 축 연장선 위에 '
                         'joint1을 두는 J1 자리(θ 0·±5·±10·±15°)로 직선 진입해 보기 자세로 다시 재고 j1 −θ로 집음. '
                         '--shape measured --orientation lying 필요, --bin과 같이 못 씀')
    ap.add_argument('--lying-j1-look-only', action='store_true',
                    help='Lv3 ASTAR-LIMIT-01 Q3 (a′)(기본 꺼짐): J1 첫 실측 — J1 자리 보기 자세 사진(lyingj1look)만 찍고 내리기 전에 팔 역순·자리에서 '
                         '빠져나와 14로 끝냄. 바닥 각은 PC에서 floor_pitch_check로 잼')
    ap.add_argument('--lying-align-look', action='store_true',
                    help='ALIGN-LOOK-01(12-13 사용자, 기본 꺼짐 — 미션이 켬): 누운 물품 내리기 직전 같은 자리에서 J1 보기 자세(j1 0)로 다시 재서 '
                         '팔 방향 기준 띠 폭·중심 확인 → 안 맞으면 --lying-j1이면 J1 자리로, 아니면 14')
    ap.add_argument('--top-tol', type=float, default=0.035, help='물품 꼭대기 높이 허용 오차(m)')
    ap.add_argument('--standing-top-min', type=float, default=STANDING_TOP_MIN,
                    help=f'세운 물품 꼭대기 하한(m, 기본 {STANDING_TOP_MIN}: 세운 채 찌그러진 물품 포함). .02 = 하한 없음(누운 물품도 세움 후보)')
    ap.add_argument('--bin-probe', type=float, default=None,
                    help='12-10 BIN-TAG 시험: 정면에서 수거함 보기 자세로 든 뒤 바퀴는 안 움직이고 이 초 동안 태그(번호·한 변 화소·깊이·범퍼~태그)만 출력 → 정면으로 돌아와 끝')
    ap.add_argument('--tag-survey', action='store_true',
                    help='TAG-SURVEY-01(12-11 사용자): 처음 보기 자리에서 수거함 보기 자세로 0°·−25°·+25°를 보며 태그 30·31·32 위치를 기억 표(--mem)에 '
                         '넣고 끝(두 개면 나머지 자리 추론). 바퀴는 제자리 회전만')
    ap.add_argument('--no-set-aside', action='store_true',
                    help='SET-ASIDE-01 끔: 낮은 장애물로 막히고 우회·비키기가 안 될 때 막은 쓰레기를 집어 옆에 내려놓기(기본 켬)')
    ap.add_argument('--home-need-open', action='store_true', help='ROT-BLOCK-02 D3: --home을 그리퍼가 열려 있을 때만(대화 명령 — Lv3 빈손일 때만)')
    ap.add_argument('--home', action='store_true', help='12-10: 정지(Abort) 뒤 운반·들기 자세에 남은 팔을 정면 자세로만(바퀴 0, 그리퍼 그대로)')
    ap.add_argument('--turn', type=float, default=None, help='제자리 회전만 하고 끝(도, +왼쪽/−오른쪽)')
    ap.add_argument('--move', type=float, default=None, help='직진만 하고 끝(m, −는 후진)')
    ap.add_argument('--move-alt', type=float, default=0.0,
                    help='FIRSTVIEW-DETOUR-01(12-11 사용자 "처음 촬영 위치가 경로가 하나는 아니잖아"): --move 전진 길이 낮은 물체로 막혀 '
                         '목표 자리로 가는 우회 길이 없으면 목표 둘레 이 반경(m) 안 다른 자리로(처음 보기 자리 .30). 기본 0 = 목표 자리만')
    ap.add_argument('--start-odom', default=None,
                    help='START-ODOM-01(Lv3 ROAM odom 원점 (1) (d)): 로봇이 출발 ▶에 있을 때 사람이 확인하고 읽은 odom "x,y,yaw(rad)". '
                         '주면 기억 표 경기장(Arena)을 이 값으로 만듦. 기본 없음 = 경기장을 새로 만들지 않음 → 경기장 탐색(roam_explore) 꺼짐')
    ap.add_argument('--start-here', action='store_true',
                    help='START-ZONE-01 Lv3 A1: 사람이 출발 ▶를 확인한 직후의 첫 실행(미션이 첫 명령에만 넘김). 이때만 --start-odom으로 출발 구역을 새로 계산. '
                         '그 밖에는 앞 지도에 저장된 구역만 쓰고, 앞 지도가 없으면 구역 없음(odom 누적·손으로 옮김 때 어긋난 구역을 막음)')
    ap.add_argument('--sweep-margin', type=float, default=0.05, help='제자리 회전 때 차체·팔 끝과 라이다 점 최소 여유(m)')
    ap.add_argument('--search-wz', type=float, default=0.15, help='찾으며 계속 돌 때 회전 속도(rad/s, 재방문 기준 .15) — 실제는 ×--speed')
    ap.add_argument('--grasp-retry', type=int, default=2, help='GRASP-RETRY-01(12-11 사용자 "최대 두번으로 하자"): --bin에서 들어 올린 뒤 빈손 판정이면 '
                    '다시 찾아 잡는 최대 횟수(기본 2 = 사용자 결정, 0이면 지금처럼 9로 끝). 판정 불가·--reset은 다시 안 함')
    ap.add_argument('--reset', action='store_true', help='12-10 밤 BIN-RESET-01(사용자): --bin 끝에 내려놓은 물품을 다시 잡아 출발점에서 '
                    '--reset-rmin~--reset-rmax m 안 무작위 본 바닥 자리에 놓고 출발 자리·방향으로 돌아와 끝냄(같은 명령으로 다시 실행)')
    ap.add_argument('--reset-rmin', type=float, default=0.5, help='무작위로 놓을 자리: 출발점에서 최소 거리(m)')
    ap.add_argument('--reset-rmax', type=float, default=1.0, help='무작위로 놓을 자리: 출발점에서 최대 거리(m)')
    ap.add_argument('--reset-seed', type=int, default=None, help='무작위 씨앗(없으면 시각, 기록에 남김)')
    ap.add_argument('--speed', type=float, default=SPEED, help='12-10 SPEED-X2: 바퀴 속도·팔 이동 빠르기 배율(1.0 = 12-10 전 속도, 기본 2.0, 0.5~2.0)')
    ap.add_argument('--search-dir', choices=['left', 'right'], default='left',
                    help='SEARCH-DIR-01: 찾기 회전 방향(left=반시계 +wz, 지금까지 동작). 자동 교사가 회차마다 무작위로 넘김')
    ap.add_argument('--search-turn-deg', type=float, default=SEARCH_TURN_DEG, help='찾기 한 바퀴의 odom 회전량(도). 12-10: odom 360°=실제 약 330°라 400')
    ap.add_argument('--confirm-need', type=int, default=3, help='의심 뒤 정지 10장 중 같은 자리에서 이만큼 보이면 찾음'
                    '(12-10 16시 사용자: 5 → 3, 처리 장 수가 모자라 기준을 못 넘는 일이 잦음)')
    ap.add_argument('--step-search', action='store_true', help='예전 방식: 30° 돌고 서서 10장 보기')
    ap.add_argument('--premeasure-x', type=float, default=0.42, help='집기 전 이 거리(link1 앞, m)에서 멈춰 다시 재고 마저 다가감')
    ap.add_argument('--grasp-dy', type=float, default=None, help='집기 좌우 보정(m, +왼쪽). 없으면 ~/p3_demo_search/grasp_calib.json의 dy(없으면 0)')
    a = ap.parse_args()
    if not (0 < a.approach_hz <= 5):
        ap.error('--approach-hz 는 0 초과 5 이하')
    if a.frames_ready and (not a.approach_frames or os.path.basename(os.path.normpath(a.approach_frames)) != 'approach'):
        ap.error('--frames-ready 는 --approach-frames <세션>/<회차>/approach 와 함께(READY는 회차 폴더에 씀)')
    if (a.guard_map or a.guard_learn_near or a.guard_freeze) and not a.guard:
        ap.error('--guard-map·--guard-learn-near·--guard-freeze 는 --guard 와 함께')
    if not (0.5 <= a.speed <= 2.0):
        ap.error('--speed 는 0.5~2.0 (Pi pi_exec_cont twist 상한 .16 m/s·.40 rad/s = 12-10 전 속도의 2배)')
    if a.lying_j1_look_only and not a.lying_j1:
        ap.error('--lying-j1-look-only 는 --lying-j1 과 함께(Lv3 ASTAR-LIMIT-01 Q3 첫 실측)')
    # J1-CARRY-01(12-13 사용자): --lying-j1 + --bin 허용 — J1으로 잡으면 들기 자세에서 든 채 j1 0으로 돌린 뒤 운반(j1 ≠ 0 운반 시작 없음)
    if a.lying_j1 and not (a.shape == 'measured' and a.orientation == 'lying'):
        ap.error('--lying-j1 은 --shape measured --orientation lying 과 함께')
    SPD = a.speed                       # SPEED-X2: 바퀴 기본값·상한 ×SPD, 팔 이동 시간 ÷SPD
    a.vx *= SPD; a.wz *= SPD; a.search_wz *= SPD
    YOLO, LAST_C, GATHER_C = [None], [None], [[]]   # YOLO-LINK-01: 요청기(--yolo일 때만), one_frame 마지막 컬러, gather 컬러들
    RUN_ID = [time.strftime('%Y%m%dT%H%M%S')]   # 12-10: RUNLOG·화면 글·사진 메타를 같은 run으로 묶음
    CONSOLE = [None]
    if not a.no_console_log:
        try:
            rep_dir = os.path.expanduser('~/p3_demo_search/reports'); os.makedirs(rep_dir, exist_ok=True)
            CONSOLE[0] = os.path.join(rep_dir, f'console_{RUN_ID[0]}.log')
            fh = open(CONSOLE[0], 'a', buffering=1, encoding='utf-8')
            sys.stdout = _Tee(sys.stdout, fh); sys.stderr = _Tee(sys.stderr, fh)
            print(f'[기록] run {RUN_ID[0]}: 화면 글 → {CONSOLE[0]}, 실행 기록 → reports/pick_{RUN_ID[0]}.json, 사진 → photos/<launch 폴더>/', flush=True)
            print('[기록] argv:', ' '.join(sys.argv[1:]), flush=True)
        except OSError as e:
            CONSOLE[0] = None
            print(f'[기록] 화면 글 파일을 못 만듦({e}) → 화면에만 출력', flush=True)
    if a.hold and not (10 <= a.hold_max <= 120 and 300 <= a.hold_ma <= 900):
        print('--hold-max 10..120 s, --hold-ma 300..900 mA만'); return 2
    try:   # Lv3 MEAS-GRIP-01 (1): 고정 A표를 SHA로 대조, 실패면 아무것도 움직이기 전에 거부
        grip_table = load_grip_table(Path(__file__).resolve().with_name(GRIP_TABLE_FILE))
    except Exception as e:  # noqa: BLE001
        print(f'시작 거부(움직임 0): 그리퍼 표 {GRIP_TABLE_FILE} 확인 실패 — {e}'); return 2

    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from std_msgs.msg import String
    from sensor_msgs.msg import Image, CameraInfo, JointState, LaserScan
    from nav_msgs.msg import Odometry
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from builtin_interfaces.msg import Duration as DurMsg
    import tf2_ros
    from rclpy.signals import SignalHandlerOptions
    signal.signal(signal.SIGINT, signal.default_int_handler)
    signal.signal(signal.SIGHUP, hangup_to_interrupt)     # 12-10 M2(a): ssh 끊김도 정지 경로로
    signal.signal(signal.SIGTERM, hangup_to_interrupt)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node('demo_search_spin')
    buf = tf2_ros.Buffer(cache_time=Duration(seconds=10))
    tf2_ros.TransformListener(buf, node)
    pub = node.create_publisher(String, '/robot_task', 10)
    arm_pub = node.create_publisher(JointTrajectory, '/arm_controller/joint_trajectory', 10)
    grip_pub = node.create_publisher(JointTrajectory, '/gripper_controller/joint_trajectory', 10)
    S = dict(color=deque(maxlen=8), depth=deque(maxlen=8), info=None, odom=None, js=None, scan=None, t={})

    def put(k):
        def f(m):
            if k in ('color', 'depth'):
                S[k].append(m)
            else:
                S[k] = m
            if k == 'js':
                S.setdefault('js_t', deque(maxlen=40)).append(time.monotonic())
            if k == 'odom':   # 12-10 LO: scan 시각의 odom을 보간하려고 기록
                o = m.pose.pose
                S.setdefault('odh', deque(maxlen=600)).append((stamp_s(m), o.position.x, o.position.y, yaw_of(o.orientation)))
            tn = time.monotonic()
            if AF['on'] and k in AF['gap'] and k in S['t']:   # 12-10 Lv3 AUTO-TEACH-02 Q2: 접근 장면 저장 중 받은 간격 최대(끊김 확인용)
                AF['gap'][k] = max(AF['gap'][k], tn - S['t'][k])
            S['t'][k] = tn
        return f
    # 12-08: 가벼운 odom·js·scan을 먼저 등록(실행기가 먼저 처리). 영상이 먼저면 찾기 중 odom 처리가 밀려 '끊김'으로 오판됨
    node.create_subscription(Odometry, '/odom', put('odom'), qos_profile_sensor_data)
    node.create_subscription(JointState, '/joint_states', put('js'), qos_profile_sensor_data)
    node.create_subscription(LaserScan, '/scan', put('scan'), qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/color/image_raw', put('color'), qos_profile_sensor_data)
    node.create_subscription(Image, '/camera/aligned_depth_to_color/image_raw', put('depth'), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/color/camera_info', put('info'), qos_profile_sensor_data)

    TRAIL = [None]   # --bin: 수거함을 본 자리부터 집은 자리까지 지나온 odom xy(되짚어 운반)
    CARRY = [None]   # --bin: 든 물품 반폭(m) — 회전 궤적 검사에서 물품 자신의 라이다 점을 뺌

    # ---------------- 12-10 SEEN-FLOOR-V1 ----------------
    # LO: 키프레임(10°·.10 m)마다 라이다 점대선 ICP로 odom 어긋남 G를 구해, 기억한 점(지나온 길·수거함·기준 scan·운반 경유점·
    #     본 바닥 격자)을 지금 odom 좌표로 고친다. pose()·TF·명령은 odom 그대로. 정합 실패면 그 구간은 고치지 않음(odom만).
    # SEEN: 깊이로 본 바닥(|h|≤.015)·장애물(.03~.40)·차체가 지나간 자리 2.5 cm 칸. 운반 길은 r .29(없으면 .25) 원이 모두 빈 칸인
    #     A* 길(Lv3 Q1: 꺾는 자리 회전 원 .29도 빈 칸), 못 보거나 판정 안 된 칸은 빈 칸 아님(Q2), 장애물은 지우지 않음(집은 물품 자리만).
    #     나중에 놓인 움직이는 장애물은 SEEN에 없을 수 있음 → 운반 중 라이다 앞 통로 검사(wait_clear)가 맡음(Q2).
    LO = dict(on=False, busy=False, pause=False, res=None, last_t=None, lidar=None, job=None, dead=None,
              judge_only=False)   # SLIP-GUARD-01 Lv3 조건 1: 원래 LO가 꺼져 있던 실행은 판정에만(G 적용 안 함)
    SJ = SG.SlipJudge()
    SLIP = dict(on=False, raise_=True, un_seg=None)   # on: 감시 켬(--no-lo면 꺼짐), raise_: 끝낼 때(done)는 기록만
    LT = NS.LoTracker()   # 키프레임 10°·.10 m(12-10 --turn 360 재생: 이어 붙인 정합 343.5° vs 정지 scan 343.2°)
    # 12-10 16시: 정합은 자식 프로세스(NS.Solver, nice 10) — run 155735에서 스레드 정합이 GIL로 주 루프를 굶김(js 1.05 s 끊김)
    RS = [None]          # NS.Solver
    # 12-10 16시(run 160756): Pi에서 정합 400점 ≈ 1 s(PC .085) → 회전 찾기 중 코어 하나를 거의 다 써서 Pi 포화(확인 8 s에 5장, 끊김 1.5 s).
    # 250점: 기록 4개 재생 정확도 같음(15.11→15.09°, 2.98→2.80°, .56→.57°, 10.51→10.61°), Pi 약 .57 s. 사용자 12-10 결정.
    LO_PTS = 250
    GATHER = [False]     # 정지 10장 확인 중: 새 정합·본 바닥 깊이 넣기 쉼(사용자 12-10)
    ICPQ = queue.Queue()   # 재고정 정합 결과 (결과, 오류)
    LAST_EMPTY = [None]  # REGRASP-LOOK-01: 빈손으로 끝난 잡기 자리(odom) — LO가 고침
    ITEM_T = [None]      # 집을 물품 odom 중심(다시 재기까지) — LO가 고침(run 155735: 찾은 뒤 회전·접근 중 odom 약 7° 더 셈)
    # 12-10 16시 --guard(자동 교사, 사용자): 처음 보는 가까운 물체 → 바퀴 정지, 몇 초 안에 비키면 계속. 멈춘 시간은 mono()에서 빼서
    # 접근 루프의 '2초 동안 안 다가감'·시간 상한이 멈춘 동안 흐르지 않게 함(--guard 없으면 paused_s 0 → time.monotonic()과 같음).
    GUARD = dict(map=None, n=0, streak=0, last_scan=None, paused_s=0.0, last_move_t=-1e9, pausing=False, n_pause=0, frozen=False)
    AF = dict(on=False, done=False, dir=None, n=0, last=0.0, stage='', t0=0.0, wall0=0.0, rows=None, err=0,   # 12-10 접근 장면
              gap=dict(js=0.0, scan=0.0, odom=0.0, color=0.0, depth=0.0),   # 저장 중 메시지 받은 간격 최대(s)
              phase=None, ph=None, phases=[], n_gather=0, lift=None, done_i=None, closed_code=None)   # 12-10 V2 교사 단계
    # 12-10 V2 교사 값(「VLA 261210 2」): 단계별 목표(odom 점 또는 함수)·경유점 번호·남은 길·찾기 회전 누적
    TEACH = dict(goal=None, wp=None, n_wp=None, rest=None, yaw_last=None, turned=0.0)
    LAST_CMD = [0.0, 0.0, -1e9]   # 마지막 /robot_task twist(vx, wz, 시각)
    ARM_GOAL = [None]             # 마지막 arm_to/grip_to 목표

    def mono():
        return time.monotonic() - GUARD['paused_s']
    SEEN = [None]       # --bin: NS.SeenFloor
    SEEN_PREV = [None]  # SEEN-KEEP-01: 같은 launch 앞 실행이 끝에 남긴 본 바닥 지도(seenmap_*.npz) — 회전 검사·새 지도 씨앗
    MV_STATE = [None]  # --move 시작점·목표·방향(lo_apply에서 갱신)
    MV_SEEN = [False]   # FIRSTVIEW-DETOUR-01: --move 전진이 본 바닥 지도를 쌓는 중(우회 길찾기용, 다른 실행 동작은 그대로)
    START_ODOM = [None]  # START-ODOM-01: --start-odom (x, y, yaw)
    if a.start_odom is not None:
        try:
            _so = tuple(float(v) for v in a.start_odom.split(','))
            assert len(_so) == 3 and all(math.isfinite(v) for v in _so) and math.hypot(_so[0], _so[1]) < 20 and abs(_so[2]) <= 4
        except (ValueError, AssertionError):
            print(f'--start-odom "{a.start_odom}" 모양이 틀림(x,y,yaw rad) → 시작 안 함(바퀴·팔 0)'); sys.exit(2)
        START_ODOM[0] = _so
    MEM = [None]        # ROAM-SEARCH-01 (a): RM.Mem(--mem일 때만)
    ITEM_DEF = {}       # 물품 찾기 OAR 한계(BIN_LIM 키) — --mem 읽을 때 저장, 수거함 찾기 장에서 물품 덩어리를 볼 때 씀
    MEM_KEY = [None]    # 기억 파일의 launch 표시(사진 폴더 CURRENT) — 다른 launch면 odom 원점이 달라 안 씀
    ROAM = dict(bin_frames=0, bin_item_frames=0, visits=[], tag_turn=None)   # 기록
    ROAM_BIN_EVERY = 3  # 수거함 찾기 장 중 물품 덩어리를 더 보는 간격(Pi CPU — 태그 찾기 장 수를 크게 줄이지 않게, CPU-GUARD-01)
    ROAM_FAR = (1e9, 1e9)   # 빈손 이동 막힘 재계획에서 수거함 둘레 점을 빼지 않음(BIN-RESET-01 FAR와 같은 뜻)
    ROAM2 = dict(views=0, explore=[], not_target=[], undecided=[], chk_calls=0, chk_ms=0.0)   # ROAM-SEARCH-02 기록(RUNLOG roam.v2)
    ROAM['v2'] = ROAM2
    CHK_T = [0.0, None]   # ROAM-02 물품 없음 칸 표시 마지막 시각·자세(Pi CPU: .5 s·5 cm·8° 넘을 때만)
    RUN_CRIT = [None]     # ROAM-02 기억 덩어리가 이 실행 물품 기준에 맞나(hints crit)
    CHK_CYL = [None]      # ROAM-02 물품 없음 칸 화면 안 판정 원기둥(가장 큰 미션 물품 (반지름, 높이))
    RUN_CYL = [None]      # ROAM-02 '대상 아님' 화면 안 판정 원기둥(이 실행 물품)
    UNION_TOP = [None]    # ROAM-02 미션 물품 꼭대기 합집합
    ROAM_RGB = [None]     # ROAM-02 기억 덩어리 빨강 비율용 마지막 컬러
    VIEW_RING = [None]    # ROAM-02 보기 자리 점수용 고리(정면 자세 FK + 공장 K)
    item_cyl = lambda k, o: (None if ITEM_TOP.get(k, {}).get(o) is None else   # noqa: E731  (반지름, 높이): 누우면 길이 절반을 반지름으로
                             ((ITEM_TOP[k]['standing'] / 2 if o == 'lying' else ITEM_HALF_W.get(k, 0.031)), ITEM_TOP[k][o]))
    LOWOBS = dict(on=False, cnt={}, t=0.0, stamp=None, n=0, photos=0, tried=set(), item_r=0.10, blocks=0)   # APPROACH-LOWOBS-01
    REF = [None]        # --bin: 수거함 본 자리 기준 scan dict(pts, P, n_bin, ok)
    BREF = [None]       # --bin: 수거함 기억값 dict(front, n, center, sight) — LO가 제자리에서 고침
    ROUTE = []          # 운반 경유점(odom) — LO가 제자리에서 고침
    PICKED = [None]     # 집은 물품 odom 자리
    RAW = deque(maxlen=12)   # TRASH-GRASP O4: --shape measured일 때만 frame_result 깊이 장(깊이 mm, K, odom←카메라 T)
    SEEN_T = [0.0, None]   # 마지막 깊이 넣은 시각, 마지막 차체 표시 pose

    def odom_at(t):
        """scan 시각 t의 odom SE2(앞뒤 기록 보간). 기록이 t보다 아직 앞이면 None(다음에 다시)."""
        h = S.get('odh')
        if not h or len(h) < 2:
            return None
        ts = [e[0] for e in h]
        if t < ts[0] or t > ts[-1]:
            return None
        i = max(1, bisect.bisect_left(ts, t))
        e0, e1 = h[i - 1], h[i]
        w = (t - e0[0]) / max(1e-6, e1[0] - e0[0])
        return NS.se2(e0[1] + w * (e1[1] - e0[1]), e0[2] + w * (e1[2] - e0[2]), e0[3] + w * math.remainder(e1[3] - e0[3], 2 * math.pi))

    def lidar_pose():
        if LO['lidar'] is None:
            T = tf_to_mat(buf.lookup_transform('base_footprint', S['scan'].header.frame_id, Time(), timeout=Duration(seconds=0.3)))
            LO['lidar'] = (float(T[0][3]), float(T[1][3]), math.atan2(T[1][0], T[0][0]))
        return LO['lidar']

    def scan_pts(s, n=400):
        """scan → base 평면 점(든 물품 둘레는 뺌, n점). LO 키프레임은 LO_PTS(250), 기준 scan·재고정은 400(수거함 둘레 점 수 기준 8이 400점에서 정한 값)."""
        ex = []
        if CARRY[0]:
            try:
                p = tf_pt('base_footprint', 'end_effector_link', (0.0, 0.0, 0.0))
                ex = [(p[0], p[1], CARRY[0] + 0.06)]
            except Exception:   # noqa: BLE001
                ex = [(0.30, 0.0, 0.15)]
        return NS.subsample(NS.scan_points(s.ranges, s.angle_min, s.angle_increment, lidar_pose(), exclude=ex), n)

    def scan_now(timeout=2.0):
        """지금 scan의 (base 점, 그 시각 odom SE2). 못 얻으면 (None, None)."""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            spin(0.05)
            s = S['scan']
            P = odom_at(stamp_s(s)) if s is not None else None
            if P is not None:
                try:
                    return scan_pts(s), P
                except Exception:   # noqa: BLE001
                    pass
        return None, None

    def lo_apply(G):
        LOWOBS.pop('last', None)  # 옛 깊이 T를 현재 좌표 관측으로 재사용하지 않음
        if MV_STATE[0] is not None:
            ms = MV_STATE[0]
            ms['start'] = NS.apply_pt(G, ms['start'])
            ms['target'] = NS.apply_pt(G, ms['target'])
            ms['yaw'] += math.atan2(G[1][0], G[0][0])
        if LOWOBS.get('detour_goal') is not None:
            gx, gy, off = LOWOBS['detour_goal']
            gx, gy = NS.apply_pt(G, (gx, gy)); LOWOBS['detour_goal'] = (gx, gy, off)
        if LOWOBS['cnt']:   # APPROACH-LOWOBS-01
            LOWOBS['cnt'] = lowobs_rekey(LOWOBS['cnt'], G)
        if TRAIL[0]:
            TRAIL[0][:] = [NS.apply_pt(G, p) for p in TRAIL[0]]
        B = BREF[0]
        if B:
            for k in ('front', 'center', 'sight'):
                B[k] = NS.apply_pt(G, B[k])
            B['n'] = NS.apply_dir(G, B['n'])
        if REF[0]:
            REF[0]['P'] = G @ REF[0]['P']
        ROUTE[:] = [NS.apply_pt(G, p) for p in ROUTE]
        if RTRAIL[0]:   # BIN-RESET-02
            RTRAIL[0][:] = [NS.apply_pt(G, p) for p in RTRAIL[0]]
        if PLACED[0] is not None:
            PLACED[0] = NS.apply_pt(G, PLACED[0])
        if START[0] is not None:   # BIN-RESET-01
            sx, sy = NS.apply_pt(G, START[0][:2]); START[0] = (sx, sy, START[0][2] + math.atan2(G[1][0], G[0][0]))
        if PICKED[0]:
            PICKED[0] = NS.apply_pt(G, PICKED[0])
        if ITEM_T[0] is not None:
            ITEM_T[0] = NS.apply_pt(G, ITEM_T[0])
        if LAST_EMPTY[0] is not None:   # REGRASP-LOOK-01
            LAST_EMPTY[0] = NS.apply_pt(G, LAST_EMPTY[0])
        if GUARD['map'] is not None:
            GUARD['map'].drift(G)
        if SEEN[0] is not None:
            SEEN[0].drift(G)
        elif SEEN_PREV[0] is not None:   # SEEN-KEEP-01: 지도 없는 실행은 이어받은 지도를 같은 G로(이어 저장할 때 어긋나지 않게)
            SEEN_PREV[0].drift(G)
        if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-01 (a) Lv3 Q4: 기억 위치도 같은 G로(--mem 없으면 새 이름을 안 거침)
            MEM[0].drift(lambda p: NS.apply_pt(G, p))
            if MEM[0].chk is not None:   # ROAM-SEARCH-02: 물품 없음 칸도 같은 G
                MEM[0].chk.drift(G)

    def lo_result(tag, res, err):
        """Solver 읽기 스레드에서 불림: 값만 넘기고 처리는 주 루프(lo_take·icp_remote)가 함."""
        if tag == 'lo':
            LO['res'] = (res, err)
        elif tag == 'icp':
            ICPQ.put((res, err))
        else:   # 자식 끝남
            if LO.get('closing'):
                return   # 끝낼 때 닫은 것(run 160756에서 '정합 프로세스 끝남'이 끝에 잘못 찍힘)
            LO['dead'] = err
            if LO['busy']:
                LO['res'] = (None, err)
            ICPQ.put((None, err))

    def lo_start():
        if not LO['on']:
            RS[0] = NS.Solver(lo_result)
            LO['on'] = True

    def lo_take():
        """끝난 정합 결과를 반영(G로 기억한 점 고침), 새 키프레임."""
        rr = LO['res']
        if rr is None:
            return
        LO['res'] = None
        res, err = rr
        r = LO['job']
        if res is None:
            r.update(T=None, rms=float('inf'), frac=0.0, ok=False, why=f'정합 프로세스 오류 {err}', dt=0.0)
        else:
            r.update(res)
        hit = None
        if SLIP['on'] and r.get('kf_t') is not None:   # SLIP-GUARD-01: LO 성패와 따로(품질만 봄, '이동 차이' 실패도 판정엔 넣음)
            try:
                hit = SJ.add(r['kf_t'], r['kf_t'], NS.se2_xyth(r['D']), None if r.get('T') is None else NS.se2_xyth(r['T']),
                             r.get('rms', float('inf')), r.get('frac', 0.0))
            except Exception as e:   # noqa: BLE001  판정 오류는 판정 불가(기록만)
                SJ.n_bad += 1
                RUNLOG.append(dict(slip_err=repr(e)))
        G = LT.take(r)
        if G is not None and not LO['judge_only']:
            lo_apply(G)
        LO['busy'] = False
        row = NS.LoTracker.log_row(r)
        if SLIP['on']:   # SLIP-GUARD-01: 이동(D·T의 x,y)도 남김 — 직선 기준을 고칠 근거
            try:
                dd = NS.se2_xyth(r['D'])
                tt = NS.se2_xyth(r['T']) if r.get('T') is not None else None
                row = row + [dict(seg=SJ.seg_n, mode=SJ.mode, D=[round(dd[0], 3), round(dd[1], 3)],
                                  T=None if tt is None else [round(tt[0], 3), round(tt[1], 3)])]
            except Exception:   # noqa: BLE001
                pass
        RUNLOG.append(dict(lo=row))
        if hit is not None:
            slip_hit(hit)

    def lo_tick():
        if not LO['on'] or S['scan'] is None:
            return
        lo_take()
        if LO['dead']:
            if LO['dead'] != LO.get('dead_said'):
                LO['dead_said'] = LO['dead']
                print(f'[LO] {LO["dead"]} → 이후 odom 그대로(재고정은 실패 처리)', flush=True)
                RUNLOG.append(dict(lo_dead=LO['dead']))
            return
        if LO['busy'] or LO['pause']:
            return
        s = S['scan']
        ts = stamp_s(s)
        if ts == LO['last_t']:
            return
        Pn = odom_at(ts)
        if Pn is None:
            return
        LO['last_t'] = ts
        if not LT.due(Pn):
            return
        try:
            job = LT.make_job(scan_pts(s, LO_PTS), Pn, ts)
        except Exception:   # noqa: BLE001  TF 아직 없음 등 → 다음 scan에
            return
        if job is not None:
            job['kf_t'] = LT.kf['t'] if LT.kf is not None else None   # SLIP-GUARD-01: 키프레임 시각(구간 경계·같은 키프레임 재시도 구별)
            LO['busy'] = True
            LO['job'] = job
            if not RS[0].submit('lo', 'lo', job):
                LO['busy'] = False

    def lo_quiet(timeout=3.0):
        """진행 중 정합을 끝내고 새 정합을 멈춤(재고정 전)."""
        LO['pause'] = True
        t0 = time.monotonic()
        while LO['busy'] and time.monotonic() - t0 < timeout:
            rclpy.spin_once(node, timeout_sec=0.02)
            lo_take()
        return not LO['busy']

    def seen_mark():
        if SEEN[0] is None:
            return
        x, y, th = pose()
        lp = SEEN_T[1]
        if lp is None or math.hypot(x - lp[0], y - lp[1]) > 0.03 or abs(math.remainder(th - lp[2], 2 * math.pi)) > math.radians(5):
            SEEN[0].mark_rect(x, y, th)
            SEEN_T[1] = (x, y, th)

    def seen_add(dep, T):
        if SEEN[0] is None or CARRY[0] or GATHER[0] or S['info'] is None or time.monotonic() - SEEN_T[0] < 0.3:
            return
        SEEN_T[0] = time.monotonic()
        try:
            SEEN[0].add_depth(dep, S['info'].k, T)
        except Exception as e:   # noqa: BLE001  기록용 격자 — 실패하면 그 장만 빠짐(본 칸이 줄 뿐, 빈 칸으로 늘지 않음)
            print(f'[본 바닥] 깊이 넣기 실패 {e!r}', flush=True)

    def spin(sec):
        end = time.monotonic() + sec
        while True:
            rclpy.spin_once(node, timeout_sec=min(0.02, max(0.0, end - time.monotonic())))
            if S['odom'] is not None:
                if TRAIL[0] is not None:
                    trail_add(TRAIL[0], pose()[:2])
                if RTRAIL[0] is not None:
                    trail_add(RTRAIL[0], pose()[:2])
                lo_tick()
                seen_mark()
                guard_tick()
                af_tick()
            if time.monotonic() >= end:
                break

    def slip_hit(hit):
        """SLIP-GUARD-01(12-11 사용자: 선 당김이면 차체·바퀴 문제로 보고 멈춤): 바퀴 정지·기록·종료 15(끝낼 때는 기록만)."""
        for _ in range(3):
            send(0, 0)
        RUNLOG.append(dict(slip=hit))
        msg = (f'[미끄러짐] 바퀴(odom) {hit["odom_deg"]:+.1f}° 도는 동안 라이다로는 {hit["lidar_deg"]:+.1f}° '
               f'(차 {hit["diff_deg"]:.1f}° > {hit["lim_deg"]:.1f}°) → 차체·바퀴 문제(선 걸림·끼임·미끄러짐) 의심, 바퀴 정지·종료 15. '
               '팔은 그 자리(물품을 들었으면 받치고 정상 종료→전원 OFF)')
        print(msg, flush=True)
        if SLIP['raise_']:
            raise SlipStop(msg)

    def send(vx, wz):
        if SLIP['on'] and (vx or wz):   # SLIP-GUARD-01
            if SJ.hit is not None:
                raise SlipStop('미끄러짐 감지 뒤 바퀴 명령 거부')
            sc = S['scan']
            SJ.on_cmd(vx, wz, stamp_s(sc) if sc is not None else time.time())
            if (not LO['on'] or LO['pause'] or LO['dead']) and SLIP['un_seg'] != SJ.seg_n:
                SLIP['un_seg'] = SJ.seg_n
                SJ.note_unjudged()   # Lv3 조건 2: LO 쉼(confirm 등)·꺼짐 동안 움직임 → 판정 불가로 셈
        LAST_CMD[:] = [vx, wz, time.monotonic()]
        if vx or wz:
            GUARD['last_move_t'] = time.monotonic()
        d = {'action': 'twist', 'vx': round(vx, 4), 'wz': round(wz, 4), 'source': 'demo_search'} if (vx or wz) \
            else {'action': 'stop', 'value': 0, 'source': 'demo_search'}
        pub.publish(String(data=json.dumps(d)))

    def stop():
        for _ in range(3):
            send(0, 0); spin(0.05)

    def pose():
        o = S['odom'].pose.pose
        return o.position.x, o.position.y, yaw_of(o.orientation)

    def arm():
        m = dict(zip(S['js'].name, S['js'].position))
        return [m.get(f'joint{i}', 0.0) for i in range(1, 5)]

    ARM_FREE = [False]   # 팔을 일부러 움직인 뒤에는 'B에서 안 움직였나' 검사를 끔
    ARM0 = [None]        # '팔 안 움직였나' 기준(시작 때, 12-10: 수거함 보기 자세 도착·정면 복귀 때 다시 잡음)

    class Abort(Exception):
        pass

    class SlipStop(BaseException):
        """SLIP-GUARD-01: 넓게 잡는 except Exception에 삼켜지지 않게 BaseException(main에서만 받음 → 종료 15)."""
        pass

    class Detour(Exception):
        """12-10 운반 우회(사용자 0-CW ③ '밝힌 칸 안 우회, 없으면 정지 대기'·12-10 '평소엔 우회 혹은 경로 변경'): 새 경유점(odom), 먼저 후진할 m."""
        def __init__(self, route, back=0.0):
            super().__init__('detour')
            self.route, self.back = route, back

    class Blocked(Abort):
        """12-10 사용자: 제자리 회전·전진이 막혀 못 움직임 → 종료 코드 5, 상세 기록(방향·감지 수단·사진 경로)."""
        def __init__(self, msg, detail=None):
            super().__init__(msg)
            self.detail = detail

    SENSOR_LIMS = (('odom', .5), ('js', 1.0), ('scan', .6))

    def sensor_wait(still):
        """SENSOR-WAIT-01(12-11): 0.3 s 더 받아도 끊긴 센서가 있으면 바로 종료하지 않고 바퀴를 세워 기다림.
        12-10 실물 58회 끊김 75번 중 72번은 0.3 s 안에 회복, 종료 4 세 번(142607·151928·202958)은 모두 odom만 0.8~1.0 s.
        odom·js(둘 다 Pi ros2_control)가 함께 1.0~1.4 s 끊기고 scan은 받던 경우가 있어 Pi 쪽 발행이 잠깐 멎은 것으로 봄(가설).
        --sensor-wait 안에 세 센서가 모두 이어 들어오면(0.1 s 간격 3번) 계속 — 멈춘 시간은 --guard 정지처럼 mono()에서 빼
        접근 루프의 '2초 동안 안 다가감'·시간 상한이 안 걸리게 함. 못 받으면 지금처럼 그 센서 끊김으로 종료(4).
        기다리는 동안 든 채(CARRY)면 팔 전류 감시(carry_watch)를 계속."""
        t_start = time.monotonic()
        ages0 = {k: round(t_start - S['t'].get(k, 0), 2) for k, _ in SENSOR_LIMS}
        stop()
        lim_txt = '무한' if math.isinf(a.sensor_wait) else f'{a.sensor_wait:g} s'
        print(f'[센서 끊김] {",".join(still)} 안 옴(받은 지 {ages0}) → 바퀴 정지, {lim_txt} 안에 다시 오면 계속', flush=True)
        ok_n = 0
        while True:
            spin(0.1)
            now = time.monotonic()
            ok_n = ok_n + 1 if all(now - S['t'].get(k, 0) <= lim for k, lim in SENSOR_LIMS) else 0
            if CARRY[0]:
                carry_watch()
            if ok_n >= 3:
                break
            if now - t_start > a.sensor_wait:
                RUNLOG.append(dict(sensor_wait=dict(stale=still, ages0=ages0, waited_s=round(now - t_start, 2), recovered=False)))
                k = next((k for k, lim in SENSOR_LIMS if now - S['t'].get(k, 0) > lim), still[0])
                raise Abort(f'{k} 끊김(마지막 받은 지 {now - S["t"].get(k, 0):.2f} s, {now - t_start:.1f} s 기다려도 안 돌아옴)')
        dur = time.monotonic() - t_start
        GUARD['paused_s'] += dur
        RUNLOG.append(dict(sensor_wait=dict(stale=still, ages0=ages0, waited_s=round(dur, 2), recovered=True)))
        print(f'[센서 끊김] {dur:.1f} s 뒤 다시 받음 → 계속', flush=True)

    FRESH_KEYS = ('scan', 'odom', 'js')   # O4-FRESH-01

    def fresh_wait(label, tmax=1.0):
        """O4-FRESH-01(12-11 Lv3): 부른 시각(Pi 시계 time.time())보다 늦은 헤더 stamp의 scan·odom·js를 받을 때까지 spin → check().
        Pi 드라이버 stamp와 time.time()은 같은 시계(103100 접근 장면 74장: time.time() − scan stamp .04~.12 s).
        tmax 안에 못 받으면 sensor_wait(기존 규칙: 바퀴 정지, --sensor-wait 안에 못 받으면 Abort 4).
        그 뒤에도 tmax 안에 늦은 stamp가 없으면 Abort → 회전·팔 명령 0."""
        t0 = time.time()
        m0 = m1 = time.monotonic()

        def late():
            out = []
            for k in FRESH_KEYS:
                m = S.get(k)
                try:
                    if m is None or stamp_s(m) <= t0:
                        out.append(k)
                except AttributeError:   # 헤더 없는 값은 새 값으로 치지 않음
                    out.append(k)
            return out
        lt = late()
        waited = False
        while lt:
            spin(0.02)
            lt = late()
            if lt and time.monotonic() - m1 > tmax:
                if waited:
                    RUNLOG.append(dict(fresh_wait=dict(label=label, late=lt, waited_s=round(time.monotonic() - m0, 2), ok=False)))
                    raise Abort(f'{label}: {",".join(lt)} 새 값(부른 뒤 stamp)이 안 옴 → 움직이지 않음')
                waited = True
                sensor_wait(lt)
                m1 = time.monotonic()
                lt = late()
        dt = time.monotonic() - m0
        if dt >= 0.3 or waited:
            RUNLOG.append(dict(fresh_wait=dict(label=label, waited_s=round(dt, 2), via_sensor_wait=waited, ok=True)))
        check()

    def check():
        lims = SENSOR_LIMS
        now = time.monotonic()
        stale = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
        if stale:   # 12-08: 영상 처리로 콜백이 밀렸을 수 있음 → 0.3 s 받아 본 뒤 다시 판단(바퀴 명령은 그대로, Pi가 0.5 s 무명령이면 멈춤)
            gaps = {k: round(now - S['t'].get(k, 0), 2) for k in stale}
            spin(0.3)
            now = time.monotonic()
            still = [k for k, lim in lims if now - S['t'].get(k, 0) > lim]
            RUNLOG.append(dict(stale=gaps, recovered=not still))
            if still:
                sensor_wait(still)   # SENSOR-WAIT-01: 바로 종료 대신 세워서 기다림
        if not ARM_FREE[0] and max(abs(x - y) for x, y in zip(arm(), ARM0[0])) > 0.05:
            raise Abort('팔 관절이 시작보다 0.05 rad 넘게 바뀜')
        guard_check()

    def guard_map_load():
        """12-10 사용자(자동 교사 처음 5회차 = 지형): --guard-map 칸 읽기. 고정 회차인데 못 읽으면 지금까지처럼 시작 1 s 배우기로(경고)."""
        gm, path = GUARD['map'], a.guard_map
        loaded, why = False, '파일 없음(첫 회차)'
        if path and os.path.exists(os.path.expanduser(path)):
            try:
                with open(os.path.expanduser(path)) as f:
                    loaded, why = gm.load_cells(json.load(f), pose())
            except (OSError, ValueError) as e:
                loaded, why = False, f'읽기 실패 {e!r}'
        GUARD['frozen'] = bool(a.guard_freeze and loaded)
        if GUARD['frozen']:
            gm.learn_s = -1.0   # 시작 창도 안 배움: 저장 칸만 '원래 있던 것'
        mode = '고정(새로 안 배움)' if GUARD['frozen'] else ('배우기(가까운 칸도)' if gm.learn_near else '기본(시작 1 s + 먼 칸)')
        if a.guard_freeze and not loaded:
            mode += ' — 고정 회차인데 지형 칸을 못 읽어 기본 배우기로'
        print(f'[지형] {path or "칸 파일 없음"}: {"읽음 " + why if loaded else why} → {mode}', flush=True)
        RUNLOG.append(dict(guard_map=dict(path=path, loaded=loaded, why=why, frozen=GUARD['frozen'], learn_near=gm.learn_near, n=len(gm.K))))

    def guard_map_save():
        gm = GUARD['map']
        if gm is None or not a.guard_map or S['odom'] is None:
            return
        p = os.path.expanduser(a.guard_map)
        try:
            os.makedirs(os.path.dirname(p) or '.', exist_ok=True)
            with open(p + '.tmp', 'w') as f:
                json.dump(gm.export(pose()), f)
            os.replace(p + '.tmp', p)
            RUNLOG.append(dict(guard_map_saved=dict(path=p, n=len(gm.K), frozen=GUARD['frozen'])))
            print(f'[지형] 칸 {len(gm.K)}개 저장 → {p}', flush=True)
        except OSError as e:
            print(f'[지형] 저장 실패 {e!r}', flush=True)

    def af_start(stage):
        """12-10 사용자(모방 학습 자료): 찾은 뒤부터 들기 판정까지 --approach-hz로 저장 시작. 실패해도 동작은 계속."""
        if not a.approach_frames or AF['on'] or AF['done']:
            return
        d = os.path.expanduser(a.approach_frames)
        try:
            os.makedirs(os.path.join(d, 'frames'), exist_ok=True)
            st = os.statvfs(d)
            free = st.f_bavail * st.f_frsize / 1e6
            if free < FRAMES_MIN_FREE_MB:   # 12-10 V2: 찾기·운반까지 늘어 회차가 커짐 → RAM 폴더가 차지 않게 기록만 끔
                print(f'[접근 장면] 기록 폴더 여유 {free:.0f} MB < {FRAMES_MIN_FREE_MB:.0f} MB → 저장 안 함(동작은 계속, PC auto_teach_pull로 옮기기)', flush=True)
                AF['done'] = True; return
            rows = open(os.path.join(d, 'frames.jsonl'), 'a')
        except OSError as e:
            print(f'[접근 장면] 폴더 못 만듦 {e!r} → 저장 안 함(동작은 계속)', flush=True); AF['done'] = True; return
        AF.update(on=True, dir=d, stage=stage, t0=time.monotonic(), wall0=time.time(), last=0.0, rows=rows,
                  gap={k: 0.0 for k in AF['gap']})
        print(f'[접근 장면] {a.approach_hz:g} Hz 저장 시작 → {d}', flush=True)

    def af_stage(st):
        if AF['on']:
            AF['stage'] = st

    def af_tick(force=False, is_done=False, phase_done=False):
        """한 장 저장 → 저장했으면 True. 12-10 V2: 단계(phase·phase_done)·라이다 72칸·교사 값·저장 시간(w_ms).
        정지 10장 확인(GATHER) 중에는 정해진 주기 장을 건너뜀(CPU-GUARD와 같은 쉼, 로봇은 서 있음 — 건넌 수 기록)."""
        if not AF['on']:
            return False
        now = time.monotonic()
        if AF['phase'] is not None and S['odom'] is not None:   # 찾기 회전 누적(°, 왼쪽 +) — 매 spin에서 더함
            yw = pose()[2]
            if TEACH['yaw_last'] is not None:
                TEACH['turned'] += math.remainder(yw - TEACH['yaw_last'], 2 * math.pi)
            TEACH['yaw_last'] = yw
        if not force and now - AF['last'] < 1.0 / a.approach_hz:
            return False
        AF['last'] = now
        if GATHER[0] and not force:
            AF['n_gather'] += 1
            return False
        try:
            c = S['color'][-1] if S['color'] else None
            if c is None or cv2 is None or c.encoding not in ('rgb8', 'bgr8'):
                return
            dm = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c))) if S['depth'] else None
            img = np.frombuffer(bytes(c.data), np.uint8).reshape(c.height, c.step)[:, :c.width * 3].reshape(c.height, c.width, 3)
            if c.encoding == 'rgb8':
                img = img[:, :, ::-1]
            i = AF['n']
            base = os.path.join(AF['dir'], 'frames', f'{i:06d}')
            cv2.imwrite(base + '.jpg', np.ascontiguousarray(img), [cv2.IMWRITE_JPEG_QUALITY, 90])
            has_d = dm is not None and dm.encoding in ('16UC1', 'mono16')
            if has_d:
                dep = np.frombuffer(bytes(dm.data), np.uint16).reshape(dm.height, dm.step // 2)[:, :dm.width]
                cv2.imwrite(base + '_depth.png', np.ascontiguousarray(dep), [cv2.IMWRITE_PNG_COMPRESSION, 1])
            js = S['js']
            age = now - LAST_CMD[2]
            row = dict(i=i, t=round(now - AF['t0'], 3), wall=round(time.time(), 3), stage=AF['stage'],
                       color_stamp=stamp_s(c), depth_stamp=stamp_s(dm) if has_d else None,
                       odom=[round(v, 4) for v in pose()] if S['odom'] else None,
                       cmd=dict(vx=round(LAST_CMD[0], 4) if age < 0.5 else 0.0, wz=round(LAST_CMD[1], 4) if age < 0.5 else 0.0, age_s=round(age, 3)),
                       arm_goal=ARM_GOAL[0], joints=dict(zip(js.name, [round(v, 4) for v in js.position])) if js else None,
                       target_odom=None if ITEM_T[0] is None else [round(v, 4) for v in ITEM_T[0]], is_done=bool(is_done),
                       age_s={k: round(now - S['t'][k], 3) for k in AF['gap'] if k in S['t']})   # 저장 순간 각 센서 마지막 메시지 나이
            # 12-10 V2 교사 기록(「VLA 261210 2」 제안): 단계·라이다 72칸·교사 값
            sc = S['scan']
            g = TEACH['goal']
            try:
                g = g() if callable(g) else g
            except Exception:   # noqa: BLE001 — 경유점 목록이 바뀌는 순간 등
                g = None
            rs = TEACH['rest']
            try:
                rs = rs() if callable(rs) else rs
            except Exception:   # noqa: BLE001
                rs = None
            row.update(phase=AF['phase'], phase_done=bool(phase_done),
                       scan72=scan72(sc.ranges, sc.angle_min, sc.angle_increment, sc.range_min, sc.range_max) if sc is not None else None,
                       scan_stamp=stamp_s(sc) if sc is not None else None,
                       teacher=teach_row(pose() if S['odom'] else None, g, wp=TEACH['wp'], n_wp=TEACH['n_wp'],
                                         rest_m=None if rs is None else round(float(rs), 4),
                                         turned_deg=round(math.degrees(TEACH['turned']), 2) if AF['phase'] is not None else None),
                       w_ms=round((time.monotonic() - now) * 1000, 1))   # 이 장 저장에 걸린 시간(주 루프가 멈춘 시간)
            AF['rows'].write(json.dumps(row, ensure_ascii=False) + '\n'); AF['rows'].flush()
            AF['n'] += 1
            return True
        except Exception as e:   # noqa: BLE001 — 기록 실패는 동작에 영향 없음
            AF['err'] += 1
            if AF['err'] <= 3:
                print(f'[접근 장면] 저장 실패 {e!r}(동작은 계속)', flush=True)
            return False

    def af_episode(code=None):
        """episode.json 쓰기(단계가 끝날 때마다·닫을 때 — 중간에 죽어도 표가 남음)."""
        info = S['info']
        res = AF['lift'] if AF['lift'] is not None else dict(held=False, why='들기 판정 전')
        ok = bool(res.get('held'))
        phases = list(AF['phases']) + ([dict(AF['ph'], open=True)] if AF['ph'] is not None else [])
        sc = S['scan']
        ep = dict(teach_v=2, speed=SPD, run=RUN_ID[0], item=a.item,   # speed: 12-10 밤 Lv3 VLA-V1-TEAM-V3-01 Q3(SPEED-X2 배율, 1.0이면 예전 속도)
                  orientation=a.orientation, hz=a.approach_hz, frames=AF['n'], errors=AF['err'],
                  success=ok, done_index=AF['done_i'] if ok else None, result=res, exit_code=code, bin=bool(a.bin),
                  phases=phases, gather_skipped=AF['n_gather'],
                  max_gap_s={k: round(v, 3) for k, v in AF['gap'].items()},   # 저장 중 메시지 간격 최대(Lv3 Q2 360 첫 보고: js·scan)
                  camera=dict(width=info.width, height=info.height, K=[float(v) for v in info.k]) if info is not None else None,
                  scan=dict(frame_id=sc.header.frame_id if sc is not None else None, bins=SCAN_BINS,
                            rule='칸 k = 라이다 좌표 앞 0°에서 반시계 [5k, 5k+5)°, 칸 안 유효 점 최소 거리(m), 없으면 null, 자기 몸 점 포함'),
                  t_start=time.strftime('%Y-%m-%dT%H:%M:%S', time.localtime(AF['wall0'])), duration_s=round(time.monotonic() - AF['t0'], 2),
                  labels=dict(cmd='마지막 /robot_task twist(0.5 s 안이면 그 값, 아니면 0)', arm_goal='마지막 arm_to(4관절 논리각)·grip_to 목표',
                              is_done='들기 판정이 잡음일 때 그 장만 True(done_index)',
                              stage='found·drive:<단계>·remeasure·near·arm:<단계>·grip:<단계>',
                              phase='bin_search(수거함 보기 자세·회전~태그 찾음) · search(물품 찾기 회전~찾음) · approach(찾음~다시 재기 거리) · '
                                    'precise(다시 재기~들기 판정, 학습 안 씀) · carry(들기 판정 뒤~정렬점) · drop(정렬점~넣기 끝, 학습 안 씀) · null(단계 사이)',
                              phase_done='그 단계가 성공으로 끝난 마지막 장만 True',
                              teacher='goal_odom(단계 목표: approach=물품 중심(LO 고침), precise=다시 재기 값, carry=지금 경유점, drop=수거함 중심)·'
                                      'bearing_deg(차체 앞 기준 왼쪽 +)·dist_m·wp/n_wp(carry 경유점 번호/수)·rest_m(carry 정렬점까지 남은 길)·'
                                      'turned_deg(단계 시작부터 회전 누적, 왼쪽 +)',
                              scan72='라이다 72칸(위 scan.rule)', w_ms='그 장 저장에 걸린 시간(ms)',
                              phases='start_i~end_i 장 번호(end_i < start_i면 그 단계 장 없음), ok·why',
                              teacher_kind='carry 단계 교사: search_spin_seen(본 바닥 지도 A* 길) · search_spin_retrace(지나온 길 되짚기)',
                              route_odom='carry 단계 경유점 [[x,y],…](odom, 계획한 순간 값 — 뒤의 LO 고침 전), 정렬점이 마지막. '
                                         'route_changes = 우회로 바뀐 길 [{i: 바뀐 장 번호, route_odom}]'))
        try:
            with open(os.path.join(AF['dir'], 'episode.json.tmp'), 'w') as f:
                json.dump(ep, f, ensure_ascii=False, indent=1, default=str)
            os.replace(os.path.join(AF['dir'], 'episode.json.tmp'), os.path.join(AF['dir'], 'episode.json'))
        except OSError as e:
            print(f'[접근 장면] episode.json 실패 {e!r}', flush=True)

    def af_begin(phase, stage=None, goal=None):
        """12-10 V2(「VLA 261210 2」 제안): 교사 단계 시작. 기록이 꺼져 있으면 켬(--approach-frames일 때만, 한 번 닫으면 다시 안 켬).
        열린 단계가 있으면 실패로 닫음. 단계 첫 장은 바로 저장."""
        af_start(stage or phase)
        if not AF['on']:
            return
        if AF['ph'] is not None:
            af_end(False, f'{phase} 시작으로 닫힘')
        AF['stage'] = stage or phase
        p = pose() if S['odom'] is not None else None
        AF['ph'] = dict(phase=phase, start_i=AF['n'], end_i=None, ok=None, why=None, t_start=round(time.monotonic() - AF['t0'], 3),
                        t_end=None, start_odom=None if p is None else [round(v, 4) for v in p], end_odom=None, done_marked=False)
        AF['phase'] = phase
        TEACH.update(goal=goal, wp=None, n_wp=None, rest=None, yaw_last=None if p is None else p[2], turned=0.0)
        af_tick(force=True)   # 단계 첫 장(목표를 같이 넘기면 첫 장부터 교사 값)

    def af_route(kind, route, change=False):
        """12-10 밤 Lv3 VLA-V1-TEAM-V3-01 Q3(「VLA 261210 3」 요청, 기록만): 열린 carry 단계에 교사 종류·경유점 목록. 우회면 route_changes에 덧붙임."""
        if not AF['on'] or AF['ph'] is None or AF['ph'].get('phase') != 'carry':
            return
        r = [[round(float(p_[0]), 4), round(float(p_[1]), 4)] for p_ in route]
        if change:
            AF['ph'].setdefault('route_changes', []).append(dict(i=AF['n'], route_odom=r)); AF['ph']['teacher_kind'] = kind
        else:
            AF['ph'].update(teacher_kind=kind, route_odom=r)

    def af_end(ok, why=None, is_done=False):
        """열린 단계를 닫음. 끝 장을 바로 저장(성공이면 phase_done True). 기록이 꺼져 있으면 아무것도 안 함."""
        if not AF['on'] or AF['ph'] is None:
            return
        wrote = af_tick(force=True, is_done=is_done, phase_done=bool(ok))
        p = pose() if S['odom'] is not None else None
        AF['ph'].update(end_i=AF['n'] - 1, ok=bool(ok), why=why, t_end=round(time.monotonic() - AF['t0'], 3),
                        end_odom=None if p is None else [round(v, 4) for v in p], done_marked=bool(ok and wrote),
                        turned_deg=round(math.degrees(TEACH['turned']), 2))
        AF['phases'].append(AF['ph'])
        AF['ph'] = None; AF['phase'] = None
        TEACH.update(goal=None, wp=None, n_wp=None, rest=None, yaw_last=None, turned=0.0)
        af_episode()

    def af_close(code=None, why=None):
        """기록 닫기: 열린 단계는 실패(why 또는 종료 코드)로 닫고 episode.json을 씀."""
        if not AF['on']:
            return
        if AF['ph'] is not None:
            af_end(False, why or (f'종료 코드 {code}' if code is not None else '기록 닫힘'))
        AF['on'] = False; AF['done'] = True; AF['closed_code'] = code
        try:
            AF['rows'].close()
        except Exception:   # noqa: BLE001
            pass
        af_episode(code)
        g = AF['gap']
        ok = bool((AF['lift'] or {}).get('held'))
        print(f'[접근 장면] {AF["n"]}장 저장 끝({"잡음" if ok else "잡음 아님·판정 불가"}, 단계 '
              f'{" ".join(x["phase"] + ("✓" if x["ok"] else "✗") for x in AF["phases"])}) → {AF["dir"]} · 저장 중 최대 간격 '
              f'js {g["js"]:.2f} s·scan {g["scan"]:.2f} s·odom {g["odom"]:.2f} s, 확인 중 건넌 장 {AF["n_gather"]}', flush=True)

    def af_lift(result, keep=False):
        """들기 판정: precise 단계 끝(잡음이면 phase_done·is_done). keep(--bin 잡음)이면 운반까지 계속 기록, 아니면 여기서 닫음(전과 같음)."""
        if not AF['on']:
            return
        ok = bool(result.get('held'))
        AF['lift'] = result
        if AF['ph'] is not None and AF['ph']['phase'] == 'precise':
            af_end(ok, None if ok else '잡음 아님·판정 불가', is_done=ok)
            wrote = AF['phases'][-1]['done_marked'] if ok else False
        else:
            wrote = af_tick(force=True, is_done=ok)
        if ok and wrote:
            AF['done_i'] = AF['n'] - 1
        if not keep:
            af_close(None)

    def af_exit(code):
        """들기 판정에서 이미 닫은 기록(--bin 아님)에 종료 코드만 덧씀."""
        p = os.path.join(AF['dir'], 'episode.json')
        try:
            with open(p) as f:
                ep = json.load(f)
            ep['exit_code'] = code
            with open(p, 'w') as f:
                json.dump(ep, f, ensure_ascii=False, indent=1, default=str)
        except (OSError, ValueError):
            pass

    def guard_tick():
        """새 scan마다 처음 보는 가까운 점 수(GUARD n)와 연속 scan 수(streak, 3점 이상)."""
        gm = GUARD['map']
        s = S['scan']
        if gm is None or s is None or s is GUARD['last_scan']:
            return
        P = odom_at(stamp_s(s))
        if P is None:
            return
        GUARD['last_scan'] = s
        try:
            learn = False if GUARD['frozen'] else (gm.learn_near or not GUARD['pausing'])   # 12-10 사용자: 배우기 회차는 멈춘 동안도
            n = gm.update(scan_pts(s), P, lidar_pose()[:2], stamp_s(s), learn=learn)
        except Exception:   # noqa: BLE001  TF 아직 없음 등
            return
        GUARD['n'] = n
        GUARD['streak'] = GUARD['streak'] + 1 if n >= 3 else 0

    def guard_check():
        """바퀴가 움직이는 중(마지막 0 아닌 명령 .5 s 안)이고 처음 보는 가까운 점이 2 scan 잇달아 3점 이상이면 정지·기다림."""
        if GUARD['map'] is None or GUARD['pausing'] or GUARD['streak'] < 2 or time.monotonic() - GUARD['last_move_t'] > 0.5:
            return
        GUARD['pausing'] = True
        t_start = time.monotonic()
        n0 = GUARD['n']
        try:
            stop()
            GUARD['n_pause'] += 1
            print(f'[가까운 물체] 라이다 {a.guard_r:.2f} m 안에 처음 보는 점 {n0}개 → 바퀴 정지. '
                  f'{a.guard_wait:.0f} s 안에 {a.guard_clear:.0f} s 동안 비면 계속', flush=True)
            save_photo('guard', 'item', dict(n=n0, r=a.guard_r))
            clear_since = None
            while True:
                spin(0.05)
                now = time.monotonic()
                for k, lim in (('odom', .5), ('js', 1.0), ('scan', .6)):
                    if now - S['t'].get(k, 0) > lim + 0.5:
                        raise Abort(f'가까운 물체로 멈춘 동안 {k} 끊김')
                if GUARD['n'] == 0:
                    clear_since = clear_since or now
                    if now - clear_since >= a.guard_clear:
                        break
                else:
                    clear_since = None
                if now - t_start > a.guard_wait:
                    RUNLOG.append(dict(guard=dict(n=n0, waited_s=round(now - t_start, 1), cleared=False)))
                    raise Abort(f'가까운 물체: 라이다 {a.guard_r:.2f} m 안 처음 보는 점이 {a.guard_wait:.0f} s 동안 안 비킴 → 정지')
            dur = time.monotonic() - t_start
            GUARD['paused_s'] += dur
            GUARD['streak'] = 0
            RUNLOG.append(dict(guard=dict(n=n0, waited_s=round(dur, 1), cleared=True)))
            print(f'[가까운 물체] {dur:.1f} s 뒤 비킴 → 계속', flush=True)
        finally:
            GUARD['pausing'] = False

    def scan_min():
        s = S['scan']
        r = np.asarray(s.ranges, float)
        ok = np.isfinite(r) & (r > max(s.range_min, 0.22)) & (r <= s.range_max)
        return float(r[ok].min()) if ok.any() else float('inf')

    def front():
        s = S['scan']
        return pi_front(s.ranges, s.angle_min, s.angle_increment, s.range_min, s.range_max)

    def look(kind='item'):
        """정지 상태 10장 자동 찾기 → (roi, 설명) 또는 (None, 이유). kind='bin'이면 수거함 기준."""
        if kind == 'bin':
            saved = {k: getattr(OAR, k) for k in BIN_LIM}
            for k, v in BIN_LIM.items():
                setattr(OAR, k, v)
            BIN_CUT[0] = True
            try:
                return look_once()
            finally:
                BIN_CUT[0] = False
                for k, v in saved.items():
                    setattr(OAR, k, v)
        exp = ITEM_TOP.get(a.item, {}).get(a.orientation) if a.item else None
        if exp is None:
            return look_once()
        saved = {k: getattr(OAR, k) for k in ('TOP_MIN', 'TOP_MAX')}
        lo_top, hi_top = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)   # CRUSHED-CAND-02
        OAR.TOP_MIN, OAR.TOP_MAX = lo_top, hi_top
        try:
            roi, why, res = look_once()
            if roi is not None:   # 조각 합치기(merge) 뒤 꼭대기가 다시 커질 수 있어 한 번 더 확인
                tops = [f['candidates'][0]['top'] for f in res if f.get('ok') and f.get('candidates')]
                top = float(np.median(tops)) if tops else None
                if top is None or not lo_top <= top <= hi_top:
                    return None, f'덩어리 꼭대기 {top} m가 {a.item} {a.orientation} 범위 {lo_top:.3f}~{hi_top:.3f} m 밖', res
            return roi, why, res
        finally:
            for k, v in saved.items():
                setattr(OAR, k, v)

    def look_once():
        res, last = [], None
        t0 = time.monotonic()
        while len(res) < 10 and time.monotonic() - t0 < 8:
            spin(0.1); check()
            if not S['color'] or not S['depth']:
                continue
            c = S['color'][-1]
            d = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c)))
            if abs(stamp_s(d) - stamp_s(c)) > 0.05 or stamp_s(d) == last:
                continue
            last = stamp_s(d)
            try:
                T = cam_fix(tf_to_mat(buf.lookup_transform('odom', c.header.frame_id, Time(), timeout=Duration(seconds=0.3))))
            except Exception:
                continue
            f = frame_result(c, d, T)
            res.append(f)
        if len(res) < 10:
            return None, f'영상 {len(res)}장뿐', res
        roi, why = combine(res)
        return roi, why, res

    # ---------------- 12-08: 계속 돌며 찾기(한 장이라도 보이면 의심 → 멈춰 확인) ----------------
    def with_limits(kind, fn):
        """look()과 같은 기준(수거함 / 물품 꼭대기 높이)으로 OAR 한계를 잠시 바꿔 fn() 실행."""
        if kind == 'bin':
            new = dict(BIN_LIM)
        else:
            lim = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)   # CRUSHED-CAND-02
            new = {} if lim is None else dict(TOP_MIN=lim[0], TOP_MAX=lim[1])
        saved = {k: getattr(OAR, k) for k in new}
        for k, v in new.items():
            setattr(OAR, k, v)
        BIN_CUT[0] = kind == 'bin'
        try:
            return fn()
        finally:
            BIN_CUT[0] = False
            for k, v in saved.items():
                setattr(OAR, k, v)

    def one_frame(last):
        """새 color·depth 한 쌍 → (find_roi 결과, depth 시각) 또는 None."""
        if not S['color'] or not S['depth'] or S['info'] is None:
            return None
        c = S['color'][-1]
        d = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c)))
        if abs(stamp_s(d) - stamp_s(c)) > 0.05 or stamp_s(d) == last:
            return None
        try:
            T = cam_fix(tf_to_mat(buf.lookup_transform('odom', c.header.frame_id, Time(), timeout=Duration(seconds=0.2))))
        except Exception:
            return None
        f = frame_result(c, d, T)
        LAST_C[0] = c   # YOLO-LINK-01: 이 판정을 만든 깊이와 짝인 컬러(같은 stamp)
        return f, stamp_s(d)

    def frame_result(c, d, T):
        """한 장 판정. 수거함(BIN_CUT 켜짐)은 태그만으로(크기 기준 안 씀), 물품은 끊은 깊이 find_roi + 같은 장 태그 수거함 근처 제외."""
        dep = img_array(d)
        seen_add(dep, T)
        if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-02: 물품 없음 칸·기억 덩어리 빨강 비율용 컬러
            ROAM_RGB[0] = c
            roam_mark(dep, T)
        if a.shape == 'measured':
            RAW.append((dep, list(S['info'].k), T))   # TRASH-GRASP O4: 누운 물품 재기(lying_pick)용
        base = pose()[:2]
        try:
            tags = tag_bins(img_array(c), dep, S['info'].k, T, base)
        except Exception as e:   # noqa: BLE001  태그 실패는 '안 보임'으로(fail-closed: 수거함 인정 안 함)
            tags = []; print(f'[태그] 검출 오류 {e}', flush=True)
        if BIN_CUT[0]:
            other = [t for t in tags if t['tag_id'] not in BIN_ACCEPT[0]]
            tags_ok = [t for t in tags if t['tag_id'] in BIN_ACCEPT[0]]
            for t in tags_ok:
                t['bin_cat'] = BIN_TAGS[0]['tags'].get(t['tag_id']) if BIN_TAGS[0] else None
            f = dict(ok=bool(tags_ok), roi=tags_ok[0]['roi'] if tags_ok else None, candidates=tags_ok,
                     rejected=[dict(t, why=f'다른 종류 수거함 태그 {t["tag_id"]}({BIN_TAGS[0]["tags"].get(t["tag_id"])})') for t in other],
                     floor=None, reason='' if tags_ok else ('다른 종류 수거함 태그만 보임' if other else '수거함 태그 안 보임'))
        else:
            f = drop_near_bins(find_roi_split(cut_range_edges(dep, S['info'].k, T) if ITEM_CUT else dep, S['info'].k, T, base), tags)   # WALL-SPLIT-01
            if a.item in ITEM_COLOR:   # ITEM-COLOR-01: 정체(색) 확인 — 전선·어댑터 같은 바닥 물체를 물품으로 잡지 않음
                col = img_array(c) if c is not None and getattr(c, 'encoding', '') in ('rgb8', 'bgr8') else None   # img_array는 rgb8·bgr8 모두 RGB로 돌려줌
                f = drop_wrong_color(f, col, a.item)
        if BIN_CUT[0] and getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-01 (a): 보기 자세 회전 중 물품 기준 덩어리(.50~2.0 m)를 기억
            ROAM['bin_frames'] += 1
            if ROAM['bin_frames'] % ROAM_BIN_EVERY == 1:
                ROAM['bin_item_frames'] += 1
                f['item_like'] = roam_bin_items(c, dep, T, base, tags)
        f['tags'] = [dict(id=t['tag_id'], side_px=t['side_px'], depth=t['depth'], xy=[round(v, 3) for v in t['xy']],
                          face=None if t.get('face') is None else [round(v, 3) for v in t['face']], face_src=t.get('face_src')) for t in tags]
        f['cam_xy'] = (T[0][3], T[1][3])
        return f

    def roam_bin_items(c, dep, T, base, tags):
        """ROAM-SEARCH-01 (a): 수거함 찾기 한 장(보기 자세)에서 이 실행 물품 기준(꼭대기 범위·폭·색, 거리 BIN_LIM R_MIN~RM.HINT_MAX) 덩어리.
        OAR 한계를 물품 값(시작 때 저장한 ITEM_DEF + item_top_lim)으로 잠시 바꿈. 실패하면 빈 목록(기록용 힌트라 판단은 그대로)."""
        saved = {k: getattr(OAR, k) for k in ITEM_DEF}
        try:
            for k, v in ITEM_DEF.items():
                setattr(OAR, k, v)
            lim = UNION_TOP[0] or item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)   # ROAM-SEARCH-02: 미션 물품 꼭대기 합집합
            if lim is not None:
                OAR.TOP_MIN, OAR.TOP_MAX = lim
            OAR.R_MAX = RM.HINT_MAX
            fi = drop_near_bins(find_roi_split(cut_range_edges(dep, S['info'].k, T) if ITEM_CUT else dep, S['info'].k, T, base), tags)
            col = img_array(c) if c is not None and getattr(c, 'encoding', '') in ('rgb8', 'bgr8') else None
            if a.item in ITEM_COLOR and UNION_TOP[0] is None:
                fi = drop_wrong_color(fi, col, a.item)
            out = []
            for cc in RM.item_like(fi, BIN_LIM['R_MIN'], RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,
                                   (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                red = cc.get('red')   # ROAM-02: 빼지 않고 빨강 비율을 기록(쓸 때 콜라 실행만 RUN_CRIT가 거름)
                if red is None and col is not None and cv2 is not None and cc.get('roi') is not None:
                    red = round(float(red_frac(col, cc['roi'])), 3)
                out.append(dict(xy=cc['xy'], dist=cc['dist'], width=cc['width'], top=cc['top'], red=red,
                                cut=not any(cc is q for q in fi.get('candidates') or [])))
            return out
        except Exception as e:   # noqa: BLE001
            print(f'[기억] 수거함 찾기 장 물품 덩어리 계산 실패 {e.__class__.__name__} → 이 장은 건너뜀', flush=True)
            return []
        finally:
            for k, v in saved.items():
                setattr(OAR, k, v)

    def roam_collect(kind, f, turned_deg):
        """ROAM-SEARCH-01 (a): 한 장에서 본 태그·물품 기준 덩어리를 기억 표에. kind='item'은 정면 자세라 1.40 m 밖(먼 의심)만
        (그 안은 회전 찾기·FAR-LOOK이 바로 확인). with_limits(kind) 안에서 부름."""
        m = MEM[0]
        t = round(mono(), 1)
        for tg in f.get('tags') or []:
            m.add_tag(tg['id'], tg['xy'], t, face=tg.get('face'))
        if kind == 'bin':
            for cc in f.get('item_like') or []:
                m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'bin_look', t, red=cc.get('red'), cut=cc.get('cut', False))
        elif UNION_TOP[0] is not None:   # ROAM-SEARCH-02 Q3: 미션 물품 꼭대기 합집합 — 이 실행 물품 후보는 1.40 밖만(안은 회전 찾기가 바로 확인)
            col = [None, False]
            for cc in RM.item_like_union(f, OAR.R_MIN, RM.HINT_MAX, S['info'].width, S['info'].height, UNION_TOP[0][0], UNION_TOP[0][1],
                                         (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                if cc['cand'] and cc['dist'] <= ITEM_R_FAR:
                    continue
                red = cc['red']
                if red is None and cc.get('roi') is not None and cv2 is not None:
                    if not col[1]:
                        cm = ROAM_RGB[0]
                        col[0] = img_array(cm) if cm is not None and getattr(cm, 'encoding', '') in ('rgb8', 'bgr8') else None
                        col[1] = True
                    if col[0] is not None:
                        red = round(float(red_frac(col[0], cc['roi'])), 3)
                m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'item_far' if cc['dist'] > ITEM_R_FAR else 'item_near', t,
                           red=red, cut=cc['cut'])
        else:
            for cc in RM.item_like(f, ITEM_R_FAR, RM.HINT_MAX, S['info'].width, S['info'].height, OAR.TOP_MAX,
                                   (OAR.WIDTH_MIN, OAR.WIDTH_MAX)):
                if cc['dist'] > ITEM_R_FAR:
                    m.add_blob(cc['xy'], cc['dist'], cc['width'], cc['top'], 'item_far', t)

    def roam_visit(kind, dismissed, avoid, far_only=False):
        """ROAM-SEARCH-01 (a)·02: 기억 힌트(이 실행 물품 기준 RUN_CRIT에 맞고 '대상 아님' 표시 없는 것, 가까운 순)마다 roam_approach로
        본 바닥 길을 STEP씩 다가가며 확인. 찾으면 res. '확인 결과 대상 아님'이면 그 덩어리에 이 물품 종류만 빼는 표시(다른 종류일 수
        있어 지우지 않음, Q3)·dismissed. '판정 못 함'(화면 밖·투명·길 끊김)은 기억을 두고 이번 실행에서만 건너뜀.
        물품 찾기 한 바퀴 뒤에만 부름(그 자리 둘레 바닥을 정면 자세로 .27 m부터 봐야 나가는 길이 생김). → (res 또는 None, 움직였나)."""
        if MEM[0] is None or SEEN[0] is None or kind != 'item':
            return None, False
        moved = False
        tried = set()
        while True:
            here = pose()[:2]
            hs = [h for h in MEM[0].hints(here, avoid, dismissed, min_dist=ITEM_R_FAR if far_only else None, crit=RUN_CRIT[0], kind=a.item)
                  if (round(h['xy'][0], 2), round(h['xy'][1], 2)) not in tried]
            if not hs:
                return None, moved
            h = hs[0]
            hk = (round(h['xy'][0], 2), round(h['xy'][1], 2)); tried.add(hk)
            hxy = tuple(h['xy'])
            rec = dict(hint=[round(v, 3) for v in hxy], n=h['n'], src=list(h['src']), from_xy=[round(v, 3) for v in here],
                       dist=round(math.dist(here, hxy), 3), far_only=far_only, top=[h.get('top_lo', h['top']), h.get('top_hi', h['top'])],
                       red=h.get('red'), cut=h.get('cut'))
            res, mv, st = roam_approach(kind, h, hxy, avoid, rec)
            moved = moved or mv
            rec['status'] = st
            ROAM['visits'].append(rec)
            if res:
                print(f'[기억] 힌트 자리에서 찾음: {rec.get("why")}', flush=True)
                save_photo('found', kind, dict(why=rec.get('why'), target=target_of(res), via='roam_hint'))
                return res, moved
            if st == 'not':
                rec['marked'] = MEM[0].mark_not(hxy, a.item)
                rec['pruned'] = MEM[0].prune_not({q.split(':')[0] for q in ROAM2.get('kinds') or ()})   # Lv3 판정 1: 모든 미션 종류가 아님이면 지움
                dismissed.append(hxy)
                ROAM2['not_target'].append(dict(hint=rec['hint'], at=rec.get('arrived'), d=rec.get('last_d')))
                RUNLOG.append(dict(roam_not_target=dict(hint=rec['hint'], item=a.item, at=rec.get('arrived'), d=rec.get('last_d'),
                                                        why=rec.get('why'), steps=len(rec.get('steps') or []))))
                print(f'[기억] 확인 결과 대상 아님: 힌트 ({hxy[0]:.2f},{hxy[1]:.2f})를 {rec.get("last_d")} m에서 화면 안에 두고 봤는데 '
                      f'{a.item}이 없음({rec.get("why")}) → 이 물품 종류만 빼고 기억은 둠', flush=True)
                save_photo('roamnot', kind, dict(hint=rec['hint'], why=rec.get('why'), d=rec.get('last_d')))
            else:
                ROAM2['undecided'].append(dict(hint=rec['hint'], status=st, why=rec.get('why')))
                print(f'[기억] 힌트 ({hxy[0]:.2f},{hxy[1]:.2f}) 판정 못 함({st}: {rec.get("why")}) → 기억은 두고 이번 실행에서만 건너뜀', flush=True)
                if st in ('undecided', 'route_cut'):
                    save_photo('roamnone', kind, dict(hint=rec['hint'], why=rec.get('why'), status=st))

    def roam_approach(kind, h, hxy, avoid, rec):
        """ROAM-SEARCH-02 Q1·Q2: 힌트 앞 설 자리(view_spots)까지 본 바닥 길을 RM.STEP씩 가며 멈출 때마다 힌트 쪽으로 서서
        새 깊이를 본 바닥 지도·물품 없음 칸에 넣고 확인. 거리 ≤ ITEM_R_FAR면 확인(정면 R_MAX 밖은 보기 자세 cut_look, 안은 정면 confirm).
        거리 ≤ D_NOT인데 확인 안 되고, 그 장 카메라로 이 실행 물품 원기둥(반지름 + 힌트 오차 ARRIVE_R)이 기울기 ±.8° 모두 화면 안이면
        '대상 아님'. 투명 물품(nolabel)은 깊이가 비어 '대상 아님'을 안 씀. 집기 판단은 늘 그 자리에서 다시 본 값(confirm·YOLO, Lv3 Q1).
        → (res, 움직였나, 상태: found·not·undecided·noroute·rotblock·route_cut·steps)."""
        here = pose()[:2]
        moved = False
        sp = None
        sps = RM.view_spots(here, hxy)
        if sps:
            route, ln, whys = None, None, []
            for cand in sps:   # 직선 쪽 자리부터, 막히면 힌트 둘레 옆 자리(30° 간격)
                route, ln = SEEN[0].plan(here, cand[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=cand[2])
                if route is not None:
                    sp = cand; break
                whys.append(str(ln))
            rec.update(spot=None if sp is None else [round(v, 3) for v in sp], route=None if route is None else len(route),
                       route_len=None if route is None else round(float(ln), 3), tried_spots=len(whys) + (sp is not None),
                       why=None if route is not None else '; '.join(sorted(set(whys))))
            if route is None:
                print(f'[기억] 힌트 ({hxy[0]:.2f},{hxy[1]:.2f}) 둘레 설 자리 {len(sps)}곳 모두 본 바닥 길 없음({rec["why"]}) → 이 힌트는 건너뜀', flush=True)
                return None, False, 'noroute'
            print(f'[기억] 힌트 ({hxy[0]:.2f},{hxy[1]:.2f})(본 장 {h["n"]}, {"/".join(h["src"])}) → 본 바닥 길 {float(ln):.2f} m를 '
                  f'{RM.STEP:.2f} m씩 다가가며 확인', flush=True)
            save_photo('roamgo', kind, dict(hint=rec['hint'], spot=rec['spot']))
        nolabel = 'nolabel' in (a.item or '')
        steps = rec.setdefault('steps', [])
        for _ in range(12):
            x, y, yaw = pose()
            d = math.dist((x, y), hxy)
            turn = math.degrees(math.remainder(math.atan2(hxy[1] - y, hxy[0] - x) - yaw, 2 * math.pi))
            if abs(turn) > 5:
                try:
                    rotate(turn); moved = True
                except Blocked as e:   # 회전 전 검사 거부 → 이 힌트는 건너뜀(기억은 둠)
                    rec.update(why=f'회전 거부: {e}')
                    print(f'[기억] 힌트 쪽 회전 거부({e}) → 이 힌트는 건너뜀', flush=True)
                    return None, moved, 'rotblock'
            T = roam_seen_now()
            res, why = None, f'아직 멂({d:.2f} m > {ITEM_R_FAR:.2f}, 확인 안 함)'
            look = False
            if d <= ITEM_R_FAR + 0.05:
                if d > OAR.R_MAX - 0.05:   # 정면 자세 R_MAX 밖: 보기 자세로 카메라만 들어 확인(FAR-LOOK과 같은 자세·R_MAX 1.40)
                    look = True
                    res, why = cut_look(kind, dict(xy=hxy, far=True, dist=round(d, 3), width=h.get('width'), top=h.get('top')), avoid, 0.0)
                else:
                    res, why, _ = confirm(kind, near=hxy, near_r=RM.ARRIVE_R, avoid=avoid)
            final = sp is None or math.dist(pose()[:2], sp[:2]) <= 0.06
            st = dict(at=[round(x, 3), round(y, 3)], d=round(d, 3), look=look, found=bool(res), why=why)
            iv = None
            if not res and d <= RM.D_NOT:
                iv = bool(T is not None and RUN_CYL[0] is not None and S['info'] is not None and
                          RM.in_view(T, S['info'].k, S['info'].width, S['info'].height, hxy, RUN_CYL[0][0] + RM.ARRIVE_R, RUN_CYL[0][1]))
                st['in_view'] = iv
            steps.append(st)
            rec.update(arrived=st['at'], last_d=st['d'], why=why)
            if res:
                return res, moved, 'found'
            if iv and not nolabel:
                return None, moved, 'not'
            if final:
                rec['why'] = f'{why}; ' + ('투명 물품이라 대상 아님 판정 안 함' if nolabel else
                                           '물품 전체가 화면 안이 아님' if iv is False else '설 자리에서도 D_NOT 밖')
                return None, moved, 'undecided'
            route, ln = SEEN[0].plan(pose()[:2], sp[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=sp[2])
            if route is None:
                rec['why'] = f'{why}; 다가가는 길 끊김({ln})'
                return None, moved, 'route_cut'
            seg, last = RM.route_prefix(pose()[:2], route, RM.STEP)
            head = sp[2] if last else math.atan2(hxy[1] - seg[-1][1], hxy[0] - seg[-1][0])
            follow_route(seg, '힌트 보러', (lambda: ROUTE[-1], head, ROAM_FAR))
            moved = True
            stop(); spin(0.3)
        rec['why'] = '멈춤 12번 넘음'
        return None, moved, 'steps'

    def roam_mark(dep, T):
        """ROAM-SEARCH-02 Q4: 이 장 깊이로 물품 없음 칸(E)·무언가 있는 칸(J) 표시 — 물품 판정 고리 .35~.90 안이고 가장 큰 미션 물품을
        그 칸에 세웠을 때 기울기 ±.8° 모두 화면 안인 칸만. 운반 중은 안 함(든 물품·손가락). Pi CPU: .5 s·5 cm·8° 넘을 때만."""
        chk = MEM[0].chk
        if chk is None or CHK_CYL[0] is None or CARRY[0] or S['info'] is None:
            return
        x, y, th = pose()
        t = time.monotonic(); lp = CHK_T[1]
        if t - CHK_T[0] < 0.5 or (lp is not None and math.hypot(x - lp[0], y - lp[1]) < 0.05
                                  and abs(math.remainder(th - lp[2], 2 * math.pi)) < math.radians(8)):
            return
        CHK_T[0] = t; CHK_T[1] = (x, y, th)
        try:
            drop = NS.finger_mask(dep, 4)
            P = NS.depth_to_odom(dep, S['info'].k, T, 4, drop=drop)
            if len(P) < 200:
                return
            chk.mark(P, NS.floor_heights(P), (x, y), T, S['info'].k, S['info'].width, S['info'].height, CHK_CYL[0])
            ROAM2['chk_calls'] += 1; ROAM2['chk_ms'] = round(ROAM2['chk_ms'] + (time.monotonic() - t) * 1000, 1)
        except Exception as e:   # noqa: BLE001  기록용 칸 — 실패하면 그 장만 빠짐(물품 없음 칸이 줄 뿐)
            print(f'[물품 없음 칸] 표시 실패 {e!r}', flush=True)

    def roam_seen_now(wait=1.0):
        """ROAM-SEARCH-02: 멈춘 자리 새 깊이 한 장을 본 바닥 지도·물품 없음 칸에 넣음(confirm 동안은 seen_add가 쉼) → 그 장 T 또는 None."""
        t0 = time.monotonic()
        last = stamp_s(S['depth'][-1]) if S['depth'] else None
        while time.monotonic() - t0 < wait:
            spin(0.05)
            if S['depth'] and S['info'] is not None and stamp_s(S['depth'][-1]) != last:
                d = S['depth'][-1]
                try:
                    T = cam_fix(tf_to_mat(buf.lookup_transform('odom', d.header.frame_id, Time(), timeout=Duration(seconds=0.2))))
                except Exception:   # noqa: BLE001
                    return None
                dep = img_array(d)
                SEEN_T[0] = 0.0
                seen_add(dep, T)
                CHK_T[0] = 0.0; CHK_T[1] = None
                roam_mark(dep, T)
                return T
        return None

    def roam_free(p):
        """ROAM-SEARCH-02: 본 바닥 지도에서 p 둘레 제자리 회전 원(ROT_R)이 모두 빈 칸인가."""
        kk = next(iter(SEEN[0]._cells(SEEN[0]._to_map([p]))))
        return SEEN[0].disc_free(kk, NS.ROT_R)

    def roam_explore(kind, dismissed, avoid):
        """ROAM-SEARCH-02 Q5·Q6: 힌트가 없을 때 경기장(설치도 외곽 −.10, 라이다와 .10 넘게 다른 쪽 띠 뺌) 안 아직 물품 없음 칸(E)·
        판정 칸(J)이 아닌 칸을 가장 많이 볼 본 바닥 자리(.25 격자, 회전 원 ROT_R)로 본 바닥 A*(Nav2 안 씀) STEP씩 감. 새 칸 GAIN_MIN 미만이면
        안 감. 실행마다 --roam-views 번까지. → 움직였나."""
        if MEM[0] is None or SEEN[0] is None or kind != 'item' or MEM[0].chk is None or MEM[0].arena is None or CHK_CYL[0] is None:
            return False
        if ROAM2['views'] >= a.roam_views:
            return False
        x, y, th = pose()
        rec = dict(n=ROAM2['views'] + 1, from_xy=[round(x, 3), round(y, 3)])
        try:
            X, Y = scan_xy(raw=True)
            c_, s_ = math.cos(th), math.sin(th)
            wall = np.stack([x + c_ * np.asarray(X) - s_ * np.asarray(Y), y + s_ * np.asarray(X) + c_ * np.asarray(Y)], 1)
        except Exception as e:   # noqa: BLE001  라이다 없으면 벽 가림·옆벽 확인 없이(설치도 그대로)
            wall = np.zeros((0, 2)); rec['scan'] = f'라이다 못 읽음 {e.__class__.__name__}'
        rec['sides'] = MEM[0].arena.side_check(wall)
        if VIEW_RING[0] is None:
            try:
                Tb = cam_fix(tf_to_mat(buf.lookup_transform('base_footprint', S['info'].header.frame_id, Time(), timeout=Duration(seconds=0.3))))
                VIEW_RING[0] = RM.view_ring(Tb, S['info'].k, S['info'].width, S['info'].height, *CHK_CYL[0]) or RM.RING
            except Exception:   # noqa: BLE001
                VIEW_RING[0] = RM.RING
        rec['ring'] = [round(v, 3) for v in VIEW_RING[0]]
        _, todo = RM.todo_cells(MEM[0].chk, MEM[0].arena)
        rec['todo'] = int(len(todo))
        sc = [q for q in RM.score_spots(RM.spot_candidates(MEM[0].arena, roam_free, (x, y)), todo, VIEW_RING[0], wall, (x, y))
              if q['gain'] >= RM.GAIN_MIN]
        best = None
        for q in sc[:RM.SPOT_PLAN_K]:
            route, ln = SEEN[0].plan((x, y), q['spot'], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R)
            if route is None:
                q['why'] = str(ln); continue
            q['len'] = round(float(ln), 3); q['score'] = round(q['gain'] / (float(ln) + 0.30), 1)
            if best is None or q['score'] > best['score']:
                best = q
        rec['cands'] = [dict(spot=[round(v, 3) for v in q['spot']], gain=q['gain'], len=q.get('len'), why=q.get('why')) for q in sc[:RM.SPOT_PLAN_K]]
        if best is None:
            rec['why'] = (f'새로 볼 칸 {RM.GAIN_MIN}개 넘는 본 바닥 자리 없음(안 본 칸 {len(todo)})' if not sc else '점수 높은 자리 모두 본 바닥 길 없음')
            ROAM2['explore'].append(rec)
            print(f'[보기 자리] {rec["why"]} → 옮기지 않음', flush=True)
            return False
        ROAM2['views'] += 1
        rec.update(spot=[round(v, 3) for v in best['spot']], gain=best['gain'], len=best['len'])
        print(f'[보기 자리] {ROAM2["views"]}/{a.roam_views}: ({best["spot"][0]:.2f},{best["spot"][1]:.2f})에서 안 본 칸 {best["gain"]}개 '
              f'(남은 {len(todo)}) → 본 바닥 길 {best["len"]:.2f} m를 {RM.STEP:.2f} m씩', flush=True)
        save_photo('roamview', kind, dict(spot=rec['spot'], gain=best['gain'], todo=len(todo)))
        moved = False
        for _ in range(20):
            here = pose()[:2]
            if math.dist(here, best['spot']) <= 0.06:
                break
            route, ln = SEEN[0].plan(here, best['spot'], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R)
            if route is None:
                rec['why_mid'] = str(ln)
                print(f'[보기 자리] 가는 길 끊김({ln}) → 지금 자리에서 돎', flush=True)
                break
            seg, _last = RM.route_prefix(here, route, RM.STEP)
            p0 = seg[-2] if len(seg) > 1 else here
            follow_route(seg, '보기 자리로', (lambda: ROUTE[-1], math.atan2(seg[-1][1] - p0[1], seg[-1][0] - p0[0]), ROAM_FAR))
            moved = True
            stop(); spin(0.3)
            roam_seen_now()
        rec['arrived'] = [round(v, 3) for v in pose()[:2]]
        ROAM2['explore'].append(rec)
        return moved

    def gather(kind, n=10, timeout=8.0, done=None):
        """정지 상태 n장. 그동안 새 정합(LO)·본 바닥 깊이 넣기는 쉼(12-10 사용자: Pi가 바빠 8 s에 5장만 처리) — 멈춰 있어 놓치는 것 없음."""
        out, last, t0 = [], None, time.monotonic()
        GATHER_C[0] = []   # YOLO-LINK-01: out과 같은 순서의 컬러 메시지
        prev = LO['pause']
        LO['pause'] = True; GATHER[0] = True
        try:
            while len(out) < n and time.monotonic() - t0 < timeout:
                spin(0.05); check()
                r = with_limits(kind, lambda: one_frame(last))
                if r:
                    out.append(r[0]); last = r[1]; GATHER_C[0].append(LAST_C[0])
                    if done is not None and done(out):   # CONFIRM-EARLY-01: 판정이 이미 정해짐(같은 자리 수는 장이 늘어도 줄지 않음)
                        break
        finally:
            LO['pause'] = prev; GATHER[0] = False
        return out

    def yolo_confirm(hits, colors):
        """YOLO-LINK-01: 후보를 본 장(hits) 가운데 처음·가운데·끝 3장의 컬러(같은 stamp)를 PC에 물음 → (통과?, 이유). 응답 없음·불일치는 뺌."""
        idx = [i for i, h in enumerate(hits) if h is not None and i < len(colors) and colors[i] is not None]
        sel = [idx[j] for j in YC.pick_frames(len(idx))]
        rec = YOLO[0].check([(colors[i], hits[i]['roi']) for i in sel], a.item)
        jpegs = rec.pop('_jpeg', [])
        rec.update(t=round(mono(), 2), frames=sel, cand_xy=[round(v, 3) for v in hits[idx[0]]['xy']] if idx else None)
        RUNLOG.append(dict(yolo=rec))
        print(f"[YOLO] {len(sel)}장 → {'통과' if rec['ok'] else '뺌'}: {rec['why']} (기다림 {rec.get('wait_ms')} ms)", flush=True)
        if jpegs and not a.no_photo:   # 사진 로그: 보낸 바로 그 장(나중 장 아님)
            try:
                d = photo_dir(); who = ITEM_SHORT.get(a.item, 'item'); base = f'{who}yolo_{time.strftime("%y%m%d%H%M%S")}'
                k0 = 1; b0 = base
                while os.path.exists(os.path.join(d, base + '.json')):
                    k0 += 1; base = f'{b0}_{k0}'
                for k, jb in enumerate(jpegs):
                    with open(os.path.join(d, f'{base}_{k}.jpg'), 'wb') as fh:
                        fh.write(jb)
                with open(os.path.join(d, base + '.json'), 'w', encoding='utf-8') as fh:
                    json.dump(dict(tag='yolo', kind='item', item=a.item, run=RUN_ID[0], yolo=rec), fh, ensure_ascii=False)
            except Exception as e:   # noqa: BLE001  기록 실패는 동작에 영향 없음
                print(f'[YOLO] 사진 저장 실패 {e}', flush=True)
        return rec['ok'], rec['why']

    def confirm(kind, near=None, near_r=0.10, allow_grip_zone=False, avoid=None):
        """정지 10장 → 같은 자리(±3 cm)에 a.confirm_need장 이상 보이는 후보 → pick()이 쓰는 res 형식, 아니면 None.
        near가 있으면 그 점 near_r 안의 후보만. allow_grip_zone이면 '그리퍼 자리'로만 빠진 후보도 near 8 cm 안이면 씀.
        avoid=(xy, r)이면 그 원 안 후보는 뺌(--bin: 물품 찾기에서 수거함 자리)."""
        def score(fr):   # CONFIRM-EARLY-01: 아래 판정과 gather 조기 종료가 같은 계산을 씀
            per = []
            for f in fr:
                cs = list(f.get('candidates') or [])
                if avoid is not None:
                    cs = [c for c in cs if math.dist(c['xy'], avoid[0]) >= avoid[1]]
                if allow_grip_zone and near is not None:   # 12-10 14:31: 다시 재기(link1 앞 .42 ≈ 차체 중심 .33)는 R_MIN .35 안이라 '거리'로도 빠짐 → 가까워서 빠진 것만 같이 받음
                    cs += [c for c in f.get('rejected', []) if c.get('why') and set(c['why']) <= {'그리퍼 자리', '거리'}
                           and ('거리' not in c['why'] or c.get('dist', 9) < OAR.R_MIN) and math.dist(c['xy'], near) < 0.08]
                if near is not None:
                    cs = [c for c in cs if math.dist(c['xy'], near) < near_r]
                per.append(cs)
            best = None
            for cs in per:
                for c in cs:
                    hits = [next((q for q in cs2 if math.dist(q['xy'], c['xy']) < 0.03), None) for cs2 in per]
                    k = sum(h is not None for h in hits)
                    key = (k, -c.get('dist', 9))
                    if best is None or key > best[0]:
                        best = (key, hits)
            return best
        early = kind == 'item' and not allow_grip_zone   # CONFIRM-EARLY-01: 물품 찾기 확인만(다시 재기·수거함은 10장 그대로)
        fr = gather(kind, done=(lambda out: (lambda b: b is not None and b[0][0] >= a.confirm_need)(score(out))) if early else None)
        best = score(fr)
        row = dict(confirm=kind, same_spot=best[0][0] if best else 0, frames=len(fr), need=a.confirm_need,
                   near=None if near is None else [round(near[0], 3), round(near[1], 3)], grip_zone=allow_grip_zone, early=early)
        if best is None or best[0][0] < a.confirm_need:   # 12-10 16시: 실패 원인을 알 수 있게 장마다 후보·빠진 후보(자리·사유·거리)
            row['detail'] = [dict(c=[[round(c['xy'][0], 3), round(c['xy'][1], 3)] for c in (f.get('candidates') or [])][:4],
                                  r=[[round(c['xy'][0], 3), round(c['xy'][1], 3), c.get('why'), round(c.get('dist', -1), 3)]
                                     for c in (f.get('rejected') or []) if c.get('xy') is not None][:4]) for f in fr]
        RUNLOG.append(row)
        if best is None or best[0][0] < a.confirm_need:
            return None, f'10장 중 같은 자리 {best[0][0] if best else 0}장(필요 {a.confirm_need})', fr
        res = [dict(ok=True, candidates=[h], cam_xy=f['cam_xy']) for h, f in zip(best[1], fr) if h is not None]
        if YOLO[0] is not None and kind == 'item' and not allow_grip_zone:   # YOLO-LINK-01: 찾기 확인만(다시 재기·운반·수거함 아님), 바퀴는 멈춘 채
            ok_y, why_y = yolo_confirm(best[1], list(GATHER_C[0]))
            if not ok_y:
                return None, why_y, fr
            return res, f'{best[0][0]}/{len(fr)}장, {why_y}', fr
        return res, f'{best[0][0]}/{len(fr)}장', fr

    def tag_survey():
        """TAG-SURVEY-01. → 종료 코드(0 끝, 2 시작 거부). 회전이 막혀도 본 것까지 기억하고 0(힌트라)."""
        if MEM[0] is None:
            print('--tag-survey는 --mem(기억 표)이 있어야 함 → 안 함'); return 2
        cur, _ = logical_now()
        look_q = list(FRONT_Q[:3]) + [FRONT_Q[3] + BIN_LOOK_DJ4]
        off_front = max(abs(c - f) for c, f in zip(cur, FRONT_Q))
        off_look = max(abs(c - f) for c, f in zip(cur, look_q))
        if off_front > FRONT_TOL and off_look > FRONT_TOL:
            print(f'팔이 정면도 보기 자세도 아님(정면 차이 {off_front:.3f}, 보기 차이 {off_look:.3f} rad) → 팔 안 움직임', flush=True)
            return 2
        if off_front <= FRONT_TOL:
            arm_to(look_q, 3.0, '수거함 보기 자세(태그 조사)', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False
        seen = {}

        def look_now(dir_deg):
            t0, last, n = mono(), None, 0
            while mono() - t0 < TS_LOOK_S:
                spin(0.05); check()
                r = with_limits('bin', lambda: one_frame(last))
                if not r:
                    continue
                f, last = r; n += 1
                for tg in f.get('tags') or []:
                    MEM[0].add_tag(tg['id'], tg['xy'], round(mono(), 1), face=tg.get('face'))
                    seen.setdefault(int(tg['id']), []).append(dir_deg)
            return n
        turned, blocked, frames = 0.0, None, []
        frames.append(look_now(0.0))
        for d in (-TS_TURN, 2 * TS_TURN):
            try:
                turned += rotate(d)
            except Blocked as e:
                blocked = str(e); print(f'[태그 조사] 회전 막힘({e}) → 본 데까지만 기억', flush=True); break
            frames.append(look_now(round(turned, 1)))
        if abs(turned) > 2.0:
            try:
                rotate(-turned)
            except Blocked as e:
                blocked = (blocked or '') + f' / 되돌림 막힘: {e}'
                print(f'[태그 조사] 처음 방향으로 되돌아 돌기 막힘({e}) — 지금 방향 그대로 끝', flush=True)
        inf, why_i = RM.infer_bin_tag(MEM[0].tags, MEM[0].arena)
        tags_now = {k: [round(v['xy'][0], 3), round(v['xy'][1], 3)] for k, v in sorted(MEM[0].tags.items())}
        RUNLOG.append(dict(tag_survey=dict(seen_dirs={str(k): v[:3] for k, v in seen.items()}, frames=frames, blocked=blocked, tags=tags_now,
                                           infer=None if inf is None else dict(id=inf['id'], xy=[round(inf['xy'][0], 3), round(inf['xy'][1], 3)], kind='inferred'),
                                           infer_why=why_i)))
        save_photo('tagsurvey', 'bin', dict(tags=tags_now, infer_why=why_i))
        print(f'[태그 조사] 이번에 본 태그 {sorted(seen)} · 기억 표 태그 {tags_now}', flush=True)
        if inf is not None:
            print(f'[태그 조사] 추론: 태그 {inf["id"]} 자리 ({inf["xy"][0]:.2f},{inf["xy"][1]:.2f}) — {why_i}', flush=True)
        else:
            print(f'[태그 조사] 추론 없음: {why_i}', flush=True)
        arm_to(list(FRONT_Q), 3.0, '정면 자세로(태그 조사 끝)', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False
        return 0

    def bin_view_ok(here, xy, face):
        """BIN-FACE-01: 지금 자리에서 그 수거함 태그가 보일 만한가(앞면 ±35° 안·BIN_LIM 거리 안). 앞면 모르면 거리만."""
        d = math.dist(here, xy)
        if not (BIN_LIM['R_MIN'] <= d <= BIN_LIM['R_MAX']):
            return False
        if face is None:
            return True
        v = ((here[0] - xy[0]) / max(d, 1e-6), (here[1] - xy[1]) / max(d, 1e-6))
        return v[0] * face[0] + v[1] * face[1] >= math.cos(math.radians(max(abs(x) for x in RM.FACE_ANGLES)))

    def bin_tag_go(only_bad=False):
        """BIN-TAG-GO-01 + BIN-FACE-01: 받을 태그(본 것 먼저, 없으면 추론 — 후보 둘이면 가까운 곳부터) 앞면 쪽 BIN_GO_D 자리까지
        본 바닥 길로 가서 태그 쪽으로 섬. only_bad: 지금 자리에서 이미 보일 만하면(bin_view_ok) 안 감. → 움직였나."""
        if MEM[0] is None or SEEN[0] is None:
            return False
        here = pose()[:2]
        for k in sorted(BIN_ACCEPT[0]):
            xy0, src_t, why_t = MEM[0].bin_tag_xy(k)
            alts = [xy0] if xy0 is not None else MEM[0].bin_tag_alts(k)
            face = MEM[0].bin_tag_face(k)
            if xy0 is None and alts:
                src_t, why_t = '추론 후보', f'{why_t} — 후보 {len(alts)}곳'
            rec0 = dict(tag=k, src=src_t, why=why_t, kind='inferred' if src_t != '본' else 'seen',   # Lv3 조건 3
                        face=None if face is None else [round(v, 3) for v in face])
            if not alts:
                RUNLOG.append(dict(bin_tag_go=rec0)); continue
            alts = sorted(alts, key=lambda p: math.dist(here, p))
            if only_bad and xy0 is not None and bin_view_ok(here, xy0, face):
                RUNLOG.append(dict(bin_tag_go=dict(rec0, xy=[round(v, 3) for v in xy0], skip='지금 자리에서 앞면이 보일 만함'))); return False
            for xy in alts:
                if moved_to_tag(k, xy, face, src_t, rec0, here):
                    return True
        return False

    def moved_to_tag(k, xy, face, src_t, rec0, here):
        """bin_tag_go 한 후보: 앞면 쪽 설 자리(face_spots) 중 길 있는 첫 곳으로 가서 그쪽으로 섬 → 움직였나."""
        if True:
            rec = dict(rec0)
            rec.update(xy=[round(v, 3) for v in xy], d=round(math.dist(here, xy), 3))
            route, ln, sp, whys = None, None, None, []
            for cand in RM.face_spots(here, xy, face, BIN_GO_D):
                route, ln = SEEN[0].plan(here, cand[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=cand[2])
                if route is not None:
                    sp = cand; break
                whys.append(str(ln))
            rec.update(found=route is not None, spot=None if sp is None else [round(v, 3) for v in sp],
                       len=None if route is None else round(float(ln), 3), why_none=None if route is not None else '; '.join(sorted(set(whys)))[:200])
            RUNLOG.append(dict(bin_tag_go=rec))
            if route is None:
                print(f'[기억] 수거함 태그 {k} 자리({src_t}) {"앞면" if face is not None else ""} 쪽 설 자리까지 본 바닥 길 없음 → 지금처럼 다른 방향으로 옮겨 찾음', flush=True)
                return False
            print(f'[기억] 수거함 태그 {k} 자리 ({xy[0]:.2f},{xy[1]:.2f})({src_t}) {"앞면(입구) 쪽" if face is not None else "앞면 모름 — 직선 쪽"} '
                  f'{math.dist(sp[:2], xy):.2f} m 자리까지 본 바닥 길 {float(ln):.2f} m로 가서 다시 찾음(태그는 수거함 안 뒷벽이라 입구 쪽에서만 보임)', flush=True)
            follow_route(route, '수거함 태그 쪽', (lambda: ROUTE[-1], sp[2], FAR))
            x, y, yaw = pose()
            turn = math.degrees(math.remainder(math.atan2(xy[1] - y, xy[0] - x) - yaw, 2 * math.pi))
            if abs(turn) > 5:
                try:
                    rotate(turn)
                except Blocked as e:
                    print(f'[기억] 태그 쪽으로 서기 막힘({e}) → 이 자리에서 돌며 찾음', flush=True)
            return True

    def roam_tag_turn():
        """ROAM-SEARCH-01 (a): 이 물품 수거함 태그(BIN_ACCEPT)를 기억하면 그쪽으로 먼저 서서 돎. 회전 전 검사로 거부되면 돌지 않고
        평소처럼 찾음(힌트라 실패해도 실행은 그대로). 찾기 결과는 기억과 비교하지 않고 새로 본 값만 씀(Q1)."""
        if MEM[0] is None:
            return
        want = [(k,) + MEM[0].bin_tag_xy(k) for k in sorted(BIN_ACCEPT[0])]   # BIN-TAG-INFER-01: 본 것 먼저, 없으면 추론
        want = [w for w in want if w[1] is not None]
        if not want:
            return
        k, txy, src_t, why_t = want[0]
        x, y, yaw = pose()
        turn = math.degrees(math.remainder(math.atan2(txy[1] - y, txy[0] - x) - yaw, 2 * math.pi))
        ROAM['tag_turn'] = dict(tag=k, xy=[round(v, 3) for v in txy], turn_deg=round(turn, 1), src=src_t, why=why_t, kind='inferred' if src_t == '추론' else 'seen')
        if abs(turn) <= 10:
            return
        print(f'[기억] 수거함 태그 {k} 자리 ({txy[0]:.2f},{txy[1]:.2f})({src_t}: {why_t}) → 그쪽으로 {turn:+.0f}° 먼저 돎', flush=True)
        try:
            rotate(turn)
            ROAM['tag_turn']['done'] = True
        except Blocked as e:
            ROAM['tag_turn']['done'] = False; ROAM['tag_turn']['why'] = str(e)
            print(f'[기억] 태그 쪽 회전 전 거부({e}) → 평소처럼 찾음', flush=True)

    def find_bin_with_look():
        """12-10 BIN-LOOK-V1(Lv3 V2): 정면 자세에서만 j4를 −.20 들어(수거함 보기 자세) 수거함을 찾고, 찾았든 못 찾았든 정면으로 돌아옴.
        -> (bres 또는 None, 거부 코드 또는 None). 정면이 아니면 팔을 안 움직이고 (None, 2). 찾는 중 Abort면 팔은 보기 자세 그대로(정지)."""
        cur, _ = logical_now()
        look_q = list(FRONT_Q[:3]) + [FRONT_Q[3] + BIN_LOOK_DJ4]
        off_front = max(abs(c - f) for c, f in zip(cur, FRONT_Q))
        off_look = max(abs(c - f) for c, f in zip(cur, look_q))
        if off_front > FRONT_TOL and off_look > FRONT_TOL:
            print(f'팔이 정면도 보기 자세도 아님(정면 차이 {off_front:.3f}, 보기 차이 {off_look:.3f} rad > {FRONT_TOL}) → 수거함 보기 자세로 안 감(정면·보기에서만 FCL 확인됨)', flush=True)
            RUNLOG.append(dict(bin_look_refused=dict(present=[round(v, 4) for v in cur], off_front=round(off_front, 4), off_look=round(off_look, 4))))
            return None, 2
        if off_front <= FRONT_TOL:
            arm_to(look_q, 3.0, '수거함 보기 자세(정면에서 j4 −0.20)', tol=0.10)
        else:   # 12-10 14:1x 실물: 앞 실행이 수거함 찾기 중 정지해 팔이 보기 자세에 남음 → 그대로 시작(launch를 끄면 팔 토크 OFF라 정면 복귀 도구 없음)
            print(f'이미 수거함 보기 자세(차이 {off_look:.3f} rad) → 팔 안 움직이고 찾기 시작', flush=True)
        ARM0[0] = arm(); ARM_FREE[0] = False       # 보기 자세에서 다시 '팔 안 움직였나' 감시
        RUNLOG.append(dict(bin_look=dict(q=[round(v, 4) for v in look_q], present=[round(v, 4) for v in logical_now()[0]])))
        save_photo('binlook', 'bin', dict(q=[round(v, 4) for v in look_q]))   # 12-10 사용자: 보기 자세에서 처음 본 장면
        bres = search('bin') if a.step_search else search_cont('bin')
        arm_to(list(FRONT_Q), 3.0, '정면 자세로(수거함 찾기 끝)', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False
        return bres, None

    def boot_id():
        try:
            return open('/proc/sys/kernel/random/boot_id').read().strip()
        except OSError:
            return None

    def abort_pose_save():
        """ROT-BLOCK-02 D3(12-13 8회차 211010: '3/물품 위' 968 mA 정지 → 팔 반쯤 뻗은 채 → --home 거부·대화 명령 없음 → 아무것도 못 함).
        grasp_tail 닫기 전(빈손) 정지면 {부팅, run, q0, 보낸 팔 목표들, 멈춘 자세}를 ABORT_POSE_FILE에. 닫은 뒤 정지는 안 남김."""
        h = ARM_HIST[0]
        if h is None:
            return
        try:
            cur, g = logical_now()
            rec = dict(boot=boot_id(), run=RUN_ID[0], t=time.strftime('%Y-%m-%dT%H:%M:%S'), q0=h['q0'], goals=h['goals'],
                       q_hold=[round(float(v), 4) for v in cur], grip=None if g is None else round(float(g), 4))
            fn = os.path.expanduser(ABORT_POSE_FILE)
            os.makedirs(os.path.dirname(fn), exist_ok=True)
            open(fn, 'w').write(json.dumps(rec, ensure_ascii=False))
            RUNLOG.append(dict(abort_pose=rec))
            print(f'[팔] 빈손 접근 중 정지 → 지나온 팔 목표 {len(h["goals"])}개 기록({fn}). "--home"(대화: "팔 정면으로")이 이 길을 거꾸로 되짚어 정면으로', flush=True)
        except Exception as e:   # noqa: BLE001 — 기록만
            RUNLOG.append(dict(abort_pose_err=repr(e)))

    def retrace_plan(cur, g, rec):
        """ROT-BLOCK-02 D3: abort_pose 기록 → ([(이름, 관절)…], None) 또는 (None, 이유). 같은 부팅·그리퍼 열림(≥ GRIP_OPEN_SEEN)·
        지금 자세가 멈춘 자세에서 HOME_TOL 안일 때만. 경로 = 도착한 팔 목표들을 거꾸로 → q0 → (q0가 정면이 아니면) 정면.
        마지막 목표는 가던 중이라 안 감(멈춘 자세는 그 목표와 앞 목표 사이 관절 직선 위 → 앞 목표로 되돌아가면 같은 선을 거꾸로)."""
        if rec is None:
            return None, '빈손 정지 기록(abort_pose.json) 없음'
        if rec.get('retrace_failed'):   # Lv3 Q2 ②: 되짚기 중 정지면 다시 시도 안 함
            return None, f'앞 되짚기가 정지로 끝남({rec["retrace_failed"].get("step")}) — 다시 시도 안 함, 사람 확인 뒤 보고'
        if rec.get('boot') != boot_id():
            return None, '빈손 정지 기록이 이번 부팅 것이 아님'
        if g is None or g < GRIP_OPEN_SEEN:
            return None, f'그리퍼가 열려 있지 않음({g})'
        dq = max(abs(c - v) for c, v in zip(cur, rec['q_hold']))
        if dq > HOME_TOL:
            return None, f'지금 팔이 멈춘 자세와 {dq:.3f} rad 다름(> {HOME_TOL})'
        goals = rec.get('goals') or []
        steps = [(f'{gl["label"]} 자리로 되짚기', list(gl['q'])) for gl in reversed(goals[:-1])]
        steps.append(('집기 전 시작 자세', list(rec['q0'])))
        if max(abs(c - f) for c, f in zip(rec['q0'], FRONT_Q)) > FRONT_TOL:
            steps.append(('정면', list(FRONT_Q)))
        return steps, None

    def arm_home():
        """12-10 run 145305: 운반 중 정지(Abort)로 팔이 운반 자세에 남으면 다음 실행이 시작 거부(정면만). 팔만 정면으로(정상 실행의
        '시작 자세 복귀'와 같은 동작). 운반·들기 자세에서 HOME_TOL 안이 아니면 안 움직임.
        ROT-BLOCK-02 D3: 아니면 빈손 집기 접근 중 정지 기록(abort_pose)으로 지나온 팔 목표를 거꾸로 되짚음. --home-need-open이면 그리퍼 열림일 때만."""
        cur, g = logical_now()
        if max(abs(c - f) for c, f in zip(cur, FRONT_Q)) <= FRONT_TOL:
            print('이미 정면 자세 → 안 움직임', flush=True); return 0
        if getattr(a, 'home_need_open', False) and (g is None or g < GRIP_OPEN_SEEN):
            print(f'그리퍼가 열려 있지 않음(관절 {g}) → 물품을 든 채일 수 있어 팔 안 움직임(대화 명령은 빈손일 때만)', flush=True); return 2
        k, steps = home_plan(cur)
        if k is None:
            fn = os.path.expanduser(ABORT_POSE_FILE)
            try:
                arec = json.loads(open(fn).read())
            except (OSError, ValueError):
                arec = None
            rsteps, why_r = retrace_plan(cur, g, arec)
            RUNLOG.append(dict(home_retrace=dict(steps=None if rsteps is None else [n for n, _ in rsteps], why=why_r, run=(arec or {}).get('run'))))
            if rsteps is not None:
                print(f'빈손 집기 접근 중 정지(run {arec.get("run")}) 자세 → 지나온 팔 목표를 거꾸로: ' + ' → '.join(n for n, _ in rsteps)
                      + '. 바퀴 0. 팔 아래 받칠 준비, 이상하면 Ctrl+C', flush=True)
                done_steps = []
                for n, q in rsteps:
                    lab = f'{n}(--home)'
                    try:
                        arm_to(q, 3.0, lab, tol=0.10)
                    except Abort as e:   # Lv3 Q2 ②: 900 mA 등 정지 → arm_to가 그 자리 hold, 다시 시도 안 함(기록에 표시)
                        arec['retrace_failed'] = dict(step=n, why=str(e), t=time.strftime('%Y-%m-%dT%H:%M:%S'))
                        try:
                            open(fn, 'w').write(json.dumps(arec, ensure_ascii=False))
                        except OSError:
                            pass
                        RUNLOG.append(dict(home_retrace_step=dict(step=n, abort=str(e), done=done_steps)))
                        print(f'[팔] 되짚기 "{n}" 중 정지({e}) → 그 자리 유지. 다시 시도 안 함(같은 기록으로 --home 안 됨) — 사람이 확인하고 보고', flush=True)
                        raise
                    last = RUNLOG[-1] if RUNLOG else {}
                    pk = last.get('peak_ma') if last.get('arm') == lab else None   # Lv3 Q2 ③: 단계별 최대 전류(arm_to 기록)
                    done_steps.append(dict(step=n, peak_ma=pk))
                    RUNLOG.append(dict(home_retrace_step=dict(step=n, peak_ma=pk)))
                    print(f'    되짚기 "{n}" 끝: 최대 전류 {pk} mA', flush=True)
                try:
                    os.remove(fn)   # 다 돌아왔으면 기록 지움(다음 정지 때 새로 씀)
                except OSError:
                    pass
                return 0
            near = {n: round(max(abs(c - v) for c, v in zip(cur, q)), 3) for n, q in HOME_FROM.items()}
            print(f'팔이 운반·들기 자세가 아님({near} > {HOME_TOL}), 빈손 되짚기도 못 함({why_r}) → 안 움직임', flush=True); return 2
        print(f'{k} 자세(그리퍼 {g}) → 팔만 ' + ' → '.join(n for n, _ in steps) + '. 바퀴 0. 팔 아래 받칠 준비, 이상하면 Ctrl+C', flush=True)
        for n, q in steps:
            arm_to(q, 2.5 if n == '들기' else 3.3, f'{n} 자세로(--home)', tol=0.10)
        return 0

    def bin_probe(secs):
        """12-10 BIN-TAG 거리 시험(사용자 요청): 바퀴 명령 없음. 정면 → 보기 자세(find_bin_with_look과 같은 팔 동작) → secs 동안
        태그 출력 → 정면. 정면이 아니면 팔을 안 움직이고 2."""
        cur, _ = logical_now()
        look_q = list(FRONT_Q[:3]) + [FRONT_Q[3] + BIN_LOOK_DJ4]
        off_front = max(abs(c - f) for c, f in zip(cur, FRONT_Q))
        off_look = max(abs(c - f) for c, f in zip(cur, look_q))
        if off_front > FRONT_TOL and off_look > FRONT_TOL:
            print(f'팔이 정면도 보기 자세도 아님(정면 차이 {off_front:.3f}, 보기 차이 {off_look:.3f} rad > {FRONT_TOL}) → 팔 안 움직임', flush=True)
            return 2
        if off_front <= FRONT_TOL:
            arm_to(look_q, 3.0, '수거함 보기 자세(태그 거리 시험, 바퀴 정지)', tol=0.10)
        else:   # 12-10 14:1x 실물: 수거함 찾기 중 정지(Abort)로 팔이 보기 자세에 남음 → 그 자리에서 시험(팔 안 움직임)
            print(f'이미 수거함 보기 자세(차이 {off_look:.3f} rad) → 팔 안 움직이고 태그 시험', flush=True)
        ARM0[0] = arm(); ARM_FREE[0] = False
        save_photo('probe', 'bin', dict(q=[round(v, 4) for v in look_q], secs=secs))
        t0, last, n_f, n_t, best = time.monotonic(), None, 0, 0, None
        BIN_CUT[0] = True
        try:
            while time.monotonic() - t0 < secs:
                spin(0.05); check()
                r = one_frame(last)
                if not r:
                    continue
                f, last = r; n_f += 1
                x, y, yaw = pose()
                for t in f['candidates']:
                    dx, dy = t['tag_xy'][0] - x, t['tag_xy'][1] - y
                    fx_ = math.cos(yaw) * dx + math.sin(yaw) * dy
                    bump = round(fx_ - FOOT[1], 3)
                    n_t += 1; best = t
                    if n_t % 5 == 1:
                        print(f'[태그] {time.monotonic() - t0:4.1f}s 번호 {t["tag_id"]} 한 변 {t["side_px"]} px 깊이 {t["depth"]} m '
                              f'범퍼~태그 약 {bump} m 태그 높이 {t["tag_z"]} m', flush=True)
                if n_f % 15 == 0 and not f['candidates']:
                    print(f'[태그] {time.monotonic() - t0:4.1f}s 안 보임(본 장 {n_f})', flush=True)
        finally:
            BIN_CUT[0] = False
        print(f'[태그 시험] {secs:.0f}s 동안 본 장 {n_f}, 태그 잡힌 장 {n_t}({(n_t / max(1, n_f)) * 100:.0f}%)', flush=True)
        RUNLOG.append(dict(bin_probe=dict(secs=secs, frames=n_f, tag_frames=n_t, last=None if best is None else
                                          dict(id=best['tag_id'], side_px=best['side_px'], depth=best['depth']))))
        save_photo('probeend', 'bin', dict(frames=n_f, tag_frames=n_t))
        arm_to(list(FRONT_Q), 3.0, '정면 자세로(태그 시험 끝)', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False
        return 0

    def cut_suspect(f, dismissed, avoid):
        """12-10 밤 사용자: '잘려 보여도 알아채야 의미 있다' — 화면 '위' 가장자리에만 걸려 빠진 물품 크기 덩어리(멀어서 윗부분이 잘림).
        왼·오른 가장자리는 회전하면 들어오고, 아래는 그리퍼 쪽이라 뺀다. 너비·거리는 그대로 보고, 높이는 잘려서 낮게 재지는 것만 봐준다
        (꼭대기가 TOP_MAX를 넘는 큰 것은 뺀다). with_limits(kind) 안에서 부른다."""
        W, H = S['info'].width, S['info'].height
        out = []
        for c in f.get('rejected') or []:
            w = set(c.get('why') or [])
            far = '거리' in w and OAR.R_MAX < c.get('dist', 9) <= ITEM_R_FAR   # FAR-LOOK-01: 멀어서 빠진 것
            edge = '화면 가장자리에 걸림' in w
            if not (edge or far):
                continue
            if not w <= ({'화면 가장자리에 걸림', '높이'} | ({'거리'} if far else set())):
                continue
            if far and not edge and '높이' in w:   # 다 보이는데 높이가 안 맞는 먼 덩어리는 물품 아님(잘려야만 높이를 봐줌)
                continue
            x, y, cw, ch = c['roi']      # find_roi가 PAD(8 px)만큼 넓힌 상자: 0·W·H에 닿은 변이 걸린 변
            if edge and not (y == 0 and x > 0 and x + cw < W and y + ch < H):
                continue
            r_hi = ITEM_R_FAR if far else OAR.R_MAX
            if not (OAR.WIDTH_MIN <= c['width'] <= OAR.WIDTH_MAX and OAR.R_MIN <= c['dist'] <= r_hi and c['top'] <= OAR.TOP_MAX):
                continue
            c = dict(c, far=far)
            if any(math.dist(c['xy'], q) <= 0.08 for q in dismissed) or (avoid is not None and math.dist(c['xy'], avoid[0]) < avoid[1]):
                continue
            out.append(c)
        return min(out, key=lambda c: c['dist']) if out else None

    def cut_look(kind, c0, avoid, turned_deg):
        """잘린 의심: 바퀴 멈춘 채 카메라만 보기 자세(정면에서 j4 −.20, 수거함 찾기에 쓰는 FCL 검증 자세)로 들어 10장 확인 → 정면 복귀."""
        far = bool(c0.get('far'))   # FAR-LOOK-01
        t_cl = mono()               # FAR-LOOK-01 Lv3: 의심마다 든 시간(dt_s, 첫 실물 보고)
        what = f'먼 덩어리(.90~{ITEM_R_FAR:.2f} m)' if far else '화면 위에 잘린 덩어리'
        print(f'[{kind} {"먼" if far else "잘린"} 의심] {turned_deg:.0f}°에서 {what}(폭 {c0.get("width")} 거리 {c0.get("dist")} 잰 꼭대기 {c0.get("top")}) '
              f'→ 멈춰 카메라를 들어 확인', flush=True)
        save_photo('suspectfar' if far else 'suspectcut', kind, dict(candidate=c0, turned_deg=round(turned_deg, 1)))
        look_q = list(FRONT_Q[:3]) + [FRONT_Q[3] + BIN_LOOK_DJ4]
        arm_to(look_q, 3.0, '잘린 의심 확인: 보기 자세(정면에서 j4 −0.20)', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False
        r_saved = OAR.R_MAX
        try:
            if far:
                OAR.R_MAX = ITEM_R_FAR   # FAR-LOOK-01: 보기 자세 확인 동안만(그 자리 near .10 안 후보만 봄)
            res, why, _ = confirm(kind, near=c0['xy'], near_r=0.10, avoid=avoid)
            if res:
                save_photo('found', kind, dict(why=why, target=target_of(res), via='far_look' if far else 'cut_look'))
        finally:
            OAR.R_MAX = r_saved
            arm_to(list(FRONT_Q), 3.0, '정면 자세로(잘린 의심 확인 끝)', tol=0.10)
            ARM0[0] = arm(); ARM_FREE[0] = False
        RUNLOG.append(dict(cut_look=kind, turned_deg=round(turned_deg, 1), candidate=dict(xy=[round(v, 3) for v in c0['xy']], dist=c0.get('dist'),
                           top=c0.get('top'), width=c0.get('width')), confirmed=bool(res), why=why, far=far, dt_s=round(mono() - t_cl, 1)))
        return res, why

    LOWLOOK = dict(on=False, saved=None)

    def lowlook_on(why):
        """LOWLOOK-01: 정면 → j4 +LOWLOOK_DJ4(FCL 계산 자세), 찾기 거리 한계 LOWLOOK_R."""
        q = list(FRONT_Q[:3]) + [FRONT_Q[3] + LOWLOOK_DJ4]
        arm_to(q, 3.0, f'낮은 보기 자세(정면에서 j4 +{LOWLOOK_DJ4:.2f}, {why})', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False
        LOWLOOK['saved'] = (OAR.R_MIN, OAR.R_MAX)
        OAR.R_MIN, OAR.R_MAX = LOWLOOK_R
        LOWLOOK['on'] = True
        RUNLOG.append(dict(lowlook=dict(on=True, why=why, q=[round(v, 4) for v in q], r=list(LOWLOOK_R))))

    def lowlook_off():
        if not LOWLOOK['on']:
            return
        OAR.R_MIN, OAR.R_MAX = LOWLOOK['saved']
        LOWLOOK['on'] = False
        arm_to(list(FRONT_Q), 3.0, '정면 자세로(낮은 보기 끝)', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False

    def search_block(SR, remain_deg, done, g2, at2, pt):
        """찾기 회전 막힘(12-13 7회차 사용자 "a~d 모두": 콜라 찾기 +60°에서 남은 회전 +273° 지점이 기억 칸(누운 페트)에 닿아 무한 대기).
        회전 검사는 남은 회전 전체를 미리 봄 → 막혔다고 바로 못 도는 게 아님.
        ① SEARCH-REV-01 앞으로: 같은 검사(sweep_reach = 라이다 + 기억 칸)로 이 방향 막히기 전까지 SEARCH_REV_MIN_DEG 이상 돌 수 있으면 거기까지만 돎
           (그 끝에서 search_leg_end가 반대로 돎).
        ② SEARCH-REV-01 반대로: 앞으로 못 가면 바로 반대로(search_reverse) — 새로 볼 각이 SEARCH_REV_MIN_DEG 이상일 때.
        ③ SETASIDE-ROT-01: 양쪽 다 막히면 막은 점이 기억 칸·기억 물품일 때 set_aside(집어 옆에 내려놓기) 한 번, 치웠으면 그 자리에서 한 바퀴 새로.
        ④ 아니면 False → 지금처럼 rot_wait(3 s 뒤 물러서기·앞으로 가기, 무한 대기)."""
        d = SR['tr'].done()
        if SR.get('reach_leg'):   # ROT-BLOCK-02 D1: reach로 정한 다리 중간에 막힘(도는 동안 기억 칸이 자람) → 남은 다리를 다시 재서 줄이고 계속,
            left_deg = math.degrees(SR['goal'] - d) * SR['dir']   # 못 줄이면 여기서 다리 끝(search_leg_end가 반대로·남은 각·기다림)
            r2 = sweep_reach(SR['dir'] * max(0.0, left_deg), a.sweep_margin)
            keep = r2 - SEARCH_REACH_PAD_DEG
            trec = dict(at_deg=round(math.degrees(d), 1), left_deg=round(left_deg, 1), block_at_deg=round(at2, 1), gap=round(g2, 3),
                        reach2_deg=round(r2, 1), pad_deg=SEARCH_REACH_PAD_DEG, trimmed=keep >= SEARCH_TRIM_MIN_DEG)
            SR.setdefault('trims', []).append(trec)
            RUNLOG.append(dict(search_trim=trec))
            if trec['trimmed']:
                SR['goal'] = d + SR['dir'] * math.radians(keep)
                print(f'[찾기 회전] 다리 중간 {math.degrees(d):+.0f}°에서 남은 궤적 {at2:+.0f}° 지점이 막힘 → 다시 재니 {r2:.0f}° 갈 수 있어 '
                      f'{keep:.0f}°만 더 돎(끝 여유 {SEARCH_REACH_PAD_DEG:.0f}°)', flush=True)
            else:
                SR['goal'] = d
                print(f'[찾기 회전] 다리 중간 {math.degrees(d):+.0f}°에서 막힘, 다시 재도 {r2:.0f}°뿐 → 여기서 이 다리 끝', flush=True)
            return True
        if SR['fwd'] is None and SR['rev'] is None:
            fwd = sweep_reach(SR['dir'] * abs(remain_deg), a.sweep_margin)
            rec = dict(at_deg=round(math.degrees(d), 1), remain_deg=round(remain_deg, 1), block_at_deg=round(at2, 1), reach_deg=round(fwd, 1),
                       block_pt=pt, gap=round(g2, 3), used=fwd >= SEARCH_REV_MIN_DEG)
            SR['fwd'] = rec
            RUNLOG.append(dict(search_fwd=rec))
            if rec['used']:
                leg = max(0.0, fwd - SEARCH_REACH_PAD_DEG)   # ROT-BLOCK-02 D1
                rec['leg_deg'] = round(leg, 1)
                SR.update(goal=d + SR['dir'] * math.radians(leg), then_rev=True, goal_full=SR['goal'], reach_leg=True)
                print(f'[찾기 회전] {math.degrees(d):+.0f}°에서 남은 회전 {at2:+.0f}° 지점이 막힘 → 막히기 전 {fwd:.0f}° 중 {leg:.0f}°까지 더 돌고'
                      f'(끝 여유 {SEARCH_REACH_PAD_DEG:.0f}°) 거기서 반대로 돌며 찾음', flush=True)
                return True
        if SR['rev'] is None and search_reverse(SR):
            return True
        print(f'[찾기 회전] 양쪽 다 더 볼 각이 없음({math.degrees(d):+.0f}°)', flush=True)
        if SR['aside'] is None and not CARRY[0]:
            blob = rot_blocker_blob(pt)
            SR['aside'] = dict(at_deg=round(math.degrees(d), 1), blob=None if blob is None else {k: v for k, v in blob.items() if k != '_hits'})
            if blob is not None:
                print(f'[찾기 회전] 막은 것은 카메라로 본 기억({blob["src"]}, odom {blob["xy"][0]:.2f}, {blob["xy"][1]:.2f}) → 미션 물품이면 집어 옆에 치움', flush=True)
                LOWOBS['trash_last'] = [{k: v for k, v in blob.items() if k != '_hits'}]
                LOWOBS['trash_hits'] = list(blob['_hits'])
                r = set_aside('찾기 회전 막힘', lambda: None, **({'target_ok': True} if SR.get('kind') == 'item' else {}))
                if isinstance(r, tuple) and r and r[0] == 'target':   # ROT-BLOCK-02 D2(12-13 8회차 210928: 막은 콜라가 대상인데 옆에 놓으려 집음)
                    SR['aside']['result'] = 'target'
                    SR['found'] = r[1]
                    print('[찾기 회전] 막은 물체가 지금 찾는 물품 → 옆에 치우지 않고 찾은 것으로(원래대로 집어 수거함에 넣음)', flush=True)
                    return True
                SR['aside']['result'] = r
                if r == 'cleared':
                    print('[찾기 회전] 치움 → 이 자리에서 한 바퀴 새로 찾음', flush=True)
                    SR.update(tr=Turn(), goal=SR['dir0'] * SR['turn'], dir=SR['dir0'], lo=0.0, hi=0.0, plan=SR['plan'] + SR['turn'],
                              fwd=None, rev=None, reset=True)
                    return True
            else:
                print('[찾기 회전] 막은 점은 라이다만 본 것(사람·벽·큰 물체) → 치우기 안 함', flush=True)
        if not CARRY[0]:   # ROT-BLOCK-03(12-13 사용자 "치우거나 우회하게", "왜 멈춰서 기다리냐고")
            prec = dict(why=f'이번 찾기에서 우회 {DETOUR_MAX_N}번 다 씀')
            if SR.get('n_detour', 0) < DETOUR_MAX_N:
                SR['n_detour'] = SR.get('n_detour', 0) + 1
                h, f, prec = spot_plan(DETOUR_MAX_F, RELOC_MIN_F, False, 'search_detour')
                SR['detour'] = prec
                RUNLOG.append(dict(search_detour=dict(prec, n=SR['n_detour'])))
                if h is not None:
                    print(f'[찾기 회전] 막힘 → {h:+d}° 돌아 {f:.2f} m 옮기면 360° 돌 수 있음(본 장애물 칸·라이다·카메라 띠 확인) → 옮겨서 한 바퀴 새로 찾음'
                          f'({SR["n_detour"]}/{DETOUR_MAX_N})', flush=True)
                    if spot_go(h, f, '찾기 막힘 우회'):
                        SR.update(tr=Turn(), goal=SR['dir0'] * SR['turn'], dir=SR['dir0'], lo=0.0, hi=0.0, plan=SR['plan'] + SR['turn'],
                                  fwd=None, rev=None, reset=True)
                        return True
            print(f'[찾기 회전] 옮길 자리 없음({prec.get("why", "회전 거부")})', flush=True)
            if (SR.get('aside') or {}).get('blob') is not None:   # 막은 것이 카메라로 본 기억(움직이지 않음) → 기다려도 안 비킴
                det = block_report('찾기 회전 막힘 — 치우기·옮기기 다 안 됨(ROT-BLOCK-03, 빈손)', 'blockrot',
                                   f'막은 것은 카메라로 본 기억({SR["aside"]["blob"].get("src")}) — 기다려도 안 비킴. 옮길 자리: {prec.get("why", "회전 거부")}',
                                   pt, g2, dict(detour=prec))
                raise Blocked('찾기 회전 막힘(빈손) — 미션은 다음 물품 먼저', det)
        return False

    def search_reverse(SR):
        """SEARCH-REV-01: 지금 자리에서 반대쪽으로 같은 검사(sweep_reach)로 돌 수 있는 만큼 → 그중 이번 바퀴에 아직 안 본 각이 SEARCH_REV_MIN_DEG 이상이면
        반대로 돎(True). 아니면 기록만(False). 바퀴마다 한 번."""
        d = SR['tr'].done()
        rdir = -SR['dir']
        stop()
        reach = sweep_reach(rdir * a.search_turn_deg, a.sweep_margin)
        leg = max(0.0, reach - SEARCH_REACH_PAD_DEG)   # ROT-BLOCK-02 D1: 끝 여유를 남긴 다리
        seen = math.degrees(d - SR['lo']) if rdir < 0 else math.degrees(SR['hi'] - d)   # 반대로 가며 다시 지나갈 본 각
        gain = leg - seen
        rec = dict(at_deg=round(math.degrees(d), 1), reach_deg=round(reach, 1), leg_deg=round(leg, 1), seen_back_deg=round(seen, 1), gain_deg=round(gain, 1),
                   used=gain >= SEARCH_REV_MIN_DEG)
        SR['rev'] = rec
        RUNLOG.append(dict(search_rev=rec))
        if rec['used']:
            SR.update(goal=d + rdir * math.radians(leg), dir=rdir, plan=SR['plan'] + math.radians(leg), then_rest=True, reach_leg=True)
            print(f'[찾기 회전] 반대쪽으로 {reach:.0f}° 돌 수 있음(같은 라이다·기억 칸 검사) → 끝 여유 {SEARCH_REACH_PAD_DEG:.0f}° 남겨 {leg:.0f}°, '
                  f'그중 안 본 각 {gain:.0f}° → 반대로 돌며 찾음', flush=True)
            return True
        print(f'[찾기 회전] 반대쪽은 {reach:.0f}°만 돌 수 있어 새로 볼 각 {max(0.0, gain):.0f}° < {SEARCH_REV_MIN_DEG:.0f}°', flush=True)
        return False

    def search_leg_end(SR):
        """SEARCH-REV-01: 목표 각에 닿음. 막히기 전까지 돈 끝이면 반대로(search_reverse), 못 하면 원래 목표로 되돌려 다음 검사가 막힘 처리(치우기·기다림).
        반대로 돈 끝이고 아직 못 본 각이 남았으면 그 방향으로 남은 만큼을 목표로(→ 막히면 치우기·기다림, 사용자 "양쪽 막히면 지금처럼 기다림").
        → True(계속 돎) / False(이 바퀴 끝)."""
        d = SR['tr'].done()
        left = SR['turn'] - (SR['hi'] - SR['lo'])
        SR.pop('reach_leg', None)   # ROT-BLOCK-02 D1: 다음 다리는 search_reverse가 다시 정함(남은 각·원래 목표 다리는 reach 다리가 아님)
        GUARD_T[0] = 0.0   # ROT-BLOCK-02 D1: 새 다리는 바퀴 명령 전에 가드가 바로 봄(0.3 s 간격 때문에 막힌 쪽으로 최대 ≈8.6° 더 도는 것 막음)
        if SR.pop('then_rev', False):
            if SR['rev'] is None and search_reverse(SR):
                return True
            SR['goal'] = SR.pop('goal_full', SR['goal'])
            return (SR['goal'] - d) * SR['dir'] > 0
        if SR.pop('then_rest', False) and left > 1e-3:
            SR.update(goal=d + SR['dir'] * left, plan=SR['plan'] + left)
            return True
        return False

    def rot_blocker_blob(pt):
        """SETASIDE-ROT-01: 회전을 막은 점 pt(차체 기준)가 카메라로 본 기억이면 치우기 덩어리 dict(lowobs_trash 모양 + src·_hits), 아니면 None.
        기억 표 물품(꼭대기·폭 앎)이 ROT_BLOB_R 안이면 그것, 아니면 본 바닥 장애물 칸 묶음(꼭대기 모름 → set_aside가 다시 잼).
        막은 점 가까이(.03)에 기억 칸이 없으면(라이다만 본 사람·벽) None."""
        if pt is None:
            return None
        x, y, yaw = pose()
        c, s_ = math.cos(yaw), math.sin(yaw)
        po = (x + c * pt[0] - s_ * pt[1], y + s_ * pt[0] + c * pt[1])
        sf = SEEN[0] if SEEN[0] is not None else SEEN_PREV[0]
        C = np.zeros((0, 2))
        if sf is not None and sf.O:
            ks = np.array(sorted(sf.O - sf.R), float).reshape(-1, 2)
            if len(ks):
                C = sf.to_odom((ks + 0.5) * sf.cell)
        dC = np.hypot(C[:, 0] - po[0], C[:, 1] - po[1]) if len(C) else np.zeros(0)
        its = [] if MEM[0] is None else [it for it in MEM[0].items if it.get('top') is not None and it.get('width') is not None
                                          and math.dist(it['xy'], po) <= ROT_BLOB_R]
        if not (len(dC) and float(dC.min()) <= 0.03) and not its:
            return None
        if its:
            it = min(its, key=lambda q: math.dist(q['xy'], po))
            return dict(xy=[round(float(it['xy'][0]), 3), round(float(it['xy'][1]), 3)], width=round(float(it['width']), 3), top=round(float(it['top']), 3),
                        n_cells=0, n_pts=0, dist=round(math.dist(it['xy'], (x, y)), 3),
                        trash=bool(it['top'] <= TRASH_TOP_MAX and it['width'] <= TRASH_W_MAX), src='기억 표 물품', _hits=[tuple(it['xy'])])
        near = [tuple(map(float, q)) for q in C[dC <= ROT_BLOB_R]]
        bl = lowobs_trash(near, None, None, here=(x, y))
        b = min(bl, key=lambda q: math.dist(q['xy'], po))
        return dict(b, src='본 바닥 장애물 칸', _hits=near)

    def suspect_center(kind, c):
        """SUSPECT-CENTER-01(Lv3 제안, 12-13 7회차: 누운 콜라 의심이 화면 오른쪽 끝 손가락 뒤 → 10장 중 0장 두 번): 물품 의심이 가로 시야 끝
        SUSPECT_EDGE_DEG 안이면 화면 가운데에서 ±SUSPECT_TARGET_DEG(두 손가락 사이·왼손가락 왼쪽 빈 곳)에 오게 조금 돌고 확인.
        회전 궤적이 막히면 돌지 않고 지금처럼 확인. → 기록 dict 또는 None(끝이 아니라 안 돎)."""
        if kind != 'item' or not c.get('xy'):
            return None
        cv = cam_view()
        if cv is None:
            return None
        bear, half, cxy = cv
        x, y, yaw = pose()
        dx, dy = c['xy'][0] - x, c['xy'][1] - y
        bx, by = math.cos(yaw) * dx + math.sin(yaw) * dy, -math.sin(yaw) * dx + math.cos(yaw) * dy
        off = math.degrees(math.remainder(math.atan2(by - cxy[1], bx - cxy[0]) - math.radians(bear), 2 * math.pi))
        if abs(off) <= half - SUSPECT_EDGE_DEG:
            return None
        turn = off - math.copysign(SUSPECT_TARGET_DEG, off)
        rec = dict(off_deg=round(off, 1), half_deg=round(half, 1), turn_deg=round(turn, 1), xy=c['xy'])
        g = sweep_gap(turn)[0]
        if g < a.sweep_margin:
            rec.update(done=False, why=f'회전 궤적 여유 {g:.2f} m')
        else:
            try:
                rotate(turn); rec['done'] = True
            except Blocked as e:
                rec.update(done=False, why=f'막힘({e})')
            stop(); spin(0.4)
        RUNLOG.append(dict(suspect_center=rec))
        print(f'[의심 돌려 보기] 의심이 화면 {"왼" if off > 0 else "오른"}쪽 끝({off:+.0f}°, 반각 {half:.0f}°) → '
              + (f'{turn:+.0f}° 돌아 손가락 안 가리는 곳에서 확인' if rec.get('done') else f'못 돎({rec.get("why")}) — 이 자리에서 확인'), flush=True)
        return rec

    def search_cont(kind, avoid=None):
        """제자리에서 계속 --search-dir 쪽(기본 왼쪽)으로 돌며 매 장 확인 → 한 장이라도 후보가 보이면 멈추고 confirm. 한 바퀴 없으면 전진(a.rounds).
        avoid=(xy, r): 그 원 안 후보는 보지 않음(--bin 물품 찾기에서 수거함 벽)."""
        dismissed = []
        n_rounds = a.rounds + (int(getattr(a, 'roam_views', 0) or 0) if getattr(a, 'mem', None) and kind == 'item' else 0)   # ROAM-SEARCH-02: 다음 보기 자리 바퀴
        for rnd in range(n_rounds):
            sdir = getattr(a, 'search_dir', 'left'); sgn = 1.0 if sdir == 'left' else -1.0   # SEARCH-DIR-01(옛 호출·가짜 a는 left)
            print(f'[{kind}] {rnd + 1}바퀴째: 계속 돌며 찾기({sgn * a.search_wz:+} rad/s, {sdir})', flush=True)
            tr = Turn(); last = None; t0 = mono(); frames = 0; gw0 = GWAIT[0]
            low = kind == 'item' and getattr(a, 'orientation', None) == 'lying' and rnd % 2 == 1 and not getattr(a, 'no_lowlook', False)   # LOWLOOK-01
            if low:
                lowlook_on(f'{rnd + 1}바퀴째(누운 물품, 차 바로 앞)')
            rs = RM.RejStats() if getattr(a, 'mem', None) else None   # 3 제안(12-11): 이 바퀴에서 빠진 덩어리 이유별 수·가까운 5개(기록만, --mem일 때)
            turn = math.radians(a.search_turn_deg)
            # SEARCH-REV-01: 목표 누적각·방향·이번 바퀴에 본 각 범위(odom 누적, lo~hi)·계획 회전량(시간 한도) — 막히면 search_block이 바꿈
            SR = dict(tr=tr, goal=sgn * turn, dir=sgn, dir0=sgn, turn=turn, lo=0.0, hi=0.0, plan=turn, fwd=None, rev=None, aside=None, kind=kind)
            try:
              while mono() - t0 - (GWAIT[0] - gw0) < SR['plan'] / a.search_wz * 2.5 + 30:   # ROT-WAIT-01
                  spin(0.05); check()
                  d_ = tr.done(); SR['lo'] = min(SR['lo'], d_); SR['hi'] = max(SR['hi'], d_)
                  if SR['hi'] - SR['lo'] >= turn:
                      break
                  if (SR['goal'] - d_) * SR['dir'] <= 0:
                      if not search_leg_end(SR):   # SEARCH-REV-01: 막히기 전까지 돈 끝 → 반대로 / 반대로 돈 끝 → 남은 못 본 각 쪽으로(막히면 기다림)
                          break
                      continue
                  guard_turn.on_block = lambda *b: search_block(SR, *b)
                  try:
                      guard_turn(math.degrees(SR['goal'] - d_), d_)
                  finally:
                      guard_turn.on_block = None
                  if SR.pop('reset', False):   # SETASIDE-ROT-01: 치운 뒤 그 자리에서 한 바퀴 새로
                      tr = SR['tr']; t0 = mono(); gw0 = GWAIT[0]
                      continue
                  if SR.get('found') is not None:   # ROT-BLOCK-02 D2: 회전을 막은 물체가 찾는 물품(확인됨)
                      res = SR.pop('found')
                      print(f'[{kind}] 찾음(회전을 막은 물체가 찾는 물품): {rnd + 1}바퀴째 {math.degrees(tr.done()):.0f}°', flush=True)
                      save_photo('found', kind, dict(why='회전을 막은 물체 = 찾는 물품(ROT-BLOCK-02 D2)', target=target_of(res)))
                      return res
                  if (SR['goal'] - tr.done()) * SR['dir'] <= 0:   # ROT-BLOCK-02 D1: 막힘 처리가 다리 끝을 지금 자리로 정함 → 바퀴 명령 없이 다리 끝 처리
                      stop(); continue
                  send(0, SR['dir'] * a.search_wz)
                  r = with_limits(kind, lambda: one_frame(last))
                  if not r:
                      continue
                  f, last = r; frames += 1
                  if rs is not None:
                      rs.add(f)
                  if rs is not None and MEM[0] is not None:
                      with_limits(kind, lambda: roam_collect(kind, f, math.degrees(tr.done())))
                  sus = [c for c in f.get('candidates') or [] if all(math.dist(c['xy'], q) > 0.08 for q in dismissed)
                         and (avoid is None or math.dist(c['xy'], avoid[0]) >= avoid[1])]
                  if not sus and kind == 'item' and not low:   # LOWLOOK-01: 낮은 보기 바퀴엔 잘린·먼 의심 없음(카메라 드는 확인은 정면에서만)
                      cut = with_limits(kind, lambda: cut_suspect(f, dismissed, avoid))
                      if cut is not None:
                          stop(); spin(0.4)
                          res, why = cut_look(kind, cut, avoid, math.degrees(tr.done()))
                          if res:
                              print(f'[{kind}] 찾음({"먼" if cut.get("far") else "잘린"} 의심 → 카메라 들어 확인): {why}, {rnd + 1}바퀴째 {math.degrees(tr.done()):.0f}°', flush=True)
                              return res
                          print(f'[{kind}] {"먼" if cut.get("far") else "잘린"} 의심 확인 안 됨({why}) → 그 자리는 건너뛰고 계속 회전', flush=True)
                          save_photo('reject', kind, dict(why=why, candidate=cut, via='cut_look'))
                          dismissed.append(cut['xy'])
                      continue
                  if not sus:
                      continue
                  stop(); spin(0.4)
                  c0 = min(sus, key=lambda c: c.get('dist', 9))
                  tg = f' 태그 {c0["tag_id"]}(한 변 {c0["side_px"]} px, 깊이 {c0["depth"]} m)' if c0.get('tag_id') is not None else ''
                  print(f'[{kind} 의심] {math.degrees(tr.done()):.0f}°에서 폭 {c0.get("width")} 높이 {c0.get("top")} 거리 {c0.get("dist")}{tg} → 멈춰 확인', flush=True)
                  save_photo('suspect', kind, dict(candidate=c0, turned_deg=round(math.degrees(tr.done()), 1)))
                  if kind == 'item' and not low:   # 수거함은 안 함(시험이 search_cont만 떼어 돌릴 때도 맞게 호출 전 거름)
                      suspect_center(kind, c0)   # SUSPECT-CENTER-01
                  res, why, _ = confirm(kind, avoid=avoid)
                  if res:
                      print(f'[{kind}] 찾음: {why}, {rnd + 1}바퀴째 {math.degrees(tr.done()):.0f}°', flush=True)
                      save_photo('found', kind, dict(why=why, target=target_of(res)))
                      return res
                  print(f'[{kind}] 확인 안 됨({why}) → 그 자리는 이번 찾기에서 건너뛰고 계속 회전', flush=True)
                  save_photo('reject', kind, dict(why=why, candidate=c0))
                  dismissed += [c['xy'] for c in sus]
            finally:
                if low:
                    stop(); spin(0.3)
                    lowlook_off()
            stop(); spin(0.4)
            seen_deg = round(math.degrees(SR['hi'] - SR['lo']), 1)   # SEARCH-REV-01: 이번 바퀴에 실제로 본 각(odom), 못 본 각 기록
            if SR['fwd'] is not None or SR['rev'] is not None or SR['aside']:
                print(f'[{kind}] 이번 바퀴 본 각 {seen_deg:.0f}°(odom), 못 본 각 {max(0.0, a.search_turn_deg - seen_deg):.0f}°'
                      + (f' — 막혀서 반대로 돎({SR["rev"]["at_deg"]:+.0f}°에서)' if SR['rev'] and SR['rev'].get('used') else ''), flush=True)
            RUNLOG.append(dict(search_round=kind, round=rnd + 1, odom_turn_deg=round(math.degrees(tr.done()), 1), target_deg=a.search_turn_deg, search_dir=getattr(a, 'search_dir', 'left'),
                               seen_deg=seen_deg, unseen_deg=round(max(0.0, a.search_turn_deg - seen_deg), 1), search_fwd=SR['fwd'], search_rev=SR['rev'], search_aside=SR['aside'],
                               frames=frames, dismissed=len(dismissed), imu='없음(12-10 launch에 /imu 토픽 없음 → odom만, Lv3 V3 대체안)',
                               **({} if rs is None else dict(rejected=rs.summary(), mem=None if MEM[0] is None else MEM[0].summary()))))
            print(f'[{kind}] {rnd + 1}바퀴(odom {math.degrees(tr.done()):.0f}°) 동안 못 찾음(본 장 {frames})', flush=True)
            save_photo('notfound', kind, dict(round=rnd + 1, odom_turn_deg=round(math.degrees(tr.done()), 1), frames=frames, dismissed=len(dismissed)))
            res, moved = roam_visit(kind, dismissed, avoid, far_only=False) if getattr(a, 'mem', None) else (None, False)   # ROAM-SEARCH-01 (a): 한 바퀴 없으면 남은 힌트(가까운 순)
            if res:
                return res
            if getattr(a, 'mem', None) and kind == 'item' and not moved and rnd + 1 < n_rounds:   # ROAM-SEARCH-02: 안 본 칸이 많은 본 바닥 자리로
                moved = roam_explore(kind, dismissed, avoid)
                if not moved and rnd + 1 >= a.rounds:   # 더 갈 자리 없고 기본 바퀴도 다 돎
                    break
            if getattr(a, 'mem', None) and kind == 'bin' and not moved and rnd + 1 < n_rounds:   # BIN-TAG-GO-01
                moved = bin_tag_go()
            if rnd + 1 < a.rounds and not moved:   # 힌트 보러 움직였으면 그 자리에서 다음 바퀴(앞으로 더 안 감)
                relocate(a.fwd)   # 12-10 사용자: 막히면 후진·회전 확인, 안 되면 종료 코드 5
        return None

    THIN = dict(calls=0, dropped=0, max_dropped=0,   # LIDAR-CLUSTER-01 기록(뺀 점 전체 — 1.9 m 밖 점은 간격 > .03이라 다 들어감)
                dropped_near=0, max_dropped_near=0, calls_with_near=0, dropped_close=0)   # THIN-NEAR-01: THIN_NEAR_R·THIN_CLOSE_R 안에서 뺀 점
    THIN_NEAR = []   # THIN-NEAR-01: 가까이서 뺀 점 묶음(가까운 순 THIN_NEAR_KEEP개)

    def scan_xy(raw=False):
        """지금 scan → base_footprint 점(X, Y), 각도 순서. 기본은 LIDAR-CLUSTER-01로 가는 점(덩어리 < LIDAR_MIN_PTS)을 뺌.
        raw=True면 모든 점(기록 그림·운반 앞 통로용)."""
        s = S['scan']
        r = np.asarray(s.ranges, float)
        ang = s.angle_min + np.arange(len(r)) * s.angle_increment
        ok = np.isfinite(r) & (r > s.range_min) & (r <= s.range_max)
        T = None
        t_tf = None; tf_stopped = False   # TF 실패 때만 시각을 잼(정상 경로는 예전과 같은 호출만)
        while T is None:   # TF-START-01(12-13 평가 2회차 151348: launch 직후 --turn 31에서 base_scan TF가 아직 없어 tf2 LookupException → 종료 1)
            try:
                T = tf_to_mat(buf.lookup_transform('base_footprint', s.header.frame_id, Time(), timeout=Duration(seconds=0.3)))
            except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as e:
                if t_tf is None:
                    t_tf = mono()
                if not tf_stopped:   # Lv3: 회전 중 sweep_gap에서 불려도 라이다 검사 없이 바퀴가 돌지 않게 먼저 멈춤
                    stop(); tf_stopped = True
                if mono() - t_tf > TF_WAIT_S:
                    raise Abort(f'라이다 TF({s.header.frame_id}→base_footprint) {TF_WAIT_S:.0f} s 동안 안 옴({type(e).__name__}) → 회전 안 함')
                spin(0.1)   # TransformListener가 따로 돌지 않으므로 여기서 받음
        x, y = r[ok] * np.cos(ang[ok]), r[ok] * np.sin(ang[ok])
        X, Y = T[0][0] * x + T[0][1] * y + T[0][3], T[1][0] * x + T[1][1] * y + T[1][3]
        if raw:
            return X, Y
        keep = lidar_cluster_keep(X, Y)
        nd = int((~keep).sum())
        THIN['calls'] += 1; THIN['dropped'] += nd; THIN['max_dropped'] = max(THIN['max_dropped'], nd)
        try:   # THIN-NEAR-01(12-11 사용자 "네, 넣어"): 가까이서 뺀 점 따로 세기·위치 남기기 — 기록만, 실패해도 판단은 그대로
            gs = thin_near_groups(X, Y, keep)
            nn = sum(g['n'] for g in gs)
            THIN['dropped_near'] += nn; THIN['max_dropped_near'] = max(THIN['max_dropped_near'], nn)
            THIN['dropped_close'] += sum(g['n'] for g in gs if g['r'] < THIN_CLOSE_R)
            if gs:
                THIN['calls_with_near'] += 1
                try:
                    od = [round(v, 3) for v in pose()]
                except Exception:   # noqa: BLE001
                    od = None
                t = time.strftime('%H:%M:%S')
                THIN_NEAR[:0] = [dict(g, t=t, odom=od) for g in gs]   # 새 것을 앞에 → 같은 거리면 나중 것이 남음(정렬은 안정)
                THIN_NEAR.sort(key=lambda q: q['r'])
                del THIN_NEAR[THIN_NEAR_KEEP:]
        except Exception:   # noqa: BLE001
            pass
        return X[keep], Y[keep]

    ARM_PTS = (('end_effector_link', .04), ('link5', .04), ('camera_link', .06), ('link4', .04), ('link3', .04))

    def arm_xy():
        """팔 점 (x, y, 반지름). TF 프레임 하나라도 없으면 Abort(fail-closed, Lv3 T1)."""
        out = []
        for f, rad in ARM_PTS:
            try:
                p = tf_pt('base_footprint', f, (0.0, 0.0, 0.0))
            except Exception as e:
                raise Abort(f'TF {f} 없음 → 회전 검사 불가, 회전 안 함 ({e.__class__.__name__})')
            out.append((p[0], p[1], rad))
        return out

    def seen_prev_load():
        """SEEN-KEEP-01(12-13 평가 4회차 첫 시도: 처음 보기 이동 170948에서 카메라로 본 콜라를, 다음 실행 171022·171039·171116이 새 빈 지도로
        시작해 잊음 → 콜라가 깊이 최소 거리 안·라이다 가는 점이라 둘 다 못 봐 제자리 회전 중 차체·팔로 침). 같은 launch 사진 폴더의
        가장 최근 seenmap_*.npz를 읽음(같은 launch = odom 이어짐). 사진 끔·자동 교사 회차 폴더(--photo-dir)·파일 없음이면 안 읽음."""
        if a.no_photo or a.photo_dir:
            start_zone_only(); return
        try:
            import glob
            fs = sorted(glob.glob(os.path.join(photo_dir(), 'seenmap_*.npz')), key=os.path.getmtime)
            if not fs:
                print('[본 바닥 기억] 같은 launch 앞 지도 없음 → 빈 지도로 시작', flush=True); start_zone_only(); return
            z = np.load(fs[-1])
            name = os.path.basename(fs[-1])[:-4]
            if 'pose' not in z.files:   # Lv3 조건 1: 저장 자세 없는 옛 파일은 안 읽음
                RUNLOG.append(dict(seen_prev=dict(name=name, loaded=False, why='저장 자세 없음')))
                print(f'[본 바닥 기억] 앞 지도 {name}에 저장 자세가 없음 → 안 읽고 빈 지도로 시작', flush=True); start_zone_only(); return
            p0, p1 = [float(v) for v in z['pose']], pose()
            dxy = math.hypot(p1[0] - p0[0], p1[1] - p0[1]); dyaw = abs(math.degrees(math.remainder(p1[2] - p0[2], 2 * math.pi)))
            if dxy > SEEN_KEEP_TOL[0] or dyaw > SEEN_KEEP_TOL[1]:
                RUNLOG.append(dict(seen_prev=dict(name=name, loaded=False, dxy=round(dxy, 3), dyaw=round(dyaw, 1), why='자세 차이')))
                print(f'[본 바닥 기억] 앞 지도 {name} 저장 때 자세와 지금이 {dxy:.3f} m·{dyaw:.1f}° 다름(> {SEEN_KEEP_TOL[0]} m·{SEEN_KEEP_TOL[1]}°, '
                      '손으로 옮김·launch 다시 켬·odom 끊김) → 안 읽고 빈 지도로 시작', flush=True); start_zone_only(); return
            sf = NS.SeenFloor()
            if abs(float(z['cell']) - sf.cell) > 1e-9:
                print(f'[본 바닥 기억] 칸 크기 다름 → 안 읽음', flush=True); return
            for k in ('F', 'O', 'R'):
                arr = np.asarray(z[k]).reshape(-1, 2) if np.asarray(z[k]).size else np.zeros((0, 2), int)
                setattr(sf, k, set(map(tuple, arr.astype(int).tolist())))
            sf.M = np.asarray(z['M'], float)
            start_zone_on(sf, np.asarray(z['Z']).reshape(-1, 2).astype(int).tolist() if 'Z' in z.files and np.asarray(z['Z']).size else None)
            SEEN_PREV[0] = sf
            RUNLOG.append(dict(seen_prev=dict(name=name, loaded=True, F=len(sf.F), O=len(sf.O), R=len(sf.R), dxy=round(dxy, 3), dyaw=round(dyaw, 1))))
            print(f'[본 바닥 기억] 같은 launch 앞 실행 지도 {name} 읽음(바닥 {len(sf.F)}·장애물 {len(sf.O)}·지나간 {len(sf.R)}칸) '
                  f'→ 제자리 회전 검사에 {SEEN_KEEP_R:.2f} m 안 장애물 칸을 넣고, 새 지도는 이것에서 시작', flush=True)
        except Exception as e:   # noqa: BLE001  기억은 덤 — 못 읽으면 예전처럼 빈 지도
            print(f'[본 바닥 기억] 읽기 실패 {e!r} → 빈 지도로 시작', flush=True)
            SEEN_PREV[0] = None; start_zone_only()

    ZONE_FRESH = [None]

    def zone_fresh_ok():
        """START-ZONE-01 Lv3 A1: 출발 구역을 --start-odom으로 새로 계산해도 되나. --start-here(▶ 확인 직후 첫 실행)이고 지금 odom이 그 값과
        SEEN_KEEP_TOL 안일 때만. 한 번 판정해 기록."""
        if ZONE_FRESH[0] is None:
            if START_ODOM[0] is None:
                ZONE_FRESH[0] = (False, '--start-odom 없음')
                return False
            if not getattr(a, 'start_here', False):
                ok_, why = False, '▶ 확인 직후 첫 실행 아님(--start-here 없음) → 앞 지도에 저장된 구역만 씀'
            else:
                try:
                    p1, so = pose(), START_ODOM[0]
                    dxy = math.hypot(p1[0] - so[0], p1[1] - so[1]); dyaw = abs(math.degrees(math.remainder(p1[2] - so[2], 2 * math.pi)))
                except Exception as e_:   # noqa: BLE001
                    ok_, why = False, f'지금 odom 못 읽음({e_!r}) → 새로 계산 안 함'
                else:
                    if dxy <= SEEN_KEEP_TOL[0] and dyaw <= SEEN_KEEP_TOL[1]:
                        ok_, why = True, f'▶ 확인 직후 첫 실행(odom 차이 {dxy:.3f} m·{dyaw:.1f}°) → 출발 구역 새로 계산'
                    else:
                        ok_, why = False, f'▶ 확인 odom과 지금이 {dxy:.3f} m·{dyaw:.1f}° 다름 → 새로 계산 안 함'
            ZONE_FRESH[0] = (ok_, why)
            RUNLOG.append(dict(start_zone_fresh=dict(ok=ok_, why=why)))
            print(f'[출발 구역] {why}', flush=True)
        return ZONE_FRESH[0][0]

    def start_zone_only():
        """START-ZONE-01: 앞 지도가 없어도 ▶ 확인 직후 첫 실행이면 출발 구역만 든 지도를 SEEN_PREV로(지도 없는 실행의 회전 물러서기·이어 저장).
        Lv3 A1: 그 밖(저장값 재사용·앞 지도 못 읽음)이면 구역 없음(fail-closed)."""
        if START_ODOM[0] is None or SEEN_PREV[0] is not None or not zone_fresh_ok():
            return
        sf = start_zone_on(NS.SeenFloor())
        if getattr(sf, 'Z', None):
            SEEN_PREV[0] = sf

    def seen_clear_on(sf):
        """SEEN-CLEAR-01: 이 지도의 add_points를 감싸, 카메라가 다시 빈 바닥으로 본 장애물 칸을 지움.
        한 장에서 그 칸에 바닥 점 ≥ SEEN_CLEAR[0]·장애물 점 0이면 1장 확인, 확인이 끊기면(안 보임·장애물 점) 0부터. 연속 SEEN_CLEAR[1]장이면 O에서 뺌.
        그 칸에 물체가 있으면 장애물 점이 같은 장에 잡히거나 바닥이 가려 바닥 점이 없음 → 안 지움."""
        if getattr(sf, '_clear_on', False):
            return sf
        orig = sf.add_points
        sf.clear_cnt, sf.cleared = {}, 0

        def add_points(P_odom, h):
            if h is None:
                return orig(P_odom, h)
            try:
                O0 = set(sf.O)
                xy = sf._to_map(P_odom[:, :2])
                f = np.abs(h) <= NS.FLOOR_H
                o = (h >= NS.OBST_H[0]) & (h <= NS.OBST_H[1])
                kf = np.floor(xy[f] / sf.cell).astype(int)
                ko = sf._cells(xy[o])
                ok = set()
                if len(kf) and O0:
                    u, c = np.unique(kf, axis=0, return_counts=True)
                    ok = {k for k, n in zip(map(tuple, u.tolist()), c.tolist()) if n >= SEEN_CLEAR[0]} & O0
                    ok -= ko
            except Exception:   # noqa: BLE001  지우기는 덤 — 실패하면 예전처럼(안 지움)
                return orig(P_odom, h)
            ret = orig(P_odom, h)
            cnt = {k: sf.clear_cnt.get(k, 0) + 1 for k in ok}
            gone = {k for k, n in cnt.items() if n >= SEEN_CLEAR[1]}
            if gone:
                sf.O -= gone
                sf.cleared += len(gone)
            sf.clear_cnt = {k: n for k, n in cnt.items() if k not in gone}
            return ret
        sf.add_points = add_points
        sf._clear_on = True
        return sf

    def start_zone_cells(sf):
        """START-ZONE-01: 출발 구역(설치도 START_ZONE_LAYOUT)을 --start-odom 기준으로 이 지도(map 칸)에 옮김.
        칸 네 꼭짓점이 모두 줄인 구역 안일 때만(L3-50 Z2). --start-odom 없으면 빈 집합."""
        so = START_ODOM[0]
        if so is None:
            return set()
        sx, sy, sth = so; c0, s0 = math.cos(sth), math.sin(sth)
        lx0, ly0, _ = START_ZONE_START
        x0, x1, y0, y1 = START_ZONE_LAYOUT
        pu, yu, px = START_ZONE_UNC

        def l2o(lx, ly):
            bx, by = lx - lx0, ly - ly0
            return sx + c0 * bx - s0 * by, sy + s0 * bx + c0 * by

        def inside(ox, oy):
            dx, dy = ox - sx, oy - sy
            lx, ly = c0 * dx + s0 * dy + lx0, -s0 * dx + c0 * dy + ly0
            m = pu + px + math.radians(yu) * math.hypot(lx - lx0, ly - ly0)
            return x0 + m <= lx <= x1 - m and y0 + m <= ly <= y1 - m
        Cm = sf._to_map([l2o(x, y) for x in (x0, x1) for y in (y0, y1)])
        out = set()
        for i in range(math.floor(Cm[:, 0].min() / sf.cell), math.floor(Cm[:, 0].max() / sf.cell) + 1):
            for j in range(math.floor(Cm[:, 1].min() / sf.cell), math.floor(Cm[:, 1].max() / sf.cell) + 1):
                cs = sf.to_odom([(i * sf.cell, j * sf.cell), ((i + 1) * sf.cell, j * sf.cell), (i * sf.cell, (j + 1) * sf.cell), ((i + 1) * sf.cell, (j + 1) * sf.cell)])
                if all(inside(x, y) for x, y in cs):
                    out.add((i, j))
        return out

    def start_zone_on(sf, Z=None):
        """START-ZONE-01: 출발 구역 칸 Z를 이 지도의 '지나갈 수 있는 칸'으로(빈 손·든 채 모두 — 12-13 사용자, 장애물 칸 O는 그대로 못 지남 = L3-50 Z4).
        Z가 없으면 ▶ 확인 직후 첫 실행일 때만 --start-odom으로 새로 계산, 아니면 구역 없음(Lv3 A1). 사용자 전제: 출발 구역 안에는 아무것도 두지 않음 — 라이다(.132) 아래 낮은 물체는 이것으로 못 막음(L3-50 D3)."""
        if Z is None:
            Z = start_zone_cells(sf) if zone_fresh_ok() else set()
        Z = set(map(tuple, Z))
        if not Z:
            return sf
        sf.Z = Z
        if not getattr(sf, '_zone_on', False):
            base = sf.free
            sf.free = lambda k: base(k) or (k in sf.Z and k not in sf.O)   # 12-13 사용자 "출발지역은 빈손 여부 상관없이 지나갈 수 있도록" → 들고 있어도(12-07 빈 손만 결정을 바꿈)
            sf._zone_on = True
        return sf

    def new_seen():
        """SEEN-KEEP-01: 새 본 바닥 지도 = 앞 실행 지도(있으면)에서 시작. SEEN-CLEAR-01: 다시 본 빈 바닥은 장애물 표시 지움.
        START-ZONE-01: 출발 구역 칸(앞 지도에 있으면 그것, 없으면 --start-odom으로 계산)."""
        sf = seen_clear_on(NS.SeenFloor())
        p = SEEN_PREV[0]
        if p is not None:
            sf.F, sf.O, sf.R, sf.M = set(p.F), set(p.O), set(p.R), np.array(p.M, float)
        return start_zone_on(sf, getattr(p, 'Z', None) or None)

    def rear_seen_ok(sf, x, y, c_, s_, b):
        """REAR-EDGE-01: 뒤로 b m 물러설 길(차체 뒤 끝에서). 가운데·옆 끝에서 REAR_TOL 안쪽 선 = 본 빈 칸(F·지나간 칸·출발 구역), 옆 끝선 = 장애물 칸 아님. → (통과, 걸린 옆 오프셋)."""
        for oy, need_free in ((FOOT[2] + REAR_TOL, True), (0.0, True), (FOOT[3] - REAR_TOL, True), (FOOT[2], False), (FOOT[3], False)):
            p0 = (x + c_ * FOOT[0] - s_ * oy, y + s_ * FOOT[0] + c_ * oy)
            p1 = (p0[0] - c_ * b, p0[1] - s_ * b)
            if need_free:
                if not sf.path_free(p0, p1):
                    return False, oy
            else:
                n = max(1, int(b / (sf.cell / 2)))
                pts = [(p0[0] + (p1[0] - p0[0]) * i / n, p0[1] + (p1[1] - p0[1]) * i / n) for i in range(n + 1)]
                if sf._cells(sf._to_map(pts)) & sf.O:
                    return False, oy
        return True, None

    SMALL_OBST = [None, None]

    def small_obst_cells(sf):
        """ROT-BLOCK-03(12-13 10회차 다시 223109: 제자리 회전마다 odom 방향이 조금씩 어긋나 기억 지도 벽이 돌아가 찍혀, 실제 벽(라이다)보다
        .15 m 안쪽 '유령 벽'이 이미 돌았던 자리의 회전을 막음 → 무한 대기). 장애물 칸(지나간 칸 R 뺌)을 8-이웃 덩어리로 묶어
        칸 중심 상자 대각이 WALL_BLOB_M 넘는 덩어리(벽·칸막이 = 라이다 .132가 보는 높은 것 → 회전 검사는 라이다가 맡음)는 빼고,
        물품 크기 덩어리(누운 물품 등 라이다 아래)만 남김. 같은 지도·같은 칸 수면 1 s 안 다시 안 셈."""
        key = (id(sf), len(sf.O), len(sf.R))
        if SMALL_OBST[0] is not None and SMALL_OBST[0][0] == key and mono() - SMALL_OBST[0][1] < 1.0:
            return SMALL_OBST[1]
        rest = set(sf.O - sf.R)
        keep, lim = set(), WALL_BLOB_M / sf.cell
        while rest:
            k0 = rest.pop(); comp = [k0]; todo = [k0]
            while todo:
                kx, ky = todo.pop()
                for dx in (-1, 0, 1):
                    for dy in (-1, 0, 1):
                        q = (kx + dx, ky + dy)
                        if q in rest:
                            rest.discard(q); comp.append(q); todo.append(q)
            xs = [k[0] for k in comp]; ys = [k[1] for k in comp]
            if math.hypot(max(xs) - min(xs), max(ys) - min(ys)) <= lim:
                keep.update(comp)
        SMALL_OBST[0] = (key, mono()); SMALL_OBST[1] = keep
        return keep

    def seen_obst_xy():
        """SEEN-KEEP-01: 기억·지금 지도의 장애물 칸(지나간 칸 R은 뺌 — 차체가 지나간 자리) 중 base에서 SEEN_KEEP_R 안 칸 중심 → base 점 (X, Y).
        ROT-BLOCK-03: 물품 크기 덩어리만(small_obst_cells — 벽·칸막이 큰 덩어리는 라이다가 봄)."""
        sf = SEEN[0] if SEEN[0] is not None else SEEN_PREV[0]
        if sf is None or not sf.O:
            return np.zeros(0), np.zeros(0)
        ks = np.array(sorted(small_obst_cells(sf)), float).reshape(-1, 2)
        if not len(ks):
            return np.zeros(0), np.zeros(0)
        C = sf.to_odom((ks + 0.5) * sf.cell)
        x, y, yaw = pose()
        dx, dy = C[:, 0] - x, C[:, 1] - y
        c, s_ = math.cos(yaw), math.sin(yaw)
        X, Y = c * dx + s_ * dy, -s_ * dx + c * dy
        m = np.hypot(X, Y) <= SEEN_KEEP_R
        return X[m], Y[m]

    def sweep_reach(deg, margin):
        """SEARCH-REV-01: 0→deg 회전 중 sweep_gap과 같은 검사(라이다 + 기억 칸 SEEN-KEEP-01, 차체·팔 자신·든 물품 뺌, 3° 간격)로
        여유 margin 아래가 처음 나오기 전까지 돌 수 있는 각(도, 0 이상). 끝까지 비면 |deg|."""
        X, Y = scan_xy()
        mX, mY = seen_obst_xy()
        X, Y = np.concatenate([X, mX]), np.concatenate([Y, mY])
        own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
        arms = arm_xy()
        if CARRY[0]:
            ex, ey, _ = arms[0]
            own |= np.hypot(X - ex, Y - ey) < CARRY[0] + 0.03
        X, Y = X[~own], Y[~own]
        if not len(X):
            return abs(deg)
        ok = 0.0
        for td in np.append(np.arange(0.0, abs(deg), 3.0), abs(deg)):
            t = math.radians(td) * (1 if deg >= 0 else -1)
            c, s_ = math.cos(-t), math.sin(-t)
            x, y = c * X - s_ * Y, s_ * X + c * Y
            dx = np.maximum(np.maximum(FOOT[0] - x, x - FOOT[1]), 0.0)
            dy = np.maximum(np.maximum(FOOT[2] - y, y - FOOT[3]), 0.0)
            d = np.hypot(dx, dy)
            for ax, ay, rad in arms:
                d = np.minimum(d, np.hypot(x - ax, y - ay) - rad)
            if float(d.min()) < margin:
                return ok
            ok = float(td)
        return abs(deg)

    def sweep_gap(deg, detail=False, shift=0.0, dest=None):
        """차체 바닥 사각형과 팔 끝(반지름 4 cm)이 0→deg 회전하는 동안 라이다 점까지 최소 거리 (m, 그때 각도°).
        처음부터 사각형 안에 있는 점은 차체·팔 자신이 잡힌 것으로 보고 뺌. shift>0: shift m 후진한 자리에서 돈다고 보고 셈(12-10)."""
        X, Y = scan_xy()
        mX, mY = seen_obst_xy()   # SEEN-KEEP-01: 카메라로 본 장애물 칸(라이다 .132 아래·깊이 최소 거리 안이라 지금 못 보는 물체)도 궤적 검사에
        X, Y = np.concatenate([X, mX]), np.concatenate([Y, mY])
        own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
        arms = arm_xy()
        if CARRY[0]:   # --bin 운반 중: 든 물품(손끝 아래) 둘레 반폭+.03 안 점은 물품 자신 → 뺌(팔 끝 점 반지름 .04가 물품을 덮음)
            ex, ey, _ = arms[0]
            own |= np.hypot(X - ex, Y - ey) < CARRY[0] + 0.03
        X, Y = X[~own] + shift, Y[~own]
        if dest is not None:   # ROT-BLOCK-03: 차체 기준 dest(x, y) 자리로 곧게 옮겨 지금 방향으로 섰다고 보고 셈(360° 검사면 방향 무관)
            X, Y = X - dest[0], Y - dest[1]
        if not len(X):
            return (float('inf'), 0.0, None) if detail else (float('inf'), 0.0)
        best = (float('inf'), 0.0, None)
        for t in np.radians(np.append(np.arange(0.0, abs(deg), 3.0), abs(deg))) * (1 if deg >= 0 else -1):
            c, s_ = math.cos(-t), math.sin(-t)
            x, y = c * X - s_ * Y, s_ * X + c * Y
            dx = np.maximum(np.maximum(FOOT[0] - x, x - FOOT[1]), 0.0)
            dy = np.maximum(np.maximum(FOOT[2] - y, y - FOOT[3]), 0.0)
            d = np.hypot(dx, dy)
            for ax, ay, rad in arms:
                d = np.minimum(d, np.hypot(x - ax, y - ay) - rad)
            m = float(d.min())
            if m < best[0]:
                i = int(d.argmin())
                best = (m, math.degrees(t), (round(float(X[i]), 3), round(float(Y[i]), 3)))
        return best if detail else best[:2]

    class MoveTimeout(RuntimeError):
        pass

    ROT_TO = [False]   # TIMEOUT-RC-01: 마지막 rotate()가 시간 초과로 끝났나(명령 각을 .03 rad 안으로 못 채움)

    def rotate(deg, deadline=None):
        print(f'제자리 {deg:+.0f}° 회전 — 라이다는 바닥 위 .132 m 아래 물체(누운 물품·세운 초코에몽)를 못 봅니다. 주변을 눈으로 확인하세요(이상하면 Ctrl+C).', flush=True)
        fresh_wait(f'제자리 {deg:+.0f}° 회전 전')   # O4-FRESH-01: 옛 scan으로 회전 궤적을 판단하지 않게(측정 중 ~7 s 무spin 뒤)
        gap, at, pt = sweep_gap(deg, detail=True)
        if gap < a.sweep_margin:
            msg = f'{deg:.0f}° 돌면 {at:.0f}° 지점에서 차체·팔과 라이다 점이 {gap:.2f} m → 제자리 회전 안 함(여유 {a.sweep_margin} m)'
            det = block_report(f'제자리 {deg:+.0f}° 회전 시작 전 거부', 'blockrot',
                               f'라이다(/scan) 회전 궤적 검사 — 차체 바닥 사각형·팔 점 5개가 0→{deg:+.0f}° 도는 동안 라이다 점까지 최소 {gap:.2f} m'
                               f'(< 여유 {a.sweep_margin} m), 회전 {at:+.0f}° 지점에서 닿음', pt, gap, dict(cmd_deg=deg, at_deg=round(at, 1)))
            if not rot_wait(deg, f'제자리 {deg:+.0f}° 회전 전 궤적에 라이다 점(차체 기준 x {pt[0]:+.2f}, y {pt[1]:+.2f} m)'):   # ROT-WAIT-01
                raise Blocked(msg, det)
        goal = math.radians(deg)
        wz = min(a.wz, CARRY_WZ * SPD) if CARRY[0] else a.wz     # Lv3 BIN-V2-01 C3: 든 채 회전 ≤ .15 rad/s × SPEED-X2
        tr = Turn()
        ROT_TO[0] = False
        t0 = mono(); gw0 = GWAIT[0]
        while True:
            spin(0.05); check()
            if CARRY[0]:
                carry_watch()                               # C3: 든 채 회전 중에도 팔 전류 900 mA 감시
            done = tr.done()
            if deadline is not None and mono() >= deadline + (GWAIT[0] - gw0):   # ROT-WAIT-01: 기다린 시간은 안 셈
                ROT_TO[0] = True
                RUNLOG.append(dict(rotate_deadline=dict(cmd_deg=deg, done_deg=math.degrees(done))))
                break
            if abs(goal - done) < 0.03:
                break
            if mono() - t0 - (GWAIT[0] - gw0) > abs(deg) / math.degrees(wz) * 2.5 + 2:   # TIMEOUT-RC-01(ROT-WAIT-01: 기다린 시간 뺌): 시간 초과는 따로 표시(돌려주는 값·멈춤은 그대로)
                ROT_TO[0] = True
                RUNLOG.append(dict(rotate_timeout=dict(cmd_deg=round(deg, 1), done_deg=round(math.degrees(done), 1), s=round(mono() - t0, 1))))
                break
            guard_turn(math.degrees(goal - done), done)
            send(0, math.copysign(wz if abs(goal - done) > 0.15 else max(0.08 * SPD, wz * 0.5), goal - done))
        stop(); spin(0.6)
        return math.degrees(tr.done())

    class Turn:
        """odom yaw를 매번 차이로 더해 감(±180° 넘어도 누적, 12-08 360° 회전이 180°에서 꼬이던 결함 수정)."""
        def __init__(self):
            self.prev = pose()[2]; self.acc = 0.0

        def done(self):
            y = pose()[2]
            self.acc += math.remainder(y - self.prev, 2 * math.pi); self.prev = y
            return self.acc

    GWAIT = [0.0]   # ROT-WAIT-01: 기다린 시간 합(회전 시간 한도에서 뺌)

    def wait_band(t, stop_x):
        """WAIT-FACE-01(12-13 5회차 181903: 옆 자리 보러 +82° 돈 채로 기다렸더니 남은 길이 = link1 x − stop_x가 음수 → 띠가 빈 것으로 보고
        '다시 감'(0 s) → 또 막힘 → 둘러보기·옆 자리 돌기를 세 번 되풀이하다 뒤 벽에 걸림). 남은 길이는 지금 방향과 상관없이 link1→대상 거리 − stop_x.
        → (확인된 장애물 칸, 대상 쪽과 방향 차°)."""
        x, y, yaw = pose()
        l1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
        remain = math.hypot(l1[0], l1[1]) - stop_x
        err = math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi))
        return lowobs_band(LOWOBS['cnt'], x, y, t, remain, LOWOBS['item_r']), err

    def front_seen_ok(sf, x, y, c_, s_, f):
        """ROT-FWD-01: 앞으로 f m 갈 길(차체 앞 끝에서). rear_seen_ok와 같은 선: 가운데·옆 끝에서 REAR_TOL 안쪽 선 = 본 빈 칸(F·지나간 칸·출발 구역),
        옆 끝선 = 장애물 칸 아님. → (통과, 걸린 옆 오프셋)."""
        for oy, need_free in ((FOOT[2] + REAR_TOL, True), (0.0, True), (FOOT[3] - REAR_TOL, True), (FOOT[2], False), (FOOT[3], False)):
            p0 = (x + c_ * FOOT[1] - s_ * oy, y + s_ * FOOT[1] + c_ * oy)
            p1 = (p0[0] + c_ * f, p0[1] + s_ * f)
            if need_free:
                if not sf.path_free(p0, p1):
                    return False, oy
            else:
                n = max(1, int(f / (sf.cell / 2)))
                pts = [(p0[0] + (p1[0] - p0[0]) * i / n, p0[1] + (p1[1] - p0[1]) * i / n) for i in range(n + 1)]
                if sf._cells(sf._to_map(pts)) & sf.O:
                    return False, oy
        return True, None

    def front_gap(dist):
        """ROT-FWD-01: 차체 앞 끝에서 dist+.05 m 띠(차체 폭+좌우 .05) 안 라이다 점 중 가장 가까운 거리. 없으면 inf(rear_gap 거울)."""
        X, Y = scan_xy()
        m = (X > FOOT[1] + 0.005) & (X < FOOT[1] + dist + 0.05) & (np.abs(Y) < FOOT[3] + 0.05)
        return float((X[m] - FOOT[1]).min()) if m.any() else float('inf')

    def rot_fwd(remain_deg):
        """ROT-FWD-01(12-13 5회차 181903·182218: 출발 자리 왼뒤 .29 m 벽 때문에 제자리 회전이 막혔는데 물러서면 벽에 더 가까워져 무한 대기 →
        다음 명령(수거함 찾기 회전)도 같은 자리에서 막힘). 물러서기로 안 될 때(빈손만) 앞으로 f(.05 m씩, ≤ ROT_BACK_MAX) 가면 남은 회전 궤적이
        비는지 sweep_gap(shift=−f)로 찾고, 앞길 = 본 빈 칸(front_seen_ok)·앞 라이다 띠 빔·카메라 낮은 장애물 띠 빔일 때만 직진.
        가는 중에도 앞 라이다·낮은 장애물 띠를 봄. 못 하면 지금처럼 기다림. → 기록 dict."""
        rec = dict(remain_deg=round(remain_deg, 1))
        f = None
        for k in range(1, int(round(ROT_BACK_MAX / 0.05)) + 1):
            if sweep_gap(remain_deg, shift=-0.05 * k)[0] >= a.sweep_margin + 0.01:
                f = 0.05 * k; break
        if f is None:
            rec.update(moved=False, why=f'{ROT_BACK_MAX:.2f} m 앞으로 가도 회전 궤적이 안 빔')
            return rec
        x, y, yaw = pose(); c_, s_ = math.cos(yaw), math.sin(yaw)
        sf = SEEN[0] if SEEN[0] is not None else SEEN_PREV[0]
        why = ''
        if sf is None:
            why = '본 바닥 지도 없음'
        else:
            okf, oy = front_seen_ok(sf, x, y, c_, s_, f)
            if not okf:
                why = f'앞 {f:.2f} m(옆 {oy:+.2f})가 본 빈 칸 아님'
        if not why:
            g = front_gap(f)
            if g < float('inf'):
                why = f'앞 {g:.2f} m에 라이다 점'
        if not why:
            far = (x + c_ * 5.0, y + s_ * 5.0)
            hb = lowobs_band(LOWOBS['cnt'], x, y, far, f + 0.05, 0.0)
            if hb:
                why = f'앞 띠에 카메라 장애물 칸 {len(hb)}개'
        rec.update(fwd=round(f, 2))
        if why:
            rec.update(moved=False, why=why)
            return rec
        print(f'[막힘] 앞으로 {f:.2f} m 가면 남은 {remain_deg:+.0f}° 회전 궤적이 빔(앞길 본 빈 칸·라이다·카메라 띠 확인) → 앞으로 감', flush=True)
        x0, y0, _ = pose(); t0 = mono(); stop_why = ''
        while True:
            spin(0.05); check_wheels(); lowobs_tick(); seen_mark()
            x, y, yaw = pose()
            done = math.hypot(x - x0, y - y0)
            if done >= f or mono() - t0 > f / 0.04 + 3:
                break
            g = front_gap(f - done)
            hb = lowobs_band(LOWOBS['cnt'], x, y, (x + math.cos(yaw) * 5.0, y + math.sin(yaw) * 5.0), f - done + 0.05, 0.0)
            if g < float('inf') or hb:
                stop_why = f'앞 {g:.2f} m에 라이다 점' if g < float('inf') else f'앞 띠에 카메라 장애물 칸 {len(hb)}개'
                stop(); print(f'[막힘] {done:.2f} m 간 뒤 {stop_why} → 멈춤', flush=True); break
            send(0.04 * SPD, 0.0)
        stop(); spin(0.5)
        rec.update(moved=True, done=round(done, 3), stop_why=stop_why)
        return rec

    SPOT_HEADS = tuple(sorted(range(-180, 181, 15), key=lambda h: (abs(h), -h)))   # ROT-BLOCK-03(Claude 제안값): 0, +15, −15, … ±180°

    def strip_obst_free(sf, x, y, c_, s_, f):
        """ROT-BLOCK-03: 차체 앞 끝에서 f+.05 m, 차체 폭 + 옆 .05 띠에 본 바닥 장애물 칸(지나간 칸 R은 뺌)이 없나."""
        O = small_obst_cells(sf)   # 벽·칸막이 큰 덩어리는 라이다 띠가 봄
        if not O:
            return True
        S_, L_ = np.meshgrid(np.arange(FOOT[1], FOOT[1] + f + 0.05 + 1e-9, sf.cell / 2),
                             np.arange(FOOT[2] - 0.05, FOOT[3] + 0.05 + 1e-9, sf.cell / 2), indexing='ij')
        px, py = x + c_ * S_ - s_ * L_, y + s_ * S_ + c_ * L_
        return not (sf._cells(sf._to_map(np.stack([px.ravel(), py.ravel()], 1))) & O)

    def spot_plan(max_f, min_f, prefer_far, tag):
        """ROT-BLOCK-03(12-13 10회차 다시 222804: 수거함 찾기 바퀴 사이 relocate(.30 앞)가 앞 라이다만 보고 가서 누운 초코에몽
        (라이다 .132 아래, 본 바닥 지도·기억 표에는 있음) 3 cm 앞에 섬 → 제자리 회전 불가 → 치우기 거부(보기 자세) → 무한 대기).
        지금 자리에서 돌 수 있는 방향(sweep_reach: 라이다 + 기억 칸) 안에서 h°로 돌아 f m 곧게 가면
        ① 길 띠에 본 바닥 장애물 칸 없음 ② 그 방향 라이다 띠 빔 ③ 카메라 낮은 장애물 띠 빔 ④ 간 자리에서 360° 회전 궤적 빔(라이다 + 기억 칸).
        → (h, f, 기록) 또는 (None, None, 기록). 방향은 |h| 작은 것부터, 거리는 prefer_far면 먼 것부터."""
        rec = dict(tag=tag, max_f=max_f, min_f=min_f, tried=0)
        sf = SEEN[0] if SEEN[0] is not None else SEEN_PREV[0]
        if sf is None:
            rec['why'] = '본 바닥 지도 없음'
            return None, None, rec
        x, y, yaw = pose()
        X, Y = scan_xy()
        own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
        X, Y = X[~own], Y[~own]
        reach_l = sweep_reach(180.0, a.sweep_margin)
        reach_r = sweep_reach(-180.0, a.sweep_margin)
        rec.update(reach_l=round(reach_l, 1), reach_r=round(reach_r, 1))
        n = int(round((max_f - min_f) / 0.05))
        fs = [round(min_f + 0.05 * k, 3) for k in range(n + 1)]
        if prefer_far:
            fs = fs[::-1]
        for h in SPOT_HEADS:
            if (h > 0 and h > reach_l - SEARCH_REACH_PAD_DEG) or (h < 0 and -h > reach_r - SEARCH_REACH_PAD_DEG):
                continue
            hr = math.radians(h)
            c_, s_ = math.cos(yaw + hr), math.sin(yaw + hr)
            ch, sh = math.cos(-hr), math.sin(-hr)
            Xh, Yh = ch * X - sh * Y, sh * X + ch * Y
            for f in fs:
                rec['tried'] += 1
                if not strip_obst_free(sf, x, y, c_, s_, f):
                    continue
                if ((Xh > FOOT[1] + 0.005) & (Xh < FOOT[1] + f + 0.05) & (np.abs(Yh) < FOOT[3] + 0.05)).any():
                    continue
                if lowobs_band(LOWOBS['cnt'], x, y, (x + c_ * 5.0, y + s_ * 5.0), f + 0.05, 0.0):
                    continue
                g = sweep_gap(360.0, dest=(f * math.cos(hr), f * math.sin(hr)))[0]
                if g < a.sweep_margin + 0.01:
                    continue
                rec.update(h=h, f=f, gap=round(g, 3))
                return h, f, rec
        rec['why'] = '돌 수 있는 방향으로 곧게 가서 360° 돌 수 있는 자리 없음(본 장애물 칸·라이다·카메라 띠·도착 자리 회전 궤적)'
        return None, None, rec

    def spot_go(h, f, label):
        """ROT-BLOCK-03: h° 돌고(rotate가 회전 궤적 다시 검사) f m 곧게(가는 중 앞 라이다·카메라 낮은 장애물 띠, rot_fwd와 같음). → 움직였나."""
        try:
            if abs(h) >= 2:
                rotate(h)
        except Blocked as e:
            print(f'[{label}] {h:+d}° 회전 거부({e}) → 안 옮김', flush=True)
            RUNLOG.append(dict(spot_go=dict(label=label, h=h, f=f, moved=False, why=str(e)[:160])))
            return False
        x0, y0, _ = pose(); t0 = mono(); stop_why = ''; done = 0.0
        while True:
            spin(0.05); check_wheels(); lowobs_tick(); seen_mark()
            x, y, yaw = pose()
            done = math.hypot(x - x0, y - y0)
            if done >= f or mono() - t0 > f / 0.04 + 3:
                break
            g = front_gap(f - done)
            hb = lowobs_band(LOWOBS['cnt'], x, y, (x + math.cos(yaw) * 5.0, y + math.sin(yaw) * 5.0), f - done + 0.05, 0.0)
            if g < float('inf') or hb:
                stop_why = f'앞 {g:.2f} m에 라이다 점' if g < float('inf') else f'앞 띠에 카메라 장애물 칸 {len(hb)}개'
                stop(); print(f'[{label}] {done:.2f} m 간 뒤 {stop_why} → 멈춤', flush=True); break
            send(0.04 * SPD, 0.0)
        stop(); spin(0.5)
        RUNLOG.append(dict(spot_go=dict(label=label, h=h, f=f, moved=True, done=round(done, 3), stop_why=stop_why)))
        return True

    def rot_back(remain_deg):
        """ROT-BACK-01(12-13 평가 3회차 161627: 콜라 찾기 회전이 오른앞 .30 m 세운 페트에 막혀 무한 대기 — 출발점에서 다시 해도 같은 자리).
        ROT_BACK_WAIT_S 동안 그대로 막혀 있으면(빈손일 때만) 남은 회전이 비는 가장 짧은 후진 b(.05 m씩, ≤ ROT_BACK_MAX)를 sweep_gap(shift=b)로 찾고,
        setaside_see와 같은 확인(본 빈 칸 세 줄 + forward_back 뒤 라이다)으로 물러섬. 못 하면 지금처럼 기다림. → 기록 dict."""
        rec = dict(remain_deg=round(remain_deg, 1))
        b = None
        for k in range(1, int(round(ROT_BACK_MAX / 0.05)) + 1):
            if sweep_gap(remain_deg, shift=0.05 * k)[0] >= a.sweep_margin + 0.01:
                b = 0.05 * k; break
        if b is None:
            rec.update(backed=False, why=f'{ROT_BACK_MAX:.2f} m 물러서도 회전 궤적이 안 빔')
        else:
            x, y, yaw = pose(); c_, s_ = math.cos(yaw), math.sin(yaw)
            ok_b, why_b = True, ''
            sf = SEEN[0] if SEEN[0] is not None else SEEN_PREV[0]   # SEEN-KEEP-01: 지도 없는 실행(--turn·태그 조사)은 같은 launch 앞 지도로 뒤를 봄
            if sf is None:
                ok_b, why_b = False, '본 바닥 지도 없음'
            else:
                okr, oy = rear_seen_ok(sf, x, y, c_, s_, b)   # REAR-EDGE-01
                if not okr:
                    ok_b, why_b = False, f'뒤 {b:.2f} m(옆 {oy:+.2f})가 본 빈 칸 아님'
            if ok_b:
                ok_b = bool(forward_back(b)); why_b = '' if ok_b else '뒤 라이다에 물체'
            rec.update(back=round(b, 2), backed=ok_b, why=why_b)
        if rec.get('backed'):
            print(f"[막힘] 물체로 보고 {rec['back']:.2f} m 물러섬 → 다시 돎", flush=True)
            return rec
        print(f"[막힘] 물체로 보고 물러서기 못 함({rec['why']}) → 앞으로 가서 돌 수 있나 봄", flush=True)
        fw = rot_fwd(remain_deg)   # ROT-FWD-01
        rec['fwd'] = fw
        if fw.get('moved'):
            print(f"[막힘] 앞으로 {fw['done']:.2f} m 감 → 다시 돎", flush=True)
        else:
            print(f"[막힘] 앞으로도 못 감({fw['why']}) — 계속 기다림", flush=True)
        return rec

    def rot_wait(remain_deg, what):
        """ROT-WAIT-01(12-11 밤 실물 7회 종료 5 — 몸 옆 .29~.31 m 작은 점, 어댑터 선·사람으로 보임): 정지해서 회전 궤적이 빌 때까지
        기다림(12-10 사용자 '평소 막힘은 우회/없으면 무한 대기'). 비고 ROT_WAIT_CLEAR_S 지나면 True. --guard(자동 교사)는 a.guard_wait 넘으면 False."""
        stop()
        t0 = mono(); last_p = 0.0; clear = None; tried_back = False
        print(f'[막힘] {what} — 비킬 때까지 정지해서 기다림(무한 대기, 멈추려면 Ctrl+C)', flush=True)
        while True:
            spin(0.1); check()
            if CARRY[0]:
                carry_watch()
            g = sweep_gap(remain_deg, detail=True)[0]
            if g >= a.sweep_margin:
                clear = clear or mono()
                if mono() - clear >= ROT_WAIT_CLEAR_S:
                    break
            else:
                clear = None
            el = mono() - t0
            if not tried_back and not CARRY[0] and el >= ROT_BACK_WAIT_S and clear is None:
                tried_back = True
                rb = rot_back(remain_deg)
                RUNLOG.append(dict(rot_back=rb))
                continue
            if a.guard and el > a.guard_wait:
                RUNLOG.append(dict(rot_wait=dict(what=what, s=round(el, 1), cleared=False)))
                return False
            if el - last_p >= 15:
                print(f'[막힘] 아직 막힘 {el:.0f} s — 기다리는 중', flush=True); last_p = el
        w = mono() - t0
        GWAIT[0] += w
        RUNLOG.append(dict(rot_wait=dict(what=what, s=round(w, 1), cleared=True)))
        print(f'[막힘] 비켜짐({w:.0f} s 기다림) → 계속 돎', flush=True)
        return True

    def guard_turn(remain_deg, done):
        """남은 회전 궤적 검사(0.3 s마다). 막히면 어느 점(차체 기준)인지 출력하고 정지.
        guard_turn.on_block(remain_deg, done, gap, at, pt)이 True면 기다리지 않고 돌아감(찾기 회전의 SEARCH-REV-01·SETASIDE-ROT-01).
        갈고리는 search_cont가 guard_turn을 부르는 동안만 걸고(그 밖 회전 — rotate·치우기·의심 돌려 보기 — 에는 없음), 부르는 동안은 비움
        (치우기 안의 회전이 다시 이 갈고리로 들어가지 않게). 함수 속성이라 시험이 guard_turn을 다른 함수로 바꿔 끼워도 됨."""
        now = time.monotonic()
        if now - GUARD_T[0] < 0.3:
            return
        GUARD_T[0] = now
        g2, at2, pt = sweep_gap(remain_deg, detail=True)
        if g2 < a.sweep_margin - 0.01:
            stop()
            msg = (f'회전 {math.degrees(done):+.0f}°에서 멈춤: 남은 회전 {at2:+.0f}° 지점에서 라이다 점(차체 기준 x {pt[0]:+.2f}, y {pt[1]:+.2f} m)과 '
                   f'{g2:.2f} m — 사람·물체가 가까이 왔거나 바퀴가 미끄러짐(확인 뒤 다시 명령)')
            det = block_report(f'제자리 회전 중 {math.degrees(done):+.0f}°에서 멈춤(남은 {remain_deg:+.0f}°)', 'blockrot',
                               f'라이다(/scan) 남은 회전 궤적 검사(0.3 s마다) — 남은 {at2:+.0f}° 지점에서 차체·팔과 라이다 점 {g2:.2f} m'
                               f'(< {a.sweep_margin - 0.01:.2f} m)', pt, g2, dict(done_deg=round(math.degrees(done), 1), remain_deg=round(remain_deg, 1)))
            ob = getattr(guard_turn, 'on_block', None)
            if ob is not None:   # SEARCH-REV-01·SETASIDE-ROT-01
                guard_turn.on_block = None
                try:
                    if ob(remain_deg, done, g2, at2, pt):
                        return
                finally:
                    guard_turn.on_block = ob
            if rot_wait(remain_deg, f'회전 {math.degrees(done):+.0f}°에서 남은 궤적에 라이다 점(차체 기준 x {pt[0]:+.2f}, y {pt[1]:+.2f} m)'):   # ROT-WAIT-01
                return
            raise Blocked(msg, det)
    GUARD_T = [0.0]

    def cam_view():
        """D435가 지금 보는 가로 방향: (차체 기준 방위°, 가로 시야 반각°, 카메라 xy). 모르면 None."""
        try:
            c = S['color'][-1] if S['color'] else None
            if c is None or S['info'] is None:
                return None
            T = tf_to_mat(buf.lookup_transform('base_footprint', c.header.frame_id, Time(), timeout=Duration(seconds=0.2)))
            half = math.degrees(math.atan2(S['info'].width / 2.0, S['info'].k[0]))
            return math.degrees(math.atan2(T[1][2], T[0][2])), half, (T[0][3], T[1][3])
        except Exception:   # noqa: BLE001 — 기록용
            return None

    def scan_snapshot(d, base, mark=None):
        """라이다 점을 위에서 본 그림(위=차체 앞, 1 px=5 mm, 2 m×2 m)과 점 목록 JSON → (png 경로, json 경로). 실패해도 동작은 계속."""
        try:
            X, Y = scan_xy(raw=True)   # 기록은 모든 점, LIDAR-CLUSTER-01로 뺀 점은 thin에 따로
            thin = ~lidar_cluster_keep(X, Y)
            keep = (np.abs(X) < 1.5) & (np.abs(Y) < 1.5)
            jp = os.path.join(d, base + '_scan.json')
            with open(jp, 'w') as f:
                json.dump(dict(frame='base_footprint(앞 +x, 왼 +y)', foot=FOOT, mark=mark,
                               points=[[round(float(x), 3), round(float(y), 3)] for x, y in zip(X[keep], Y[keep])],
                               thin=[[round(float(x), 3), round(float(y), 3)] for x, y in zip(X[keep & thin], Y[keep & thin])],
                               cluster=dict(min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D)), f)
            if cv2 is None:
                return None, jp
            n, px = 400, 0.005
            img = np.full((n, n, 3), 255, np.uint8)

            def uv(x, y):
                return int(n / 2 - y / px), int(n / 2 - x / px)
            cs = [(FOOT[1], FOOT[3]), (FOOT[1], FOOT[2]), (FOOT[0], FOOT[2]), (FOOT[0], FOOT[3])]
            cv2.polylines(img, [np.array([uv(*q) for q in cs], np.int32)], True, (0, 0, 0), 1)
            cv2.arrowedLine(img, uv(0, 0), uv(FOOT[1] + 0.12, 0), (0, 0, 0), 1)
            try:
                for ax, ay, rad in arm_xy():
                    cv2.circle(img, uv(ax, ay), max(1, int(rad / px)), (200, 120, 0), 1)
            except Exception:   # noqa: BLE001
                pass
            for x, y, th in zip(X, Y, thin):
                if abs(x) < 1.0 and abs(y) < 1.0:
                    u, v = uv(x, y)
                    cv2.circle(img, (u, v), 1, (0, 200, 255) if th else (120, 120, 120), -1)   # 주황 = 가늘어 장애물로 안 봄
            if mark is not None:
                cv2.circle(img, uv(*mark), 6, (0, 0, 255), 2)
            cv2.putText(img, 'up = robot front, red = blocking point', (4, 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (0, 0, 0), 1)
            pp = os.path.join(d, base + '_scan.png')
            cv2.imwrite(pp, img)
            return pp, jp
        except Exception as e:   # noqa: BLE001
            print(f'[막힘] 라이다 그림 저장 실패: {e!r}', flush=True)
            return None, None

    def block_report(what, tag, sensor, pt=None, gap=None, extra=None):
        """12-10 사용자: 막혀서 끝낼 때 상세 기록 — 무엇이 막혔나, 어느 방향(차체 기준), 무엇으로 감지했나, D435 사진·라이다 그림 경로."""
        det = dict(what=what, sensor=sensor, gap_m=None if gap is None else round(gap, 3), extra=extra)
        lines = [f'[막힘] {what} → 종료 코드 5', f'  감지 수단: {sensor}']
        if pt is not None:
            sd, b = side_of(*pt)
            dc = math.hypot(*pt)
            det.update(point_base_xy=[round(pt[0], 3), round(pt[1], 3)], bearing_deg=round(b, 1), side=sd, dist_center_m=round(dc, 3))
            lines.append(f'  장애물 방향: 차체 기준 {sd}(방위 {b:+.0f}°, 0°=앞 +90°=왼), 점 x {pt[0]:+.2f} y {pt[1]:+.2f} m, 차체 중심에서 {dc:.2f} m'
                         + (f', 차체·팔과 간격 {gap:.2f} m' if gap is not None else ''))
        cvw = cam_view()
        name = save_photo(tag, 'item', dict(block=det))
        d = photo_dir()
        if name:
            det['d435_photo'] = os.path.join(d, name + '.jpg')
            det['d435_depth'] = os.path.join(d, name + '_depth.png')
        if cvw is not None and pt is not None:
            cb, half, cxy = cvw
            pb = math.degrees(math.atan2(pt[1] - cxy[1], pt[0] - cxy[0]))
            inview = abs(math.degrees(math.remainder(math.radians(pb - cb), 2 * math.pi))) <= half
            det.update(d435_bearing_deg=round(cb, 1), d435_half_fov_deg=round(half, 1), in_d435_view=bool(inview))
            where = '화면 안(가로 방향만 판단)' if inview else '화면 밖 — 사진에는 안 보일 수 있음'
            lines.append(f'  D435(감지에는 안 씀, 참고 사진): 카메라 방위 {cb:+.0f}°·가로 ±{half:.0f}° → 장애물 {where}')
        lines.append(f'  D435 사진: {det.get("d435_photo") or "저장 안 됨(--no-photo·디스크·실패)"}'
                     + (f' (깊이 {det["d435_depth"]})' if name else ''))
        pp, jp = scan_snapshot(d, name or f'{tag}_{time.strftime("%y%m%d%H%M%S")}', None if pt is None else (pt[0], pt[1]))
        det.update(scan_png=pp, scan_json=jp)
        lines.append(f'  라이다 위에서 본 그림: {pp} (점 목록 {jp})')
        lines.append(f'  콘솔 로그: {CONSOLE[0]}, 보고서: ~/p3_demo_search/reports/pick_{RUN_ID[0]}.json')
        print('\n'.join(lines), flush=True)
        RUNLOG.append(dict(block=det))
        return det

    LIDAR_XY = [None]

    def lidar_xy():
        if LIDAR_XY[0] is None:
            T = tf_to_mat(buf.lookup_transform('base_footprint', S['scan'].header.frame_id, Time(), timeout=Duration(seconds=0.3)))
            LIDAR_XY[0] = (T[0][3], T[1][3])
        return LIDAR_XY[0]

    RELOC_BACKS = (0.0, 0.10, 0.20, 0.30)
    RELOC_HEADS = tuple(sorted([h for h in range(15, 181, 15)] + [-h for h in range(15, 180, 15)], key=lambda h: (abs(h), -h)))

    def relocate(dist):
        """12-10 사용자: 앞으로 못 가면 후진 뒤 회전해서 나아갈 수 있는지 확인 → 되면 (후진)·회전·전진, 안 되면 Blocked(5, 상세 기록).
        후진은 뒤 띠(rear_gap) 비었을 때만, 회전은 sweep_gap(후진한 자리 기준) 여유, 앞은 Pi 정지 계산을 돈 뒤 자리로 옮겨 front_clear 이상.
        라이다만(바닥 위 .132 m 아래 낮은 물체는 못 봄 — 지금 다른 이동과 같음).
        ROT-BLOCK-03: 본 바닥 지도가 있으면 spot_plan(길 띠 장애물 칸·라이다·카메라 띠·도착 자리 360° 회전 궤적)으로 고른 자리로만 옮김.
        자리가 없으면 라이다만으로 가지 않고 Blocked(5). 지도가 없을 때만 예전 방식."""
        h, f, prec = spot_plan(dist, RELOC_MIN_F, True, 'relocate')
        RUNLOG.append(dict(relocate_spot=prec))
        if h is not None:
            print(f'[옮겨 찾기] {h:+d}° 돌아 {f:.2f} m 앞으로(길에 본 장애물 칸·라이다·카메라 띠 없음, 간 자리에서 360° 돌 수 있음)', flush=True)
            if spot_go(h, f, '옮겨 찾기'):
                return True
        if prec.get('why') != '본 바닥 지도 없음':
            det = block_report('옮겨 찾기 자리 없음(ROT-BLOCK-03)', 'blockfwd',
                               f'본 바닥 지도·라이다·카메라 띠로 {RELOC_MIN_F:.2f}~{dist:.2f} m 옮길 자리 없음: {prec.get("why", "회전 거부")}',
                               None, None, dict(spot=prec))
            raise Blocked('옮겨 찾기 자리 없음', det)
        f0 = front()
        if f0 >= a.front_clear and forward(dist):
            return True
        X, Y = scan_xy()
        own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
        X, Y = X[~own], Y[~own]
        lid = lidar_xy()
        tried, plan = [], None
        for b in RELOC_BACKS:
            if b > 0:
                rg = rear_gap(b)
                if rg < float('inf'):
                    tried.append(dict(back=b, why=f'뒤 띠 {rg:.2f} m에 물체 → 후진 {b} m 못 함')); break
            n_front, n_sweep, best = 0, 0, None
            for h in RELOC_HEADS:
                pf, _ = front_pt_xy(X, Y, math.radians(h), b, lid)
                if pf < a.front_clear:
                    continue
                n_front += 1
                g, at = sweep_gap(h, shift=b)
                if g < a.sweep_margin:
                    n_sweep += 1; continue
                if best is None or pf > best[1] + 0.05:
                    best = (h, pf, g)
            tried.append(dict(back=b, heads_front_ok=n_front, heads_sweep_blocked=n_sweep, best=None if best is None else
                              dict(turn_deg=best[0], front_after=round(best[1], 2), sweep_gap=round(best[2], 3))))
            if best is not None:
                plan = (b, best[0], best[1]); break
        RUNLOG.append(dict(relocate=dict(front=round(f0, 3), need=a.front_clear, tried=tried, plan=plan)))
        if plan is not None:
            b, h, pf = plan
            print(f'[전진 막힘] 앞 {f0:.2f} m(< {a.front_clear}) → {"후진 " + str(b) + " m 뒤 " if b else ""}{h:+d}° 돌면 앞 {pf:.2f} m 예상 → 그렇게 진행', flush=True)
            save_photo('reloc', 'item', dict(front=round(f0, 3), back=b, turn=h, front_after=round(pf, 3)))
            if b and not forward_back(b):
                pass   # 뒤가 그새 막힘 → 제자리에서 회전 가능성은 아래 rotate가 다시 검사
            rotate(h)
            if forward(dist):
                return True
            f0 = front()
        fp, fpt = front_pt_xy(X, Y, 0.0, 0.0, lid)
        summ = '; '.join(f'후진 {t["back"]} m: ' + (t['why'] if 'why' in t else f'앞 트인 방향 {t["heads_front_ok"]}개 중 회전 막힘 {t["heads_sweep_blocked"]}개')
                         for t in tried)
        det = block_report('전진 못 함(후진·회전 뒤에도 앞이 막힘)', 'blockfwd',
                           f'라이다(/scan) 앞 ±20° 3번째 가까운 점 {f0:.2f} m (< 전진 기준 {a.front_clear} m, Pi .30 m 정지와 같은 계산). '
                           f'확인한 것: {summ}', fpt, None, dict(front=round(f0, 3), tried=tried))
        raise Blocked(f'앞 {f0:.2f} m, 후진·회전으로도 나아갈 방향 없음', det)

    def forward(dist):
        f = front()
        if f < a.front_clear:
            return False
        x0, y0, _ = pose()
        t0 = mono()
        while True:
            spin(0.05); check()
            x, y, _ = pose()
            if math.hypot(x - x0, y - y0) >= dist or front() < a.front_clear - 0.15 or mono() - t0 > dist / a.vx * 2 + 2:
                break
            send(a.vx, 0)
        stop(); spin(0.6)
        return True

    def pick_measure_decision(stage, t, res, why, face_center_fn, target_of_fn):
        """12-10 B1: 집기 전 측정 판정. 실패면 (None, 사유) — 처음 값으로 계속하지 않는다(12-08 콜라·초코에몽 실패 원인).
        stage: 'remeasure'(다시 재기) | 'final'(집는 자리 마지막 재기). 성공이면 (새 중심, 사유)."""
        if not res:
            return None, f'{stage} 실패({why}) → 집기 안 함(팔 안 내림)'
        t2 = face_center_fn(target_of_fn(res), res)
        return t2, f'{stage} 성공({why}): 이전 값과 {math.dist(t, t2) * 100:.1f} cm 차이 → 새 값 사용'

    def target_of(res):
        xy = [f['candidates'][0]['xy'] for f in res if f.get('ok') and f.get('candidates')]
        return (float(np.median([p[0] for p in xy])), float(np.median([p[1] for p in xy]))) if xy else None


    # ---------------- 집기 ----------------
    import arm_ik
    if os.environ.get('ARM_IK_LIM', 'r6').lower() != 'r6' or arm_ik.LIM is not arm_ik.LIM_R6:
        print('ARM_IK_LIM이 r6가 아님 → 중단(launch 한계를 넓혔으므로 R6는 IK만 지킴, Lv3 T2)'); return 2
    poses = json.load(open(os.path.expanduser('~/arm_poses.json')))
    OFF = [float(poses['_j1_front'])] + [float(v) for v in poses['_offsets']]
    B_REF = [1.333, -0.27303, 1.10982, -0.80752]
    FRONT_REF = [0.0, -0.27303, 1.10982, -0.80752]

    def home_of(q):
        for name, ref in (('front', FRONT_REF), ('B', B_REF)):
            if max(abs(x - y) for x, y in zip(q, ref)) <= 0.15:
                return name
        return None

    def leave_home(q0):
        """시작 자세 → 집기 쪽. 정면이면 바로 IK 자세로 가도 손이 목표보다 낮아지지 않음(PC 계산), B면 예전 두 단계."""
        if home_of(q0) == 'B':
            arm_to([q0[0], q0[1], 0.0, 0.0], 3.0, 'B에서 팔뚝 펴기', tol=0.2)
            arm_to([0.0, q0[1], 0.0, 0.0], 3.0, '정면으로 돌리기', tol=0.2)

    def snap_home(label):
        """12-10 밤 자동 교사: 집기 뒤 '시작 자세 복귀'가 처진 실제값을 목표로 써서 실행마다 처짐이 쌓임
        (j2 −.249 → −.221 → −.183, 카메라 7.6° 더 아래) → 코크 윗부분이 화면 밖 → '화면 가장자리에 걸림'으로 2회 다 못 찾음.
        찾기 전에 정면·B 근처면 설계 자세(FRONT_REF·B_REF)로 다시 맞춘다. 근처가 아니면 그대로 두고 알림."""
        q, _ = logical_now()
        h = home_of(q)
        if h is None:
            print(f'[팔] {label}: 정면·B 근처가 아님 {[round(v, 3) for v in q]} → 그대로', flush=True)
            RUNLOG.append(dict(snap_home=label, home=None, q=[round(v, 4) for v in q])); return
        ref = list(FRONT_REF if h == 'front' else B_REF)
        err = max(abs(x - y) for x, y in zip(q, ref))
        RUNLOG.append(dict(snap_home=label, home=h, err=round(err, 4), q=[round(v, 4) for v in q]))
        if err > 0.01:
            arm_to(ref, 3.0, f'{label}: 설계 {h} 자세로 다시 맞춤(오차 {err:.3f})', tol=0.10)
        ARM0[0] = arm(); ARM_FREE[0] = False

    def go_home(q0, label='시작 자세 복귀'):
        if home_of(q0) == 'B':
            arm_to([0.0, q0[1], 0.0, 0.0], 2.5, '정면 위로', tol=0.2)
            arm_to([q0[0], q0[1], 0.0, 0.0], 3.0, '왼쪽으로', tol=0.2)
        arm_to(q0, 2.5, label, tol=0.15)
    ARM_J = ['joint1', 'joint2', 'joint3', 'joint4']
    ARM_HIST = [None]   # ROT-BLOCK-02 D3: grasp_tail 시작~닫기 전 {q0, goals}

    EFFORT_OK = [False]
    START = [None]   # BIN-RESET-01: 출발 자세 odom (x, y, yaw) — LO가 고침
    RTRAIL = [None]  # BIN-RESET-02: 출발부터 지나온 길 전체(odom, LO가 고침) — 출발 자리로 되짚어 돌아갈 때
    PLACED = [None]  # BIN-RESET-02: 원위치로 놓은 물품 자리(odom, LO가 고침)
    RUNLOG = [dict(speed=dict(factor=SPD, vx=round(a.vx, 3), wz=round(a.wz, 3), search_wz=round(a.search_wz, 3), carry_wz=round(CARRY_WZ * SPD, 3)))]   # SPEED-X2

    # ---------------- 12-08: 기록 사진(사용자 지시) ----------------
    # 한 launch에서 찍은 사진은 같은 폴더: start_pick_demo.sh가 ~/p3_demo_search/photos/launch_<시각>을 만들고 CURRENT에 경로를 적음.
    # 이름: <물품><동작>_<YYMMDDHHMM>(.jpg 컬러, _depth.png 16비트 mm, .json 자세·후보). 같은 이름이면 _2, _3.
    PHOTO_ROOT = os.path.expanduser('~/p3_demo_search/photos')
    PHOTO_MIN_FREE_MB = 550        # smooth_arm_move 시작 조건(500 MB)을 지키려고 그보다 위에서 멈춤
    ITEM_SHORT = {'coke250': 'coke', 'pokeball_soda220_label': 'pokeball', 'pokeball_soda220_nolabel': 'pokeballclear',
                  'chocoemong190_choco': 'choco', 'chocoemong190_matcha': 'matcha'}
    PHOTO_N = [0]
    PHOTO_SLOW_S = 1.0
    PHOTO_CARRY_TAGS = ('carry', 'carrywp', 'blocked', 'detour', 'binalign', 'binputback', 'bindrop')   # 물품을 든 채 찍는 사진(Lv3는 carrywp·blocked 지정, 나머지도 든 채라 같이 봄)

    def photo_dir():
        if a.photo_dir:   # 12-10 자동 교사 회차 폴더
            d = os.path.expanduser(a.photo_dir)
            os.makedirs(d, exist_ok=True)
            return d
        try:
            d = open(os.path.join(PHOTO_ROOT, 'CURRENT')).read().strip()
        except OSError:
            d = ''
        if not d or not os.path.isdir(d):
            d = os.path.join(PHOTO_ROOT, time.strftime('nolaunch_%y%m%d%H%M%S'))
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(PHOTO_ROOT, 'CURRENT'), 'w') as f:
                f.write(d)
        return d

    def save_photo(tag, kind='item', extra=None):
        """지금 컬러·깊이 한 쌍을 저장. 실패해도 동작은 계속(기록용)."""
        if a.no_photo:
            return None
        t_ph = time.monotonic()   # Lv3 PHOTO-LOG P1: 사진마다 걸린 시간(12-07 SD 쓰기 4.27 s 멈춤 전례)
        try:
            import shutil
            import cv2
            free = shutil.disk_usage(PHOTO_ROOT if os.path.isdir(PHOTO_ROOT) else os.path.expanduser('~')).free / 2**20
            if free < PHOTO_MIN_FREE_MB:
                print(f'[사진] 디스크 여유 {free:.0f} MB < {PHOTO_MIN_FREE_MB} → 저장 안 함', flush=True); return None
            spin(0.15)
            if not S['color']:
                return None
            c = S['color'][-1]
            dm = min(S['depth'], key=lambda x: abs(stamp_s(x) - stamp_s(c))) if S['depth'] else None
            h, w = c.height, c.width
            ch = 3 if c.encoding in ('rgb8', 'bgr8') else None
            if ch is None:
                return None
            img = np.frombuffer(bytes(c.data), np.uint8).reshape(h, c.step)[:, :w * 3].reshape(h, w, 3)
            if c.encoding == 'rgb8':
                img = img[:, :, ::-1]
            d = photo_dir()
            who = 'bin' if kind == 'bin' else ITEM_SHORT.get(a.item, 'item')
            base = f'{who}{tag}_{time.strftime("%y%m%d%H%M")}'
            k = 1; name = base
            while os.path.exists(os.path.join(d, name + '.jpg')):
                k += 1; name = f'{base}_{k}'
            cv2.imwrite(os.path.join(d, name + '.jpg'), np.ascontiguousarray(img), [cv2.IMWRITE_JPEG_QUALITY, 92])
            if dm is not None and dm.encoding in ('16UC1', 'mono16'):
                dep = np.frombuffer(bytes(dm.data), np.uint16).reshape(dm.height, dm.step // 2)[:, :dm.width]
                cv2.imwrite(os.path.join(d, name + '_depth.png'), np.ascontiguousarray(dep))
            js = S['js']
            meta = dict(name=name, tag=tag, kind=kind, item=a.item, orientation=a.orientation, t=time.strftime('%Y-%m-%dT%H:%M:%S'),
                        color_stamp=stamp_s(c), depth_stamp=stamp_s(dm) if dm is not None else None,
                        odom_xyyaw=[round(v, 4) for v in pose()] if S['odom'] else None,
                        joints=dict(zip(js.name, [round(v, 4) for v in js.position])) if js else None,
                        K=list(S['info'].k) if S['info'] else None, run=RUN_ID[0], extra=extra,
                        save_s_before_meta=round(time.monotonic() - t_ph, 3))
            with open(os.path.join(d, name + '.json'), 'w') as f:
                json.dump(meta, f, ensure_ascii=False, default=str)
            PHOTO_N[0] += 1
            took = round(time.monotonic() - t_ph, 3)
            RUNLOG.append(dict(photo=name, dir=d, save_s=took))
            if tag in PHOTO_CARRY_TAGS and took > PHOTO_SLOW_S:   # 판단·동작은 그대로, 기록만(Lv3 P1)
                RUNLOG.append(dict(photo_slow_warning=dict(name=name, tag=tag, save_s=took, limit_s=PHOTO_SLOW_S)))
                print(f'[사진] 경고: 든 채 사진 저장 {took:.2f} s > {PHOTO_SLOW_S} s(SD 쓰기 느림 의심)', flush=True)
            print(f'[사진] {name}', flush=True)
            return name
        except Exception as e:  # noqa: BLE001 — 사진 실패는 기록만
            print(f'[사진] 저장 실패: {e!r}', flush=True)
            return None

    def effort_ma():
        m = S['js']
        if m is None or len(m.effort) != len(m.name):
            return None
        e = dict(zip(m.name, m.effort))
        v = [e.get(j) for j in ARM_J]
        if any(x is None or not math.isfinite(x) for x in v):
            return None
        EFFORT_OK[0] = True
        return v

    def logical_now():
        m = dict(zip(S['js'].name, S['js'].position))
        return [m[j] - o for j, o in zip(ARM_J, OFF)], m.get('gripper_left_joint')

    def dmsg(t):
        return DurMsg(sec=int(t), nanosec=int((t - int(t)) * 1e9))

    def js_period():
        ts = list(S.get('js_t', []))
        if len(ts) < 5:
            return None
        d = sorted(b - a for a, b in zip(ts, ts[1:]))
        return round(d[len(d) // 2], 3)

    def arm_to(q, dur, label, tol=0.15):
        ARM_GOAL[0] = dict(arm=[round(float(v), 4) for v in q], grip=(ARM_GOAL[0] or {}).get('grip'), label=label)
        if ARM_HIST[0] is not None:   # ROT-BLOCK-02 D3: 집기 접근 중(닫기 전) 보낸 팔 목표(--home 되짚기용)
            ARM_HIST[0]['goals'].append(dict(label=label, q=[round(float(v), 4) for v in q]))
        af_stage('arm:' + label)
        raw = [v + o for v, o in zip(q, OFF)]
        if any(abs(v) > math.pi - 0.05 for v in raw):
            raise Abort(f'{label}: 모터 범위 밖 {raw}')
        cur0, _ = logical_now(); effort_ma()
        dur = dur / SPD                                            # SPEED-X2: 팔 이동 시간 1/SPEED
        need = 3.0 / SPD * max(abs(x - y) for x, y in zip(q, cur0))      # Lv3 6: Δq/dur × .15 s ≤ .05 rad → SPEED-X2로 ≤ .05×SPEED rad
        if need > dur:
            dur = need
        dur = max(dur, 3.0) if not EFFORT_OK[0] else dur          # effort 못 받으면 dur ≥ 3 s
        print(f'  팔 {label}: 논리 {[round(v, 3) for v in q]} ({dur:.1f}s, joint_states 주기 {js_period()} s)', flush=True)
        ARM_FREE[0] = True
        arm_pub.publish(JointTrajectory(joint_names=ARM_J, points=[JointTrajectoryPoint(
            positions=raw, velocities=[0.0] * 4, time_from_start=dmsg(dur))]))
        t0 = time.monotonic(); peak = 0.0
        while time.monotonic() - t0 < dur + 0.8:
            spin(0.05)
            if time.monotonic() - S['t'].get('js', 0) > 1.0:
                raise Abort('joint_states 끊김')
            ma = effort_ma()
            if ma is not None:
                peak = max(peak, max(abs(x) for x in ma))
                if peak > 900:
                    hold(); raise Abort(f'{label}: 팔 전류 {[round(x) for x in ma]} mA > 900 → 그 자리 유지')
        RUNLOG.append(dict(arm=label, dur=round(dur, 2), peak_ma=round(peak) if EFFORT_OK[0] else None, js_period_s=js_period()))
        cur, _ = logical_now()
        err = max(abs(x - y) for x, y in zip(cur, q))
        print(f'    도착 오차 최대 {err:.3f} rad, 현재 {[round(v, 3) for v in cur]}', flush=True)
        if err > tol:
            hold()
            raise Abort(f'{label}: 관절이 목표에 못 감(오차 {err:.2f} rad) → 그 자리 유지')

    def hold():
        cur, _ = logical_now()
        raw = [v + o for v, o in zip(cur, OFF)]
        arm_pub.publish(JointTrajectory(joint_names=ARM_J, points=[JointTrajectoryPoint(
            positions=raw, velocities=[0.0] * 4, time_from_start=dmsg(0.3))]))
        spin(0.1)

    def grip_to(v, label, wait=1.5):
        ARM_GOAL[0] = dict(arm=(ARM_GOAL[0] or {}).get('arm'), grip=round(float(v), 4), label=label)
        af_stage('grip:' + label)
        print(f'  그리퍼 {label} {v}', flush=True)
        grip_pub.publish(JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
            positions=[v], velocities=[0.0], time_from_start=dmsg(1.0))]))
        spin(wait)
        return logical_now()[1]

    def gap_to_joint(gap):
        return GRIP_CLOSED + (gap - GAP_CLOSED) / (GAP_OPEN - GAP_CLOSED) * (GRIP_OPEN - GRIP_CLOSED)

    def joint_to_gap(v):
        return GAP_CLOSED + (v - GRIP_CLOSED) / (GRIP_OPEN - GRIP_CLOSED) * (GAP_OPEN - GAP_CLOSED)

    def grip_close_g3(width):
        """Lv3 G3: 목표 = 물품 폭 −10 mm(닫힘 한계 아래면 닫힘). 닫는 동안 그리퍼 위치가 .4 s 정체 = 접촉 → 그 자리 hold.
        성공 = 접촉했고 손끝 간격 ∈ [폭−6, 폭+2] mm. 그리퍼 전류는 안 나옴(위치 정체로만 판단).
        Lv3 MEAS-GRIP-01 (1): 간격은 고정 A표(grip_table) 구간 보간. 환산 불가면 판정 안 함(None, 잡음으로 보지 않음)."""
        tgt = max(GRIP_CLOSED, gap_to_joint(width - 0.010))
        GRIP_LAST.clear()   # HELD-LIFT-01: 이번 닫기 값만 비교에 씀
        print(f'  그리퍼 닫기(G3): 물품 폭 {width * 1000:.1f} mm → 목표 간격 {joint_to_gap(tgt) * 1000:.1f} mm (관절 {tgt:.4f}), 2.0 s', flush=True)
        grip_pub.publish(JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
            positions=[tgt], velocities=[0.0], time_from_start=dmsg(2.0))]))
        t0 = time.monotonic(); last = logical_now()[1]; last_t = t0; contact = False; moved = False
        while time.monotonic() - t0 < 3.0:
            spin(0.05); g = logical_now()[1]
            if g is None:
                continue
            if abs(g - last) > 0.0003:
                last, last_t = g, time.monotonic(); moved = True
            elif moved and time.monotonic() - last_t > 0.4 and g > tgt + 0.002:
                contact = True; break
            if abs(g - tgt) < 0.0005:
                break
        g = logical_now()[1]
        if contact:      # 접촉: 지금 위치를 목표로 고정(더 조이지 않음)
            grip_pub.publish(JointTrajectory(joint_names=['gripper_left_joint'], points=[JointTrajectoryPoint(
                positions=[g], velocities=[0.0], time_from_start=dmsg(0.2))]))
            spin(0.3)
        GRIP_LAST.update(g=g, tgt=tgt)   # HELD-LIFT-01
        gap = table_gap(grip_table, g)
        gap_old = joint_to_gap(g) if g is not None else None
        if gap is None:
            ok = None
            print(f'  그리퍼 {g}: A표 환산 불가(범위 밖) → 잡음 판정 안 함(잡음으로 보지 않음), 접촉 {contact}', flush=True)
        else:
            ok = contact and width - 0.006 <= gap <= width + 0.002
            print(f'  그리퍼 {g:.4f} (A표 간격 {gap * 1000:.1f} mm, 옛 직선 {gap_old * 1000:.1f}), 접촉 {contact} → {"잡음" if ok else "잡음 아님"}', flush=True)
        RUNLOG.append(dict(grip=None if g is None else round(g, 4), gap_mm=None if gap is None else round(gap * 1000, 1),
                           gap_old_line_mm=None if gap_old is None else round(gap_old * 1000, 1), gap_basis=GRIP_TABLE_FILE,
                           contact=contact, held=ok))
        return ok

    def tf_pt(target, source, p):
        T = tf_to_mat(buf.lookup_transform(target, source, Time(), timeout=Duration(seconds=0.5)))
        return [T[i][0] * p[0] + T[i][1] * p[1] + T[i][2] * p[2] + T[i][3] for i in range(3)]

    def hold_wait():
        """든 채 멈춤: 엔터(내려놓기)·유지 상한·팔 전류 > --hold-ma 중 먼저 오는 것까지. 그동안 바퀴 명령 0.
        Lv3 H1: joint_states가 1.0 s 넘게 끊기면 경고하고 Abort(내려놓기 명령 안 보냄 — 드라이버 응답 없음).
        Lv3 H2: effort를 못 받으면 유지 상한 20 s. Lv3 H3: 시작·끝 사진 메타에 최대 전류·js 나이."""
        import select
        spin(0.3)
        ma0 = effort_ma()
        hold_max = a.hold_max if ma0 else min(a.hold_max, 20.0)
        if not ma0:
            print('팔 전류(effort)를 못 받음 → 전류 감시 없음, 유지 상한 20 s로 줄임(Lv3 H2)', flush=True)
        js_age = lambda: round(time.monotonic() - S['t'].get('js', 0), 2)  # noqa: E731
        save_photo('pick', 'item', dict(hold='start', peak_ma=max(abs(x) for x in ma0) if ma0 else None, js_age_s=js_age(), hold_max_s=hold_max))
        print(f'*** 든 채 멈춤. 내려놓으려면 엔터(최대 {hold_max:.0f} s 뒤 자동으로 내려놓음' +
              (f', 팔 전류 > {a.hold_ma:.0f} mA면 바로' if ma0 else '') + '). 팔 아래를 받칠 준비를 하세요. ***', flush=True)
        t0 = time.monotonic(); peak = max(abs(x) for x in ma0) if ma0 else 0.0; why = 'timeout'
        while time.monotonic() - t0 < hold_max:
            spin(0.2)
            if js_age() > 1.0:
                RUNLOG.append(dict(hold_s=round(time.monotonic() - t0, 1), hold_end='js_lost', js_age_s=js_age(), hold_peak_ma=round(peak) if ma0 else None))
                print('\n' + '!' * 60 + f'\n!!! 드라이버 응답 없음(joint_states {js_age():.1f} s 끊김) — 팔 아래를 받치세요 !!!\n'
                      '!!! 내려놓기 명령은 보내지 않음(드라이버가 없으면 의미 없음). launch 상태를 확인하세요 !!!\n' + '!' * 60, flush=True)
                raise Abort(f'든 채 joint_states {js_age():.1f} s 끊김 → hold 끝(내려놓기 안 함)')
            ma = effort_ma()
            if ma:
                peak = max(peak, max(abs(x) for x in ma))
                if max(abs(x) for x in ma) > a.hold_ma:
                    why = f'current {max(abs(x) for x in ma):.0f} mA'; break
            try:
                if sys.stdin.isatty() and select.select([sys.stdin], [], [], 0)[0]:
                    sys.stdin.readline(); why = 'enter'; break
            except (OSError, ValueError):
                pass
        dur = round(time.monotonic() - t0, 1)
        RUNLOG.append(dict(hold_s=dur, hold_end=why, hold_max_s=hold_max, hold_peak_ma=round(peak) if ma0 else None))
        save_photo('pickend', 'item', dict(hold='end', hold_end=why, hold_s=dur, peak_ma=round(peak) if ma0 else None, js_age_s=js_age()))
        print(f'든 채 {dur} s ({why}), 최대 {peak:.0f} mA → 내려놓기', flush=True)

    def pick_lying(res, bin_front=None):
        """TRASH-GRASP O4(Lv3 승인, --shape measured · --orientation lying): 누운 물품 → O1 재기(끝 쪽 자리·±15° 한 번) → O2 창 안에서만
        φ .9 수직 집기 → grasp_tail(세운 물품과 같은 내리기·처짐 보정·닫기·들기·확인·운반·놓기).
        - 끝 쪽 자리(물품 중심이 link1 앞 --premeasure-x) 이동: 본 바닥 길(빈손 원 .25, 출발 둘레 .20 면제 — reset_return과 같음) + follow_route
          (운반과 같은 앞 통로·막힘 검사·우회/대기). 길 없으면 다른 끝, 둘 다 없으면 14.
        - 집는 자리: 지금 집는 자리 접근과 같은 루프(앞 라이다·Pi .30 정지·2초 정체)로 x_target까지, 잰 뒤 이동 ≤ FINAL_MOVE_MAX.
        - 물품까지 r이 O2 창 밖이면 odom 직진 한 번(앞: 같은 루프, 뒤: forward_back 뒤 띠 검사)으로 맞춤, 그래도 밖이면 팔 안 내림(14).
        - 견딤 < 인식 오차는 기록만(lying_grasp.records, Lv3 Q2)."""
        t = target_of(res)
        if t is None:
            print('대상 좌표 없음'); return 3
        if a.item not in LG.ITEM_VARIANTS:
            print(f'누운 물품 표(lying_grasp.LYING)에 없는 물품 {a.item} → 집기 안 함'); return 7
        q0, _ = logical_now()
        if home_of(q0) is None:
            print(f'팔이 정면·B 자세가 아님 {[round(v, 3) for v in q0]} → 집기 안 함'); return 7
        q0 = list(FRONT_REF if home_of(q0) == 'front' else B_REF)
        ITEM_T[0] = None
        af_begin('approach', stage='found', goal=t)
        lx = float(tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0])
        sb = a.premeasure_x + lx            # 끝 쪽 자리: 차체 중심에서 물품 중심까지(link1 앞 premeasure_x)
        rec = dict(odom_found=[round(t[0], 3), round(t[1], 3)], standoff_link1=a.premeasure_x, standoff_base=round(sb, 4),
                   win_tol=LP.WIN_TOL, o2=LG.O2_RESULTS_SHA)
        RUNLOG.append(dict(lying=rec))
        print(f'[누운 물품] 찾은 자리 odom ({t[0]:.3f},{t[1]:.3f}) → 정지해서 재기(O1)', flush=True)

        def frames_now():
            RAW.clear(); gather('item')
            return list(RAW)

        def save_depth(tag, frames, extra=None):
            """FIRST-DEPTH-01(12-13 7회차: 누운 콜라 처음 잰 짧은 변 .0925 오측정 → 깊이를 안 남겨 원인 못 봄).
            잰 뒤 한 번에(Lv3) 그 장들의 깊이(mm, uint16)·K·T를 사진 폴더에 npz 하나로. 실패해도 동작 계속. → 파일 이름 또는 None."""
            if a.no_photo or not frames:
                return None
            t_s = time.monotonic()
            try:
                import shutil
                d = photo_dir()
                free = shutil.disk_usage(d).free / 2**20
                if free < PHOTO_MIN_FREE_MB:
                    print(f'[깊이 저장] 디스크 여유 {free:.0f} MB < {PHOTO_MIN_FREE_MB} → 저장 안 함', flush=True); return None
                name = f'{ITEM_SHORT.get(a.item, "item")}{tag}_{time.strftime("%y%m%d%H%M%S")}_depth{len(frames)}.npz'
                np.savez_compressed(os.path.join(d, name), depth=np.stack([np.asarray(f[0], np.uint16) for f in frames]),
                                    K=np.array([np.asarray(f[1], float).ravel()[:9] for f in frames]),
                                    T=np.array([np.asarray(f[2], float) for f in frames]),
                                    meta=np.array(json.dumps(dict(run=RUN_ID[0], item=a.item, odom_xyyaw=[round(v, 4) for v in pose()],
                                                                  extra=extra), ensure_ascii=False, default=str)))
                took = round(time.monotonic() - t_s, 3)
                RUNLOG.append(dict(depth_npz=name, dir=d, n=len(frames), save_s=took))
                print(f'[깊이 저장] {name} ({len(frames)}장, {took:.2f} s)', flush=True)
                return name
            except Exception as e:   # noqa: BLE001 — 기록용, 동작은 계속
                print(f'[깊이 저장] 실패: {e}', flush=True); return None

        def go_spot_straight(sp, cxy=None, th=None, h_end=None, via=None):
            """O4-STRAIGHT-01(12-11): 본 바닥 지도가 없는 실행(--bin 아님) → 빈손 직선 이동(세운 물품 접근과 같은 규칙).
            물품 중심–직선 길 거리 ≥ 차체 반폭 .155 + 띠 여유 .03 + LP.R_OBJ .13(= .315, 물품 반 길이 + 위치 오차)이고 거리 ≤ STRAIGHT_MAX일 때만.
            돌기는 rotate(라이다 회전 궤적), 가기 전 1 s 서서 띠 깊이를 쌓고, 가는 동안 앞 라이다 .33·LOWOBS 띠(대상 제외 반경 0)·2 s 안 줄면 멈춤.
            J1-DIAG-01: cxy·th·h_end를 주면(J1 진입 출발점 E) 물품 중심·축은 그 값, 도착 뒤 h_end 방향으로 돎. 안 주면 지금과 같음
            (물품 중심 = 끝 쪽 자리 + sb·방향, 축 = sp[2], 도착 뒤 물품 쪽으로 돎)."""
            x, y, yaw = pose()
            if cxy is None:
                cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            th_i = sp[2] if th is None else th
            d0 = math.dist((x, y), sp[:2])
            vx_, vy_ = sp[0] - x, sp[1] - y
            ll = vx_ * vx_ + vy_ * vy_
            u_ = 0.0 if ll < 1e-12 else max(0.0, min(1.0, ((cxy[0] - x) * vx_ + (cxy[1] - y) * vy_) / ll))
            clr = math.hypot(x + u_ * vx_ - cxy[0], y + u_ * vy_ - cxy[1])
            need = FOOT[3] + LOWOBS_MARGIN + LP.R_OBJ
            vs = [LG.LYING[v] for v in LG.ITEM_VARIANTS.get(a.item, [])]   # Lv3 조건 1: 물품 외곽 = 그 물품 누운 변종 중 가장 큰 길이·폭
            hl = max([v['L'] for v in vs], default=2 * LP.R_OBJ) / 2
            hw = max([v['across'] for v in vs], default=2 * LP.R_OBJ) / 2
            h_go = math.atan2(sp[1] - y, sp[0] - x)
            h_face = math.atan2(cxy[1] - sp[1], cxy[0] - sp[0]) if h_end is None else h_end
            sw = straight_sweep_min((x, y, yaw), h_go, sp[:2], h_face, cxy, th_i, hl, hw)
            rec = dict(spot=[round(v, 3) for v in sp], start=[round(x, 3), round(y, 3)], dist=round(d0, 3), item_clear=round(clr, 3), via=via,
                       need=round(need, 3), max=STRAIGHT_MAX, sweep_min=round(sw, 3), sweep_need=SWEEP_MIN, item_half=[round(hl, 4), round(hw, 4)],
                       lowobs=bool(LOWOBS['on']))
            why = None
            if d0 > STRAIGHT_MAX:
                why = f'직선 {d0:.2f} m > {STRAIGHT_MAX} m'
            elif clr < need:
                why = f'직선 길이 물품 중심에서 {clr:.3f} m(< {need:.3f}) — 물품을 지남'
            elif sw < SWEEP_MIN:
                why = f'회전·직진 중 차체–물품 최소 {sw:.3f} m(< {SWEEP_MIN}) — 라이다에 안 보이는 물품을 쓸 수 있음'
            if why is not None and via is None:   # 각 다리가 거리·물품 거리·쓸기를 다시 검사
                W = straight_via((x, y), sp[:2], cxy, need, STRAIGHT_MAX)   # DOGLEG-01
                if W is not None:
                    hw_ = math.atan2(sp[1] - W[1], sp[0] - W[0])
                    RUNLOG.append(dict(lying_straight=dict(rec, ok=False, why=why, via=[round(W[0], 3), round(W[1], 3)])))
                    print(f'[누운 물품] 끝 쪽 자리 직선 안 됨({why}) → 물품에서 {need:.2f} m 넘게 떨어진 경유점 ({W[0]:.2f},{W[1]:.2f})을 거쳐 '
                          f'두 번 직선으로 감', flush=True)
                    ok1, info1 = go_spot_straight((W[0], W[1], th_i), cxy, th_i, hw_, via='leg1')
                    if not ok1:
                        return False, f'경유점까지 못 감: {info1}'
                    return go_spot_straight(sp, cxy, th, h_end, via='leg2')
            if why is not None:
                RUNLOG.append(dict(lying_straight=dict(rec, ok=False, why=why)))
                return False, f'직선 이동 조건 안 맞음({"본 바닥 지도 없음" if SEEN[0] is None else "본 바닥 길 없음"}) → {why}'
            print(f'[누운 물품] {"경유점" if via == "leg1" else "끝 쪽 자리"}까지 직선 {d0:.2f} m(물품과 {clr:.2f} m 비낌 — 세운 물품 접근과 같은 규칙: '
                  f'라이다 회전·앞 .33·낮은 장애물 띠)', flush=True)
            rotate(math.degrees(math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)))
            ir0 = LOWOBS['item_r']
            LOWOBS['item_r'] = 0.0   # 대상은 끝 쪽 자리(바닥) — 물품은 길 밖(clr ≥ need)이라 빼지 않음
            n0, b0 = LOWOBS['n'], LOWOBS['blocks']
            try:
                if LOWOBS['on']:
                    t_w = mono()
                    while mono() - t_w < 1.0:   # 가기 전 띠 깊이 쌓기(LOWOBS_NEED장 확인)
                        spin(0.1); lowobs_tick()
                t0 = mono(); best = (float('inf'), mono()); end = 'arrive'
                while True:
                    spin(0.05); check()
                    x, y, yaw = pose()
                    d = math.dist((x, y), sp[:2])
                    err = math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)
                    if d <= 0.04:
                        break
                    if abs(err) > math.radians(60) or mono() - t0 > 30 or front() < 0.33:
                        end = 'front' if front() < 0.33 else ('timeout' if mono() - t0 > 30 else 'heading')
                        break
                    if LOWOBS['on']:
                        lowobs_tick()
                        x, y, yaw = pose()
                        hits = lowobs_band(LOWOBS['cnt'], x, y, sp[:2], d, 0.0)
                        if hits:
                            lowobs_blocked(hits, lambda: sp[:2], -lx, '누운 물품 끝 쪽 자리')   # 지도 없음 → 우회 없이 대기(WAIT-POLICY)
                            x, y, yaw = pose()
                            rotate(math.degrees(math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)))
                            t0 = mono(); best = (float('inf'), mono())
                            continue
                    if d < best[0] - 0.003:
                        best = (d, mono())
                    elif mono() - best[1] > 2.0:
                        end = 'stall'
                        break
                    send(min(a.vx, 0.6 * d + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * err)))
                stop(); spin(0.8)
            finally:
                LOWOBS['item_r'] = ir0
            x, y, yaw = pose()
            d = math.dist((x, y), sp[:2])
            rec.update(end=end, err=round(d, 3), lowobs_frames=LOWOBS['n'] - n0, lowobs_blocks=LOWOBS['blocks'] - b0)
            if d > 0.04:
                RUNLOG.append(dict(lying_straight=dict(rec, ok=False, why=f'도착 못 함({end}, 남은 {d:.3f} m)')))
                return False, f'직선 이동 도착 못 함({end}, 남은 {d:.3f} m)'
            fine_to(sp)
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder((math.atan2(cxy[1] - y, cxy[0] - x) if h_end is None else h_end) - yaw, 2 * math.pi)))
            rec.update(err=round(math.dist((x, y), sp[:2]), 3))
            if h_end is not None and via != 'leg1':
                rec.update(j1_entry_start=True, h_end=round(h_end, 4), item_c=[round(v, 3) for v in cxy], item_th=round(th_i, 4))
            RUNLOG.append(dict(lying_straight=dict(rec, ok=True)))
            return True, dict(len=round(d0, 3), n=0, err=rec['err'], mode='straight')

        def go_spot(sp, cxy=None, th=None, h_end=None):
            """J1-DIAG-01: cxy·th·h_end는 go_spot_straight와 같은 뜻(J1 진입 출발점 E). 안 주면 지금과 같음."""
            if SEEN[0] is None:
                return go_spot_straight(sp, cxy, th, h_end)   # O4-STRAIGHT-01(12-11): 예전엔 '본 바닥 지도 없음' → 14
            here = pose()
            stop()   # 길찾기(상한 LYING_PLAN_MAX_S) 동안 주 루프가 멈추므로 바퀴 정지를 먼저(pi_exec_cont는 마지막 명령 유지). ASTAR-LIMIT-01: 끝 쪽 자리도
            t_pl = mono()
            route, ln = SEEN[0].plan(here[:2], sp[:2], r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=sp[2], max_s=LYING_PLAN_MAX_S)
            prec = dict(ms=round((mono() - t_pl) * 1000), ok=route is not None, why=None if route is not None else str(ln),
                        timeout=route is None and NS.PLAN_TIMEOUT_TAG in str(ln), max_s=LYING_PLAN_MAX_S)
            if h_end is not None:   # Lv3 J1-ENTRY-01 조건 2: J1 E 길찾기 1회 시간
                RUNLOG.append(dict(lying_j1_plan=dict(prec, E=[round(v, 3) for v in sp])))
            else:   # ASTAR-LIMIT-01: 끝 쪽 자리 길찾기 시간도 기록
                RUNLOG.append(dict(lying_end_plan=dict(prec, spot=[round(v, 3) for v in sp])))
            if prec['timeout']:
                print(f'[누운 물품] 길찾기 {LYING_PLAN_MAX_S:.0f} s 넘음 → 길 없음처럼(직선 확인 뒤 다음 자리)', flush=True)
            if route is None:   # O4-STRAIGHT-01: 본 바닥 길이 없으면 빈손 직선(같은 조건·검사)
                ok_s, info_s = go_spot_straight(sp, cxy, th, h_end)
                return (ok_s, info_s) if ok_s else (False, f'본 바닥 길 없음({ln}); 직선도 안 됨: {info_s}')
            if route:
                follow_route(route, '누운 물품 끝 쪽 자리' if h_end is None else '누운 물품 J1 진입 출발점', (lambda: ROUTE[-1], sp[2], FAR))
            fine_to(sp)
            x, y, yaw = pose()
            if cxy is None:
                cxy = (sp[0] + sb * math.cos(sp[2]), sp[1] + sb * math.sin(sp[2]))
            rotate(math.degrees(math.remainder((math.atan2(cxy[1] - y, cxy[0] - x) if h_end is None else h_end) - yaw, 2 * math.pi)))
            return True, dict(len=round(float(ln), 3), n=len(route), err=round(math.dist((x, y), sp[:2]), 3))

        def fine_to(sp, tol=0.006):
            """follow_route는 경유점 .04 안에서 멈춤 → 끝 쪽 자리에 곧장 맞춤(본 바닥 길 도착 원 안, ≤ .04 m). 옆으로 어긋나면 다가가는 방향이
            축과 틀어져(.02 m면 3.5°) 긴 띠가 닫는 방향으로 더 잡힘(.133·sin 3.5° = .008). 회전은 rotate(라이다 회전 궤적), 직진은 앞 라이다 .33."""
            x, y, yaw = pose()
            d = math.dist((x, y), sp[:2])
            if d <= tol:
                return
            rotate(math.degrees(math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)))
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                x, y, yaw = pose()
                d = math.dist((x, y), sp[:2])
                err = math.remainder(math.atan2(sp[1] - y, sp[0] - x) - yaw, 2 * math.pi)
                if d <= tol or abs(err) > math.radians(60) or mono() - t0 > 15 or front() < 0.33:
                    break
                if d < best[0] - 0.002:
                    best = (d, mono())
                elif mono() - best[1] > 2.0:
                    break
                send(min(a.vx, 0.6 * d + 0.01), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * err)))
            stop(); spin(0.5)

        def look_here(centre):
            RAW.clear()
            res2, why2, _ = confirm('item', near=tuple(centre), near_r=0.10, allow_grip_zone=True)
            return list(RAW), res2 is not None, why2

        def near_first(t0_):
            """O4-NEAR-01: 찾은 base 거리 > NEAR_D_MAX → 물품 쪽으로 NEAR_D_GOAL까지 다가가 confirm으로 다시 찾음 → (ok, 새 t, 이유).
            세운 물품 다시 재기 전 접근(drive_to)과 같은 규칙: 정면 회전(rotate: 라이다 회전 궤적·센서 새 값), 남은 접근 띠 낮은 장애물
            (대상 제외 LOWOBS['item_r'])이면 lowobs_blocked(본 칸 우회/대기), 2 s 안 줄면 Pi 안전 정지로 보고 그 자리, 40 s 상한.
            바퀴는 send(Pi /robot_task)만. 다시 못 찾으면 팔 안 움직이고 건너뜀."""
            af_stage('drive:누운 물품 가까이')
            x, y, yaw = pose()
            d0 = math.hypot(t0_[0] - x, t0_[1] - y)
            stop_x = NEAR_D_GOAL - lx   # link1 앞 거리(lowobs_blocked 대기 루프와 같은 기준)
            nrec = dict(d_found=round(d0, 3), d_max=NEAR_D_MAX, d_goal=NEAR_D_GOAL, odom_found=[round(t0_[0], 3), round(t0_[1], 3)])
            print(f'[누운 물품] 찾은 거리 {d0:.2f} m > {NEAR_D_MAX} m → {NEAR_D_GOAL} m까지 다가가 다시 찾기'
                  f'(멀면 짧은 변을 크게 잼: 실물 .62 m +14.5 mm·.89 m +56 mm)', flush=True)
            rotate(math.degrees(math.remainder(math.atan2(t0_[1] - y, t0_[0] - x) - yaw, 2 * math.pi)))
            low = LOWOBS['on']
            n0, b0 = LOWOBS['n'], LOWOBS['blocks']
            alt_tried = set()   # 이미 가 본 다른 자리(.05 m 칸) — 같은 자리는 다시 안 감(횟수 상한 없음, 후보가 다 떨어지면 기존 대기)

            def near_alt(t0_):
                """NEAR-ALT-01: 막힌 접근 대신 물품 둘레 다른 자리로 → 'ok'(그 자리에서 물품 쪽을 봄) / None(못 감, 기존 대기로)."""
                x, y, yaw = pose()
                obs = [((k[0] + 0.5) * LOWOBS_CELL, (k[1] + 0.5) * LOWOBS_CELL) for k, n in LOWOBS['cnt'].items() if n >= LOWOBS_NEED]
                obs = [o for o in obs if math.hypot(o[0] - t0_[0], o[1] - t0_[1]) >= LOWOBS['item_r']]
                cands = [c for c in near_alt_spots(t0_, (x, y), obs, NEAR_D_GOAL, NS.ROT_R)
                         if (round(c[0] / 0.05), round(c[1] / 0.05)) not in alt_tried]
                arec = dict(here=[round(x, 3), round(y, 3), round(yaw, 3)], item=[round(t0_[0], 3), round(t0_[1], 3)], d_goal=NEAR_D_GOAL,
                            rot_r=NS.ROT_R, clear_min=NEAR_ALT_CLEAR, n_obs=len(obs), n_tried=len(alt_tried),
                            cands=[dict(xy=[round(c[0], 3), round(c[1], 3)], phi=c[2], clear=c[3]) for c in cands])
                print(f'[누운 물품] 가까이 가기 막힘 → 물품 둘레 다른 접근 자리 후보 {len(cands)}개'
                      + (f'(먼저 {cands[0][2]:+d}°, 장애물까지 {cands[0][3]:.2f} m)' if cands else '(장애물에서 떨어진 자리 없음)'), flush=True)
                for sx, sy, ph, mclr in cands:
                    alt_tried.add((round(sx / 0.05), round(sy / 0.05)))
                    x, y, yaw = pose()
                    L = math.hypot(sx - x, sy - y)
                    rotate(math.degrees(math.remainder(math.atan2(sy - y, sx - x) - yaw, 2 * math.pi)))
                    if ROT_TO[0]:
                        arec.update(end='rotate_timeout'); RUNLOG.append(dict(near_alt=arec)); return None
                    t_l = mono(); n_l = LOWOBS['n']
                    while mono() - t_l < 3.0 and (mono() - t_l < 1.2 or LOWOBS['n'] - n_l < LOWOBS_NEED):   # 돈 방향 띠를 카메라로 먼저 봄
                        spin(0.05); check(); lowobs_tick(); seen_mark()
                    x, y, yaw = pose()
                    if LOWOBS['n'] - n_l < LOWOBS_NEED:
                        print(f'[누운 물품] {ph:+d}° 자리 쪽 길을 카메라로 못 봄(깊이 {LOWOBS["n"] - n_l}장) → 다음 후보', flush=True)
                        arec.setdefault('unseen', []).append(ph); continue
                    if SEEN[0] is not None:
                        ux, uy = (sx - x) / max(L, 1e-6), (sy - y) / max(L, 1e-6)
                        if not SEEN[0].path_free((x + ux * FOOT[1], y + uy * FOOT[1]), (sx + ux * FOOT[1], sy + uy * FOOT[1])):
                            print(f'[누운 물품] {ph:+d}° 자리 쪽 길에 카메라로 아직 못 본 칸 → 다음 후보', flush=True)
                            arec.setdefault('unseen', []).append(ph); continue
                    hb = lowobs_band(LOWOBS['cnt'], x, y, (sx, sy), L, LOWOBS['item_r'])
                    hb = [h for h in hb if math.hypot(h[0] - t0_[0], h[1] - t0_[1]) >= LOWOBS['item_r']]
                    if hb:
                        print(f'[누운 물품] {ph:+d}° 자리 쪽 띠에 장애물 칸 {len(hb)}개(범퍼 앞 {hb[0][3]:.2f} m) → 다음 후보', flush=True)
                        arec.setdefault('band_blocked', []).append(ph); continue
                    print(f'[누운 물품] {ph:+d}° 자리로 직진 {L:.2f} m(물품 둘레 {NEAR_D_GOAL} m, 카메라 띠 검사)', flush=True)
                    t_d = mono(); bst = (float('inf'), mono()); why = None
                    while True:
                        spin(0.05); check(); lowobs_tick()
                        x, y, yaw = pose()
                        rem = math.hypot(sx - x, sy - y)
                        if rem <= 0.02:
                            break
                        if mono() - t_d > 30:
                            why = 'timeout'; break
                        nh = lowobs_band(LOWOBS['cnt'], x, y, (sx, sy), rem, LOWOBS['item_r'])
                        nh = [h for h in nh if math.hypot(h[0] - t0_[0], h[1] - t0_[1]) >= LOWOBS['item_r']]
                        if nh:
                            why = f'새 장애물 칸 {len(nh)}개(범퍼 앞 {nh[0][3]:.2f} m)'; break
                        if rem < bst[0] - 0.003:
                            bst = (rem, mono())
                        elif mono() - bst[1] > 2.0:
                            why = f'2초 동안 안 다가감(앞 라이다 {front():.2f} m)'; break
                        hd_e = math.remainder(math.atan2(sy - y, sx - x) - yaw, 2 * math.pi)
                        send(min(a.vx, 0.6 * rem + 0.015) if abs(hd_e) < 0.35 else 0.0, max(-0.12 * SPD, min(0.12 * SPD, 1.5 * hd_e)))
                    stop(); spin(0.5)
                    x, y, yaw = pose()
                    if why is not None:
                        print(f'[누운 물품] {ph:+d}° 자리 가다 멈춤: {why}', flush=True)
                        arec.update(end='drive_stop', why=why, at=[round(x, 3), round(y, 3)]); RUNLOG.append(dict(near_alt=arec)); return None
                    rotate(math.degrees(math.remainder(math.atan2(t0_[1] - y, t0_[0] - x) - yaw, 2 * math.pi)))
                    arec.update(end='ok', spot=[round(sx, 3), round(sy, 3)], phi=ph, clear=mclr, at=[round(x, 3), round(y, 3)])
                    RUNLOG.append(dict(near_alt=arec))
                    print(f'[누운 물품] {ph:+d}° 자리 도착 → 물품 쪽 봄(물품까지 {math.hypot(t0_[0] - x, t0_[1] - y):.2f} m)', flush=True)
                    return 'ok'
                arec.update(end='no_spot'); RUNLOG.append(dict(near_alt=arec))
                return None

            tm = mono(); best = (float('inf'), mono()); end = 'arrive'
            while True:
                spin(0.05); check()
                p1 = tf_pt('link1', 'odom', (t0_[0], t0_[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= 0.005:
                    break
                if mono() - tm > 40:
                    end = 'timeout'; break
                if low:
                    lowobs_tick()
                    x, y, yaw = pose()
                    hits = lowobs_band(LOWOBS['cnt'], x, y, t0_, remain, LOWOBS['item_r'])
                    if hits:
                        stop()
                        if near_alt(t0_) == 'ok':   # NEAR-ALT-01: 고정 기둥 등은 치울 수 없음 → 물품 둘레 다른 자리
                            tm = mono(); best = (float('inf'), mono())
                            continue
                        how = lowobs_blocked(hits, lambda: t0_, stop_x, '누운 물품 가까이')
                        if how == 'detour':
                            x, y, yaw = pose()
                            rotate(math.degrees(math.remainder(math.atan2(t0_[1] - y, t0_[0] - x) - yaw, 2 * math.pi)))
                        tm = mono(); best = (float('inf'), mono())   # 기다리기·우회 시간은 40 s·2 s 판정에 안 셈
                        continue
                if remain < best[0] - 0.003:
                    best = (remain, mono())
                elif mono() - best[1] > 2.0:
                    end = 'stall'
                    print(f'[누운 물품] 가까이 가기: 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m). 이 자리에서 다시 찾음', flush=True)
                    break
                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)
            x, y, yaw = pose()
            nrec.update(end=end, d_now=round(math.hypot(t0_[0] - x, t0_[1] - y), 3))
            if low:
                nrec.update(lowobs_frames=LOWOBS['n'] - n0, lowobs_blocks=LOWOBS['blocks'] - b0)
            res2, why2, _ = confirm('item', near=tuple(t0_), near_r=0.10)
            t2 = target_of(res2) if res2 is not None else None
            if t2 is None:
                nrec.update(ok=False, why=f'다가간 자리에서 다시 못 찾음({why2})')
                RUNLOG.append(dict(lying_near=nrec))
                return False, None, nrec['why']
            x, y, yaw = pose()
            nrec.update(ok=True, odom_near=[round(t2[0], 3), round(t2[1], 3)], shift=round(math.dist(t2, t0_), 3),
                        d_after=round(math.hypot(t2[0] - x, t2[1] - y), 3))
            RUNLOG.append(dict(lying_near=nrec))
            print(f'[누운 물품] 다가가 다시 찾음: 거리 {nrec["d_after"]:.2f} m, 찾은 자리와 {nrec["shift"] * 100:.1f} cm 차이', flush=True)
            return True, t2, None

        x_, y_, _ = pose()
        if math.hypot(t[0] - x_, t[1] - y_) > NEAR_D_MAX:
            ok_n, t_n, why_n = near_first(t)
            if not ok_n:
                save_photo('lyingskip', 'item', dict(stage='near', why=why_n))
                print(f'[누운 물품] {why_n} → 팔 안 움직이고 끝({LP.SKIP_CODE})', flush=True)
                RUNLOG.append(dict(pick_stop='lying', why=why_n)); return LP.SKIP_CODE
            t = t_n
            rec['odom_near'] = [round(t[0], 3), round(t[1], 3)]

        J1C = [None]   # J1-DIAG-01: run_lying_j1이 만든 LJ.Ctx(빠져나오기에 다시 씀)

        def j1_scan_odom():
            """지금 라이다 점(LIDAR-CLUSTER 뺀 것, 차체 자신 FOOT+.01 안 뺌 — relocate와 같음) → odom (X, Y), base 기준 라이다 (x, y).
            O4-FRESH-01과 같게 부른 뒤 stamp의 scan·odom을 받고 셈(서 있을 때만 부름)."""
            fresh_wait('누운 물품 J1 라이다 계획')
            X, Y = scan_xy()
            own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
            X, Y = X[~own], Y[~own]
            x, y, yaw = pose()
            c, s_ = math.cos(yaw), math.sin(yaw)
            return x + c * X - s_ * Y, y + s_ * X + c * Y, lidar_xy()

        def j1_back(dist):
            """진입 직선 역방향 후진: forward_back(뒤 띠 라이다 검사). 끝까지 갔을 때만 True(중간에 멈추면 False)."""
            x0, y0, _ = pose()
            if not forward_back(dist):
                return False
            x1, y1, _ = pose()
            return math.hypot(x1 - x0, y1 - y0) >= dist - 0.01

        def j1_lowobs_prime():
            if LOWOBS['on']:
                t_w = mono()
                while mono() - t_w < 1.0:   # go_spot_straight와 같음(가기 전 띠 깊이 쌓기)
                    spin(0.1); lowobs_tick()

        def j1_lowobs_hits(tgt, rem):
            if not LOWOBS['on']:
                return []
            lowobs_tick()
            x, y, _ = pose()
            return lowobs_band(LOWOBS['cnt'], x, y, tgt, rem, 0.0)   # 물품 칸은 LJ가 물품 외곽 + .04로 뺌

        def j1_lowobs_note(hits, label):
            """lowobs_blocked 앞부분과 같은 기록(우회는 안 함: 검사한 진입 직선 밖으로 안 나감)."""
            LOWOBS['blocks'] += 1
            x, y, yaw = pose()
            first = hits[0]
            info = dict(label=label, n_cells=len(hits), nearest_ahead_m=round(first[3], 3), frames=LOWOBS['n'],
                        cells=[[round(h[0], 3), round(h[1], 3), h[2], round(h[3], 3)] for h in hits[:8]], pose=[round(x, 3), round(y, 3), round(yaw, 3)],
                        detour=False)
            print(f'[낮은 장애물] {label}: 남은 진입 띠에 카메라로 {LOWOBS_NEED}장 넘게 본 장애물 칸 {len(hits)}개'
                  f'(가장 가까운 것 범퍼 앞 {first[3]:.2f} m) → 바퀴 정지·그 자리에서 기다림(검사한 직선 밖으로 우회 안 함, '
                  f'최대 {"무한" if not a.guard else f"{a.guard_wait:.0f} s(자동 교사)"})', flush=True)
            if LOWOBS['photos'] < 3:
                LOWOBS['photos'] += 1
                info['photo'] = save_photo('lowobs', 'item', dict(lowobs=info))
            RUNLOG.append(dict(lowobs=info))

        def j1_wait_timeout(hits, waited):
            label = '누운 물품 J1 자리 직선 진입'
            x, y, yaw = pose()
            h0 = hits[0]
            c, s_ = math.cos(yaw), math.sin(yaw)
            dx, dy_ = h0[0] - x, h0[1] - y
            pt = (c * dx + s_ * dy_, -s_ * dx + c * dy_)
            RUNLOG.append(dict(lowobs_wait=label, waited_s=round(waited, 1), cleared=False, n_cells=len(hits)))
            det = block_report(f'{label}: 낮은 장애물이 {a.guard_wait:.0f} s 동안 안 비킴(자동 교사 대기 규칙)', 'blocklowobs',
                               f'손목 D435 깊이 — 바닥 위 {NS.OBST_H[0]:.2f}~{NS.OBST_H[1]:.2f} m 점을 {LOWOBS_NEED}장 넘게 연속으로 본 칸 '
                               f'{len(hits)}개가 남은 진입 띠 안(물품 외곽 + {LJ.LOWOBS_ITEM_PAD} m는 뺌)',
                               pt, h0[3], dict(cells=[[round(h[0], 3), round(h[1], 3), h[2]] for h in hits[:8]], waited_s=round(waited, 1)))
            raise Blocked(f'{label}: 낮은 장애물이 {a.guard_wait:.0f} s 동안 안 비킴 → 정지', det)

        def run_lying_j1(flow_rec, entry='spot_fail'):
            """J1-DIAG-01: 지금 흐름이 끝 쪽 자리에 못 간 뒤 J1 흐름 → int(종료 코드, 팔 정면 j1 0) 또는 run_j1 결과 dict(팔 보기 자세 j1)."""
            q_now, _ = logical_now()
            m1 = ((flow_rec or {}).get('steps') or [{}])[0].get('meas')
            jrec = dict(entry=entry, axis_ref='joint1')
            if home_of(q_now) != 'front':   # C2 FCL은 정면 자세에서 시작하는 경로만 계산함
                jrec['why'] = f'팔 시작 자세가 정면이 아님({home_of(q_now)}) → J1 안 함(C2는 정면에서만 계산)'
                RUNLOG.append(dict(lying_j1=jrec))
                print(f'[J1] {jrec["why"]}', flush=True)
                return LP.SKIP_CODE
            if not LOWOBS['on']:   # Lv3 J1-ENTRY-01 조건 1: 누운 물품 둘레(라이다 .132 아래)는 손목 D435 띠로만 봄 → 꺼져 있으면 진입 안 함
                jrec['why'] = '손목 D435 낮은 장애물 띠 검사 꺼짐(--no-lowobs) → J1 진입 안 함(누운 물품 둘레는 라이다에 안 보임)'
                RUNLOG.append(dict(lying_j1=jrec))
                print(f'[J1] {jrec["why"]}', flush=True)
                return LP.SKIP_CODE
            vs = [LG.LYING[v] for v in LG.ITEM_VARIANTS.get(a.item, [])]
            hl = max([v['L'] for v in vs], default=2 * LP.R_OBJ) / 2
            hw = max([v['across'] for v in vs], default=2 * LP.R_OBJ) / 2
            af_stage('drive:누운 물품 J1 자리')
            jc = LJ.Ctx(item=a.item, item_half=(hl, hw), fit_floor=OAR.fit_floor, link1_x=lx, front_q=list(FRONT_REF),
                        margin=a.sweep_margin, e_min=FOOT[3] + LOWOBS_MARGIN + LP.R_OBJ, vmax=a.vx, spd=SPD,
                        pose=pose, pivot=lambda: tuple(tf_pt('odom', 'link1', (LJ.PIVOT_X, 0.0, 0.0))[:2]), scan_odom=j1_scan_odom,
                        go_spot=lambda E_, c_, th_, h_: go_spot(E_, c_, th_, h_), rotate=rotate, back=j1_back,
                        spin=spin, send=send, stop=stop, check=check, mono=mono, front=front,
                        lowobs_prime=j1_lowobs_prime, lowobs_hits=j1_lowobs_hits, lowobs_note=j1_lowobs_note,
                        wait_lim=a.guard_wait if a.guard else float('inf'), wait_timeout=j1_wait_timeout,
                        arm=lambda q, label: arm_to(q, 3.0, label, tol=0.2), look=look_here,
                        log=lambda m: print(m, flush=True), photo=lambda tag, extra=None: save_photo(tag, 'item', extra or {}),
                        look_only=bool(getattr(a, 'lying_j1_look_only', False)))   # 인자 묶음을 직접 만드는 가짜·호출도 그대로
            J1C[0] = jc
            print(('[J1] 끝 쪽 자리 두 곳 모두 갈 길 없음' if entry == 'spot_fail' else '[J1] 내리기 전 다시 보니 팔 방향과 물품이 안 맞음(ALIGN-LOOK-01)')
                  + ' → J1 자리(물품 축 연장선 위 joint1, θ 0·±5·±10·±15°)로 직선 진입 시도(--lying-j1)', flush=True)
            jr = LJ.run_j1(jc, m1, entry)
            RUNLOG.append(dict(lying_j1=jr['rec']))
            rec['j1'] = dict(stage=jr['rec'].get('stage'), why=jr.get('why'))
            if jr['code'] is not None:
                print(f'[J1] {jr["why"]} → 끝({jr["code"]})', flush=True)
                RUNLOG.append(dict(pick_stop='lying_j1', why=jr['why']))
                return jr['code']
            return jr

        def j1_out(why):
            """J1으로 잡기로 했으나 집기 목표 단계에서 그만둠 → 팔 보기(j1) → 정면(j1) → 정면(j1 0)(C2 p2·p1 역순) → 자리에서 빠져나옴."""
            if J1 is None:
                return
            j1v = J1['j1']
            arm_to(LJ.with_j1(FRONT_REF, j1v), 3.0, 'J1/정면(집기 그만둠, C2 p2 역순)', tol=0.2)
            arm_to(LJ.with_j1(FRONT_REF, 0.0), 3.0, 'J1/정면 j1 0(C2 p1 역순) — 바퀴 움직이기 전', tol=0.2)
            ok_l, why_l = LJ.leave_spot(J1C[0], J1['entered'])
            RUNLOG.append(dict(lying_j1_out=dict(why=why, leave_ok=ok_l, leave_why=why_l)))
            print(f'[J1] 집기 그만둠({why}) → 팔 정면 j1 0·자리에서 빠져나옴: {why_l}', flush=True)

        def lying_back(dist, centre=None):
            """BACK-RETRY-01(「VLA 261211 3」 지적 반영): 뒤 끝(FOOT x 최소)부터 dist까지 차체 폭 세 줄(가운데·양 옆)이 본 빈 칸일 때만
            forward_back(뒤 라이다 띠 검사)으로 물러섬. 지도(SEEN)가 없으면 물러서지 않음(라이다 .132 아래를 뒤에서 못 봄).
            centre(물품 odom)를 주면 잰 뒤 이동 한계를 지키게 줄임: 물러선 뒤 물품 link1 x − 창 아래 끝 ≤ FINAL_MOVE_MAX − .005
            (「VLA 261211 3」: 물러선 만큼 잰 뒤 이동이 늘어 .20을 넘으면 잡지 못함). 줄인 거리가 .02 아래면 안 물러섬."""
            if SEEN[0] is None:
                return False, '본 바닥 지도 없음 → 안 물러섬'
            if centre is not None:
                vs_ = [LG.LYING[v]['window'][0] for v in LG.ITEM_VARIANTS.get(a.item, [])]
                if vs_:
                    p1x = tf_pt('link1', 'odom', (centre[0], centre[1], 0.0))[0]
                    cap = FINAL_MOVE_MAX - 0.005 - (p1x - (min(vs_) - LP.WIN_TOL))
                    if cap < dist:
                        dist = round(cap, 3)
                    if dist < 0.02:
                        return False, f'물러서면 잰 뒤 이동이 {FINAL_MOVE_MAX} m를 넘음(물품 link1 {p1x:.3f} m) → 안 물러섬'
            x, y, yaw = pose(); c_, s_ = math.cos(yaw), math.sin(yaw)
            okr, oy = rear_seen_ok(SEEN[0], x, y, c_, s_, dist)   # REAR-EDGE-01
            if not okr:
                return False, f'뒤 {dist} m(옆 {oy:+.2f})가 본 빈 칸 아님 → 안 물러섬'
            return bool(forward_back(dist)), dist

        def lying_near_see(centre):
            """NEAR-SEE-01(12-11 밤 사용자 "J1으로 차체 바로 근처에 대상이 남아있음을 확인하면 볼수 있으며 depth가 나오는 거리의 위치로
            이동하여 재시도"): 끝 쪽·돌린 뒤 재기에서 물품을 못 잼 → 팔로 가까이 봐서 남아 있나 확인 → 보이고 깊이 나오는 거리에서 다시 잼.
            보기: 낮은 보기(정면 j4 +LOWLOOK_DJ4, link1 .35~.49, item_lowlook_v1 FCL) → 못 보면 J1 보기 LJ.LOOK_Q j1 0·+15·−15
            (link1 .21~.36, C2 경로 순서). 남아 있으면: 낮은 보기에서 폭까지 잼, 너무 가까우면 팔 정면 → lying_back(본 빈 칸·뒤 라이다·
            잰 뒤 이동 한계)으로 LP.NEAR_SEE_D까지 물러서 다시 잼. 회전 없음. 끝에 팔 정면. → (잰 값 또는 None, 기록)."""
            q_now, _ = logical_now()
            nrec = dict(centre=[round(centre[0], 3), round(centre[1], 3)], looks=[])
            if home_of(q_now) != 'front':   # 낮은 보기·C2 경로는 정면에서 시작하는 것만 계산함
                nrec['why'] = f'팔 시작 자세가 정면 아님({home_of(q_now)}) → 가까이 보기 안 함'
                RUNLOG.append(dict(near_see=nrec)); return None, nrec
            low_q = list(FRONT_Q[:3]) + [FRONT_Q[3] + LOWLOOK_DJ4]

            def low_look(label):
                arm_to(low_q, 3.0, f'가까이 보기 — 낮은 보기 자세(정면 j4 +{LOWLOOK_DJ4:.2f}, {label})', tol=0.10)
                fr, _, _ = look_here(centre)
                m_, w_ = LP.measure_frames(fr, centre, pose()[:2], OAR.fit_floor)
                nrec['looks'].append(dict(pose='lowlook', label=label, n=None if m_ is None else m_['n'],
                                          width_max=None if m_ is None else m_['width_max'], frame_why=w_))
                return m_

            out_m = None
            try:
                found, where = low_look('처음'), 'lowlook'
                if found is None:
                    arm_to(list(FRONT_Q), 3.0, '정면(J1 가까이 보기 전)', tol=0.10)
                    for a_deg in (0.0, 15.0, -15.0):   # Lv3 J1 Q3: ±15 먼저
                        aj = math.radians(a_deg)
                        arm_to(LJ.with_j1(FRONT_REF, aj), 3.0, f'J1/정면 j1 {a_deg:+.0f}°(C2 p1)', tol=0.2)
                        arm_to(LJ.with_j1(LJ.LOOK_Q, aj), 3.0, f'J1/가까이 보기 j1 {a_deg:+.0f}°(C2 p2)', tol=0.2)
                        fr, _, _ = look_here(centre)
                        mj, wj = LP.measure_frames(fr, centre, pose()[:2], OAR.fit_floor)
                        cj = mj['centre_rect'] if mj is not None else centre   # Lv3 Q4: J1 보기 때 link1–물품 거리·차체 위치 기록
                        bx, by, byaw = pose()
                        nrec['looks'].append(dict(pose='j1_look', j1_deg=a_deg, n=None if mj is None else mj['n'], frame_why=wj,
                                                  link1_d=round(float(tf_pt('link1', 'odom', (cj[0], cj[1], 0.0))[0]), 3),
                                                  d_of='found' if mj is not None else 'first_measure',
                                                  base=[round(bx, 3), round(by, 3), round(byaw, 3)]))
                        arm_to(LJ.with_j1(FRONT_REF, aj), 3.0, f'J1/정면 j1 {a_deg:+.0f}°(C2 p2 역순)', tol=0.2)
                        arm_to(LJ.with_j1(FRONT_REF, 0.0), 3.0, 'J1/정면 j1 0(C2 p1 역순)', tol=0.2)
                        if mj is not None:
                            found, where = mj, f'j1 {a_deg:+.0f}'
                            break
                if found is None:
                    nrec['why'] = '가까이 봐도 처음 잰 자리 둘레에 물품 점 없음(없어졌거나 옮겨짐)'
                    print(f'[누운 물품] 가까이 보기: {nrec["why"]}', flush=True)
                    return None, nrec
                c = found['centre_rect']
                d1 = float(tf_pt('link1', 'odom', (c[0], c[1], 0.0))[0])
                nrec.update(found=where, link1_d=round(d1, 3), centre_found=[round(c[0], 3), round(c[1], 3)])
                print(f'[누운 물품] 가까이 보기: 물품이 남아 있음({where}, link1 앞 {d1:.2f} m)', flush=True)
                if where == 'lowlook' and found.get('width_max') is not None and d1 >= LP.NEAR_SEE_D - LP.NEAR_SEE_TOL:
                    out_m = found   # 낮은 보기에서 이미 보이고 폭까지 잼
                    return out_m, nrec
                if d1 < LP.NEAR_SEE_D - LP.NEAR_SEE_TOL:
                    arm_to(list(FRONT_Q), 3.0, '정면(물러서기 전 — 바퀴 움직일 땐 정면)', tol=0.10)
                    ok_b, why_b = lying_back(round(LP.NEAR_SEE_D - d1, 3), c)
                    nrec['back'] = dict(want=round(LP.NEAR_SEE_D - d1, 3), ok=bool(ok_b), why=why_b)
                    print('[누운 물품] 가까이 보기: 너무 가까움 → ' + (f'{why_b} m 물러섬' if ok_b else f'못 물러섬: {why_b}'), flush=True)
                    if not ok_b:
                        nrec['why'] = f'물러설 수 없음({why_b})'
                        return None, nrec
                m2 = low_look('물러선 뒤' if 'back' in nrec else '다시')
                if m2 is None or m2.get('width_max') is None:
                    nrec['why'] = '보이는 거리에서도 폭을 못 잼'
                    return None, nrec
                out_m = m2
                return out_m, nrec
            finally:
                arm_to(list(FRONT_Q), 3.0, '정면 자세로(가까이 보기 끝)', tol=0.10)
                ARM0[0] = arm(); ARM_FREE[0] = False
                RUNLOG.append(dict(near_see=dict(nrec, ok=out_m is not None)))

        ctx = LP.Ctx(item=a.item, standoff_base=sb, fit_floor=OAR.fit_floor, pose=pose, frames=frames_now, go_spot=go_spot,
                     look=look_here, rotate=rotate, log=lambda m: print(m, flush=True),
                     back=lying_back,   # BACK-RETRY-01: 지나온(본 빈) 칸 + 뒤 라이다 검사 후진
                     near_see=lying_near_see,   # NEAR-SEE-01
                     photo=lambda tag, extra=None: save_photo(tag, 'item', extra or {}),
                     save_depth=save_depth)   # FIRST-DEPTH-01
        out = LP.run_flow(ctx, t)
        rec.update(flow=out['rec'], why=out['why'])
        J1 = None   # J1-DIAG-01: J1으로 잡기로 했을 때 run_j1 결과(팔은 보기 자세 j1)
        if out['code'] is not None and a.lying_j1 and LJ.spot_fail(out['rec']):
            jr = run_lying_j1(out['rec'])
            if isinstance(jr, int):
                return jr
            J1 = jr
            out = dict(out, code=None, t=jr['t'], variant=jr['variant'], meas=jr['meas'], why=jr['why'])
        if out['code'] is not None:
            print(f'[누운 물품] {out["why"]} → 팔 안 움직이고 끝({out["code"]})', flush=True)
            RUNLOG.append(dict(pick_stop='lying', why=out['why'])); return out['code']
        t, variant = out['t'], out['variant']
        fresh_wait('누운 물품 측정 뒤 첫 팔 명령 전')   # O4-FRESH-01(Lv3 12-11 조건 1 (2))
        v = LG.LYING[variant]
        rec['variant'] = variant
        af_end(True)
        af_begin('precise', stage='lying' if J1 is None else 'lying_j1', goal=t)
        TEACH['goal'] = t
        dy = a.grasp_dy
        if dy is None:
            try:
                dy = float(json.load(open(os.path.expanduser('~/p3_demo_search/grasp_calib.json')))['dy'])
            except Exception:
                dy = 0.0
        rem_xy = pose()[:2]

        def approach_x(stop_x, label, tol=0.005):
            """물품 중심이 link1 앞 stop_x까지(pick 집는 자리 접근과 같은 루프). 창 맞추기는 tol .001(작은 dx도 움직이게)."""
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= tol or mono() - t0 > 40:
                    break
                if remain < best[0] - 0.003:
                    best = (remain, mono())
                elif mono() - best[1] > 2.0:
                    print(f'{label}: 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m). 이 자리(link1 앞 {p1[0]:.3f} m)에서 계속', flush=True)
                    break
                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)

        def target_now():
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            floor = tf_pt('link1', 'base_footprint', (0.0, 0.0, 0.0))[2]
            if J1 is not None:
                # J1-DIAG-01: 좌우 보정 dy는 팔 방향에 수직(j1 0에서 잰 값) → j1만큼 돌림(Claude 제안). O2 창·dz는 j1 0 등가 거리(C2의 x)로 찾음.
                jj = LJ.j1_of(p1[0], p1[1])
                gx, gy = p1[0] - dy * math.sin(jj), p1[1] + dy * math.cos(jj)
                ok_c, why_c, xe, jd = LJ.contract(gx, gy)
                rec['j1_target'] = dict(gx=round(gx, 4), gy=round(gy, 4), x_eq=round(xe, 4), j1_deg=round(jd, 2), ok=ok_c, why=why_c,
                                        j1_look_deg=round(math.degrees(J1['j1']), 2))
                if not ok_c:
                    return gx, gy, floor, None, why_c
                g, why = LG.grasp_params(variant, xe, 0.0, floor, tol=LP.WIN_TOL)
                if g is not None:
                    g = dict(g, gx=gx, gy=gy)
                return gx, gy, floor, g, why
            gx, gy = p1[0], p1[1] + dy
            g, why = LG.grasp_params(variant, gx, gy, floor, tol=LP.WIN_TOL)
            return gx, gy, floor, g, why

        if J1 is None:
            approach_x(v['x_target'], '누운 물품 집는 자리 접근')
        gx, gy, floor, g, why = target_now()
        rec['first'] = dict(gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
        if g is None and J1 is None:
            dx = LP.window_dx(math.hypot(gx, gy), variant)
            print(f'[누운 물품] {why} → odom 직진 {dx:+.3f} m로 맞춤', flush=True)
            if dx > 0:
                approach_x(gx - dx, '누운 물품 창 맞추기(앞)', tol=0.001)
            elif dx < 0:
                forward_back(-dx)
            gx, gy, floor, g, why = target_now()
            rec['fix'] = dict(dx=round(dx, 4), gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
        moved = math.dist(rem_xy, pose()[:2])
        rec['moved_since_measure_m'] = round(moved, 3)
        if g is None:
            print(f'[누운 물품] {"J1 자리에서" if J1 is not None else "맞춘 뒤에도"} {why}', flush=True)
            j1_out(why)
            RUNLOG.append(dict(pick_stop='lying_window' if J1 is None else 'lying_j1_window', why=why)); return LP.SKIP_CODE
        if not final_move_ok(moved):
            print(f'[누운 물품] 잰 뒤 odom {moved:.3f} m 이동 > {FINAL_MOVE_MAX} m → 집기 안 함(팔 안 내림)', flush=True)
            j1_out(f'moved {moved:.3f}')
            RUNLOG.append(dict(pick_stop='lying_final', why=f'moved {moved:.3f} > {FINAL_MOVE_MAX}')); return LP.SKIP_CODE
        if J1 is None and getattr(a, 'lying_align_look', False) and not (ALIGN_X_RANGE[0] <= gx <= ALIGN_X_RANGE[1]):
            # Lv3 조건 1: C2 근거 x 범위 밖 → 보기 자세로 가지 않고 예전처럼(다시 보기 없이) 잡음
            RUNLOG.append(dict(lying_align=dict(result='skip_range', gx=round(gx, 4), gy=round(gy, 4), x_range=list(ALIGN_X_RANGE),
                                                why='다시 보기 자세 근거(C2 a 0 p2) x 범위 밖 → 다시 보기 생략')))
            print(f'[누운 물품] 다시 보기 생략: 물품 link1 x {gx:.3f} m가 근거 범위 {ALIGN_X_RANGE[0]}~{ALIGN_X_RANGE[1]} 밖(C2) → 예전처럼 잡음', flush=True)
        elif J1 is None and getattr(a, 'lying_align_look', False):
            # ALIGN-LOOK-01(12-13 10회차 run 230807: 끝 쪽 자리에서 잰 뒤 .155 m 다가가며 물품 중심 쪽으로 돌아 팩 긴 축이 닫는 방향에서
            # 크게 틀어진 채 내림 → 41.8 mm까지 닫혀 빈손). 내리기 직전 같은 자리에서 다시 재서 팔 방향(joint1) 기준으로 확인.
            al = dict(shift_max=ALIGN_SHIFT_MAX, shift_max_src='Claude 제안값', before=[round(t[0], 4), round(t[1], 4)], variant_before=variant,
                      gx=round(gx, 4), x_range=list(ALIGN_X_RANGE))
            t_al = mono()
            RUNLOG.append(dict(lying_align=al))
            arm_to(LJ.with_j1(LJ.LOOK_Q, 0.0), 3.0, '누운 물품 내리기 전 다시 보기(ALIGN-LOOK-01, C2 p2 a 0)', tol=0.2)
            frames_a, cok_a, cwhy_a = look_here(t)
            piv_a = tuple(tf_pt('odom', 'link1', (LJ.PIVOT_X, 0.0, 0.0))[:2])
            ma, wa = LP.measure_frames(frames_a, t, piv_a, OAR.fit_floor)
            sta = LG.next_step('end', ma, a.item)
            bada = LP.sanity(ma, a.item) if sta['action'] == 'grasp' else None
            shift = None if ma is None else math.dist(ma['centre_rect'], t)
            al.update(confirm_ok=bool(cok_a), confirm_why=cwhy_a, frame_why=wa, action=sta['action'], step_why=sta['why'],
                      variant=sta.get('variant'), sanity=bada, shift=None if shift is None else round(shift, 4),
                      meas=None if ma is None else {k: ma[k] for k in ('width_max', 'width_mid', 'H', 'S1', 'L1', 'th1', 'centre_rect', 'view', 'n')})
            if ma is not None:
                al['gamma_deg'] = round(LG.fold_angle_deg(ma['view'], ma['th1']), 2)
            save_photo('lyingalign', 'item', dict(action=sta['action'], width_max=None if ma is None else ma['width_max']))
            al['look_s'] = round(mono() - t_al, 2)   # Lv3 조건 4: 다시 보기(팔 보기 자세+잼) 실제 시간
            print(f'[누운 물품] 내리기 전 다시 보기(팔 방향 기준): {LP._brief(ma)} → {sta["why"]}'
                  + (f' (치수표 밖 {bada})' if bada else '') + ('' if shift is None else f', 앞 잰 중심과 {shift * 100:.1f} cm'), flush=True)
            ok_a = (sta['action'] == 'grasp' and not bada and shift is not None and shift <= ALIGN_SHIFT_MAX
                    and sta.get('variant') == variant)
            if ok_a:
                t = (float(ma['centre_rect'][0]), float(ma['centre_rect'][1]))   # 더 가까이·팔 방향으로 잰 새 중심
                gx, gy, floor, g, why = target_now()
                al['after'] = dict(gx=round(gx, 4), gy=round(gy, 4), ok=g is not None, why=why)
                if g is None:
                    ok_a = False
                    al['why_not'] = f'새 중심으로 집기 창 밖: {why}'
            arm_to(list(FRONT_REF), 3.0, '정면(다시 보기 끝, C2 p2 역순)', tol=0.2)   # 잡기는 지금과 같은 정면→'3/물품 위' 길(C2 p3는 x .29~.305만이라 안 씀)
            if ok_a:
                al['result'] = 'grasp'
                print('[누운 물품] 다시 보기 맞음 → 새 중심으로 잡음', flush=True)
            else:
                why_al = al.get('why_not') or (f'다시 보기: {sta["why"]}' + (f'·치수표 밖 {bada}' if bada else '')
                                               + ('' if shift is None or shift <= ALIGN_SHIFT_MAX else f'·중심 {shift:.3f} m 차 > {ALIGN_SHIFT_MAX}')
                                               + ('' if sta.get('variant') in (None, variant) else f'·변종 {sta.get("variant")} ≠ {variant}'))
                if not a.lying_j1 or ma is None:
                    al['result'] = 'skip'
                    print(f'[누운 물품] {why_al} → 팔 안 내리고 끝(14)', flush=True)
                    RUNLOG.append(dict(pick_stop='lying_align', why=why_al)); return LP.SKIP_CODE
                al['result'] = 'j1'
                print(f'[누운 물품] {why_al} → J1 자리로 다시 잡기', flush=True)
                jr = run_lying_j1(dict(steps=[dict(meas=ma)]), entry='align')
                if isinstance(jr, int):
                    return jr
                J1 = jr
                t, variant = jr['t'], jr['variant']
                v = LG.LYING[variant]
                rec['variant'] = variant
                rec['j1_from_align'] = True
                rem_xy = pose()[:2]
                gx, gy, floor, g, why = target_now()
                rec['first_j1'] = dict(gx=round(gx, 4), gy=round(gy, 4), r=round(math.hypot(gx, gy), 4), ok=g is not None, why=why)
                if g is None:
                    print(f'[누운 물품] J1 자리에서 {why}', flush=True)
                    j1_out(why)
                    RUNLOG.append(dict(pick_stop='lying_j1_window', why=why)); return LP.SKIP_CODE
                moved = math.dist(rem_xy, pose()[:2])
        gz, phi = g['gz'], g['phi']
        jg = arm_ik.ik_phi(gx, gy, gz, phi)                  # O2가 계산한 φ 그대로(다른 φ로 바꾸지 않음)
        jp = arm_ik.ik_phi(gx, gy, gz + 0.06, phi) if jg is not None else None
        if jp is None and jg is not None:
            jp, _ = arm_ik.ik(gx, gy, gz + 0.06)
        jl = arm_ik.ik_phi(gx, gy, gz + 0.08, phi) if jg is not None else None
        if jl is None and jg is not None:
            jl, _ = arm_ik.ik(gx, gy, gz + 0.08)
        MEAS = [dict(stage='lying', variant=variant, odom=[round(t[0], 3), round(t[1], 3)], r=g['r'], dz=g['dz'],
                     width_max=out['meas']['width_max'], moved_since_measure_m=round(moved, 3))]
        print(f'[누운 물품] {variant}: 집기 목표 link1 ({gx:.3f},{gy:.3f},{gz:.3f}) r {g["r"]:.3f}, 바닥 {floor:.3f}, φ {phi}, dz {g["dz"]}, '
              f'닫는 폭 {g["grip_w"]}, 넣는 깊이 {g["inside"]} | 기록만: {g.get("note", "")}', flush=True)
        RUNLOG.append(dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], target_odom=[round(t[0], 3), round(t[1], 3)], dy=dy,
                           phi=phi, lying=dict(variant=variant, grasp={k: g[k] for k in g if k not in ('gx', 'gy', 'gz')}), candidates=MEAS))
        PICKED[0] = (float(t[0]), float(t[1]))
        if jg is None or jp is None or jl is None:
            print(f'IK 실패(φ {phi} 고정, R6): link1 앞 {gx:.3f} m·높이 {gz:.3f} m → 팔 안 움직임')
            j1_out('IK 실패')
            return 8
        if J1 is not None:   # J1-DIAG-01: IK j1이 계약 j1과 같은지 기록(같은 식이라 차 0이어야 함)
            rec['j1_target']['ik_j1_deg'] = [round(math.degrees(q_[0]), 2) for q_ in (jp, jg, jl)]

        def lower_two_step():
            """Lv3 O4 F4(충돌 방지): S1 목표 +.03까지 내려 명령 FK − 실제 FK 차(처짐 dz_sag·ex·ey)를 재고 그만큼 옮긴 최종 목표로(같은 φ IK, 없으면 14).
            S2 최종 도착 뒤 실제 관절 FK로 손가락–바닥 여유(lying_pick.finger_clearance) < .002면 닫지 않고 +.06 위로 올린 뒤 14.
            → (None, 최종 관절) 또는 (14, None). 12-10 14:41 세운 집기 실측 처짐 1.45 cm > O2 손가락–바닥 .002(900 mA 정지는 닿은 뒤)."""
            rl = dict(stage_dz=LP.LOWER_STAGE_DZ, need=LP.FINGER_FLOOR_MIN)
            RUNLOG.append(dict(lying_lower=rl))

            def abort(why):
                rl['abort'] = why
                print(f'[누운 물품] {why} → 닫지 않고 위로(+.06)·팔 복귀, 14', flush=True)
                arm_to(jp, 2.0, '4x/위로(+.06)', tol=0.25)
                save_photo('lyingabort', 'item', dict(why=why))
                go_home(q0)
                return LP.SKIP_CODE, None

            r4 = lambda v: [round(float(u), 4) for u in v]  # noqa: E731
            jh = arm_ik.ik_phi(gx, gy, gz + LP.LOWER_STAGE_DZ, phi)
            if jh is None:
                return abort(f'목표 +{LP.LOWER_STAGE_DZ} m 같은 φ IK 없음 → 내리지 않음')
            arm_to(jh, 2.5, f'4a/내리기(목표 +{LP.LOWER_STAGE_DZ})', tol=0.25)
            cur, _ = logical_now()
            pa, pha = arm_ik.fk(cur)
            pc, _ = arm_ik.fk(jh)
            tgt, e = LP.sag_target((gx, gy, gz), pc, pa)
            rl['stage'] = dict(cmd=r4(pc), actual=r4(pa), phi_actual=round(pha, 4), ex=round(e[0], 4), ey=round(e[1], 4), dz_sag=round(e[2], 4))
            print(f'[누운 물품] +{LP.LOWER_STAGE_DZ} 자세 처짐: 높이 {e[2] * 100:+.1f} cm·앞 {e[0] * 100:+.1f}·옆 {e[1] * 100:+.1f} → 그만큼 옮겨 내림', flush=True)
            jf = arm_ik.ik_phi(tgt[0], tgt[1], tgt[2], phi)
            rl['final_cmd'] = r4(tgt)
            if jf is None:
                return abort('처짐 보정 목표 같은 φ IK 없음 → 내리지 않음')
            arm_to(jf, 2.5, '4b/내리기(처짐 보정)', tol=0.25)
            cur, _ = logical_now()
            pf, phf = arm_ik.fk(cur)
            clr = LP.finger_clearance(pf[2] - floor, phf)
            rl['final'] = dict(actual=r4(pf), phi_actual=round(phf, 4), pad_above_floor=round(pf[2] - floor, 4),
                               clearance=None if clr is None else round(clr, 4), miss=r4((gx - pf[0], gy - pf[1], gz - pf[2])))
            if clr is None or clr < LP.FINGER_FLOOR_MIN:
                return abort(f'도착 뒤 손가락–바닥 여유 {"판정 불가(φ 표 밖)" if clr is None else f"{clr * 1000:.1f} mm"} < {LP.FINGER_FLOOR_MIN * 1000:.0f} mm')
            print(f'[누운 물품] 도착: 손가락–바닥 여유 {clr * 1000:.1f} mm, 목표와 차 높이 {(gz - pf[2]) * 100:+.1f} cm', flush=True)
            return None, jf

        return grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, g['grip_w'],
                          dict(inside=g['inside'], grip_w=g['grip_w'], drop_window=list(v['drop_window']), lying=variant),
                          lower=lower_two_step, j1_zero=J1 is not None)

    def pick(res, bin_front=None):
        if a.shape == 'measured' and a.orientation == 'lying':
            return pick_lying(res, bin_front)   # TRASH-GRASP O4(기본 off라 지금 동작 그대로)
        t = target_of(res)
        tops = [f['candidates'][0]['top'] for f in res if f.get('ok') and f.get('candidates')]
        if t is None or not tops:
            print('대상 좌표 없음'); return 3
        top = float(np.median(tops))
        exp_top = ITEM_TOP.get(a.item, {}).get(a.orientation) if a.item else None
        if exp_top is None or a.orientation != 'standing' or exp_top < 0.118 or a.item not in ITEM_GRIP_W:
            print(f'집기는 세운 물품만(꼭대기 ≥ .118 m, --item 필요) — Lv3 DEMO-FRONT-SMOOTH-01 (d). 지금: {a.item} {a.orientation} → 집기 안 함'); return 7
        q0, g0 = logical_now()
        if home_of(q0) is None:
            print(f'팔이 정면·B 자세가 아님 {[round(v, 3) for v in q0]} → 집기 안 함'); return 7
        q0 = list(FRONT_REF if home_of(q0) == 'front' else B_REF)   # 12-10 밤: 복귀 목표는 설계 자세(처진 실제값을 쓰면 실행마다 쌓임)
        def face_center(t, res):
            """보이는 앞면 중앙값 → 물품 중심(카메라에서 멀어지는 쪽으로 반지름×.8)."""
            cams = [f['cam_xy'] for f in res if f.get('cam_xy')]
            hd = face_shift(a.item, ITEM_HALF_DEPTH, NEAR_FACE_K)   # PACK-CENTER-01
            if not cams or hd <= 0:
                return t
            cx, cy = float(np.median([q[0] for q in cams])), float(np.median([q[1] for q in cams]))
            v = np.array([t[0] - cx, t[1] - cy]); v = v / max(1e-6, np.linalg.norm(v))
            return (t[0] + v[0] * hd, t[1] + v[1] * hd)

        t = face_center(t, res)
        ITEM_T[0] = (float(t[0]), float(t[1]))   # 12-10 16시: 다시 재기까지 LO가 고침
        # 12-10 사용자: 찾은 뒤부터 들기 판정까지 접근 장면(V2: approach 단계, 교사 목표 = 물품 중심(LO 고침))
        af_begin('approach', stage='found', goal=lambda: ITEM_T[0])
        MEAS = [dict(stage='first', odom=[round(t[0], 3), round(t[1], 3)])]
        if a.orientation == 'standing' and top < exp_top - a.top_tol:   # CRUSHED-CAND-02
            print(f'꼭대기 {top * 100:.1f} cm < 기대 {exp_top * 100:.1f}−{a.top_tol * 100:.1f} cm → 세운 채 찌그러진 물품으로 봄(집는 높이는 잰 꼭대기−1.2 cm)', flush=True)
            RUNLOG.append(dict(crushed_standing=dict(top=round(top, 4), exp=exp_top, lo=round(item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min)[0], 4))))
        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f})(앞면→중심 보정), 높이 {top * 100:.1f} cm → 정면 회전·link1 앞 {a.premeasure_x} m에서 다시 재기', flush=True)

        def drive_to(t, stop_x, label):
            """t 쪽으로 돌고 link1 앞 stop_x까지. ITEM_T가 있으면 LO가 고친 그 값을 매번 씀(돌기 전·접근 중)."""
            af_stage('drive:' + label)
            cur = (lambda: ITEM_T[0]) if ITEM_T[0] is not None else (lambda: t)
            x, y, yaw = pose()
            t = cur()
            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
            low = LOWOBS['on']   # APPROACH-LOWOBS-01: 이 접근(다시 재기 전)만
            if low:
                n0, b0 = LOWOBS['n'], LOWOBS['blocks']
                print(f'[낮은 장애물] 감시 켬: 남은 접근 띠(폭 ±{FOOT[3] + LOWOBS_MARGIN:.3f} m)에 카메라로 {LOWOBS_NEED}장 넘게 본 낮은 장애물이면 정지'
                      f'(사각: 범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안, 3 cm 미만)', flush=True)
            t0 = mono(); best = (float('inf'), mono())
            while True:
                spin(0.05); check()
                t = cur()
                p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
                remain = p1[0] - stop_x
                if remain <= 0.005 or mono() - t0 > 40:
                    break
                if low:
                    lowobs_tick()
                    x, y, yaw = pose()
                    hits = lowobs_band(LOWOBS['cnt'], x, y, t, remain, LOWOBS['item_r'])
                    if hits:
                        how = lowobs_blocked(hits, cur, stop_x, label)
                        if how == 'detour':
                            x, y, yaw = pose(); t = cur()
                            rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
                        t0 = mono(); best = (float('inf'), mono())   # 기다리기·우회 시간은 40 s·2 s 판정에 안 셈
                        continue
                if remain < best[0] - 0.003:
                    best = (remain, mono())
                elif mono() - best[1] > 2.0:
                    print(f'{label}: 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m, Pi는 .30 m 미만이면 전진 막음). '
                          f'이 자리(물품 link1 앞 {p1[0]:.3f} m)에서 계속', flush=True)
                    break
                send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
            stop(); spin(0.8)
            if low:
                RUNLOG.append(dict(lowobs_summary=dict(label=label, frames=LOWOBS['n'] - n0, blocks=LOWOBS['blocks'] - b0,
                                                       cells_now=sum(1 for v in LOWOBS['cnt'].values() if v >= LOWOBS_NEED))))

        p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
        rem_xy = pose()[:2]
        if p1[0] > a.premeasure_x + 0.03:
            drive_to(t, a.premeasure_x, '다시 재기 전 접근')
            if ITEM_T[0] is not None and math.dist(ITEM_T[0], t) > 0.002:
                MEAS.append(dict(stage='lo_corrected', odom=[round(ITEM_T[0][0], 3), round(ITEM_T[0][1], 3)],
                                 shift_cm=round(math.dist(ITEM_T[0], t) * 100, 1)))
                print(f'[LO] 물품 자리 고침 {math.dist(ITEM_T[0], t) * 100:.1f} cm → ({ITEM_T[0][0]:.3f},{ITEM_T[0][1]:.3f})', flush=True)
                t = ITEM_T[0]
            ITEM_T[0] = None
            af_end(True)                                   # V2: approach 끝(다시 재기 거리 도착)
            af_begin('precise', stage='remeasure', goal=t)
            res2, why2, _ = confirm('item', near=t, near_r=0.10, allow_grip_zone=True)
            t2, msg = pick_measure_decision('remeasure', t, res2, why2, face_center, target_of)
            if t2 is None and REMEASURE_SIDE_DEG > 0:   # REMEASURE-SIDE-01
                MEAS.append(dict(stage='remeasure', ok=False, why=why2, side_deg=0))
                save_photo('remeasure', 'item', dict(why=why2, ok=False, candidates=MEAS))
                print(f'[다시 재기] 정면에서 실패({why2}) — 그리퍼 손가락이 물품 아래를 가렸을 수 있음 → 오른쪽으로 '
                      f'{REMEASURE_SIDE_DEG:.0f}° 돌아 한 번 더 잼(Claude 제안값)', flush=True)
                try:
                    rotate(-REMEASURE_SIDE_DEG)
                    res2, why2, _ = confirm('item', near=t, near_r=0.10, allow_grip_zone=True)
                except Blocked as e:
                    res2, why2 = None, f'옆으로 돌기 막힘({e})'
                t2, msg = pick_measure_decision('remeasure', t, res2, why2, face_center, target_of)
                RUNLOG.append(dict(remeasure_side=dict(deg=-REMEASURE_SIDE_DEG, ok=t2 is not None, why=why2)))
            MEAS.append(dict(stage='remeasure', ok=t2 is not None, why=why2,
                             odom=None if t2 is None else [round(t2[0], 3), round(t2[1], 3)],
                             shift_cm=None if t2 is None else round(math.dist(t, t2) * 100, 1)))   # Lv3 G3
            save_photo('remeasure', 'item', dict(why=why2, ok=bool(res2), candidates=MEAS))
            print(msg, flush=True)
            if t2 is None:
                RUNLOG.append(dict(pick_stop='remeasure', why=why2, candidates=MEAS)); return 14
            t = t2
            TEACH['goal'] = t
            rem_xy = pose()[:2]
        else:
            ITEM_T[0] = None
            af_end(True, '처음 측정이 이미 다시 재기 거리 안')   # V2: approach 장이 거의 없음
            af_begin('precise', stage='near', goal=t)
            MEAS.append(dict(stage='remeasure', skipped=f'처음 측정이 이미 link1 앞 {p1[0]:.3f} m'))
        dy = a.grasp_dy
        if dy is None:
            try:
                dy = float(json.load(open(os.path.expanduser('~/p3_demo_search/grasp_calib.json')))['dy'])
            except Exception:
                dy = 0.0
        deep = GRASP_DEEP[0]   # GRASP-DEEP-01: 다시 잡기면 >0
        if deep > 0:
            print(f'[다시 잡기 궤적] 이번엔 물품을 {deep * 100:.1f} cm 더 깊이 손가락 사이로: 차체를 그만큼 더 다가가고 팔은 같은 거리로 뻗음(Claude 제안값)', flush=True)
        t0 = mono(); best = (float('inf'), mono())
        x, y, yaw = pose()
        rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
        while True:
            spin(0.05); check()
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            remain = p1[0] - (a.grasp_x - deep)
            if remain <= 0.005 or mono() - t0 > 40:
                break
            if remain < best[0] - 0.003:
                best = (remain, mono())
            elif mono() - best[1] > 2.0:
                print(f'2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 라이다 {front():.2f} m, Pi는 .30 m 미만이면 전진 막음). '
                      f'이 자리(물품 link1 앞 {p1[0]:.3f} m)에서 집기 계산', flush=True)
                break
            send(min(a.vx, 0.6 * remain + 0.015), max(-0.12 * SPD, min(0.12 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
        stop(); spin(0.8)
        # 12-10 B1 마지막 재기는 집는 자리(link1 앞 .30 ≈ 차체 중심 .21)에서 D435 깊이가 물품에 12~15 %만 나오고(최소 거리 안) 그리퍼가 가려
        # 물리적으로 못 잼(12-10 14:36 cokefinalmeasure_2612101436). → 카메라로 잰 마지막 값은 다시 재기(.42) 값이고, 거기서 집는 자리까지 odom 직진만.
        moved = math.dist(rem_xy, pose()[:2])
        MEAS.append(dict(stage='final', camera=False, why='집는 자리는 깊이 최소 거리 안·그리퍼 가림 → 다시 재기 값 사용',
                         odom=[round(t[0], 3), round(t[1], 3)], moved_since_measure_m=round(moved, 3)))
        save_photo('finalmeasure', 'item', dict(camera=False, moved_since_measure_m=round(moved, 3), candidates=MEAS))
        if not final_move_ok(moved):
            print(f'집는 자리: 마지막으로 잰 뒤 odom {moved:.3f} m 이동 > {FINAL_MOVE_MAX} m → 카메라 없이 먼 거리를 온 것이라 집기 안 함(팔 안 내림)', flush=True)
            RUNLOG.append(dict(pick_stop='final', why=f'moved {moved:.3f} > {FINAL_MOVE_MAX}', candidates=MEAS)); return 14
        print(f'집는 자리: 카메라 재기 안 함(깊이 최소 거리 안·그리퍼 가림). 마지막으로 잰 뒤 odom {moved:.3f} m 이동, 그 값으로 집기', flush=True)
        p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
        floor = tf_pt('link1', 'base_footprint', (0.0, 0.0, 0.0))[2]
        gz = max(floor + top - 0.012, floor + 0.012)
        gy = p1[1] + dy
        if dy:
            print(f'좌우 보정 dy {dy:+.3f} m 적용(+왼쪽)', flush=True)
        d_used, jg, jp, jl, phi = grasp_ik_deep(arm_ik.ik, arm_ik.ik_phi, p1[0], gy, gz, deep)   # GRASP-DEEP-01
        gx = p1[0] + d_used
        if deep > 0:
            RUNLOG.append(dict(grasp_deep=dict(want=round(deep, 3), used=round(d_used, 3), item_link1_x=round(p1[0], 3))))
            print(f'[다시 잡기 궤적] 물품 link1 앞 {p1[0]:.3f} m, 팔은 {gx:.3f} m로(더 넣음 {d_used * 100:.1f} cm'
                  + ('' if d_used >= deep - 1e-9 else f', {deep * 100:.1f} cm는 IK 범위 밖이라 줄임') + ')', flush=True)
        print(f'집기 목표 link1 ({gx:.3f},{gy:.3f},{gz:.3f}), 바닥 {floor:.3f}, phi {phi}', flush=True)
        RUNLOG.append(dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], target_odom=[round(t[0], 3), round(t[1], 3)], dy=dy, phi=phi, candidates=MEAS))
        PICKED[0] = (float(t[0]), float(t[1]))
        if not (jg and jp and jl):
            print(f'IK 실패: link1 앞 {gx:.3f} m·높이 {gz:.3f} m는 R6 관절 범위 밖(서 있는 물품은 약 .37 m, 누운 물품은 약 .32 m까지) → 팔 안 움직임'); return 8
        return grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, ITEM_GRIP_W[a.item])

    def grasp_tail(gx, gy, gz, phi, jg, jp, jl, q0, bin_front, MEAS, grip_w, G_extra=None, lower=None, j1_zero=False):
        """pick()의 집기 뒤 공통 부분(물품 위→내리기→처짐 보정→닫기→들기→확인→운반/내려놓기). TRASH-GRASP O4: pick_lying도 씀.
        본문은 앞 판 pick()과 같고 닫는 폭(grip_w)·deliver/reset에 넘기는 G_extra(inside·grip_w·drop_window·lying)만 인자로 받음."""
        save_photo('prepick', 'item', dict(grasp_target_link1=[round(gx, 3), round(gy, 3), round(gz, 3)], candidates=MEAS))
        try:
            ARM_HIST[0] = dict(q0=[round(float(v), 4) for v in q0], goals=[])   # ROT-BLOCK-02 D3
            leave_home(q0)
            grip_to(GRIP_OPEN_CMD, '열기')
            arm_to(jp, 3.0, '3/물품 위', tol=0.2)
            if lower is not None:   # TRASH-GRASP O4 누운 물품: Lv3 F4 두 단계 내리기(S1)·도착 뒤 손가락–바닥 확인(S2)
                code_, jg = lower()   # 이후 내려놓기·deliver·reset은 보정한 최종 관절을 씀
                if code_ is not None:
                    return code_
            else:
                arm_to(jg, 2.5, '4/내리기', tol=0.25)
                # 12-10 14:41 실물: 내린 자세에서 j3가 .049 rad 덜 가 손끝이 목표보다 .9 cm 짧고 1.45 cm 낮음(콜라 앞 허공에서 닫힘).
                # 실제 관절 FK로 수평 차이만 다시 겨눔(높이는 그대로: 낮아진 만큼 물품 옆면을 더 깊게 잡음).
                cur, _ = logical_now()
                pa, _ = arm_ik.fk(cur)
                ex, ey = gx - pa[0], gy - pa[1]
                RUNLOG.append(dict(sag=dict(target=[round(gx, 4), round(gy, 4), round(gz, 4)], actual=[round(v, 4) for v in pa], ex=round(ex, 4), ey=round(ey, 4))))
                jf, why_sag = sag_aim((gx, gy, gz), pa, phi, arm_ik.ik_phi, z_up=grip_w < CAP_GRIP_W_MAX)   # CAP-Z-01
                print(f'처짐 보정: {why_sag}', flush=True)
                RUNLOG[-1]['sag']['decision'] = why_sag
                if jf is not None:
                    arm_to(jf, 1.5, '4b/처짐 보정', tol=0.25)
                    cur, _ = logical_now(); pb, _ = arm_ik.fk(cur)
                    RUNLOG.append(dict(sag_after=dict(actual=[round(v, 4) for v in pb], ex=round(gx - pb[0], 4), ey=round(gy - pb[1], 4), ez=round(gz - pb[2], 4))))
                    print(f'    보정 뒤 손끝 차이 앞 {(gx - pb[0]) * 100:+.1f} cm·옆 {(gy - pb[1]) * 100:+.1f} cm', flush=True)
            ARM_HIST[0] = None   # ROT-BLOCK-02 D3: 닫기부터는 물품이 손에 있을 수 있음 → 되짚기 기록 끝
            held = grip_close_g3(grip_w)
            save_photo('grasp', 'item', dict(held_reference_only=held))
            t_g = max((stamp_s(x) for x in S['depth']), default=float('-inf'))   # HELD-LIFT-01: 잡은 직후 받은 깊이보다 늦은 것
            dl_b, d_before = time.monotonic() + 1.0, None
            while d_before is None and time.monotonic() < dl_b:
                spin(0.05)
                d_before = fresh_after(list(S['depth']), t_g, stamp_s)
            if d_before is None:
                print('들기 전 깊이: 1 s 안에 새 프레임이 안 옴 → 들기 전후 비교 안 함', flush=True)
            arm_to(jl, 2.5, '5/들기', tol=0.25)
            t_ref = max((stamp_s(x) for x in S['depth']), default=float('inf'))   # 들기 완료 때까지 받은 깊이보다 늦은 것만
            dl, d_new = time.monotonic() + 1.0, None
            while d_new is None and time.monotonic() < dl:
                spin(0.05)
                d_new = fresh_after(list(S['depth']), t_ref, stamp_s)
            lh, lfrac = None, None
            if d_new is None:
                print('들기 확인: 들기 뒤 새 깊이 프레임이 1 s 안에 안 옴 → unknown, 그리퍼 판정 그대로', flush=True)
            else:
                try:
                    inf_ = S['info']
                    lh, lfrac = lift_held(img_array(d_new), region=lift_region_for(inf_.k, inf_.width, inf_.height, CS))   # 12-10 360도 같은 시야
                except Exception as e:   # noqa: BLE001
                    print(f'들기 확인 깊이 오류 {e} → unknown, 그리퍼 판정 그대로', flush=True)
            lh_old, fb, dv, lu = lh, None, None, None
            if d_new is not None and d_before is not None:
                try:
                    inf_ = S['info']
                    reg = lift_region_for(inf_.k, inf_.width, inf_.height, CS)
                    fb = region_valid_frac(img_array(d_before), reg)
                    dv = None if fb is None or lfrac is None else round(lfrac - fb, 3)
                    lu = lift_unchanged_held(fb, lfrac, GRIP_LAST.get('g'), GRIP_LAST.get('tgt'))
                except Exception as e:   # noqa: BLE001
                    print(f'들기 전후 깊이 비교 오류 {e} → 비교 안 함', flush=True)
            if lu and lh is not True:
                lh = True
            g_l, t_l = GRIP_LAST.get('g'), GRIP_LAST.get('tgt')
            RUNLOG.append(dict(lift_check=dict(grip_held=held, depth_valid=lfrac, lift_held='unknown' if lh is None else lh,
                                               lift_held_old='unknown' if lh_old is None else lh_old, depth_valid_before=fb, dv=dv,
                                               grip_over_tgt=None if g_l is None or t_l is None else round(g_l - t_l, 4),
                                               unchanged_held='unknown' if lu is None else lu)))
            if lh_old and not held:
                print(f'그리퍼 간격으로는 빈손이지만 들어 올린 뒤 손가락 사이 깊이 유효 {lfrac}(< {LIFT_VALID_MAX}) → 물품이 들려 있음(눌리는 빈 캔 등)', flush=True)
            elif lu and not lh_old and not held:
                print(f'그리퍼 간격으로는 빈손이지만 들기 전후 깊이 유효 {fb}→{lfrac}(변화 {dv:+.2f} < {LIFT_DV_MAX})로 화면이 그대로이고 '
                      f'그리퍼가 목표보다 {(g_l - t_l):.4f} 덜 닫혀 멈춤 → 물품이 같이 들림(HELD-LIFT-01)', flush=True)
            elif lh is False and held:
                print(f'주의: 그리퍼는 잡음인데 들어 올린 뒤 손가락 사이 깊이 유효 {lfrac} → 물품이 안 보임', flush=True)
            held = held_after_lift(held, lh)
            print('*** 들어 올림(잡음 판정은 참고용, 근거 없음): ' + ('물품 잡음' if held else ('판정 불가(A표 환산 불가)' if held is None else '빈손')) + ' ***', flush=True)
            keep_rec = bin_front is not None and bool(held)
            af_lift(dict(held=held, lift_held=lh, depth_valid=lfrac, depth_valid_before=fb, dv=dv), keep=keep_rec)   # 12-10: 들기 판정까지(V2: --bin 잡음이면 운반까지 계속)
            if keep_rec:
                af_begin('carry')
            spin(1.0)
            if a.hold and bin_front is None:
                hold_wait()
            else:
                save_photo('pick', 'item', dict(held_reference_only=held))
                spin(2.0)
            if bin_front is not None:
                if not held:
                    if held is False and a.grasp_retry > 0 and not a.reset:   # Lv3 MISSION-FIX-ALL-01 조건 4: 다시 잡기 전 열기는 낮은 자세에서
                        print('빈손 → 수거함 가지 않음, 잡은 낮은 자세로 내려 그리퍼를 연 뒤 팔 복귀(판정이 틀려도 물품은 바닥에 놓임)', flush=True)
                        arm_to(jg, 2.5, '다시 잡기 전/내려놓기', tol=0.25)
                        grip_to(GRIP_OPEN_CMD, '다시 잡기 전 열기(낮은 자세)')
                        arm_to(jp, 2.0, '다시 잡기 전/위로', tol=0.25)
                        RUNLOG.append(dict(regrasp_open=dict(at='jg', why='Lv3 조건 4')))
                    else:
                        print('빈손 → 수거함 가지 않음, 팔 복귀')
                    try:   # REGRASP-LOOK-01: 잡으려던 자리(odom)를 기억 — 다시 잡기는 그 자리부터 봄
                        LAST_EMPTY[0] = tuple(float(v) for v in tf_pt('odom', 'link1', (gx, gy, 0.0))[:2])
                    except Exception:   # noqa: BLE001
                        LAST_EMPTY[0] = None
                    go_home(q0)
                    RUNLOG.append(dict(pick_empty=held is False, xy=None if LAST_EMPTY[0] is None else [round(v, 3) for v in LAST_EMPTY[0]]))   # GRASP-RETRY-01: 확실한 빈손만 True(판정 불가 None은 다시 안 함)
                    if a.reset:   # BIN-RESET-01: 물품은 그대로, 출발점으로만 돌아옴
                        reset_return(9)
                    return 9
                if j1_zero and abs(float(jl[0])) > 1e-3:
                    # J1-CARRY-01(12-13 사용자): J1으로 잡았으면 들기 자세(+.08)에서 든 채 j1만 0으로 → 그 뒤는 j1 0으로 잡은 것과 같은 자세(반경 r 같음).
                    # 근거(Lv3 조건 1 정정): j1만 돌리므로 높이(들기 +.08)·φ·반경 그대로 → 도는 동안 자세는 j1-DIAG C2(c2.json ef22bb58)가 x .29~.305·
                    # j1 −25~+25°(5° 간격)에서 든 물품 포함 FCL로 통과시킨 p4 들기 끝 자세들의 연속. j1 0이 차체에서 가장 멀고, 가장 가까운 건 시작(|j1| 최대).
                    j1_was = float(jl[0])
                    if abs(math.degrees(j1_was)) > LJ.J1_MAX_DEG + 1.0:
                        # Lv3 J1-CARRY-01 조건 2: 근거(C2 p4 FCL)는 |j1| ≤ 25°·x .29~.305 안만 — 밖이면 돌지 않고 든 채 그 자리 hold로 끝(fail-closed)
                        why_ = f'J1 든 채 j1 {math.degrees(j1_was):+.1f}° > {LJ.J1_MAX_DEG:.0f}°+1 — 돌림 근거(C2) 밖 → 돌지 않고 든 채 hold로 끝'
                        print(f'[J1] {why_}. 팔을 받칠 준비를 하세요.', flush=True)
                        RUNLOG.append(dict(pick_stop='j1_carry_range', why=why_, j1_deg=round(math.degrees(j1_was), 2)))
                        save_photo('j1carryrange', 'item', dict(j1_deg=round(math.degrees(j1_was), 2)))
                        return LP.SKIP_CODE
                    jl0, jg0, jp0 = LJ.with_j1(jl, 0.0), LJ.with_j1(jg, 0.0), LJ.with_j1(jp, 0.0)
                    print(f'[J1] 든 채 j1 {math.degrees(j1_was):+.1f}° → 0°(들기 높이 그대로, 운반 전) — J1-CARRY-01', flush=True)
                    arm_to(jl0, 3.0, '5j/든 채 j1 0으로(J1-CARRY-01)', tol=0.2)
                    cur_, _ = logical_now()
                    RUNLOG.append(dict(j1_carry=dict(j1_deg=round(math.degrees(j1_was), 2), r=round(math.hypot(gx, gy), 4),
                                                     q_after=[round(float(v), 4) for v in cur_])))
                    save_photo('j1carry', 'item', dict(j1_deg=round(math.degrees(j1_was), 2)))
                    gx, gy = math.hypot(gx, gy), 0.0
                    jl, jg, jp = jl0, jg0, jp0
                Gd = dict(gx=gx, gz=gz, phi=phi, jg=jg, jp=jp, jl=jl, **(G_extra or {}))   # O4: 누운 물품은 inside·grip_w 등
                rc = deliver(bin_front, Gd, q0)
                if a.reset:
                    reset_cycle(Gd, q0, rc)
                return rc
            if SETASIDE[0] is not None:   # SET-ASIDE-01
                return aside_place(gx, gy, gz, phi, jg, jp, q0, held)
            if a.keep:
                print('--keep: 든 채 끝냄. 팔을 받칠 준비를 하세요.'); return 0 if held else 9
            arm_to(jg, 2.5, '6/내려놓기', tol=0.25)
            grip_to(GRIP_OPEN_CMD, '놓기')
            arm_to(jp, 2.0, '7/위로', tol=0.25)
            save_photo('place', 'item')
            go_home(q0, '8/시작 자세 복귀')
            save_photo('after', 'item')
            print('집기 시도 끝: ' + ('잡았다가 내려놓음' if held else ('판정 불가(A표 환산 불가)' if held is None else '놓침')) + ', 팔 복귀', flush=True)
            return 0 if held else 9
        except Abort:
            abort_pose_save()   # ROT-BLOCK-02 D3: 닫기 전(빈손) 접근 중 정지면 지나온 팔 목표를 남김
            raise
        finally:
            ARM_HIST[0] = None

    # ---------------- 수거함 넣기 v2 (12-09, 실물 미시험) ----------------
    def bin_from(res):
        """수거함 후보 → (앞 끝 odom xy, 바깥 방향 단위벡터, 중심). 방향은 '관측한 카메라 쪽이 수거함 앞(입구)'이라고 가정."""
        c = target_of(res)
        cams = [f['cam_xy'] for f in res if f.get('ok')]
        if c is None or not cams:
            return None
        cx, cy = float(np.median([q[0] for q in cams])), float(np.median([q[1] for q in cams]))
        n = np.array([cx - c[0], cy - c[1]]); n = n / max(1e-6, np.linalg.norm(n))
        front = (c[0] + n[0] * BIN_HALF_DEPTH, c[1] + n[1] * BIN_HALF_DEPTH)
        return front, (float(n[0]), float(n[1])), c

    def carry_watch():
        """운반 중 팔 전류 > 900 mA면 바퀴 정지·팔 그 자리 유지."""
        ma = effort_ma()
        if ma is None:   # 12-10 Lv3 K1: 전류를 못 받으면 900 mA 감시가 꺼진 채 들고 가게 됨 → 든 채 정지
            stop(); hold()
            raise Abort('운반 중 팔 전류(joint_states effort)를 못 받음 → 바퀴 정지·팔 그 자리 유지(팔 아래 받치기)')
        if max(abs(x) for x in ma) > 900:
            stop(); hold()
            raise Abort(f'운반 중 팔 전류 {[round(x) for x in ma]} mA > 900 → 바퀴 정지·팔 그 자리 유지(팔 아래 받치기)')

    def corridor_hits(ahead=0.35, side=0.03):
        """운반 중 차체 앞 통로(범퍼 앞 ahead m, 차체 폭 ± side) 안 라이다 점 수 — 든 물품 자신(손끝 둘레 반폭+.03)은 뺌.
        Pi(3번째 최소)와 달리 점 1개도 셈: 든 물품이 정면을 가려 봉 가장자리만 보일 때 대비(12-09 시험에서 발견).
        LIDAR-CLUSTER-01(12-11)의 덩어리 거르기는 여기 안 씀(raw) — 바꿀지는 사용자 결정."""
        X, Y = scan_xy(raw=True)
        m = (X > FOOT[1]) & (X < FOOT[1] + ahead) & (np.abs(Y) < FOOT[3] + side)
        m &= ~((X <= CARRY_SELF_BOX[0]) & (np.abs(Y) <= CARRY_SELF_BOX[1]))   # CARRY-SELF-01: 운반 중 로봇에 붙은 점(B1) 뺌
        if CARRY[0]:
            ex, ey, _ = tf_pt('base_footprint', 'end_effector_link', (0.0, 0.0, 0.0))
            m &= np.hypot(X - ex, Y - ey) >= CARRY[0] + 0.03
        return int(m.sum())

    BLOCK_N = [0]

    def wait_clear(why, ahead=CORR_AHEAD):
        """앞이 막혔고 본 바닥 칸 안 우회 길도 없음(사용자 0-CW ③: 없으면 정지 대기). --bin-wait 안에 앞 .45 m가 비면 다시 감, 아니면 든 채 정지.
        기본은 무한 대기(사용자 12-10). 기다리는 동안에도 팔 전류 900 mA·센서 끊김이면 든 채 정지."""
        stop()
        lim_txt = '무한' if math.isinf(a.bin_wait) else f'{a.bin_wait:.0f} s'
        print(f'[운반] {why} → 정지 대기(최대 {lim_txt})', flush=True)
        if BLOCK_N[0] < 3:   # 12-10 사용자: 막힌 장면(무엇이 막았는지) 기록, 한 번 실행에 3장까지
            BLOCK_N[0] += 1; save_photo('blocked', 'item', dict(why=why, front=round(front(), 3)))
        t0 = time.monotonic(); t_say = t0
        while time.monotonic() - t0 < a.bin_wait:
            spin(0.2); check_wheels(); carry_watch()
            if time.monotonic() - t_say >= 30.0:   # 무한 대기 중 살아 있음 알림
                t_say = time.monotonic(); print(f'[운반] 아직 막힘 {t_say - t0:.0f} s(앞 {front():.2f} m) — 기다리는 중', flush=True)
            if front() >= 0.45 and corridor_hits(ahead) == 0:
                RUNLOG.append(dict(carry_wait=why, waited_s=round(time.monotonic() - t0, 1), cleared=True))
                print('[운반] 앞이 비어 다시 감', flush=True)
                return
        RUNLOG.append(dict(carry_wait=why, waited_s=round(time.monotonic() - t0, 1), cleared=False, front=round(front(), 3)))
        raise Abort(f'운반 중 앞 {front():.2f} m·앞 통로(범퍼 앞 {ahead:.2f} m) 점 {corridor_hits(ahead)}개가 {a.bin_wait:.0f} s 동안 안 비킴 → 든 채 정지(팔 아래 받치기)')

    LAST_DETOUR = [None]

    def carry_blocked(why, ahead, goal):
        """12-10: 운반 중 막힘 → 지금 라이다 점(1.5 m 안, 차체·든 물품·수거함 둘레 뺌)을 본 바닥 지도 장애물 칸으로 넣고, 카메라로 본 바닥 칸
        안에서 정렬점까지 다른 길(plan_carry, 회전 원 검사 포함)을 찾음. 지금 자리에서 길이 없으면 지나온 빈 칸으로 .10·.20 m 후진한 자리에서도 봄.
        있으면 Detour(경유점, 후진) — 없거나 직전과 같은 길이면 정지 대기(무한, wait_clear)."""
        stop()
        if goal is None or SEEN[0] is None:
            return wait_clear(why, ahead)
        goal_of, face, bin_c = goal
        X, Y = scan_xy()
        own = (X > FOOT[0] - .01) & (X < FOOT[1] + .01) & (Y > FOOT[2] - .01) & (Y < FOOT[3] + .01)
        if CARRY[0]:
            ex, ey, _ = arm_xy()[0]
            own |= np.hypot(X - ex, Y - ey) < CARRY[0] + 0.03
        x, y, yaw = pose()
        c, s_ = math.cos(yaw), math.sin(yaw)
        OX, OY = x + c * X - s_ * Y, y + s_ * X + c * Y
        keep = ~own & (np.hypot(X, Y) < 1.5) & (np.hypot(OX - bin_c[0], OY - bin_c[1]) >= BIN_EXCL_R)
        n_mark = SEEN[0].mark_obstacles(np.stack([OX[keep], OY[keep]], 1))
        g = goal_of()
        tried, found = [], None
        for back in (0.0, 0.10, 0.20):
            st = (x - c * back, y - s_ * back)
            if back and (rear_gap(back) < float('inf') or not SEEN[0].path_free((x, y), st)):
                tried.append(dict(back=back, why='뒤 라이다 점 또는 지나온 빈 칸 아님')); break
            sp, sl, sr = NS.plan_carry(SEEN[0], st, g, goal_heading=face)
            if sp is not None and sl + back > a.bin_max_carry:
                tried.append(dict(back=back, why=f'우회 길 {sl:.2f} m > --bin-max-carry')); continue
            tried.append(dict(back=back, found=sp is not None, len=None if sp is None else round(sl, 3), r=sr, why=None if sp is not None else sl))
            if sp is not None:
                found = (sp, sl, sr, back); break
        same = found is not None and LAST_DETOUR[0] is not None and math.dist(found[0][0], LAST_DETOUR[0]) <= 0.03
        RUNLOG.append(dict(carry_detour=dict(why=why, lidar_cells_marked=n_mark, tried=tried, detour=found is not None and not same, same_as_last=same)))
        if found is not None and not same:
            sp, sl, sr, back = found
            LAST_DETOUR[0] = sp[0]
            print(f'[운반] {why} → 우회: 라이다 점을 장애물 칸 {n_mark}개로 넣고 본 바닥 칸 안 다른 길 {len(sp)}점 {sl:.2f} m'
                  f'(원 반경 {sr}){f", 먼저 {back} m 후진" if back else ""}', flush=True)
            save_photo('detour', 'item', dict(why=why, back=back, route=[[round(float(v), 3) for v in p_] for p_ in sp], len=round(sl, 3)))
            seen_save('detour', [([(x, y)] + list(sp), (0, 170, 0))])
            raise Detour(list(sp), back)
        print(f'[운반] {why} → 본 바닥 칸 안 우회 길 없음({"; ".join(str(t.get("why")) for t in tried)}) → 정지 대기', flush=True)
        wait_clear(why, ahead)

    def turn_pref(goal):
        """TURN-SIDE-01: 목표(goal[0] = 정렬점·돌아갈 자리, 점 또는 함수) 방위 부호(+1 왼·−1 오른). 목표가 없거나 ±5°·±175° 안이면 0(짧은 쪽)."""
        if goal is None:
            return 0.0
        g = goal[0]() if callable(goal[0]) else goal[0]
        if g is None:
            return 0.0
        x, y, yaw = pose()
        b = math.degrees(math.remainder(math.atan2(g[1] - y, g[0] - x) - yaw, 2 * math.pi))
        return 0.0 if abs(b) < 5.0 or abs(b) > 175.0 else math.copysign(1.0, b)

    def carry_turn(wp_of, label, goal):
        """TURN-SIDE-01(12-10 밤, run 222419): 운반 중 경유점(wp_of) 쪽으로 서서 돌기.
        ① 180°에 가까우면 목표 쪽으로(turn_pick). ② 돌기 전·도는 중 라이다 점으로 막히면(rotate의 Blocked — 멈춤은 그대로 바로)
        멈춘 자리에서 ROT_RECHECK_S마다 지금 자세 기준 두 방향을 다시 봄: 비는 쪽이 있으면 그쪽으로 남은 만큼 돎(다시 막히면 또 멈추고 봄).
        두 방향 모두 계속 막히면 운반 막힘과 같은 정지 대기(--bin-wait, 기본 무한 — 사용자 12-10 대기 정책), 넘으면 처음 막힘 기록 그대로 종료 5.
        멈추는 기준(시작 전 여유 --sweep-margin·도는 중 −.01)·검사 주기(0.3 s)는 바꾸지 않음."""
        ok = lambda d: sweep_gap(d)[0] >= a.sweep_margin   # noqa: E731

        def err_now():
            wp = wp_of() if callable(wp_of) else wp_of
            x, y, yaw = pose()
            return math.degrees(math.remainder(math.atan2(wp[1] - y, wp[0] - x) - yaw, 2 * math.pi))

        first_bk, t0, t_say, n_chk, n_clear = None, None, None, 0, 0
        while True:
            e = err_now()
            if abs(e) <= math.degrees(TURN_MIN_CARRY):
                return
            pref = turn_pref(goal)
            deg, why = turn_pick(e, pref, ok)
            RUNLOG.append(dict(carry_turn=dict(label=label, short_deg=round(e, 1), pref=pref, deg=None if deg is None else round(deg, 1),
                                               why=why, recheck=n_chk)))
            n_clear = n_clear + 1 if deg is not None else 0
            if deg is not None and (n_chk == 0 or n_clear >= 2):   # 막힌 뒤에는 두 번 연속(1 s) 비어야 돎 — 깜박이는 점에 돌기·멈춤 반복 방지
                if deg != e:
                    print(f'[운반] {label}: 서서 {deg:+.0f}° 돎({why}, 짧은 쪽은 {e:+.0f}°)', flush=True)
                if n_chk:
                    print(f'[운반] {label}: 다시 보니 비었음({n_chk}번째, {time.monotonic() - t0:.1f} s) → 돎', flush=True)
                try:
                    rotate(deg)
                    return
                except Blocked as bk:
                    first_bk = first_bk or bk; n_clear = 0
                    print(f'[운반] {label}: 회전이 라이다 점으로 막혀 멈춤 → 멈춘 자리에서 {ROT_RECHECK_S} s마다 다시 봄'
                          f'(두 번 연속 비면 비는 쪽으로 이어 돎·둘 다 막히면 기다림. 위 「종료 코드 5」는 --bin-wait 넘게 안 비킬 때만)', flush=True)
            elif deg is None:
                stop()
                if n_chk == 0:
                    print(f'[운반] {label}: {why} → 멈춘 자리에서 {ROT_RECHECK_S} s마다 다시 봄', flush=True)
            if t0 is None:
                t0 = t_say = time.monotonic()
            if time.monotonic() - t0 >= a.bin_wait:
                RUNLOG.append(dict(carry_turn_wait=dict(label=label, checks=n_chk, waited_s=round(time.monotonic() - t0, 1), cleared=False)))
                if first_bk is not None:
                    raise first_bk
                raise Blocked(f'[운반] {label}: 서서 돌 두 방향이 {a.bin_wait:.0f} s 동안 라이다 점으로 막힘 → 든 채 정지(팔 아래 받치기)')
            spin(ROT_RECHECK_S); check_wheels(); carry_watch(); n_chk += 1
            if time.monotonic() - t_say >= 30.0:
                t_say = time.monotonic()
                print(f'[운반] {label}: 아직 두 방향 회전이 막힘 {t_say - t0:.0f} s — 기다리는 중', flush=True)

    def carry_goto(wp_of, label, tol=0.04, rest_of=0.0, goal=None, motion_guard=None):
        """든 채로 odom 점까지(≤ .04 m/s, Lv3 B3). wp_of는 점 또는 점을 돌려주는 함수(LO가 경유점을 고치면 고친 점으로).
        rest_of: 이 점 다음 남은 길 길이(m, 또는 함수) — 앞 통로 길이 = min(.35, 이 점까지 + 남은 길 + .10).
        (12-10 SEEN-FLOOR-V1: 6abbad2d는 다음 경유점까지만 봐서 .10 간격 되짚기에서 통로가 .20으로 줄어 그 너머 장애물을 놓침 → 남은 길 포함)
        방향 차이 > 25°면 서서 회전(회전 궤적 검사, 물품 자신은 뺌), 앞(Pi와 같은 계산) < .35 m거나 3초 동안 안 다가가면 정지 대기."""
        t0 = mono(); best = (float('inf'), mono())
        while True:
            spin(0.05); check_wheels(); carry_watch()
            if motion_guard is not None:
                motion_guard(wp_of)
            wp = wp_of() if callable(wp_of) else wp_of
            x, y, yaw = pose()
            d = math.hypot(wp[0] - x, wp[1] - y)
            err = math.remainder(math.atan2(wp[1] - y, wp[0] - x) - yaw, 2 * math.pi)
            if d < tol or (d < 0.08 and abs(err) > math.radians(25)):
                break
            if mono() - t0 > 120:
                raise Abort(f'[운반] {label}: 120 s 안에 못 감(남은 {d:.2f} m) → 든 채 정지(팔 아래 받치기)')
            if abs(err) > math.radians(25):
                stop(); spin(0.3)
                carry_turn(wp_of, label, goal)   # TURN-SIDE-01: 방향 고르기·막히면 멈춘 자리에서 다시 봄
                if motion_guard is not None and ROT_TO[0]:
                    raise MoveTimeout('우회 중 회전 시간 초과')
                best = (float('inf'), mono()); t0 = mono(); continue
            ahead = corridor_len(d + (rest_of() if callable(rest_of) else rest_of))
            hits = corridor_hits(ahead)
            if front() < 0.35 or hits:
                carry_blocked(f'{label}: 앞 {front():.2f} m, 앞 통로(범퍼 앞 {ahead:.2f} m) 점 {hits}개', ahead, goal)
                best = (float('inf'), mono()); t0 = mono(); continue   # 12-10: 기다린 시간은 120 s에 안 셈(무한 대기 결정)
            if d < best[0] - 0.003:
                best = (d, mono())
            elif mono() - best[1] > 3.0:
                carry_blocked(f'{label}: 3초 동안 안 다가감(Pi 정지로 보임, 앞 {front():.2f} m)', ahead, goal)
                best = (float('inf'), mono()); t0 = mono(); continue
            send(min(0.04 * SPD, 0.6 * d + 0.015), max(-0.15 * SPD, min(0.15 * SPD, 1.5 * err)))
        stop(); spin(0.3)

    def ik_near(x, y, z, phi, dphi=0.40, step=0.05):
        """잡은 각 phi에서 가까운 각부터 IK(물품 기울기 변화 최소)."""
        for o in [0.0] + [s_ * k * step for k in range(1, int(round(dphi / step)) + 1) for s_ in (1, -1)]:
            j = arm_ik.ik_phi(x, y, z, phi + o)
            if j is not None:
                return j, phi + o
        return None, None

    def scan_rec(tag, pts, P, **extra):
        """정합 입력(base 점·그 시각 odom SE2)을 사진 폴더에 JSON으로(재생용, 12-11 Lv3 찬성). 실패해도 동작은 계속."""
        try:
            if a.no_photo or pts is None:
                return
            fn = os.path.join(photo_dir(), f'{tag}_{RUN_ID[0]}.json')
            with open(fn, 'w') as f:
                json.dump(dict(tag=tag, run=RUN_ID[0], t=time.strftime('%Y-%m-%dT%H:%M:%S'), pts=np.asarray(pts).round(4).tolist(),
                               P=np.asarray(P).round(6).tolist(), **extra), f, default=float)
            RUNLOG.append(dict(scan_rec=fn))
        except Exception as e:   # noqa: BLE001
            print(f'[기록] {tag} scan 저장 실패 {e!r}', flush=True)

    def ref_capture(B):
        """수거함을 본 자리 기준 scan(Lv3 Q4). 수거함 외곽(+.03) 안 점이 BIN_REF_MIN 이상이어야 정렬점 재고정에 씀."""
        pts, P = scan_now()
        if pts is None:
            REF[0] = dict(pts=None, P=None, n_bin=0, ok=False)
        else:
            nb = NS.bin_box_count(NS.se2_apply_pts(P, pts), B['center'], B['n'])
            REF[0] = dict(pts=pts, P=P, n_bin=nb, ok=nb >= BIN_REF_MIN and len(pts) >= 100)
        RUNLOG.append(dict(bin_ref=dict(n_pts=0 if pts is None else len(pts), n_bin=REF[0]['n_bin'], ok=REF[0]['ok'], need=BIN_REF_MIN)))
        scan_rec('binref', pts, P, B=dict(center=list(B['center']), n=list(B['n'])), n_bin=REF[0]['n_bin'])   # 정렬점 재고정 재생용(12-11)
        print(f'[수거함] 라이다 기준 scan: 점 {0 if pts is None else len(pts)}개, 수거함 둘레 {REF[0]["n_bin"]}개 '
              f'(필요 {BIN_REF_MIN}) → {"재고정 가능" if REF[0]["ok"] else "모자람 → 정렬점에서 가까이 수거함 맞춤"}', flush=True)

    def icp_remote(A, B, init, timeout=6.0):
        """재고정 정합: 자식 프로세스에서(기다리는 동안 ROS 콜백 계속), 자식이 없으면(--no-lo·시험) 여기서. 실패면 (D, inf, 0)."""
        if RS[0] is None:
            return NS.icp2d(A, B, init=init)
        while not ICPQ.empty():
            ICPQ.get_nowait()
        if RS[0].submit('icp', 'icp', (A, B, tuple(init))):
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout:
                rclpy.spin_once(node, timeout_sec=0.02)
                try:
                    res, err = ICPQ.get_nowait()
                except queue.Empty:
                    continue
                if res is not None:
                    return res
                print(f'[수거함] 재고정 정합 오류: {err}', flush=True)
                break
            else:
                print(f'[수거함] 재고정 정합 {timeout:.0f} s 넘음', flush=True)
        return NS.se2(*init), float('inf'), 0.0

    def bin_reloc():
        """정렬점: 기준 scan(수거함 본 자리)과 지금 scan 점대선 ICP → 남은 어긋남 G. 품질·보정 크기(Q4) 통과 때만 기억값을 고침.
        → ((중심 이동 m, 회전 °), 설명) 또는 (None, 사유)."""
        ref = REF[0]
        if ref is None or not ref['ok']:
            return None, '기준 scan 없음'
        ref.pop('big', None)   # BIN-RELOC-02: 지난 큰 보정 후보는 버림
        lo_quiet()
        try:
            pts, P = scan_now()
            if pts is None:
                return None, '지금 scan 없음'
            D = NS.se2_inv(ref['P']) @ P
            T, rms, frac = icp_remote(ref['pts'], pts, NS.se2_xyth(D))
            scan_rec('binreloc', pts, P, ref_P=np.asarray(ref['P']).tolist(), T=None if T is None else np.asarray(T).tolist(), rms=rms, frac=frac)
            fc = reloc_front_check(ref['pts'], pts, T, ref['P'], BREF[0]['center'], BREF[0]['n'], pair_d=NS.ICP_PAIR_D)   # FRONT-FRAC-01
            ok, why = NS.icp_ok(T, rms, fc['frac_front'], D, check_odom=False)   # 보정 크기는 아래 Q4 한계로. 짝 비율은 정면 점만
            why = f'{why}(정면 ±{RELOC_FRONT_DEG:.0f}° {fc["n_front"]}점, 전체 짝 {frac:.2f})'
            if ok and fc['n_bin_ok'] < BIN_REF_MIN:   # Lv3: 수거함이 옮겨진 경우를 성공으로 받지 않게
                ok, why = False, f'기억한 수거함 자리에 짝인 점 {fc["n_bin_ok"]}개 < {BIN_REF_MIN}(상자 안 {fc["n_bin_now"]}개) → 수거함이 옮겨졌을 수 있음'
            G = NS.drift_G(ref['P'], D, T)
            c = BREF[0]['center']
            sh = math.dist(NS.apply_pt(G, c), c)
            th = NS.se2_xyth(G)[2]
            RUNLOG.append(dict(bin_reloc=dict(ok=ok, why=why, rms=round(rms, 4), frac=round(frac, 2), frac_front=round(fc['frac_front'], 3),
                                              n_front=fc['n_front'], n_bin_now=fc['n_bin_now'], n_bin_ok=fc['n_bin_ok'], shift=round(sh, 3),
                                              rot_deg=round(math.degrees(th), 2), max_d=RELOC_MAX_D, max_deg=math.degrees(RELOC_MAX_TH))))
            if not ok:
                return None, why
            if sh > RELOC_MAX_D or abs(th) > RELOC_MAX_TH:
                ref['big'] = dict(pts=pts, P=P, D=D, T=T, G=G, sh=sh, th=th)   # BIN-RELOC-02: 품질 통과한 큰 보정 후보(받을지는 deliver의 reloc_big)
                return None, f'보정이 큼(중심 {sh * 100:.1f} cm, 회전 {math.degrees(th):+.1f}° > {RELOC_MAX_D * 100:.0f} cm·{math.degrees(RELOC_MAX_TH):.0f}°)'
            lo_apply(G)
            LT.reset(pts, P, stamp_s(S['scan']))
            return (sh, math.degrees(th)), f'{why}, 중심 {sh * 100:.1f} cm·{math.degrees(th):+.1f}° 고침'
        finally:
            LO['pause'] = False

    def bin_near(turn):
        """12-10 밤 BIN-NEAR-FIT-01: 기준 scan에 수거함 점이 모자랄 때, 정렬점 scan에서 수거함 ㄷ자(안쪽 뒷벽·양옆 벽)를 직접 맞춤.
        한계는 Q4와 같음(중심 ≤ RELOC_MAX_D, 회전 ≤ RELOC_MAX_TH). 수거함 자리(중심·n·앞 끝)만 고침 — 어긋남이 odom 탓인지 카메라 탓인지
        모르므로 odom·본 바닥 지도·지나온 길은 안 고침. → ((중심 이동 m, 회전 °), 설명) 또는 (None, 사유).
        12-10 밤 BIN-NEAR-LOOK-01(run 194612: 든 콜라가 라이다 정면을 가려 정면 한 장으로는 뒷벽·왼벽이 안 보임, 사용자 제안
        "20도를 덜 돌고 맞춘 후에 마저 돌면 되지"): 수거함 정면으로 turn°를 돌 때 NEAR_LOOK_DEG 덜 돈 자리에서 scan A, 마저 돈 정면에서 scan B.
        A를 B 자리로 점대선 ICP(품질 통과 때만)로 옮겨 합친 점으로 맞춤(콜라 그림자가 두 장에서 다른 곳 → 서로 메움). ICP 실패면 B만.
        |turn| < NEAR_LOOK_DEG이면 A 자리가 반대쪽이라 그만큼 더 돎. 추가 회전 없음(|turn| ≥ 20)."""
        B = BREF[0]
        sgn = 1.0 if turn >= 0 else -1.0
        first = turn - sgn * NEAR_LOOK_DEG
        face = lambda: math.atan2(-B['n'][1], -B['n'][0])  # noqa: E731
        lo_quiet()
        try:
            rotate(first)
            ptsA, PA = scan_now()
            rest = math.degrees(math.remainder(face() - pose()[2], 2 * math.pi))
            rotate(rest)
            ptsB, PB = scan_now()
            if ptsB is None:
                return None, '정면 scan 없음'
            view = dict(turn_deg=round(turn, 1), first_deg=round(first, 1), rest_deg=round(rest, 1), n_a=0 if ptsA is None else len(ptsA),
                        n_b=len(ptsB), merged=False)
            pts = np.asarray(ptsB, float)
            lb = np.asarray(lidar_xy(), float)
            org = np.tile(lb, (len(pts), 1))   # BIN-WALL-FIT-01: 점마다 라이다 원점(정면 장 base 좌표)
            if ptsA is not None:
                D = NS.se2_inv(PB) @ PA
                T, rms, frac = icp_remote(ptsB, ptsA, NS.se2_xyth(D))
                ok_i, why_i = NS.icp_ok(T, rms, frac, D, check_odom=False)
                view.update(icp_ok=ok_i, icp_why=why_i, icp_rms=round(float(rms), 4) if math.isfinite(rms) else None, icp_frac=round(float(frac), 2),
                            odom_minus_icp_deg=round(math.degrees(NS.se2_xyth(D)[2] - NS.se2_xyth(T)[2]), 2))
                if ok_i:
                    pts = np.vstack([pts, NS.se2_apply_pts(T, ptsA)])
                    org = np.vstack([org, np.tile(NS.se2_apply_pts(T, lb[None, :])[0], (len(ptsA), 1))])
                    view['merged'] = True
            Po = NS.se2_apply_pts(PB, pts)
            Oo = NS.se2_apply_pts(PB, org)
            t0 = mono()
            # BIN-WALL-FIT-01(사용자 "벽에 거의 붙어있거나 아예붙어있어"): 뒷벽 점 상한·빔 관통 벌점·안쪽 점 벌점·한쪽 옆벽(+관통 0) 받기, 회전 창 ±16°
            f = NS.bin_fit_near(Po, B['center'], B['n'], max_d=RELOC_MAX_D, max_th=NEAR_MAX_TH, origin=Oo,
                                back_cap=NS.NEAR_BACK_CAP, ray_pen=NS.NEAR_RAY_PEN, one_side=NS.NEAR_ONE_SIDE)
            dt = mono() - t0
            near = [[round(float(q[0]), 3), round(float(q[1]), 3)] for q in Po if math.dist(q, B['center']) < 0.6]
            RUNLOG.append(dict(bin_near=dict(ok=f['ok'], why=f['why'], before=dict(center=[round(v, 3) for v in B['center']],
                                                                                   n=[round(v, 3) for v in B['n']]),
                                             after=dict(center=[round(v, 3) for v in f['center']], n=[round(v, 3) for v in f['n']]),
                                             shift=f['shift'], rot_deg=f['rot_deg'], n_in=f['n_in'], n_back=f['n_back'],
                                             n_left=f['n_left'], n_right=f['n_right'], rms=f['rms'], second=f['second'],
                                             n_roi=f['n_roi'], dt=round(dt, 3), max_d=RELOC_MAX_D,
                                             max_deg=math.degrees(NEAR_MAX_TH), views=view, pts_near=near,
                                             n_viol=f.get('n_viol'), n_inside=f.get('n_inside'), fit='wall_v1',
                                             origin=[round(float(v_), 3) for v_ in Oo[0]] if len(Oo) else None)))
            two = '두 장 합침' if view['merged'] else '정면 한 장(덜 돈 장 정합 안 됨)'
            if not f['ok']:
                return None, f'{f["why"]} [{two}]'
            B['center'] = f['center']
            B['n'] = f['n']
            B['front'] = (f['center'][0] + f['n'][0] * BIN_HALF_DEPTH, f['center'][1] + f['n'][1] * BIN_HALF_DEPTH)
            return (f['shift'], f['rot_deg']), f'{f["why"]}, {two}, 계산 {dt:.2f} s'
        finally:
            LO['pause'] = False

    def seen_save(tag, extra=()):
        """본 바닥 격자 기록(PNG·npz). 실패해도 동작은 계속."""
        sf = SEEN[0] if SEEN[0] is not None else SEEN_PREV[0]   # SEEN-KEEP-01: 지도 없는 실행(--turn·태그 조사)도 앞 지도를 다음 실행으로 넘김
        if sf is None or a.no_photo:
            return
        try:
            import cv2
            img = sf.image(extra)
            d = photo_dir()
            name = f'{tag}_{RUN_ID[0]}'
            if img is not None:
                cv2.imwrite(os.path.join(d, name + '.png'), np.ascontiguousarray(img[:, :, ::-1]))
            np.savez_compressed(os.path.join(d, name + '.npz'), F=np.array(sorted(sf.F)), O=np.array(sorted(sf.O)),
                                R=np.array(sorted(sf.R)), M=sf.M, cell=sf.cell, pose=np.array(pose(), float),
                                Z=np.array(sorted(getattr(sf, 'Z', set())), int).reshape(-1, 2))   # START-ZONE-01
            RUNLOG.append(dict(seenmap=name, dir=d, carried=sf is not SEEN[0], cleared=getattr(sf, 'cleared', 0), start_zone=len(getattr(sf, 'Z', ()))))
            print(f'[본 바닥] {name} (바닥 {len(sf.F)}·장애물 {len(sf.O)}·지나간 {len(sf.R)}칸·다시 본 빈 바닥으로 지운 장애물 {getattr(sf, "cleared", 0)}칸' + (', 앞 실행 지도 그대로' if sf is not SEEN[0] else '') + ')', flush=True)
        except Exception as e:   # noqa: BLE001
            print(f'[본 바닥] 기록 실패 {e!r}', flush=True)

    NEAR_CLOSER_D = ALIGN_LO   # NEAR-CLOSER-01: 다시 볼 정렬점 거리(수거함 앞 끝 바깥) = 승인된 align_dist 범위 하한

    def near_closer(ad, why1):
        """NEAR-CLOSER-01(12-10 밤, run 202249): 정렬점(앞 끝 바깥 ad)에서 bin_near 실패 → 같은 n 위 NEAR_CLOSER_D 자리까지 곧장 다가가 bin_near 한 번 더.
        본 바닥 길(plan_carry, 면제 없음)·방향 차이 ≤ 25°일 때만. 못 가면 처음 실패 그대로(→ 내려놓기 13). → (res, why)."""
        r3 = lambda v: [round(float(t), 3) for t in v]  # noqa: E731  R3-FIX 12-11: deliver의 지역 r3를 못 봄(NameError, 실물 093358)
        B = BREF[0]
        if ad - NEAR_CLOSER_D < 0.04:
            return None, f'{why1}; 더 다가갈 거리 없음(정렬점 {ad:.2f} m)'
        if SEEN[0] is None:
            return None, f'{why1}; 본 바닥 지도 없음 → 다가가 다시 보기 안 함'
        fr = B.get('front') or (B['center'][0] + B['n'][0] * BIN_HALF_DEPTH, B['center'][1] + B['n'][1] * BIN_HALF_DEPTH)
        tgt = (fr[0] + B['n'][0] * NEAR_CLOSER_D, fr[1] + B['n'][1] * NEAR_CLOSER_D)
        face = math.atan2(-B['n'][1], -B['n'][0])
        x, y, yaw = pose()
        err = math.remainder(math.atan2(tgt[1] - y, tgt[0] - x) - yaw, 2 * math.pi)
        sp, sl, sr = NS.plan_carry(SEEN[0], (x, y), tgt, goal_heading=face)
        rec = dict(first_why=why1, from_ad=round(ad, 3), to_ad=NEAR_CLOSER_D, target=r3(tgt), dist=round(math.hypot(tgt[0] - x, tgt[1] - y), 3),
                   err_deg=round(math.degrees(err), 1), seen_ok=sp is not None, seen_why=None if sp is not None else sl)
        if sp is None or abs(err) > math.radians(25):
            RUNLOG.append(dict(near_closer=rec))
            why = f'.30까지 본 바닥 길 없음({sl})' if sp is None else f'다가갈 방향이 정면에서 {math.degrees(err):+.0f}°(> 25°)'
            return None, f'{why1}; {why} → 다가가 다시 보기 안 함'
        print(f'[수거함] 정렬점 맞춤 실패({why1}) → 수거함 쪽으로 {rec["dist"]:.2f} m 다가가(앞 끝 바깥 {NEAR_CLOSER_D:.2f} m) 한 번 더 맞춤', flush=True)
        save_photo('bincloser', 'bin', dict(first_why=why1, target=r3(tgt)))
        t0 = mono(); best = (float('inf'), mono()); stopped = None
        while True:
            spin(0.05); check_wheels(); carry_watch()
            x, y, yaw = pose()
            d = math.hypot(tgt[0] - x, tgt[1] - y)
            along = (tgt[0] - x) * math.cos(yaw) + (tgt[1] - y) * math.sin(yaw)
            if along <= 0.01 or mono() - t0 > 20:
                break
            if d < best[0] - 0.003:
                best = (d, mono())
            elif mono() - best[1] > 2.0:
                stopped = round(d, 3)
                print(f'[수거함] 2초 동안 안 다가감 → Pi 안전 정지로 보임(남은 {d:.2f} m, 앞 {front():.2f} m). 이 자리에서 다시 맞춤', flush=True)
                break
            e2 = math.remainder(math.atan2(tgt[1] - y, tgt[0] - x) - yaw, 2 * math.pi)
            send(min(0.04 * SPD, 0.6 * d + 0.01), max(-0.10 * SPD, min(0.10 * SPD, 1.5 * e2)))
        stop(); spin(0.5)
        x, y, yaw = pose()
        rec.update(moved_to=r3((x, y)), left=round(math.hypot(tgt[0] - x, tgt[1] - y), 3), pi_stop_left=stopped)
        turn2 = math.degrees(math.remainder(face - yaw, 2 * math.pi))
        res, why2 = bin_near(turn2)
        rec.update(ok=res is not None, why=why2)
        RUNLOG.append(dict(near_closer=rec))
        return res, (f'.30에서 다시 맞춤: {why2}' if res is not None else f'{why1}; .30에서 다시: {why2}')

    def deliver(B, G, q0):
        """든 물품을 수거함 앞 입구로 넣기. B = 수거함(front, n, center, sight), G = 집기 자세(gx, gz, phi, jg, jp, jl).
        1) 운반 자세(라이다 쪽으로 당김) 2) 서서 라이다 확인(B1: Pi가 물품을 보면 내려놓고 끝) 3) 지나온 길 되짚기 → 정렬점
        4) 수거함 정면·다시 보기 5) 앞 끝이 link1 앞 stop_x까지 .04 m/s 6) 안쪽 .08 안 되면 팔 뻗기 7) 놓기 8) 위로·후진·복귀."""
        trail = list(TRAIL[0] or [])
        TRAIL[0] = None
        BREF[0] = B
        bfr, n, center, sight = B['front'], B['n'], B['center'], B['sight']
        r_item = ITEM_HALF_W.get(a.item, 0.031)
        r3 = lambda v: [round(float(t), 3) for t in v]  # noqa: E731
        RUNLOG.append(dict(bin=dict(front=r3(bfr), n=r3(n), center=r3(center), sight=r3(sight), trail_n=len(trail),
                                    trail_len=round(path_len(trail), 3))))

        def put_back(why, code):
            af_end(False, why)   # V2: carry·drop 단계 실패
            CARRY[0] = None
            print(f'[수거함] {why} → 지금 자리에 내려놓고 끝', flush=True)   # 12-10 밤: 운반 뒤면 집은 자리가 아님(문구 정정)
            RUNLOG.append(dict(bin_put_back=why, code=code))
            arm_to(G['jl'], 2.5, '되돌리기/들기 자세', tol=0.25)
            arm_to(G['jg'], 2.5, '되돌리기/내려놓기', tol=0.25)
            grip_to(GRIP_OPEN_CMD, '되돌리기/놓기')
            arm_to(G['jp'], 2.0, '되돌리기/위로', tol=0.25)
            go_home(q0)
            save_photo('binputback', 'item', dict(why=why))
            return code

        # Lv3 Q4: 정렬점 라이다 재고정 기준(수거함 본 자리 scan). LO가 꺼졌으면 운반하지 않음(그대로).
        # 12-10 밤 BIN-NEAR-FIT-01: 기준 scan에 수거함 점이 모자라면(run 190913: 1.59 m에서 빔이 수거함에 안 맞아 0점) 운반하지 않던 것을
        # → 운반하고 정렬점(수거함 앞 .30~.45 m)에서 라이다로 수거함 ㄷ자를 직접 맞춤(같은 한계 .20 m·10°, 못 맞추면 그 자리에 내려놓음 13).
        ref = REF[0]
        if not LO['on']:
            return put_back('정렬점 라이다 재고정 불가(LO 꺼짐)', 13)
        near_mode = ref is None or not ref['ok']
        if near_mode:
            why_ref = '기준 scan 없음' if ref is None else f'기준 scan 수거함 둘레 점 {ref["n_bin"]}개 < {BIN_REF_MIN}'
            print(f'[수거함] {why_ref} → 운반하고 정렬점에서 라이다로 수거함 ㄷ자를 직접 맞춤', flush=True)
            RUNLOG.append(dict(bin_near_mode=why_ref))
        if PICKED[0] is not None and SEEN[0] is not None:   # Q2 예외: 집은 물품 자리 장애물 지움, 물품이 서 있던 바닥은 빈 칸
            SEEN[0].clear_disc(PICKED[0], r_item + 0.04, r_item + 0.018)
        # 1) 운반 자세
        cp = carry_pose(arm_ik.ik_phi, G['gx'], G['gz'], G['phi'])
        if cp is None:
            return put_back('운반 자세 IK 없음(R6)', 11)
        cx, dz, cphi, jc = cp
        print(f'[수거함] 운반 자세: 물품 link1 앞 {cx:.3f} m, 바닥 위 +{dz:.2f} m, 도구 각 {cphi:.2f}(잡은 각 {G["phi"]:.2f})', flush=True)
        arm_to(jc, 2.5, '운반 자세', tol=0.25)
        CARRY[0] = r_item
        spin(0.8)
        # 2) B1: 서서 라이다 확인
        s = S['scan']
        try:
            ip = tf_pt(s.header.frame_id, 'end_effector_link', (0.0, 0.0, 0.0))
        except Exception as e:  # noqa: BLE001
            return put_back(f'TF end_effector_link 없음({e.__class__.__name__}) → 물품을 라이다 좌표로 못 옮김', 11)
        cnt, rmin, allr = pi_sees_item(s.ranges, s.angle_min, s.angle_increment, s.range_max, ip[:2], r_item)
        f_now = front()
        RUNLOG.append(dict(b1=dict(item_scan_xy=r3(ip[:2]), pi_counted=cnt, pi_min=rmin, item_ranges=allr[:40], front=round(f_now, 3),
                                   carry=dict(x=cx, dz=dz, phi=round(cphi, 3)))))
        save_photo('carry', 'item', dict(b1_pi_counted=cnt, b1_min=rmin, front=round(f_now, 3)))
        print(f'[수거함] B1 라이다: 물품 중심 라이다 앞 {math.hypot(*ip[:2]):.3f} m, 물품 둘레 점 {len(allr)}개 '
              f'(최소 {allr[0] if allr else None}), Pi가 셀 점(.22~.30·±20°) {cnt}개, 지금 앞 {f_now:.2f} m', flush=True)
        if cnt >= 3:
            return put_back(f'Pi가 든 물품을 앞 장애물로 봄(.22~.30 m 점 {cnt}개, 최소 {rmin:.3f}) → 이대로면 Pi가 전진을 막음(B1)', 11)
        if cnt:
            print(f'[수거함] 주의: 물품 점 {cnt}개가 Pi 계산 범위에 걸림 — 잡음이 더해지면 Pi가 멈출 수 있음(그러면 정지 대기 뒤 든 채 정지)', flush=True)
        # 3) 운반 길: 본 바닥 A*(되짚기보다 SEEN_SHORTER 이상 짧을 때만) 아니면 지나온 길 되짚기 → 정렬점
        here = pose()[:2]
        wps = retrace_points(trail, here)
        bfr, n, center = B['front'], B['n'], B['center']
        ad = align_dist(bfr, n, B['sight'])
        align = (bfr[0] + n[0] * ad, bfr[1] + n[1] * ad)
        back = [here] + wps + [align]
        back_len = path_len(back)
        face = math.atan2(-n[1], -n[0])
        sp, sl, sr = (None, 'SEEN 없음', None) if SEEN[0] is None else NS.plan_carry(SEEN[0], here, align, goal_heading=face,
                                                                                   start_free_r=NS.START_FREE_R)   # SEEN-START-01: 출발 면제 .20
        # 12-10 밤 ALIGN-TRY-01(사용자 "왜 되짚기가 된거지?", run 222419): 정렬점(.45) 회전 원 421칸 중 안 본 칸 2개(가장자리 .25~.28)로 본 바닥 길이
        # 거부돼 출발점까지 1.14 m 되짚기(178° 돌기 두 번) → 회전 중 정지(5). 정렬점 .40이면 원이 다 본 바닥이라 0.21 m 곧장(오른쪽).
        # → 본 바닥 길이 없거나 충분히 짧지 않으면 정렬점 거리를 .025씩 줄여(align_dist 범위 하한 ALIGN_LO까지) 다시 찾음. Q1 회전 원 조건은 그대로.
        tries = [(round(ad, 3), sp is not None)]
        if SEEN[0] is not None and (sp is None or sl > back_len - SEEN_SHORTER):
            ad2 = ad - ALIGN_TRY_STEP
            while ad2 >= ALIGN_LO - 1e-9:
                al2 = (bfr[0] + n[0] * ad2, bfr[1] + n[1] * ad2)
                sp2, sl2, sr2 = NS.plan_carry(SEEN[0], here, al2, goal_heading=face, start_free_r=NS.START_FREE_R)
                tries.append((round(ad2, 3), sp2 is not None))
                if sp2 is not None and sl2 <= path_len([here] + wps + [al2]) - SEEN_SHORTER:
                    ad, align, sp, sl, sr = ad2, al2, sp2, sl2, sr2
                    back = [here] + wps + [align]; back_len = path_len(back)
                    print(f'[수거함] 정렬점 앞 끝 바깥 {tries[0][0]:.2f} m에서는 본 바닥 길 없음 → {ad:.3f} m로 당겨 본 바닥 길 찾음', flush=True)
                    break
                ad2 -= ALIGN_TRY_STEP
        use_seen = sp is not None and sl <= back_len - SEEN_SHORTER
        route = sp if use_seen else wps + [align]
        total = sl if use_seen else back_len
        RUNLOG.append(dict(carry_plan=[r3(p) for p in [here] + route], carry_len=round(total, 3), align_d=round(ad, 3),
                           carry_kind='seen' if use_seen else 'retrace', retrace_len=round(back_len, 3), align_tries=tries,
                           seen_len=round(sl, 3) if sp is not None else None, seen_r=sr, seen_why=None if sp is not None else sl,
                           seen_cells=None if SEEN[0] is None else dict(F=len(SEEN[0].F), O=len(SEEN[0].O), R=len(SEEN[0].R))))
        seen_save('seenmap', [(back, (255, 140, 0))] + ([([here] + sp, (0, 170, 0))] if sp is not None else []))
        if use_seen:
            print(f'[수거함] 운반: 본 바닥 길(원 반경 {sr}) {len(route)}점 {sl:.2f} m(되짚기 {back_len:.2f} m보다 짧음)', flush=True)
        else:
            print(f'[수거함] 운반: 지나온 길 {len(wps)}점 되짚기 + 정렬점(앞 끝 바깥 {ad:.2f} m), 모두 {back_len:.2f} m'
                  f'(본 바닥 길: {"없음 — " + str(sl) if sp is None else f"{sl:.2f} m, 충분히 짧지 않음"})', flush=True)
        if total > a.bin_max_carry:
            return put_back(f'든 채 이동 {total:.2f} m > --bin-max-carry {a.bin_max_carry} m', 12)
        ROUTE[:] = list(route)   # LO가 운반 중 고침
        af_route('search_spin_seen' if use_seen else 'search_spin_retrace', ROUTE)   # Lv3 VLA-V1-TEAM-V3-01 Q3 기록만
        TEACH.update(goal=lambda: ROUTE[TEACH['wp']] if TEACH['wp'] is not None and TEACH['wp'] < len(ROUTE) else None,
                     rest=lambda: path_len([pose()[:2]] + list(ROUTE[TEACH['wp']:])) if TEACH['wp'] is not None else None)   # V2 교사
        def follow_route(face, use_seen):
            """ROUTE 경유점을 든 채로(carry_goto: 센서 끊김 check_wheels·물품 감시 carry_watch·막힘/Pi 정지 carry_blocked·회전 carry_turn).
            본 바닥 칸 안 우회(Detour)는 ROUTE를 바꿔 처음부터. BIN-RELOC-02: 운반과 큰 보정 뒤 다시 가기가 이 함수 하나를 씀. → 우회 수."""
            k, n_detour = 0, 0
            goal = (lambda: ROUTE[-1], face, B['center'])
            while k < len(ROUTE):
                last = k == len(ROUTE) - 1
                TEACH.update(wp=k, n_wp=len(ROUTE))
                try:
                    carry_goto(lambda k=k: ROUTE[k], '정렬점' if last else f'경유 {k + 1}/{len(ROUTE) - 1}', rest_of=lambda k=k: path_len(ROUTE[k:]), goal=goal)
                except Detour as dt:   # 12-10: 본 바닥 칸 안 다른 길로 바꿈(정렬점은 그대로)
                    n_detour += 1
                    if dt.back and not forward_back(dt.back):
                        print('[운반] 우회 전 후진이 막힘 → 지금 자리에서 다시 봄', flush=True)
                    ROUTE[:] = dt.route; k = 0; use_seen = True
                    af_route('search_spin_seen', ROUTE, change=True)
                    RUNLOG.append(dict(carry_route_changed=n_detour, route=[r3(p_) for p_ in ROUTE]))
                    continue
                if not last and (k < 6 or k == len(ROUTE) - 2):   # 12-10 사용자: 경유점 도달 사진(앞 6점과 마지막)
                    save_photo('carrywp', 'item', dict(k=k + 1, n=len(ROUTE) - 1, wp=r3(ROUTE[k]), kind='seen' if use_seen else 'retrace'))
                k += 1
            return n_detour

        def reloc_big(why1):
            """BIN-RELOC-02 B1·B2·B3: bin_reloc가 남긴 큰 보정 후보(REF[0]['big'], 품질 통과·Q4 초과). 상한(RELOC_BIG_D·TH) 안이고
            시작점 8개 ICP 중 품질 통과(bin_reloc와 같은 판정: 정면 짝·수거함 상자 짝 ≥ BIN_REF_MIN)인데 다른 답(3 cm·1° 밖)이 없을 때만
            lo_apply(G) → (('big', 중심 m, 회전 °), 설명). 아니면 (None, 사유)."""
            ref = REF[0]
            c_ = ref.get('big') if ref else None
            if c_ is None:
                return None, why1
            sh, th = c_['sh'], c_['th']
            rec = dict(shift=round(sh, 3), rot_deg=round(math.degrees(th), 2), max_d=RELOC_BIG_D, max_deg=math.degrees(RELOC_BIG_TH))
            if sh > RELOC_BIG_D or abs(th) > RELOC_BIG_TH:
                rec.update(ok=False, why='큰 보정 상한 넘음')
                RUNLOG.append(dict(bin_reloc_big=rec))
                return None, f'{why1}; 큰 보정 상한({RELOC_BIG_D * 100:.0f} cm·{math.degrees(RELOC_BIG_TH):.0f}°)도 넘음'
            lo_quiet()
            try:
                t0 = mono()
                res, starts = [], []
                for (dx, dy, dth), ini in zip(RELOC_MS_STARTS, ms_inits(c_['D'])):
                    Ti, rmsi, fraci = icp_remote(ref['pts'], c_['pts'], ini)
                    fci = reloc_front_check(ref['pts'], c_['pts'], Ti, ref['P'], BREF[0]['center'], BREF[0]['n'], pair_d=NS.ICP_PAIR_D)
                    oki, _w = NS.icp_ok(Ti, rmsi, fci['frac_front'], c_['D'], check_odom=False)
                    oki = bool(oki and fci['n_bin_ok'] >= BIN_REF_MIN)
                    dl, da = se2_gap(Ti, c_['T'])
                    res.append((Ti, oki))
                    starts.append(dict(start=[dx, dy, dth], ok=oki, rms=round(rmsi, 4) if math.isfinite(rmsi) else None,
                                       frac_front=round(fci['frac_front'], 3), n_bin_ok=fci['n_bin_ok'], d=round(dl, 3), deg=round(math.degrees(da), 2)))
                dt_ = mono() - t0
                other = ms_others(res, c_['T'])
                rec.update(starts=starts, ms_dt=round(dt_, 3), n_other=len(other))   # Lv3 (b): 8회 ICP Pi 실측 시간
                if other:
                    rec.update(ok=False, why='여러 시작점에서 다른 답')
                    RUNLOG.append(dict(bin_reloc_big=rec))
                    return None, f'{why1}; 여러 시작점 {len(starts)}개 중 {len(other)}개가 품질 통과인데 다른 곳 → 정합이 모호함'
                lo_apply(c_['G'])
                LT.reset(c_['pts'], c_['P'], stamp_s(S['scan']))
                ref.pop('big', None)
                rec.update(ok=True)
                RUNLOG.append(dict(bin_reloc_big=rec))
                n_ok = sum(1 for q_ in starts if q_['ok'])
                return ('big', sh, math.degrees(th)), (f'{why1} → 여러 시작점 {len(starts)}개 중 품질 통과 {n_ok}개 모두 같은 답({dt_:.1f} s), '
                                                       f'큰 보정을 받고 고친 정렬점으로 다시 감')
            finally:
                LO['pause'] = False

        def realign_big(first, why1):
            """BIN-RELOC-02 B4·B5(Lv3 Q3: 한 실행 1번): 큰 보정을 받은 뒤(lo_apply가 B=BREF[0]·본 바닥 지도를 고침) 고친 정렬점까지 본 바닥 길
            (plan_carry, 출발 면제 START_FREE_R, 못 찾으면 ALIGN_TRY_STEP씩 당겨 ALIGN_LO까지)을 운반과 같은 follow_route로 가서
            정면에서 bin_reloc 한 번 더(Q4 .20 m·10°·품질·수거함 상자 안 점 그대로 — 또 크면 실패). 길 없음·두 번째 실패면 (None, 사유)."""
            rec = dict(first=dict(shift=round(first[1], 3), rot_deg=round(first[2], 2)), first_why=why1)
            here = pose()[:2]
            bfr2, n2 = B['front'], B['n']
            face2 = math.atan2(-n2[1], -n2[0])
            ad2 = align_dist(bfr2, n2, B['sight'])
            tries, sp, sl = [], None, 'SEEN 없음'
            while SEEN[0] is not None and ad2 >= ALIGN_LO - 1e-9:
                al2 = (bfr2[0] + n2[0] * ad2, bfr2[1] + n2[1] * ad2)
                sp, sl, _sr = NS.plan_carry(SEEN[0], here, al2, goal_heading=face2, start_free_r=NS.START_FREE_R)
                tries.append((round(ad2, 3), sp is not None))
                if sp is not None:
                    break
                ad2 -= ALIGN_TRY_STEP
            rec.update(here=r3(here), align_tries=tries)
            if sp is None:
                rec.update(ok=False, why=f'고친 정렬점까지 본 바닥 길 없음({sl})')
                RUNLOG.append(dict(bin_realign=rec))
                return None, f'{why1}; 고친 정렬점까지 본 바닥 길 없음({sl})'
            rec.update(route=[r3(p_) for p_ in [here] + list(sp)], len=round(sl, 3), align_d=round(ad2, 3))
            print(f'[수거함] 큰 보정(중심 {first[1] * 100:.1f} cm·{first[2]:+.1f}°)을 받아 고친 정렬점(앞 끝 바깥 {ad2:.2f} m)으로 '
                  f'본 바닥 길 {len(sp)}점 {sl:.2f} m 다시 감', flush=True)
            ROUTE[:] = list(sp)
            n_det = follow_route(face2, True)
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(face2 - yaw, 2 * math.pi)))
            save_photo('binrealign', 'bin', dict(first=rec['first'], len=rec['len'], align_d=rec['align_d']))
            res, why2 = bin_reloc()
            rec.update(n_detour=n_det, ok=res is not None, why=why2)
            RUNLOG.append(dict(bin_realign=rec))
            if res is None:
                return None, f'{why1}; 다시 간 정렬점에서: {why2}'
            return res, f'큰 보정 뒤 다시 간 정렬점에서 {why2}'

        follow_route(face, use_seen)
        af_end(True)          # V2: carry 끝(정렬점 도착)
        af_begin('drop', goal=lambda: BREF[0]['center'] if BREF[0] else None)
        # 4) 수거함 정면(LO가 고친 n), 라이다 재고정(Lv3 Q4, C1 카메라 다시 보기 대신 — 운반 자세 카메라는 태그를 못 봄)
        x, y, yaw = pose()
        turn = math.degrees(math.remainder(math.atan2(-B['n'][1], -B['n'][0]) - yaw, 2 * math.pi))
        how = '가까이 수거함 맞춤' if near_mode else '라이다 재고정'
        if near_mode:          # BIN-NEAR-LOOK-01: 20° 덜 돈 자리 scan + 정면 scan(돌기는 bin_near 안에서)
            res_rl, why_rl = bin_near(turn)
            if res_rl is None:   # NEAR-CLOSER-01: 승인 범위 하한 .30까지 다가가 한 번 더(run 202249 옆벽 점 부족)
                res_rl, why_rl = near_closer(ad, why_rl)
        else:
            rotate(turn)
            res_rl, why_rl = bin_reloc()
            if res_rl is None and REF[0] and REF[0].get('big') is not None:   # BIN-RELOC-02: 품질 통과 + Q4 초과 → 큰 보정 확인 → 다시 가기(1번)
                res_rl, why_rl = reloc_big(why_rl)
                if res_rl is not None:
                    res_rl, why_rl = realign_big(res_rl, why_rl)
        save_photo('binalign', 'bin', dict(reloc=why_rl, how=how))
        try:   # 12-11: 정렬점 라이다 그림(재생·원인 확인용). 기록만, 실패해도 동작은 계속
            if not a.no_photo:
                scan_snapshot(photo_dir(), f'binalign_{RUN_ID[0]}')
        except Exception as e:   # noqa: BLE001
            print(f'[기록] 정렬점 scan 그림 실패 {e!r}', flush=True)
        if res_rl is None:   # 못 맞추거나 보정이 크면 접근하지 않고 이 자리에 내려놓음(바퀴 0)
            return put_back(f'정렬점 {how} 실패({why_rl})', 13)
        center, n = B['center'], B['n']
        bfr = (center[0] + n[0] * BIN_HALF_DEPTH, center[1] + n[1] * BIN_HALF_DEPTH)
        print(f'[수거함] {how}({why_rl}) → 수거함 중심 ({center[0]:.3f},{center[1]:.3f})', flush=True)
        RUNLOG.append(dict(bin_reloc_used=dict(center=r3(center), front=r3(bfr), n=r3(n), how=how)))
        # 5) 앞 끝이 link1 앞 stop_x가 될 때까지 .04 m/s(물품은 턱 위, 입구로 들어감)
        ins_t = G.get('inside', BIN_INSIDE)   # TRASH-GRASP O4: 누운 물품은 O2 놓기 창 안 값(포켓볼 .098), 세운 물품은 BIN_INSIDE 그대로
        stop_x = a.bin_front_x if a.bin_front_x is not None else bin_stop_front_x(cx, ins_t)
        t0 = mono(); best = (float('inf'), mono())
        while True:
            spin(0.05); check_wheels(); carry_watch()
            p1 = tf_pt('link1', 'odom', (bfr[0], bfr[1], 0.0))
            remain = p1[0] - stop_x
            if remain <= 0.005 or mono() - t0 > 40:
                break
            if remain < best[0] - 0.003:
                best = (remain, mono())
            elif mono() - best[1] > 2.0:
                print(f'[수거함] 2초 동안 안 다가감 → Pi 안전 정지로 보임(앞 {front():.2f} m). 이 자리에서 넣기', flush=True)
                break
            send(min(0.04 * SPD, 0.6 * remain + 0.01), max(-0.10 * SPD, min(0.10 * SPD, 1.5 * math.atan2(p1[1], p1[0]))))
        stop(); spin(0.8)
        p1 = tf_pt('link1', 'odom', (bfr[0], bfr[1], 0.0))
        inside, lat = cx - p1[0], p1[1]
        print(f'[수거함] 앞 끝 link1 x {p1[0]:.3f} y {lat:+.3f}(입구 반폭 .12) → 물품 중심이 앞 끝 안쪽 {inside:.3f} m', flush=True)
        # 6) 안쪽 BIN_INSIDE − .02 못 되면 팔을 더 뻗음(잡은 각 가까운 것부터, 옆은 ±.04까지 가운데로)
        if inside < ins_t - 0.02:
            yy = max(-0.04, min(0.04, lat))
            for k in (0.0, 0.01, 0.02, 0.03, 0.04):
                want = p1[0] + ins_t - k
                if want <= cx + 0.005:
                    break
                j, ph = ik_near(want, yy, G['gz'] + dz, cphi)
                if j is not None:
                    arm_to(j, 2.5, f'넣기/팔 뻗기(앞 끝 안쪽 {want - p1[0]:.2f} m)', tol=0.25)
                    inside = want - p1[0]
                    break
        cur, _ = logical_now()
        tip_y = arm_ik.fk(cur)[0][1]
        lok, ld, llim = drop_lateral_ok(lat, tip_y, r_item)
        RUNLOG.append(dict(bin_final=dict(front_link1=r3(p1[:2]), inside=round(inside, 3), lateral=round(lat, 3), tip_y=round(tip_y, 3),
                                          lateral_diff=round(ld, 3), lateral_limit=round(llim, 3), bin_half_w=BIN_HALF_W, stop_x=stop_x,
                                          inside_target=ins_t, drop_window=G.get('drop_window'),   # O4 기록(놓기 창 밖이어도 기록만)
                                          in_drop_window=None if not G.get('drop_window') else
                                          bool(G['drop_window'][0] <= inside <= G['drop_window'][1]))))
        if inside < 0.03:
            raise Abort(f'물품 중심이 앞 끝 안쪽 {inside:.3f} m뿐(팔 더 못 뻗음) → 놓지 않고 든 채 정지(팔 아래 받치기)')
        if not lok:   # Lv3 C2: 놓기 직전 옆 오차
            raise Abort(f'놓기 전 옆 오차 |입구 가운데 {lat:+.3f} − 손끝 {tip_y:+.3f}| = {ld:.3f} > {llim:.3f}(입구 반폭 {BIN_HALF_W} − 물품 {r_item} − .02) '
                        '→ 놓지 않고 든 채 정지(팔 아래 받치기)')
        # 7) 놓기
        grip_to(GRIP_OPEN_CMD, '넣기/놓기', wait=1.5)
        CARRY[0] = None
        save_photo('bindrop', 'bin', dict(inside=round(inside, 3), lateral=round(lat, 3)))
        # 8) 위로 +.06 먼저(Lv3 B3) → 후진 .25 → 시작 자세
        cur, _ = logical_now()
        (ex, ey, ez), ephi = arm_ik.fk(cur)
        # C4(12-09): 놓은 뒤 빈 그리퍼라 도구각 ±.40까지 찾음(±.20이면 콜라·포켓볼 운반 자세에서 +.06 해가 없어 항상 그대로 후진했음, 필요 −.25)
        ju, uphi = ik_near(ex, ey, ez + 0.06, ephi, dphi=0.4)
        RUNLOG.append(dict(bin_up=dict(ok=ju is not None, dphi=round(uphi - ephi, 3) if ju is not None else None)))   # Lv3 C4 기록: 고른 도구각 차이
        if ju is not None:
            arm_to(ju, 2.0, '넣기/위로 +.06', tol=0.25)
        else:
            print('[수거함] 위로 +.06 IK 없음 → 그대로 후진', flush=True)
        if not forward_back(0.25):
            raise Abort('뒤가 막혀 후진 못 함 → 팔을 수거함 앞에 둔 채 정지(손으로 빼기)')
        go_home(q0)
        save_photo('binafter', 'bin')
        print('[수거함] 넣기 끝. 팔 복귀함(넣은 뒤 확인은 사진 binafter로 사람이 봄)', flush=True)
        af_end(True)   # V2: drop 끝
        return 0

    FAR = (1e9, 1e9)   # BIN-RESET-01: 막혀 다시 계획할 때 수거함 둘레 라이다 점을 빼지 않음(원위치 길에서는 수거함도 장애물)

    def follow_route(route, label, goal, motion_guard=None):
        """BIN-RESET-01: odom 점들을 carry_goto로 차례로(운반과 같은 앞 통로·막힘 검사, 막히면 본 바닥 칸 안 우회·정지 대기)."""
        ROUTE[:] = list(route)
        k, n_detour = 0, 0
        while k < len(ROUTE):
            try:
                if motion_guard is None:
                    carry_goto(lambda k=k: ROUTE[k], f'{label} {k + 1}/{len(ROUTE)}', rest_of=lambda k=k: path_len(ROUTE[k:]), goal=goal)
                else:
                    carry_goto(lambda k=k: ROUTE[k], f'{label} {k + 1}/{len(ROUTE)}', rest_of=lambda k=k: path_len(ROUTE[k:]), goal=goal, motion_guard=motion_guard)
            except Detour as dt:
                n_detour += 1
                if dt.back and not forward_back(dt.back):
                    print(f'[{label}] 우회 전 후진이 막힘 → 지금 자리에서 다시 봄', flush=True)
                ROUTE[:] = dt.route; k = 0
                continue
            k += 1
        return n_detour

    RESET_BACK = 0.15   # BIN-RESET-02: 놓은 뒤 곧장 후진(m) — 차체 앞 모서리 회전 반경 .173 > 놓은 물품 앞면(손끝 .198 − 반폭 .026 = .172)이라 그 자리에서 돌면 닿음
    CORNER_R = math.hypot(FOOT[1], FOOT[3])   # 차체 앞 모서리 회전 반경 .173(정면 자세 손끝은 바닥 위 .21 m라 세운 물품 .133보다 높음)

    def reset_back_off(pl, r_item):
        """BIN-RESET-02: 놓은 물품 pl 앞에서 곧장 후진(뒤 라이다 띠 검사). 뒤 막혀 못 가거나 덜 가서 돌면 앞 모서리가 닿을 거리면 False."""
        ok = forward_back(RESET_BACK)
        x, y, _ = pose()
        d = math.dist((x, y), pl)
        need = CORNER_R + r_item + 0.03
        if not ok or d < need:
            print(f'[원위치] 뒤가 막혀 후진을 못 했거나 덜 함(놓은 물품까지 {d:.2f} m < {need:.2f}) → 돌면 놓은 물품에 닿을 수 있어 여기서 끝', flush=True)
            return False, round(d, 3)
        return True, round(d, 3)

    def seg_dist(p, a_, b_):
        """점 p와 선분 a_–b_ 거리."""
        ax, ay = a_; bx, by = b_; px, py = p
        dx, dy = bx - ax, by - ay
        L2 = dx * dx + dy * dy
        t = 0.0 if L2 < 1e-12 else max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / L2))
        return math.hypot(px - ax - t * dx, py - ay - t * dy)

    RETRACE_HW = 0.12   # BIN-RESET-02: 되짚는 길 띠 반폭 — 이 안에 장애물 칸이 있으면 안 감(차체가 지나간 칸은 mark_rect가 장애물 표시를 지웠으니, 남은 건 지나간 뒤 새로 본 것)
    RETRACE_TURN_R = 0.26   # 되짚는 길에서 서서 도는 경유점: 이 원 안에 장애물 칸이 없어야 함(차체 뒤 모서리 .257; 못 본 칸은 허용 — 라이다 회전 검사·.132 아래 경고 그대로)

    def retrace_home(trail, here, avoid, clr, sm=None):
        """BIN-RESET-02: 지나온 길 전체(trail[0] = 출발 자리)를 거꾸로 → (경유점 목록, '') 또는 (None, 사유).
        - 놓은 물품(avoid) clr 안 점은 빼고, 모든 구간이 avoid에서 clr 이상(차체 반경 .25 + 물품 반폭).
        - sm(본 바닥 지도)이 있으면: 구간 띠 RETRACE_HW 안·도는 경유점 RETRACE_TURN_R 안에 장애물 칸이 없어야 함."""
        if not trail:
            return None, '지나온 길 기록 없음'
        wps = retrace_points(trail, here)
        if not wps or math.dist(wps[-1], trail[0]) > 1e-6:
            wps = wps + [tuple(trail[0])]
        if avoid is not None:
            wps = [p_ for p_ in wps[:-1] if math.dist(p_, avoid) >= clr] + [wps[-1]]
        pts = [tuple(here)] + [tuple(p_) for p_ in wps]
        if avoid is not None:
            for a_, b_ in zip(pts, pts[1:]):
                if seg_dist(avoid, a_, b_) < clr:
                    return None, f'되짚는 길이 놓은 물품에서 {seg_dist(avoid, a_, b_):.2f} m(< {clr:.2f})'
        if sm is not None and sm.O:
            Oo = ((np.array(sorted(sm.O), float) + 0.5) * sm.cell) @ sm.M[:2, :2].T + sm.M[:2, 2]
            for i_, (a_, b_) in enumerate(zip(pts, pts[1:])):
                ab = np.subtract(b_, a_); L2 = float(ab @ ab)
                t_ = np.zeros(len(Oo)) if L2 < 1e-12 else np.clip(((Oo - a_) @ ab) / L2, 0.0, 1.0)
                dmin = float(np.min(np.hypot(*(Oo - a_ - t_[:, None] * ab).T)))
                if dmin < RETRACE_HW:
                    return None, f'되짚는 길 {i_ + 1}구간 띠 안 장애물 칸({dmin:.2f} m < {RETRACE_HW})'
            for p_ in pts[:-1]:
                dmin = float(np.min(np.hypot(*(Oo - p_).T)))
                if dmin < RETRACE_TURN_R:
                    return None, f'되짚는 길 경유점 ({p_[0]:.2f},{p_[1]:.2f})에서 돌 원 안 장애물 칸({dmin:.2f} m < {RETRACE_TURN_R})'
        return wps, ''

    def reset_pick_spot(off, r_item, rng, B):
        """BIN-RESET-01·02: 출발점에서 rmin~rmax m 안 무작위 물품 자리 P(본 바닥, 물품 둘레 +.03 빈 칸)와, 그 자리에 놓을 때 설 자세,
        본 바닥 운반 길(plan_carry, 회전 원 포함). 수거함 중심 .50 m 안은 뺌.
        02: 놓은 뒤 RESET_BACK 후진할 자리 둘레(.25)도 본 빈 바닥이고, 거기서 지나온 길을 거꾸로 출발 자리까지 갈 때 P에서 .25+반폭 이상 떨어져야 함
        (run 211025: 출발 둘레를 카메라가 못 봐 본 바닥 길이 없고, 놓은 콜라가 돌아갈 길 옆). 60번 뽑아 처음 되는 것."""
        sm = SEEN[0]
        here = pose()
        clr = NS.ROBOT_R + r_item
        tried = []
        for i in range(60):
            rho = rng.uniform(a.reset_rmin, a.reset_rmax); ph = rng.uniform(-math.pi, math.pi)
            P = (START[0][0] + rho * math.cos(ph), START[0][1] + rho * math.sin(ph))
            if B is not None and math.dist(P, B['center']) < 0.50:
                tried.append('수거함 가까움'); continue
            cm = sm._to_map([P])[0]
            if not all(sm.free(q) for q in sm._disc_cells(cm, r_item + 0.03)):
                tried.append('물품 자리 본 바닥 아님'); continue
            th = math.atan2(P[1] - here[1], P[0] - here[0])
            c_, s_ = math.cos(th), math.sin(th)
            St = (P[0] - (c_ * off[0] - s_ * off[1]), P[1] - (s_ * off[0] + c_ * off[1]))
            Bk = (St[0] - c_ * RESET_BACK, St[1] - s_ * RESET_BACK)
            if not sm.disc_free(tuple(math.floor(v / sm.cell) for v in sm._to_map([Bk])[0]), NS.ROBOT_R):
                tried.append('후진 자리 본 바닥 아님'); continue
            sp, sl, sr = NS.plan_carry(sm, here[:2], St, goal_heading=th, start_free_r=NS.START_FREE_R)
            if sp is None:
                tried.append('길 없음'); continue
            if sl > a.bin_max_carry:
                tried.append('길 김'); continue
            wps, why = retrace_home(list(RTRAIL[0] or []) + [tuple(here[:2])] + [tuple(p_) for p_ in sp], Bk, P, clr, sm)
            if wps is None:
                tried.append('돌아갈 길이 놓을 자리 옆'); continue
            return dict(P=P, stand=St, back=Bk, th=th, route=sp, len=sl, r=sr, n_try=i + 1, home_len=round(path_len([Bk] + wps), 3))
        return dict(fail=True, why={k: tried.count(k) for k in set(tried)})

    def reset_return(code, avoid=None):
        """BIN-RESET-01·02: 빈손으로 출발 자리까지 → 출발 방향으로 돎.
        먼저 본 바닥 길(빈손 원 .25, 출발·도착 둘레 .20 면제), 없으면 지나온 길 전체를 거꾸로(차체가 실제로 지나간 칸 — run 211025에서
        출발 둘레 .26~.6 m는 카메라가 22~26%만 봐 본 바닥 길이 없었음). avoid = 방금 놓은 물품(그 둘레 .25+반폭은 안 지남)."""
        rec = dict(code=code)
        RUNLOG.append(dict(reset_return=rec))
        if START[0] is None or SEEN[0] is None:
            rec['why'] = '출발 자세·본 바닥 지도 없음'; print('[원위치] 출발 자세·본 바닥 지도 없음 → 돌아가지 않음', flush=True); return False
        sx, sy, syaw = START[0]
        here = pose()
        kind = 'seen'
        if math.dist(here[:2], (sx, sy)) < 0.05:
            sp, sl = [], 0.0
        else:
            # 도착 둘레 .20도 출발처럼 원 검사 면제(로봇이 처음 서 있던 자리, 장애물 칸은 못 지남), 도착 회전 원은 rotate() 라이다 검사
            sp, sl = SEEN[0].plan(here[:2], (sx, sy), r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=None, goal_free_r=NS.START_FREE_R)
            rec['seen_why'] = None if sp is not None else sl
            if sp is None:
                r_item = ITEM_HALF_W.get(a.item, 0.031)
                sp, why = retrace_home(list(RTRAIL[0] or []), here[:2], avoid, NS.ROBOT_R + r_item, SEEN[0])
                kind = 'retrace'
                sl = path_len([here[:2]] + sp) if sp is not None else why
        rec.update(kind=kind, start=[round(sx, 3), round(sy, 3), round(syaw, 3)], here=[round(v, 3) for v in here],
                   route=None if sp is None else [[round(p[0], 3), round(p[1], 3)] for p in sp], len=sl if sp is None else round(sl, 3))
        if sp is None:
            print(f'[원위치] 출발 자리까지 길 없음(본 바닥: {rec.get("seen_why")}; 되짚기: {sl}) → 여기서 끝', flush=True); return False
        print(f'[원위치] 출발 자리로: {"본 바닥 길" if kind == "seen" else "지나온 길 되짚기(본 바닥 길 없음: " + str(rec.get("seen_why")) + ")"} {len(sp)}점 {sl:.2f} m', flush=True)
        follow_route(sp, '출발 자리', (lambda: ROUTE[-1], syaw, FAR))
        x, y, yaw = pose()
        rotate(math.degrees(math.remainder(syaw - yaw, 2 * math.pi)))
        x, y, yaw = pose()
        rec['end'] = [round(x, 3), round(y, 3), round(yaw, 3)]
        rec['err'] = dict(d=round(math.dist((x, y), (sx, sy)), 3), deg=round(math.degrees(math.remainder(yaw - syaw, 2 * math.pi)), 1))
        save_photo('resetend', 'item', dict(err=rec['err'], kind=kind))
        print(f'[원위치] 출발 자리 도착: 거리 차 {rec["err"]["d"]:.3f} m·방향 차 {rec["err"]["deg"]:+.1f}°', flush=True)
        return True

    def reset_cycle(G, q0, code):
        """12-10 밤 BIN-RESET-01(사용자 "캔을 내려놓은뒤 다시 잡고 일정 범위의 랜덤한 곳에 놓은 뒤 출발위치로 돌아가게 하고 끝내자.
        그러면 계속 재실행해도 되잖아"): deliver 뒤
        - 수거함에 넣었으면(0) 물품은 수거함 안에 둠(수거함 안 다시 잡기는 실물 기하 확인 전이라 안 함) → 출발 자리로만.
        - 지금 자리에 내려놓았으면(put_back) 바퀴 안 움직인 채 같은 관절로 다시 잡기(물품 위 → 내리기 → 닫기 → 들기)
          → 운반 자세 → 출발점 rmin~rmax 안 무작위 본 바닥 자리까지 본 바닥 길(운반과 같은 규칙) → 같은 관절로 내려놓기
          → (02) RESET_BACK 곧장 후진·놓은 물품을 본 바닥 장애물 칸으로 → 출발 자리로."""
        rng_seed = a.reset_seed if a.reset_seed is not None else time.time_ns() % (2 ** 31)
        rng = random.Random(rng_seed)
        rec = dict(code=code, seed=rng_seed)
        RUNLOG.append(dict(reset=rec))
        put = any('bin_put_back' in r for r in RUNLOG)
        if code == 0 or not put:
            rec['regrab'] = False
            print('[원위치] ' + ('수거함에 넣음 → 물품은 그대로 두고' if code == 0 else '내려놓은 물품 없음 →') + ' 출발 자리로', flush=True)
            return reset_return(code)
        r_item = ITEM_HALF_W.get(a.item, 0.031)
        print('[원위치] 내려놓은 물품 다시 잡기(바퀴 그대로, 같은 관절)', flush=True)
        leave_home(q0)
        grip_to(GRIP_OPEN_CMD, '원위치/열기')
        arm_to(G['jp'], 3.0, '원위치/물품 위', tol=0.2)
        arm_to(G['jg'], 2.5, '원위치/내리기', tol=0.25)
        try:
            ee = tf_pt('base_footprint', 'end_effector_link', (0.0, 0.0, 0.0))
            off = (float(ee[0]), float(ee[1]))     # 놓을 때 물품 자리 = 차체 앞 이 점(같은 관절로 놓으므로)
        except Exception as e:   # noqa: BLE001
            rec['why'] = f'손끝 TF 없음 {e!r}'
            print('[원위치] 손끝 위치(TF)를 못 읽음 → 다시 잡지 않고 출발 자리로', flush=True)
            arm_to(G['jp'], 2.0, '원위치/위로', tol=0.25); go_home(q0)
            x, y, yaw = pose()
            pl = (x + math.cos(yaw) * 0.198, y + math.sin(yaw) * 0.198)   # deliver가 놓은 자리(손끝 약 .198 앞)
            ok_back, rec['back_d'] = reset_back_off(pl, r_item)
            return reset_return(code, avoid=pl) if ok_back else False
        held = grip_close_g3(G.get('grip_w', ITEM_GRIP_W[a.item]))   # O4: 누운 물품은 잡은 폭
        arm_to(G['jl'], 2.5, '원위치/들기', tol=0.25)
        rec.update(regrab=True, held_reference_only=held, off=[round(off[0], 3), round(off[1], 3)])
        save_photo('resetgrab', 'item', dict(held_reference_only=held))
        cp = carry_pose(arm_ik.ik_phi, G['gx'], G['gz'], G['phi'])
        spot = None if cp is None else reset_pick_spot(off, r_item, rng, BREF[0])
        if spot is None or spot.get('fail'):
            rec['spot'] = '운반 자세 IK 없음' if cp is None else spot
            print(f'[원위치] 무작위 자리 못 고름({rec["spot"]}) → 이 자리에 다시 내려놓고 출발 자리로', flush=True)
        else:
            rec['spot'] = dict(P=[round(spot['P'][0], 3), round(spot['P'][1], 3)], stand=[round(spot['stand'][0], 3), round(spot['stand'][1], 3)],
                               back=[round(spot['back'][0], 3), round(spot['back'][1], 3)], len=round(spot['len'], 3), r=spot['r'],
                               n_try=spot['n_try'], home_len=spot['home_len'])
            print(f'[원위치] 무작위 자리 ({spot["P"][0]:.2f},{spot["P"][1]:.2f})(출발점에서 {math.dist(spot["P"], START[0][:2]):.2f} m)까지 '
                  f'본 바닥 길 {spot["len"]:.2f} m, 놓은 뒤 되짚어 돌아갈 길 {spot["home_len"]:.2f} m', flush=True)
            arm_to(cp[3], 2.5, '원위치/운반 자세', tol=0.25)
            CARRY[0] = r_item
            spin(0.5)
            follow_route(spot['route'], '무작위 자리', (lambda: ROUTE[-1], spot['th'], FAR))
            x, y, yaw = pose()
            rotate(math.degrees(math.remainder(spot['th'] - yaw, 2 * math.pi)))
            arm_to(G['jl'], 2.5, '원위치/들기 자세', tol=0.25)
        arm_to(G['jg'], 2.5, '원위치/내려놓기', tol=0.25)
        grip_to(GRIP_OPEN_CMD, '원위치/놓기')
        CARRY[0] = None
        arm_to(G['jp'], 2.0, '원위치/위로', tol=0.25)
        go_home(q0)
        x, y, yaw = pose()
        pl = (x + math.cos(yaw) * off[0] - math.sin(yaw) * off[1], y + math.sin(yaw) * off[0] + math.cos(yaw) * off[1])
        PLACED[0] = pl
        rec['placed_odom'] = [round(pl[0], 3), round(pl[1], 3)]
        save_photo('resetplace', 'item', dict(placed_odom=rec['placed_odom']))
        # 02: 놓은 물품은 카메라 최소 거리 안이라 깊이로 안 잡힘 → 본 바닥 지도에 장애물 칸으로 직접 넣음(그 둘레 .25+반폭은 길로 안 씀)
        rr = r_item + 0.01
        SEEN[0].mark_obstacles([(pl[0] + dx, pl[1] + dy) for dx in np.arange(-rr, rr + 1e-9, 0.01) for dy in np.arange(-rr, rr + 1e-9, 0.01)
                                if dx * dx + dy * dy <= rr * rr])
        # 02: 그 자리에서 돌면 차체 앞 모서리(반경 .173)가 놓은 물품에 닿음 → 먼저 곧장 후진(뒤 라이다 띠 검사). 못 하면 돌지 않고 끝.
        ok_back, rec['back_d'] = reset_back_off(PLACED[0], r_item)
        if not ok_back:
            return False
        return reset_return(code, avoid=PLACED[0])

    def check_wheels():
        """운반 중: 센서 끊김만 검사(팔은 일부러 움직였으므로 B 대비 검사 안 함).
        SENSOR-WAIT-01: check()처럼 0.3 s 더 받아 보고, 그래도 끊겼으면 세워서 기다림(전에는 바로 종료)."""
        now = time.monotonic()
        stale = [k for k, lim in SENSOR_LIMS if now - S['t'].get(k, 0) > lim]
        if stale:
            gaps = {k: round(now - S['t'].get(k, 0), 2) for k in stale}
            spin(0.3)
            now = time.monotonic()
            still = [k for k, lim in SENSOR_LIMS if now - S['t'].get(k, 0) > lim]
            RUNLOG.append(dict(stale=gaps, recovered=not still, where='carry'))
            if still:
                sensor_wait(still)
        guard_check()

    def rear_gap(dist):
        """차체 뒤 끝에서 dist+.05 m 띠(차체 폭+좌우 .05) 안 라이다 점 중 가장 가까운 거리. 없으면 inf."""
        X, Y = scan_xy()
        m = (X < FOOT[0] - 0.005) & (X > FOOT[0] - dist - 0.05) & (np.abs(Y) < FOOT[3] + 0.05)
        return float((FOOT[0] - X[m]).min()) if m.any() else float('inf')

    def lowobs_tick():
        """APPROACH-LOWOBS-01: 차체 아래 칸 수를 지우고, 새 깊이 한 장(LOWOBS_DT 간격)을 장애물 칸 수에 넣음. 실패하면 그 장만 빠짐."""
        x, y, th = pose()
        lowobs_clear_foot(LOWOBS['cnt'], x, y, th)
        if not S['depth'] or S['info'] is None or time.monotonic() - LOWOBS['t'] < LOWOBS_DT:
            return
        d = S['depth'][-1]
        if stamp_s(d) == LOWOBS['stamp']:
            return
        try:
            T = cam_fix(tf_to_mat(buf.lookup_transform('odom', d.header.frame_id, Time(), timeout=Duration(seconds=0.1))))
        except Exception:   # noqa: BLE001
            return
        LOWOBS['t'] = time.monotonic(); LOWOBS['stamp'] = stamp_s(d)
        try:
            dep = img_array(d)
            if lowobs_frame(LOWOBS['cnt'], dep, list(S['info'].k), T) is not None:
                LOWOBS['n'] += 1
                LOWOBS['last'] = (dep, list(S['info'].k), T)   # LOWOBS-TRASH-01: 막혔을 때 덩어리 꼭대기·폭을 이 장으로 잼
            if MV_SEEN[0]:   # FIRSTVIEW-DETOUR-01: 전진 길 깊이를 본 바닥 지도에도(우회 길은 본 빈 바닥 칸으로만)
                seen_add(dep, T)
        except Exception as e:   # noqa: BLE001
            print(f'[낮은 장애물] 깊이 처리 실패 {e!r}', flush=True)

    SIDE_TRIED = set()   # SIDE-STEP-01: 이미 가 본 옆 자리(.05 m 칸) — 같은 자리는 다시 안 감(횟수 상한 없음)

    def side_go(px, py, excl_xy, excl_r, why_lbl):
        """SIDE-STEP-01: 지금 자리 → (px, py) 직진(손목 카메라 띠 검사·30 s·2 s 정체 정지). 바퀴는 send만. → None(도착) / 멈춘 까닭."""
        x, y, yaw = pose()
        L = math.hypot(px - x, py - y)
        rotate(math.degrees(math.remainder(math.atan2(py - y, px - x) - yaw, 2 * math.pi)))
        if ROT_TO[0]:
            return 'rotate_timeout'
        t_l = mono(); n_l = LOWOBS['n']
        while mono() - t_l < 3.0 and (mono() - t_l < 1.2 or LOWOBS['n'] - n_l < LOWOBS_NEED):   # 돈 방향 띠를 카메라로 먼저 봄(모자라면 3 s까지)
            spin(0.05); check(); lowobs_tick(); seen_mark()
        if LOWOBS['n'] - n_l < LOWOBS_NEED:
            return f'카메라 깊이 {LOWOBS["n"] - n_l}장(< {LOWOBS_NEED})이라 {why_lbl} 쪽 길을 못 봄'
        x, y, yaw = pose()
        if SEEN[0] is not None:   # 「VLA 261211 3」 확인: 가는 길은 카메라로 본 빈 바닥 칸이어야 함(범퍼 앞부터 도착 뒤 앞 끝까지)
            ux, uy = (px - x) / max(L, 1e-6), (py - y) / max(L, 1e-6)
            if not SEEN[0].path_free((x + ux * FOOT[1], y + uy * FOOT[1]), (px + ux * FOOT[1], py + uy * FOOT[1])):
                return f'{why_lbl} 쪽 길에 카메라로 아직 못 본 칸이 있음'
        hb = [h for h in lowobs_band(LOWOBS['cnt'], x, y, (px, py), L, 0.0) if math.hypot(h[0] - excl_xy[0], h[1] - excl_xy[1]) >= excl_r]
        if hb:
            return f'{why_lbl} 쪽 띠에 장애물 칸 {len(hb)}개(범퍼 앞 {hb[0][3]:.2f} m)'
        print(f'[낮은 장애물] {why_lbl}로 직진 {L:.2f} m(카메라 띠 검사)', flush=True)
        t_d = mono(); bst = (float('inf'), mono())
        while True:
            spin(0.05); check(); lowobs_tick(); seen_mark()
            x, y, yaw = pose()
            rem = math.hypot(px - x, py - y)
            if rem <= 0.02:
                stop(); spin(0.4); return None
            if mono() - t_d > 30:
                stop(); return 'timeout'
            nh = [h for h in lowobs_band(LOWOBS['cnt'], x, y, (px, py), rem, 0.0) if math.hypot(h[0] - excl_xy[0], h[1] - excl_xy[1]) >= excl_r]
            if nh:
                stop(); return f'새 장애물 칸 {len(nh)}개(범퍼 앞 {nh[0][3]:.2f} m)'
            if rem < bst[0] - 0.003:
                bst = (rem, mono())
            elif mono() - bst[1] > 2.0:
                stop(); return f'2초 동안 안 다가감(앞 라이다 {front():.2f} m)'
            hd_e = math.remainder(math.atan2(py - y, px - x) - yaw, 2 * math.pi)
            send(min(a.vx, 0.6 * rem + 0.015) if abs(hd_e) < 0.35 else 0.0, max(-0.12 * SPD, min(0.12 * SPD, 1.5 * hd_e)))

    SETASIDE = [None]

    def bin_look_q():
        return list(FRONT_Q[:3]) + [FRONT_Q[3] + BIN_LOOK_DJ4]

    def set_aside(label, t_of, target_ok=False):
        """ROT-BLOCK-03(12-13 10회차 다시 222804·223109: 수거함 찾기 회전이 막혀 치우려는데 '팔이 정면 자세가 아님'으로 거부 → 무한 대기).
        팔이 수거함 보기 자세(정면에서 j4만 −.20)면 정면 자세로 내린 뒤 치우고, 끝나면(치웠든 못 했든) 팔이 정면일 때만 다시 보기 자세로."""
        cur = logical_now()[0]
        look = (not a.no_set_aside and CARRY[0] is None and SETASIDE[0] is None and home_of(cur) != 'front'
                and max(abs(c - q) for c, q in zip(cur, bin_look_q())) <= FRONT_TOL)
        if look:
            print('[치우기] 팔이 수거함 보기 자세 → 정면 자세로 내린 뒤 치움(끝나면 다시 보기 자세)', flush=True)
            arm_to(list(FRONT_Q), 3.0, '치우기 전 정면 자세로(보기 자세에서 j4 +0.20)', tol=0.10)
            ARM0[0] = arm(); ARM_FREE[0] = False
        r = set_aside_inner(label, t_of, target_ok)
        if look and CARRY[0] is None:
            if home_of(logical_now()[0]) == 'front':
                arm_to(bin_look_q(), 3.0, '치운 뒤 다시 수거함 보기 자세로', tol=0.10)
                ARM0[0] = arm(); ARM_FREE[0] = False
            else:
                print('[치우기] 끝난 뒤 팔이 정면이 아님 → 보기 자세로 안 감(정면·보기에서만 FCL 확인됨)', flush=True)
        return r

    def set_aside_inner(label, t_of, target_ok=False):
        """SET-ASIDE-01. → 'cleared'(옆에 내려놓음) 또는 None(안 함·실패 → 지금처럼 기다림).
        ROT-BLOCK-02 D2: target_ok(찾기 회전 막힘만)이면 지금 찾는 물품(a.item·orientation)을 먼저 확인하고, 맞으면 집지 않고 ('target', 확인 결과)."""
        why = None
        if a.no_set_aside:
            why = '--no-set-aside'
        elif SETASIDE[0] is not None:
            why = '이미 치우는 중'
        elif CARRY[0] is not None:
            why = '물품을 든 채(운반 중)'
        elif SEEN[0] is None:
            why = '본 바닥 지도 없음(놓을 자리를 확인 못 함)'
        elif getattr(a, 'approach_frames', None):
            why = '접근 장면 녹화 중(교사 자료가 섞이지 않게)'
        elif home_of(logical_now()[0]) != 'front':
            why = '팔이 정면 자세가 아님'
        trash = [tb for tb in (LOWOBS.get('trash_last') or []) if tb.get('trash') and tb.get('top') is not None]
        if why is None and not trash:
            unk = [tb for tb in (LOWOBS.get('trash_last') or []) if tb.get('top') is None]
            if not unk:
                why = '막은 물체가 쓰레기 후보가 아님(크기·높이)'
            else:   # SETASIDE-REMEASURE-01(12-13 사용자 "그리퍼로 잡을 수 있는지 다시 재고 치우는 거"): 꼭대기를 못 잰 물체는 다시 잼
                tb_r, rec_r = setaside_remeasure(unk)
                RUNLOG.append(dict(setaside_remeasure=rec_r))
                if tb_r is not None and tb_r['trash']:
                    trash = [tb_r]
                else:
                    why = ('다시 재도 꼭대기를 못 잼' if tb_r is None else
                           f'다시 재 보니 꼭대기 {tb_r["top"]:.3f} m·폭 {tb_r["width"]:.2f} m(> {TRASH_TOP_MAX}·{TRASH_W_MAX}) — 그리퍼로 잡을 물품 크기 아님')
                    setaside_unturn(rec_r.get('see') or {})
        if why is not None:
            print(f'[치우기] 안 함: {why}', flush=True)
            RUNLOG.append(dict(set_aside=dict(label=label, done=False, why=why))); return None
        x, y, _ = pose()
        tb = min(trash, key=lambda b: math.dist(b['xy'], (x, y)))
        kinds = RM.parse_kinds(getattr(a, 'mem_kinds', ''), a.item, a.orientation)
        cand = [(k, o) for k, o in kinds if (lambda lim: lim is not None and lim[0] <= tb['top'] <= lim[1])(item_top_lim(k, o, a.top_tol, a.standing_top_min))]
        rec = dict(label=label, trash=dict(xy=[round(v, 3) for v in tb['xy']], top=tb['top'], width=tb['width']), kinds=[f'{k}:{o}' for k, o in cand], tries=[])
        if not cand:
            print(f'[치우기] 막은 물체 꼭대기 {tb["top"]:.3f} m가 미션 물품 {[f"{k}:{o}" for k, o in kinds]} 높이와 안 맞음 → 안 함', flush=True)
            rec.update(done=False, why='물품 높이와 안 맞음'); RUNLOG.append(dict(set_aside=rec)); return None
        if target_ok:   # ROT-BLOCK-02 D2: 지금 찾는 물품을 먼저 확인
            cand.sort(key=lambda ko: ko != (a.item, a.orientation))
            rec['kinds'] = [f'{k}:{o}' for k, o in cand]
        rec['see'] = setaside_see(tb['xy'])   # SETASIDE-NEAR-01: 너무 가까우면 물러서서 보이게(못 물러서도 지금 자리에서 봄)
        saved = dict(item=a.item, orientation=a.orientation, shape=a.shape)
        tgt_res = None
        saved_t, saved_p, saved_goal = ITEM_T[0], PICKED[0], TEACH.get('goal')   # 바깥 집기(진짜 대상)의 목표가 덮이지 않게
        ok = False
        try:
            for k, o in cand:
                a.item, a.orientation = k, o
                if o == 'lying':
                    a.shape = 'measured'
                res, why_c, _ = confirm('item', near=tuple(tb['xy']), near_r=0.12)
                rec['tries'].append(dict(kind=f'{k}:{o}', found=bool(res), why=why_c))
                if not res:
                    continue
                if target_ok and (k, o) == (saved['item'], saved['orientation']):   # ROT-BLOCK-02 D2: 막은 것이 찾는 물품 → 집지 않고 돌려줌
                    rec.update(as_target=True, kind=f'{k}:{o}')
                    tgt_res = res
                    print(f'[치우기] 막은 물체를 지금 찾는 {k}({o})로 확인 → 옆에 치우지 않고 찾은 것으로', flush=True)
                    break
                SETASIDE[0] = dict(kind=f'{k}:{o}', target=t_of())
                print(f'[치우기] 길을 막은 쓰레기를 {k}({o})로 봄 → 집어서 옆에 내려놓고 지나감', flush=True)
                rc = pick(res, bin_front=None)
                rec.update(rc=rc, **{kk: vv for kk, vv in SETASIDE[0].items() if kk != 'target'})
                ok = rc == 0 and SETASIDE[0].get('placed') is not None
                break
        finally:
            SETASIDE[0] = None
            a.item, a.orientation, a.shape = saved['item'], saved['orientation'], saved['shape']
            ITEM_T[0], PICKED[0] = saved_t, saved_p
            TEACH['goal'] = saved_goal
            LOWOBS['item_r'] = lowobs_item_r(a.item, a.orientation)
        rec['done'] = ok
        RUNLOG.append(dict(set_aside=rec))
        if tgt_res is not None:   # ROT-BLOCK-02 D2
            return ('target', tgt_res)
        if not ok:
            print('[치우기] 못 치움 → 지금처럼 기다림', flush=True)
        return 'cleared' if ok else None

    def setaside_remeasure(unk):
        """SETASIDE-REMEASURE-01(12-13 평가 3회차 163740: 길을 막은 세운 초코에몽이 막힌 때 왼쪽 앞 사각(~.20)에 들어 꼭대기를 못 잼 →
        '쓰레기 후보 아님' → 무한 대기). 가장 가까운 못 잰 덩어리 쪽으로 setaside_see(본 빈 칸으로 최대 .25 물러서 물체가 손가락 왼쪽에 오게 돎)
        뒤, 새 깊이(lowobs_tick)를 SETASIDE_REMEASURE_S까지 받아 막힌 때 칸(trash_hits)으로 lowobs_trash를 다시 잼. → (덩어리 dict 또는 None, 기록)."""
        x, y, _ = pose()
        u = min(unk, key=lambda b: math.dist(b['xy'], (x, y)))
        rec = dict(xy=u['xy'])
        print(f'[치우기] 막은 물체 odom ({u["xy"][0]:.2f}, {u["xy"][1]:.2f}) 꼭대기를 못 잼 → 물러서·돌아 보이게 한 뒤 그리퍼로 잡을 수 있는지 다시 잼', flush=True)
        rec['see'] = setaside_see(u['xy'])
        hits = LOWOBS.get('trash_hits') or []
        LOWOBS['last'] = None
        t_end = mono() + SETASIDE_REMEASURE_S
        got, frames = None, 0
        while mono() < t_end and hits:
            spin(0.1); lowobs_tick()
            last = LOWOBS.get('last')
            if last is None:
                continue
            LOWOBS['last'] = None; frames += 1
            dep_t, K_t, T_t = last
            P_t = NS.depth_to_odom(dep_t, K_t, T_t, 4, drop=NS.finger_mask(dep_t, 4))
            h_t = NS.floor_heights(P_t) if len(P_t) >= 200 else None
            if h_t is None:
                continue
            x, y, _ = pose()
            blobs = [b for b in lowobs_trash(hits, P_t, h_t, here=(x, y)) if b['top'] is not None and math.dist(b['xy'], u['xy']) <= 0.10]
            if blobs:
                got = min(blobs, key=lambda b: math.dist(b['xy'], u['xy'])); break
        rec.update(frames=frames, blob=got)
        print('[치우기] 다시 잼: ' + ('못 잼(새 깊이에 그 물체 점 3개 미만)' if got is None else
              f'꼭대기 {got["top"]:.3f} m·폭 {got["width"]:.2f} m → ' + ('쓰레기 후보' if got['trash'] else '그리퍼로 잡을 크기 아님')), flush=True)
        if got is not None:
            LOWOBS['trash_last'] = [got]
        return got, rec

    def setaside_unturn(see):
        """SETASIDE-REMEASURE-01: 다시 재기에서 물러서 돈 만큼 되돌아 돎(같은 자리 회전 원 — setaside_see가 물러선 뒤에만 돌았음). 물러선 거리는 그대로."""
        if see.get('backed') and see.get('bear_deg') is not None:
            try:
                rotate(-(see['bear_deg'] - REMEASURE_SIDE_DEG))
            except Blocked as e:
                print(f'[치우기] 되돌아 돌기 막힘({e}) — 이 방향에서 기다림', flush=True)

    def setaside_see(t):
        """SETASIDE-NEAR-01(12-13 평가 1회차 145410: 길을 막은 세운 초코에몽 base .243 m → 인식 거리 OAR.R_MIN .35 밖이라 confirm 0/10 → 무한 대기).
        막은 물체가 base에서 SETASIDE_SEE_D보다 가까우면 regrasp_look과 같은 방법(본 빈 칸 세 줄 + forward_back 뒤 라이다)으로 최대 SETASIDE_BACK_MAX
        물러선 뒤, 물체가 손가락 왼쪽에 오게 돈다(REMEASURE_SIDE_DEG). 못 물러서면 그 자리에서 봄. 팔은 정면 그대로. → 기록 dict."""
        x, y, yaw = pose()
        d = math.hypot(t[0] - x, t[1] - y)
        rec = dict(dist_before=round(d, 3))
        back = min(SETASIDE_BACK_MAX, SETASIDE_SEE_D - d)
        if back <= 0.02:   # ROT-BLOCK-02 D4(12-13 9회차 212650: .66 m 페트를 옆 자리 보러 62° 넘게 돈 채 확인 → 0/10 → 무한 대기)
            bear = math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi))
            rec['bear_deg'] = round(bear, 1)
            if abs(bear) > SETASIDE_FACE_DEG:   # 물체는 SETASIDE_SEE_D 밖이라 회전 원과 안 겹침, 회전 검사(라이다+기억 칸)는 rotate 그대로
                print(f'[치우기] 막은 물체가 화면 밖 쪽({bear:+.0f}°) → 그쪽으로 돌아서 확인', flush=True)
                try:
                    rotate(bear); rec['faced'] = True
                except Blocked as e:
                    rec.update(faced=False, face_why=f'막힘({e})')
                    print(f'[치우기] 물체 쪽으로 돌기 막힘({e}) — 이 방향에서 봄', flush=True)
            return rec
        try:
            ok_b, why_b = True, ''
            if SEEN[0] is None:
                ok_b, why_b = False, '본 바닥 지도 없음'
            else:
                c_, s_ = math.cos(yaw), math.sin(yaw)
                okr, oy = rear_seen_ok(SEEN[0], x, y, c_, s_, back)   # REAR-EDGE-01
                if not okr:
                    ok_b, why_b = False, f'뒤 {back:.2f} m(옆 {oy:+.2f})가 본 빈 칸 아님'
            if ok_b:
                ok_b = bool(forward_back(back)); why_b = '' if ok_b else '뒤 라이다에 물체'
            print(f'[치우기] 막은 물체가 {d:.2f} m로 너무 가까워(인식 {OAR.R_MIN:.2f} m부터) {back:.2f} m 물러섬: '
                  + ('함' if ok_b else f'못 함({why_b}) — 이 자리에서 봄'), flush=True)
            x, y, yaw = pose()
            bear = math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi))
            if ok_b:   # 못 물러섰으면 돌지 않음(막은 물체가 회전 원 안일 수 있음 — side_step이 이미 '회전 원 안 장애물'로 거른 자리)
                rotate(bear - REMEASURE_SIDE_DEG)   # 물체가 화면에서 손가락 왼쪽에 오게(regrasp_look과 같음)
            x, y, _ = pose()
            rec.update(back=round(back, 3), backed=ok_b, back_why=why_b, bear_deg=round(bear, 1),
                       dist_after=round(math.hypot(t[0] - x, t[1] - y), 3))
        except Blocked as e:
            rec.update(back=round(back, 3), backed=False, back_why=f'막힘({e})')
            print(f'[치우기] 물러서기·돌기 막힘({e}) — 이 자리에서 봄', flush=True)
        return rec

    def aside_place(gx, gy, gz, phi, jg, jp, q0, held):
        """SET-ASIDE-01 grasp_tail 뒤(들어 올림 판정 뒤): 서서 ±ASIDE_TURN 돌아 본 바닥 빈 칸·원래 접근 띠 밖에 내려놓음. → 종료 코드."""
        sa = SETASIDE[0]
        if not held:
            sa['why'] = '빈손(들어 올린 뒤 물품 없음)'
            print('[치우기] 빈손 → 팔 복귀', flush=True); go_home(q0); return 9
        ot = ITEM_TOP.get(a.item, {})
        r_place = (ot.get('standing', 0.13) / 2 if a.orientation == 'lying' else ITEM_HALF_W.get(a.item, 0.031)) + 0.01
        x, y, yaw = pose()
        tgt = sa.get('target') or (x + math.cos(yaw), y + math.sin(yaw))
        hd0 = math.atan2(tgt[1] - y, tgt[0] - x)
        l1 = tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))
        cp = carry_pose(arm_ik.ik_phi, gx, gz, phi)
        jdown = None if cp is None else (arm_ik.ik_phi(cp[0], 0.0, gz, cp[2]) or arm_ik.ik(cp[0], 0.0, gz)[0])
        jup = None if cp is None else (arm_ik.ik_phi(cp[0], 0.0, gz + 0.06, cp[2]) or arm_ik.ik(cp[0], 0.0, gz + 0.06)[0])

        def spot_at(th_deg):
            h = yaw + math.radians(th_deg)
            fx = l1[0] + cp[0]
            return (x + math.cos(h) * fx - math.sin(h) * l1[1], y + math.sin(h) * fx + math.cos(h) * l1[1])
        opts = []
        if cp is not None and jdown and jup:
            for th in (ASIDE_TURN, -ASIDE_TURN):
                p = spot_at(th)
                k = next(iter(SEEN[0]._cells(SEEN[0]._to_map([p]))))
                lat = abs(-math.sin(hd0) * (p[0] - x) + math.cos(hd0) * (p[1] - y))
                need = FOOT[3] + r_place + LOWOBS_MARGIN
                opts.append(dict(turn=th, spot=[round(p[0], 3), round(p[1], 3)], seen_free=bool(SEEN[0].disc_free(k, r_place + ASIDE_CLEAR)),
                                 lat=round(lat, 3), lat_need=round(need, 3)))
        sa['opts'] = opts
        rot_ok = bool(roam_free((x, y)))   # Lv3 MISSION-FIX-ALL-01 조건 2: 든 채 회전은 회전 원 본 빈 칸 100 %일 때만(L3-29 E4)
        sa['rot_seen_free'] = rot_ok
        pick_o = next((o for o in opts if o['seen_free'] and o['lat'] >= o['lat_need']), None) if rot_ok else None
        if pick_o is None:
            sa['why'] = ('든 채 돌 회전 원(.29 m)이 모두 본 빈 칸이 아님(L3-29 E4)' if not rot_ok else
                         '운반 자세 IK 없음' if cp is None or not (jdown and jup) else '좌우 놓을 자리가 본 바닥 빈 칸이 아니거나 길 띠 안')
            print(f'[치우기] {sa["why"]}({opts}) → 원래 자리에 다시 놓음', flush=True)
            arm_to(jg, 2.5, '치우기/원래 자리에 내려놓기', tol=0.25)
            grip_to(GRIP_OPEN_CMD, '치우기/놓기')
            arm_to(jp, 2.0, '치우기/위로', tol=0.25)
            go_home(q0)
            return 11
        cx, dz, cphi, jc = cp
        arm_to(jc, 2.5, '치우기/운반 자세', tol=0.25)
        CARRY[0] = ITEM_HALF_W.get(a.item, 0.031)
        yaw0 = yaw
        goal_h = yaw0 + math.radians(pick_o['turn'])
        carry_turn(lambda: (pose()[0] + math.cos(goal_h), pose()[1] + math.sin(goal_h)), '치우기 회전', None)
        x2, y2, yaw2 = pose()
        p = (x2 + math.cos(yaw2) * (l1[0] + cx) - math.sin(yaw2) * l1[1], y2 + math.sin(yaw2) * (l1[0] + cx) + math.cos(yaw2) * l1[1])
        k = next(iter(SEEN[0]._cells(SEEN[0]._to_map([p]))))
        if not SEEN[0].disc_free(k, r_place + ASIDE_CLEAR):   # 돈 뒤 실제 자리 다시 확인 — 아니면 처음 방향으로 돌아와 원래 자리에
            sa['why'] = f'돈 뒤 놓을 자리 ({p[0]:.2f},{p[1]:.2f})가 본 바닥 빈 칸 아님'
            print(f'[치우기] {sa["why"]} → 처음 방향으로 돌아와 원래 자리에 다시 놓음', flush=True)
            carry_turn(lambda: (pose()[0] + math.cos(yaw0), pose()[1] + math.sin(yaw0)), '치우기 되돌아 돌기', None)
            arm_to(jg, 2.5, '치우기/원래 자리에 내려놓기', tol=0.25)
            grip_to(GRIP_OPEN_CMD, '치우기/놓기'); CARRY[0] = None
            arm_to(jp, 2.0, '치우기/위로', tol=0.25); go_home(q0)
            return 11
        arm_to(jdown, 2.5, '치우기/옆에 내려놓기', tol=0.25)
        grip_to(GRIP_OPEN_CMD, '치우기/놓기')
        CARRY[0] = None
        arm_to(jup, 2.0, '치우기/위로', tol=0.25)
        save_photo('aside', 'item', dict(spot=[round(p[0], 3), round(p[1], 3)], turn=pick_o['turn']))
        go_home(q0, '치우기/시작 자세 복귀')
        if PICKED[0] is not None:   # 집은 자리는 빈 바닥, 놓은 자리는 장애물
            SEEN[0].clear_disc(PICKED[0], r_place + 0.04, r_place + 0.018)
        SEEN[0].mark_obstacles([(p[0] + r_place * math.cos(t_), p[1] + r_place * math.sin(t_)) for t_ in np.linspace(0, 2 * math.pi, 12, endpoint=False)] + [p])
        LOWOBS['tried'] = set()
        if MEM[0] is not None:
            MEM[0].add_blob(p, 0.0, 2 * r_place, ITEM_TOP.get(a.item, {}).get(a.orientation, 0.06), 'aside', round(mono(), 1))
        sa['placed'] = [round(p[0], 3), round(p[1], 3)]
        print(f'[치우기] 쓰레기를 ({p[0]:.2f},{p[1]:.2f})에 내려놓음(기억 표에도 넣음, 나중에 집을 물품) → 원래 방향으로 돌아 지나감', flush=True)
        x3, y3, yaw3 = pose()
        rotate(math.degrees(math.remainder(yaw0 - yaw3, 2 * math.pi)))
        return 0

    def side_step(t_of, spots, label):
        """SIDE-STEP-01: 본 바닥 A* 길이 없을 때 막은 장애물 옆 자리로 비켜 감. spots(처음 보기 이동)가 있으면 옆 자리 → 목표 자리까지.
        → 'detour'(도착) / 'timeout'(처음 보기 이동 회전 시간 초과) / None(못 감 → 기존 대기)."""
        move = spots is not None
        if CARRY[0] is not None:   # 운반 중(든 채)은 비켜 가지 않음 — '운반은 D435로 이미 본 경로만'
            RUNLOG.append(dict(side_step=dict(label=label, end='carry_skip')))
            return None
        t = t_of()
        excl_r = 0.0 if move else LOWOBS['item_r']
        x, y, yaw = pose()
        obs = [((k[0] + 0.5) * LOWOBS_CELL, (k[1] + 0.5) * LOWOBS_CELL) for k, n_ in LOWOBS['cnt'].items() if n_ >= LOWOBS_NEED]
        obs = [o for o in obs if math.hypot(o[0] - t[0], o[1] - t[1]) >= excl_r]
        if move:   # 처음 보기 이동: 목표 자리 회전 원 안에 장애물이 있으면 그 자리에는 설 수 없음 → --move-alt 안 자리를 목표로
            goals = [tuple(t[:2])] + [tuple(p[:2]) for p in (spots() if callable(spots) else spots or [])]
            goals = [g for g in goals if all(math.hypot(o[0] - g[0], o[1] - g[1]) >= NS.ROT_R for o in obs)]
        else:
            goals = [tuple(t[:2])]
        cands = []
        for g in goals:
            cands = [(*c, g) for c in side_spots((x, y), g, obs, NS.ROT_R, goal_excl=excl_r)
                     if (round(c[0] / 0.05), round(c[1] / 0.05)) not in SIDE_TRIED]
            if cands:
                break
        srec = dict(label=label, here=[round(x, 3), round(y, 3), round(yaw, 3)], goal=[round(t[0], 3), round(t[1], 3)], rot_r=NS.ROT_R,
                    clear_min=NEAR_ALT_CLEAR, excl_r=excl_r, n_obs=len(obs), n_tried=len(SIDE_TRIED),
                    goals_ok=[[round(g[0], 3), round(g[1], 3)] for g in goals],
                    cands=[dict(xy=[round(c[0], 3), round(c[1], 3)], side=c[2], along=c[3], clear=c[4], goal=[round(c[5][0], 3), round(c[5][1], 3)])
                           for c in cands], tries=[])
        print(f'[낮은 장애물] {label}: 옆으로 비켜 갈 자리 후보 {len(cands)}개'
              + (f'(먼저 {"왼쪽" if cands[0][2] > 0 else "오른쪽"} {abs(cands[0][2]):.2f} m, 장애물까지 {cands[0][4]:.2f} m)' if cands else
                 '(장애물에서 떨어진 자리 없음 — 지금 자리 회전 원 안에 장애물이 있거나 양옆이 막힘)'), flush=True)
        for px, py, sv, f, mclr, g_use in cands:
            SIDE_TRIED.add((round(px / 0.05), round(py / 0.05)))
            side_txt = f'{"왼쪽" if sv > 0 else "오른쪽"} {abs(sv):.2f} m 옆 자리'
            why = side_go(px, py, t[:2], excl_r, side_txt)
            x, y, yaw = pose()
            rot_seen = None
            if SEEN[0] is not None:   # 기록만: 도착 자리 회전 원 중 본 빈 칸 비율(판단에 안 씀 — 회전은 라이다·카메라 사각 그대로)
                kk = SEEN[0]._disc_cells(SEEN[0]._to_map([(px, py)])[0], NS.ROT_R)
                rot_seen = round(sum(1 for q in kk if SEEN[0].free(q)) / max(1, len(kk)), 3)
            srec['tries'].append(dict(xy=[round(px, 3), round(py, 3)], side=sv, why=why, at=[round(x, 3), round(y, 3)], rot_seen_frac=rot_seen))
            if why == 'rotate_timeout':
                srec.update(end='rotate_timeout'); RUNLOG.append(dict(side_step=srec))
                return 'timeout' if move else None
            if why is not None:
                print(f'[낮은 장애물] {side_txt}: {why} → 다음 후보', flush=True)
                if why.startswith('새 장애물') or why.startswith('2초') or why == 'timeout':
                    break   # 이미 움직였음 → 이 자리 기준으로 다시 판단(호출한 쪽 루프가 다시 띠를 봄)
                continue
            if not move:
                rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
                srec.update(end='ok', spot=[round(px, 3), round(py, 3)], side=sv); RUNLOG.append(dict(side_step=srec))
                print(f'[낮은 장애물] {side_txt} 도착 → 대상 쪽 봄(대상까지 {math.hypot(t[0] - x, t[1] - y):.2f} m)', flush=True)
                return 'detour'
            for gi, g in enumerate([g_use] + [g for g in goals if g != g_use]):
                off_g = math.dist(g, t[:2])
                gw = side_go(g[0], g[1], g, 0.0, '목표 자리' if off_g < 1e-6 else f'목표 옆 {off_g:.2f} m 자리')
                if gw is None:
                    LOWOBS['detour_goal'] = (g[0], g[1], off_g)
                    srec.update(end='ok', spot=[round(px, 3), round(py, 3)], side=sv, goal_used=[round(g[0], 3), round(g[1], 3)], goal_index=gi)
                    RUNLOG.append(dict(side_step=srec))
                    return 'detour'
                if gw == 'rotate_timeout':
                    srec.update(end='rotate_timeout'); RUNLOG.append(dict(side_step=srec)); return 'timeout'
                srec['tries'].append(dict(goal=[round(g[0], 3), round(g[1], 3)], why=gw))
                if gw.startswith('새 장애물') or gw.startswith('2초') or gw == 'timeout':
                    break
            srec.update(end='goal_blocked'); RUNLOG.append(dict(side_step=srec))
            return None
        srec.update(end='no_spot' if not srec['tries'] else 'drive_stop'); RUNLOG.append(dict(side_step=srec))
        return None

    def lowobs_blocked(hits, t_of, stop_x, label, spots=None, look=None, heading=None, start_rot_free=False):
        """APPROACH-LOWOBS-01 D2(Lv3: 사용자 대기 규칙 WAIT-POLICY-01을 따름). 남은 접근 띠에 확인된 낮은 장애물 → 바퀴 정지 →
        (1) 본 바닥 지도(--bin)가 있고 처음 막은 칸이면: 그 칸을 지도 장애물로 넣고 멈출 자리(대상 앞 link1 stop_x)까지 본 바닥 칸 안 우회
            (누운 물품 끝 쪽 자리 go_spot과 같은 plan + follow_route) → 'detour'
        (2) 우회 길이 없거나 같은 칸으로 이미 우회했으면 그 자리에서 기다림: 띠가 비면(그 칸에 바닥만 보이면) 'clear'.
            자동 교사(--guard)는 --guard-wait(기본 120 s) 뒤 정지(종료 5, 상세 기록), 그 밖은 무한 대기(30 s마다 알림, Ctrl+C로 끝냄).
        사각(범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안)에 든 칸은 다시 볼 수 없어 치워도 안 비워질 수 있음 → 알림에 적음."""
        stop()
        LOWOBS['blocks'] += 1
        x, y, yaw = pose()
        t = t_of()
        hit_map = None if SEEN[0] is None else [(NS.apply_pt(NS.se2_inv(SEEN[0].M), h[:2]), h[2], h[3]) for h in hits]
        first = hits[0]
        info = dict(label=label, n_cells=len(hits), nearest_ahead_m=round(first[3], 3), frames=LOWOBS['n'],
                    cells=[[round(h[0], 3), round(h[1], 3), h[2], round(h[3], 3)] for h in hits[:8]], pose=[round(x, 3), round(y, 3), round(yaw, 3)])
        print(f'[낮은 장애물] {label}: 남은 접근 띠에 카메라로 {LOWOBS_NEED}장 넘게 본 장애물 칸 {len(hits)}개'
              f'(가장 가까운 것 범퍼 앞 {first[3]:.2f} m) → 바퀴 정지', flush=True)
        if LOWOBS['photos'] < 3:   # 막힘 사진(한 실행 3장까지 — BLOCK_N과 같은 방식)
            LOWOBS['photos'] += 1
            info['photo'] = save_photo('lowobs', 'item', dict(lowobs=info))
        RUNLOG.append(dict(lowobs=info))
        if hit_map is not None:
            hits = [(*NS.apply_pt(SEEN[0].M, p), n, d) for p, n, d in hit_map]
        x, y, yaw = pose(); t = t_of()
        try:   # LOWOBS-TRASH-01(12-11 사용자): 막은 낮은 물체를 장애물로만 두지 않고 치울 쓰레기 후보로 기록·기억
            P_t = h_t = None
            if LOWOBS.get('last') is not None:
                dep_t, K_t, T_t = LOWOBS['last']
                P_t = NS.depth_to_odom(dep_t, K_t, T_t, 4, drop=NS.finger_mask(dep_t, 4))
                h_t = NS.floor_heights(P_t) if len(P_t) >= 200 else None
            trash = lowobs_trash(hits, P_t, h_t, here=(x, y))
            LOWOBS['trash_last'] = trash   # SET-ASIDE-01
            LOWOBS['trash_hits'] = list(hits)   # SETASIDE-REMEASURE-01: 다시 잴 때 같은 칸으로 덩어리를 다시 묶음
            RUNLOG.append(dict(lowobs_trash=dict(label=label, blobs=trash)))
            for tb in trash:
                if tb['trash']:
                    print(f'[쓰레기 후보] {label}: 길을 막은 낮은 물체 odom ({tb["xy"][0]:.2f}, {tb["xy"][1]:.2f}) 폭 {tb["width"]:.2f} m·꼭대기 '
                          f'{tb["top"]:.3f} m → 치울 쓰레기 후보로 기록(이동 중 장애물은 유지)' + (' ·기억 표에 넣음(다음 물품 찾기 힌트)' if MEM[0] is not None else ''), flush=True)
                    if MEM[0] is not None:
                        MEM[0].add_blob(tb['xy'], tb['dist'] or 0.0, tb['width'], tb['top'], 'lowobs', round(mono(), 1))
                else:
                    why_t = '꼭대기를 못 잼' if tb['top'] is None else f'꼭대기 {tb["top"]:.3f} m·폭 {tb["width"]:.2f} m(> {TRASH_TOP_MAX}·{TRASH_W_MAX})'
                    print(f'[낮은 장애물] {label}: odom ({tb["xy"][0]:.2f}, {tb["xy"][1]:.2f}) 물체는 {why_t} → 쓰레기 후보 아님(장애물로만)', flush=True)
        except Exception as e:   # noqa: BLE001  기록용 — 실패해도 정지·우회 판단은 그대로
            print(f'[쓰레기 후보] 덩어리 재기 실패 {e!r}', flush=True)
        keys = {(math.floor(h[0] / LOWOBS_CELL), math.floor(h[1] / LOWOBS_CELL)) for h in hits}
        if SEEN[0] is not None and not keys <= LOWOBS['tried']:
            LOWOBS['tried'] |= keys
            n_mark = SEEN[0].mark_obstacles([(h[0], h[1]) for h in hits])
            l1x = tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0]
            hd = math.atan2(t[1] - y, t[0] - x)
            dd = stop_x + l1x
            sp = (t[0] - dd * math.cos(hd), t[1] - dd * math.sin(hd), hd)
            gh = hd if heading is None else heading   # FIRSTVIEW-DETOUR-01: --move는 처음 방향으로 도착
            n_rot = 0
            goals = [sp[:2]] + list(spots() if callable(spots) else (spots or []))
            gh = MV_STATE[0]['yaw'] if heading is not None and MV_STATE[0] is not None else gh
            inv_map = NS.se2_inv(SEEN[0].M)
            goal_map = [NS.apply_pt(inv_map, p) for p in goals]
            heading_map = gh - math.atan2(SEEN[0].M[1][0], SEEN[0].M[0][0])
            tries = []
            plan_spent = [0.0]
            deadline = mono() + MOVE_REPLAN_TOTAL_S

            def try_goals(phase_budget=MOVE_PLAN_TOTAL_S):
                for gi, mp in enumerate(goal_map):
                    if spots is not None:
                        remaining = min(phase_budget - plan_spent[0], deadline - mono())
                        if remaining <= 0:
                            return None, '전체 재계획 예산 소진', None, None
                        spin(0.05); check(); lowobs_tick(); seen_mark()
                    cx, cy, _ = pose()
                    gp = NS.apply_pt(SEEN[0].M, mp)
                    gh_now = heading_map + math.atan2(SEEN[0].M[1][0], SEEN[0].M[0][0])
                    t_plan = mono()
                    if spots is None:
                        rt, ln_ = SEEN[0].plan((cx, cy), gp, r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=gh_now)
                    else:
                        remaining = min(MOVE_PLAN_S, phase_budget - plan_spent[0], deadline - mono())
                        if remaining <= 0:
                            return None, '전체 재계획 예산 소진', None, None
                        rt, ln_ = SEEN[0].plan((cx, cy), gp, r=NS.ROBOT_R, start_free_r=NS.START_FREE_R, goal_heading=gh_now, max_s=remaining)
                    plan_spent[0] += mono() - t_plan
                    tries.append(dict(spot=[round(gp[0], 3), round(gp[1], 3)], found=rt is not None, why=None if rt is not None else str(ln_)))
                    if rt is not None:
                        return rt, ln_, gi, gp
                return None, ln_, None, None
            route, ln, gi, gp = try_goals(MOVE_PLAN_TOTAL_S / 2 if look is not None else MOVE_PLAN_TOTAL_S)
            looked = False
            if route is None and look is not None:   # FIRSTVIEW-DETOUR-01: 옆 바닥을 아직 못 봐서 길이 없을 수 있음 → 좌우를 둘러보고 한 번 더
                print(f'[낮은 장애물] 본 바닥 칸 안 우회 길 없음({ln}) → 좌우를 둘러봐 옆 바닥을 본 뒤 다시 찾음', flush=True)
                if look(deadline=deadline) is False:
                    return 'timeout'
                looked = True
                x, y, yaw = pose()
                # 장애물과 목표는 지도 좌표로 추적. 보정 전 hits 재삽입 금지.
                route, ln, gi, gp = try_goals()
            RUNLOG.append(dict(lowobs_detour=dict(cells_marked=n_mark, found=route is not None, why=None if route is not None else str(ln),
                                                  n=None if route is None else len(route), len=None if route is None else round(float(ln), 3),
                                                  spot=[round(v, 3) for v in sp], looked=looked, tries=tries, start_rot_cells=n_rot,
                                                  goal=None if gp is None else [round(gp[0], 3), round(gp[1], 3)], goal_index=gi,
                                                  goal_off_m=None if gp is None else round(math.dist(goal_map[gi], goal_map[0]), 3),
                                                  plan_spent_s=round(plan_spent[0], 3), budget_exhausted='예산 소진' in str(ln))))
            if route is not None:
                off = math.dist(goal_map[gi], goal_map[0])
                gh = heading_map + math.atan2(SEEN[0].M[1][0], SEEN[0].M[0][0])
                print(f'[낮은 장애물] 본 바닥 칸 안 우회: {len(route)}점 {float(ln):.2f} m → '
                      + (f'멈출 자리(대상 link1 앞 {stop_x:.2f} m)' if gi == 0 else f'목표 자리 대신 {off:.2f} m 옆 자리(목표 둘레가 막힘)'), flush=True)
                LOWOBS['detour_goal'] = (gp[0], gp[1], off)
                if route:
                    def guard_route(wp_of):
                        check(); lowobs_tick(); seen_mark()
                        wx, wy = wp_of() if callable(wp_of) else wp_of
                        bx, by, _ = pose()
                        nh = lowobs_band(LOWOBS['cnt'], bx, by, (wx, wy), math.hypot(wx-bx, wy-by), 0.0)
                        if nh:
                            stop()
                            SEEN[0].mark_obstacles([(h[0], h[1]) for h in nh])
                            RUNLOG.append(dict(move_detour_blocked=dict(cells=[list(h) for h in nh[:8]])))
                            raise Blocked('빈손 우회 중 새 낮은 장애물 → 정지')
                    follow_route(route, '낮은 장애물 우회', (lambda: ROUTE[-1], gh, FAR), motion_guard=guard_route if MV_SEEN[0] else None)
                return 'detour'
            print(f'[낮은 장애물] 본 바닥 칸 안 우회 길 없음({ln}) → 장애물 옆으로 비켜 갈 자리를 찾음', flush=True)
        ss = side_step(t_of, spots, label)   # SIDE-STEP-01: 기다리기 전에 옆으로 비켜 감(지도 없을 때도)
        if ss in ('detour', 'timeout'):
            return ss
        if set_aside(label, t_of) == 'cleared':   # SET-ASIDE-01(12-11 사용자): 기다리기 전에 막은 쓰레기를 집어 옆에 내려놓음
            return 'clear'
        print(f'[낮은 장애물] {label}: 옆으로 비켜 갈 자리도 없음 → 그 자리에서 기다림', flush=True)
        _, err0 = wait_band(t_of(), stop_x)
        if abs(err0) > WAIT_FACE_DEG:   # WAIT-FACE-01: 옆 자리 보러 돈 채로 기다리면 카메라가 띠를 못 봄 → 대상 쪽으로 돌아서 기다림
            print(f'[낮은 장애물] 대상 쪽과 {err0:+.0f}° 돌아 있어 카메라가 띠를 못 봄 → 대상 쪽으로 돌아 기다림', flush=True)
            RUNLOG.append(dict(wait_face=dict(label=label, err_deg=round(err0, 1))))
            rotate(err0)
        lim = a.guard_wait if a.guard else float('inf')
        lim_txt = '무한' if math.isinf(lim) else f'{lim:.0f} s(자동 교사)'
        print(f'[낮은 장애물] 정지 대기(최대 {lim_txt}) — 그 칸에 바닥만 보이면 다시 감. 범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안은 카메라 사각이라 치워도 '
              f'안 비워질 수 있음(그때는 Ctrl+C)', flush=True)
        t_w = time.monotonic(); t_say = t_w
        n_clear = None   # WAIT-FACE-01: 띠가 빈 것을 처음 본 깊이 장 번호
        while True:
            spin(0.2); check()
            lowobs_tick()
            x, y, yaw = pose()
            t = t_of()
            now_hits, err = wait_band(t, stop_x)
            waited = time.monotonic() - t_w
            if not now_hits and abs(err) <= WAIT_FACE_DEG:
                n_clear = LOWOBS['n'] if n_clear is None else n_clear
                if LOWOBS['n'] - n_clear >= WAIT_CLEAR_FRAMES:
                    RUNLOG.append(dict(lowobs_wait=label, waited_s=round(waited, 1), cleared=True, frames=LOWOBS['n'] - n_clear, err_deg=round(err, 1)))
                    print(f'[낮은 장애물] 띠가 비어 다시 감({waited:.0f} s 기다림, 빈 띠를 깊이 {LOWOBS["n"] - n_clear}장으로 확인)', flush=True)
                    return 'clear'
            else:
                n_clear = None
            if waited > lim:
                h0 = now_hits[0] if now_hits else hits[0]
                c, s_ = math.cos(yaw), math.sin(yaw)
                dx, dy = h0[0] - x, h0[1] - y
                pt = (c * dx + s_ * dy, -s_ * dx + c * dy)
                RUNLOG.append(dict(lowobs_wait=label, waited_s=round(waited, 1), cleared=False, n_cells=len(now_hits)))
                det = block_report(f'{label}: 낮은 장애물이 {lim:.0f} s 동안 안 비킴(자동 교사 대기 규칙)', 'blocklowobs',
                                   f'손목 D435 깊이(좌우 폭 {LOWOBS_CROP_FRAC * 100:.2f} % 버림, 그리퍼 손가락 뺌) — 바닥 위 {NS.OBST_H[0]:.2f}~{NS.OBST_H[1]:.2f} m 점을 '
                                   f'{LOWOBS_NEED}장 넘게 연속으로 본 칸 {len(now_hits)}개가 남은 접근 띠(폭 ±{FOOT[3] + LOWOBS_MARGIN:.3f} m) 안',
                                   pt, h0[3], dict(cells=[[round(h[0], 3), round(h[1], 3), h[2]] for h in now_hits[:8]], waited_s=round(waited, 1)))
                raise Blocked(f'{label}: 낮은 장애물이 {lim:.0f} s 동안 안 비킴 → 정지', det)
            if time.monotonic() - t_say >= LOWOBS_SAY:
                t_say = time.monotonic()
                print(f'[낮은 장애물] 아직 막힘 {waited:.0f} s(' + (f'칸 {len(now_hits)}개, 가장 가까운 것 범퍼 앞 {now_hits[0][3]:.2f} m' if now_hits else
                      f'띠는 비었지만 대상 쪽과 {err:+.0f}° · 빈 띠 확인 장 수 모자람') + ') — 기다리는 중', flush=True)
                if abs(err) > WAIT_FACE_DEG:   # WAIT-FACE-01: 앞서 돌기가 시간 초과 등으로 덜 됐으면 30 s마다 다시 대상 쪽으로
                    rotate(err)

    def regrasp_look(t):
        """REGRASP-LOOK-01(12-11 밤 사용자 "그대로 한번 더 내리는게 아니라 이미지를 보고 … 뒤로가는 등으로 공간 확보하고 재시도"):
        빈손 뒤 잡으려던 자리 t(odom)를 보이는 거리(REGRASP_LINK1)까지 물러서서(본 빈 칸 세 줄 + forward_back 뒤 라이다) 보고,
        물품을 손가락 왼쪽(+REMEASURE_SIDE_DEG)에 두어(정면이면 손가락 뒤에 가림, 12-11 214622) 같은 확인 규칙(3장·near .12)으로 다시 찾음.
        누운 물품은 낮은 보기 자세. → confirm 결과(그대로 pick에 넘김 → 다시 재고 IK 새로 계산) 또는 None(그러면 예전처럼 돌며 찾기)."""
        if t is None:
            return None
        lying = a.orientation == 'lying'
        rec = dict(xy=[round(t[0], 3), round(t[1], 3)], lying=lying)
        try:
            p1 = tf_pt('link1', 'odom', (t[0], t[1], 0.0))
            back = min(REGRASP_BACK_MAX, REGRASP_LINK1['lying' if lying else 'standing'] - p1[0])
            rec['link1_before'] = round(p1[0], 3)
            if back > 0.02:
                ok_b, why_b = True, ''
                if SEEN[0] is None:
                    ok_b, why_b = False, '본 바닥 지도 없음'
                else:
                    x, y, yaw = pose(); c_, s_ = math.cos(yaw), math.sin(yaw)
                    okr, oy = rear_seen_ok(SEEN[0], x, y, c_, s_, back)   # REAR-EDGE-01
                    if not okr:
                        ok_b, why_b = False, f'뒤 {back:.2f} m(옆 {oy:+.2f})가 본 빈 칸 아님'
                if ok_b:
                    ok_b = bool(forward_back(back)); why_b = '' if ok_b else '뒤 라이다에 물체'
                rec.update(back=round(back, 3), backed=ok_b, back_why=why_b)
                print(f'[다시 잡기] 잡으려던 자리를 다시 보려고 {back:.2f} m 물러섬: ' + ('함' if ok_b else f'못 함({why_b}) — 이 자리에서 봄'), flush=True)
            x, y, yaw = pose()
            bear = math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi))
            rotate(bear - REMEASURE_SIDE_DEG)   # 물품이 화면에서 손가락 왼쪽에 오게
            if lying:
                lowlook_on('다시 잡기 — 잡으려던 자리 보기')
            try:
                res, why, _ = confirm('item', near=t, near_r=0.12, allow_grip_zone=True)
            finally:
                lowlook_off()
        except Blocked as e:
            res, why = None, f'막힘({e})'
        rec.update(found=bool(res), why=why)
        RUNLOG.append(dict(regrasp_look=rec))
        save_photo('regrasplook', 'item', dict(rec))
        print('[다시 잡기] 잡으려던 자리 다시 보기: ' + (f'찾음({why}) → 새로 재서 다시 집기' if res else f'못 찾음({why}) → 돌며 찾기'), flush=True)
        return res if res else None

    def forward_back(dist):
        """후진 dist m. 시작 전과 매 순간 뒤 띠(뒤 끝 ~ dist+.05)에 라이다 점이 있으면 정지(뒤로 가지 않음)."""
        g = rear_gap(dist)
        if g < float('inf'):
            print(f'[후진] 뒤 {g:.2f} m에 물체 → 후진 안 함(제자리에서 팔 복귀)', flush=True); return False
        x0, y0, _ = pose(); t0 = mono()
        while True:
            spin(0.05); check_wheels()
            if CARRY[0]:
                carry_watch()   # 12-10 우회 전 든 채 후진: 900 mA 감시
            x, y, _ = pose()
            done = math.hypot(x - x0, y - y0)
            if done >= dist or mono() - t0 > dist / 0.04 + 3:
                break
            g = rear_gap(dist - done)
            if g < float('inf'):
                stop(); print(f'[후진] {done:.2f} m 간 뒤 뒤 {g:.2f} m에 물체 → 멈춤', flush=True); break
            send(-0.04 * SPD, 0.0)
        stop(); spin(0.5)
        return True

    def search(kind):
        """제자리 회전·전진하며 kind(item/bin) 찾기 → res 또는 None."""
        if not a.step_search:
            return search_cont(kind)
        steps = max(1, round(360 / a.step_deg))
        for rnd in range(a.rounds):
            for k in range(steps):
                roi, why, res = look(kind)
                if roi is not None:
                    print(f'[{kind}] 찾음: ROI {roi} ({why}), 회차 {rnd + 1}, 회전 {k * a.step_deg:.0f}°', flush=True)
                    return res
                c = (res[-1]['candidates'] + res[-1]['rejected'])[:2] if res else []
                print(f'[{kind} {rnd + 1}-{k + 1}/{steps}] 없음: {why} | ' +
                      '; '.join(f"폭{x.get('width')} 높이{x.get('top')} 거리{x.get('dist')} {x.get('why', '')}" for x in c), flush=True)
                rotate(a.step_deg)
            if rnd + 1 < a.rounds:
                relocate(a.fwd)   # 12-10 사용자: 막히면 후진·회전 확인, 안 되면 종료 코드 5
        return None

    def approach(res):
        t = target_of(res)
        if t is None:
            print('대상 좌표 없음'); return 3
        x, y, yaw = pose()
        d = math.hypot(t[0] - x, t[1] - y)
        print(f'대상 odom ({t[0]:.3f},{t[1]:.3f}) 거리 {d:.2f} m → 정면으로 회전 뒤 {a.stop_d} m까지 접근')
        rotate(math.degrees(math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)))
        t0 = mono()
        while True:
            spin(0.05); check()
            x, y, yaw = pose()
            d = math.hypot(t[0] - x, t[1] - y)
            err = math.remainder(math.atan2(t[1] - y, t[0] - x) - yaw, 2 * math.pi)
            if d <= a.stop_d or mono() - t0 > 30:
                break
            f = front()
            if f < 0.33:
                print(f'앞 {f:.2f} m에 물체 → 접근 멈춤'); break
            send(min(a.vx, 0.5 * (d - a.stop_d) + 0.02), max(-0.15 * SPD, min(0.15 * SPD, 1.2 * err)))
        stop(); spin(0.6)
        x, y, yaw = pose()
        print(f'접근 끝: 물품까지 {math.hypot(t[0] - x, t[1] - y):.2f} m')
        rotate(-90.0)       # 물품을 팔 카메라 쪽(왼쪽)에 둠
        roi, why, res2 = look()
        t2 = target_of(res2) if roi is not None else None
        if t2 is None:
            print(f'집기 자리 재관측: 물품 못 봄({why})'); return 6
        x, y, yaw = pose()
        print(f'집기 자리 재관측: 물품 odom ({t2[0]:.3f},{t2[1]:.3f}), 거리 {math.hypot(t2[0] - x, t2[1] - y):.2f} m, ROI {roi}')
        print('집기 자세 도착. (실물 팔 집기 명령은 아직 없음 — 여기서 정지)')
        return 0

    rc = 3
    RCV = [None]

    def done(code):   # 12-10 Lv3 K2: 어떤 종료든 RUNLOG에 종료 코드를 남김
        RCV[0] = code
        if AF['on']:
            af_close(code, next((x.get('abort') for x in reversed(RUNLOG[-3:]) if isinstance(x, dict) and 'abort' in x), None))
        if AF['dir']:
            af_exit(code)
        guard_map_save()
        try:   # END-STATE-01: 미션이 '든 채일 수 있음'을 종료 코드가 아니라 그리퍼 값으로 정하게
            gp = logical_now()[1]
            gopen = None if gp is None else bool(gp >= GRIP_OPEN_SEEN)
            RUNLOG.append(dict(end_gripper=dict(pos=None if gp is None else round(float(gp), 4), open=gopen, thr=GRIP_OPEN_SEEN)))
            print(f'[끝 상태] 그리퍼 {"열림 → 빈손" if gopen else "닫힘 → 물품을 들었을 수 있음" if gopen is False else "값 없음"}'
                  f'{"" if gp is None else f"(관절 {gp:.4f})"}', flush=True)
        except Exception as e:   # noqa: BLE001
            RUNLOG.append(dict(end_gripper=dict(pos=None, open=None, err=repr(e))))
        try:
            seen_save('seenmap')   # END-STATE-01: 본 바닥 지도(PNG·npz)는 매 실행 끝에
        except Exception:   # noqa: BLE001
            pass
        SLIP['raise_'] = False   # SLIP-GUARD-01: 끝내는 중엔 걸려도 기록만
        if getattr(a, 'mem', None) and MEM[0] is not None:   # ROAM-SEARCH-01 (a): 다음 물품 실행으로 넘김(같은 launch에서만 읽힘)
            try:
                if MEM_KEY[0] is not None:
                    MEM[0].save(os.path.expanduser(a.mem), MEM_KEY[0])
                RUNLOG.append(dict(roam=dict(ROAM, saved=MEM_KEY[0] is not None, **MEM[0].summary())))
                print(f'[기억] 덩어리 {len(MEM[0].items)}개(힌트 {len(MEM[0].hints())})·태그 {sorted(MEM[0].tags)} '
                      f'{"저장" if MEM_KEY[0] else "저장 안 함(launch 표시 없음)"}, 힌트 보러 {len(ROAM["visits"])}번', flush=True)
            except Exception as e:   # noqa: BLE001
                print(f'[기억] 저장 실패 {e!r}', flush=True)
        RUNLOG.append(dict(thin_lidar=dict(THIN, min_pts=LIDAR_MIN_PTS, link_d=LIDAR_LINK_D,   # LIDAR-CLUSTER-01: 가늘어 뺀 점 수
                                           near_r=THIN_NEAR_R, close_r=THIN_CLOSE_R,   # THIN-NEAR-01: 가까이서 뺀 점 묶음(가까운 순)
                                           near_closest=list(THIN_NEAR))))
        if THIN['calls']:
            print(f'[라이다] 가늘어서 장애물로 안 본 점: {THIN_CLOSE_R:.1f} m 안 {THIN["dropped_close"]}개·{THIN_NEAR_R:.1f} m 안 {THIN["dropped_near"]}개'
                  f'(검사 {THIN["calls"]}번, 한 번 최대 {THIN["max_dropped_near"]}개) — 위치는 실행 기록 thin_lidar.near_closest(가까운 순)', flush=True)
        if LO['on']:
            spin(0.3)
            lo_quiet(2.0)
            dts = LT.dts
            RUNLOG.append(dict(lo_summary=dict(ok=LT.n_ok, bad=LT.n_bad, odom_excess_deg=round(math.degrees(LT.rot), 2),
                                               icp_s_max=round(max(dts), 2) if dts else None)))
            print(f'[LO] 정합 {LT.n_ok}번(실패 {LT.n_bad}), odom이 실제보다 더 돈 양 합 {math.degrees(LT.rot):+.1f}°'
                  f'{f", 정합 최대 {max(dts):.2f} s" if dts else ""}', flush=True)
            if RS[0] is not None:
                LO['closing'] = True
                RS[0].close()
        if SLIP['on']:   # SLIP-GUARD-01: 판정 요약·LO 자식 계산 시간(Lv3 조건 2: 첫 실물 보고에 적음)
            dts = sorted(LT.dts)
            sm = dict(SJ.summary(), judge_only=LO['judge_only'], icp_n=len(dts),
                      icp_s_med=round(dts[len(dts) // 2], 3) if dts else None, icp_s_max=round(dts[-1], 3) if dts else None)
            RUNLOG.append(dict(slip_guard=sm))
            print(f'[미끄러짐] 판정 {SJ.n_add}번·판정 불가 {SJ.n_bad}(품질)·{SJ.n_unjudged_move}(LO 쉼 중 움직임), '
                  f'{"걸림 " + str(SJ.hit) if SJ.hit else "걸림 없음"}, 직선 기록 {len(SJ.trans_flags)}건, '
                  f'정합 {len(dts)}번 중앙 {sm["icp_s_med"]} s·최대 {sm["icp_s_max"]} s', flush=True)
        return code

    try:
        t0 = time.monotonic()
        while time.monotonic() - t0 < 15:
            spin(0.2)
            if S['color'] and S['depth'] and S['info'] and S['odom'] and S['js'] and S['scan']:
                break
        else:
            print('센서 없음 — 촬영 launch가 떠 있는지 확인'); return done(2)
        cam_ok, cam_why = camera_check(S['info'], OAR, CS)   # 12-10 팀 규격 640x360
        RUNLOG.append(dict(camera=dict(ok=cam_ok, why=cam_why, width=S['info'].width, height=S['info'].height, fx=round(float(S['info'].k[0]), 2))))
        print(f'[카메라] {cam_why}', flush=True)
        if not cam_ok:
            print('카메라 화면을 다룰 수 없음 → 시작 안 함'); return done(2)
        if a.yolo and a.bin_probe is None and not a.home and a.turn is None and a.move is None and not a.tag_survey:   # YOLO-LINK-01 Q3: 노드 없이 돌지 않게
            if a.item not in YC.CLASSES:
                print(f'--yolo: {a.item}은 YOLO 클래스가 아님({YC.CLASSES}) → 시작 안 함'); return done(2)
            YOLO[0] = YC.YoloClient(node, spin, RUN_ID[0])
            spin(1.0)
            ok_p, why_p = YOLO[0].ping(S['color'][-1])
            RUNLOG.append(dict(yolo_ping=dict(ok=ok_p, why=why_p, model8=YC.MODEL8, tau=YC.TAU)))
            print(f'[YOLO] 시작 확인: {why_p}', flush=True)
            if not ok_p:
                print('PC yolo_item_node 응답 없음 — PC에서 lessons/13-react/yolo_item/run_node.sh 켜기 → 시작 안 함(바퀴·팔 0)'); return done(2)
        if a.mem:   # ROAM-SEARCH-01 (a)(ARM0 앞: YOLO-LINK S4가 'ARM0[0] = arm()' 바로 뒤 LO 시작을 확인)
            ITEM_DEF.update({k: getattr(OAR, k) for k in BIN_LIM})
            try:
                MEM_KEY[0] = open(os.path.join(PHOTO_ROOT, 'CURRENT')).read().strip() or None
            except OSError:
                MEM_KEY[0] = None
            if MEM_KEY[0] is None:
                MEM[0], why_m = RM.Mem(), 'launch 표시(사진 폴더 CURRENT) 없음 → 빈 표, 저장 안 함'
            else:
                MEM[0], why_m = RM.Mem.load(os.path.expanduser(a.mem), MEM_KEY[0])
            kinds_m = RM.parse_kinds(a.mem_kinds, a.item, a.orientation)   # ROAM-SEARCH-02
            UNION_TOP[0] = RM.union_top(kinds_m, lambda k, o: item_top_lim(k, o, a.top_tol, a.standing_top_min))
            CHK_CYL[0] = RM.biggest_cyl(kinds_m, item_cyl)
            RUN_CYL[0] = item_cyl(a.item, a.orientation) if a.item else None
            lim_m = item_top_lim(a.item, a.orientation, a.top_tol, a.standing_top_min) if a.item else None
            RUN_CRIT[0] = None if lim_m is None else (lambda it, lim=lim_m, red=ITEM_COLOR.get(a.item, {}).get('min_red'): RM.blob_fits(it, lim, red))
            if MEM[0].chk is None:
                MEM[0].chk = RM.Checked()
            if MEM[0].arena is None and START_ODOM[0] is not None:   # START-ODOM-01: 사람이 ▶에서 확인한 odom으로만(12-11 실측 launch 원점 ≠ ▶)
                MEM[0].arena = RM.Arena.from_start(start_odom=START_ODOM[0])
            if MEM[0].arena is None:
                print('[기억] --start-odom 없음 → 경기장(설치도 사각)을 만들지 않음 → 경기장 탐색(다음 보기 자리) 꺼짐, 기억 힌트만 씀', flush=True)
            ROAM2.update(kinds=[f'{k}:{o}' for k, o in kinds_m], union_top=UNION_TOP[0], chk_cyl=CHK_CYL[0], run_cyl=RUN_CYL[0],
                         arena=None if MEM[0].arena is None else MEM[0].arena.note, roam_views=a.roam_views, d_not=RM.D_NOT, step=RM.STEP,
                         start_odom=START_ODOM[0])
            print(f'[기억] {why_m}', flush=True)
            print(f'[기억] 물품 {ROAM2["kinds"]} 꼭대기 합집합 {UNION_TOP[0]}, 보기 자리 상한 {a.roam_views}, 대상 아님 거리 {RM.D_NOT} m', flush=True)
            RUNLOG.append(dict(roam_load=dict(path=a.mem, launch=MEM_KEY[0], why=why_m, **MEM[0].summary())))
        ARM0[0] = arm()
        lo_full = a.bin or a.turn is not None or a.move is not None or a.tag_survey or (a.guard and a.guard_map)
        if not a.no_lo:
            lo_start()   # 12-10: 자동 교사(--guard-map)는 집기 실행도 LO — 지형 칸이 odom 어긋남을 따라가게
            LO['judge_only'] = not lo_full   # SLIP-GUARD-01 Lv3 조건 1: 원래 LO 없던 실행은 미끄러짐 판정에만(G 적용 안 함)
            SLIP['on'] = True
            print(f'[미끄러짐] 감시 켬(LO {"위치 보정+판정" if lo_full else "판정에만"}): 회전 {math.degrees(SG.ROT_MIN):.0f}° 넘게 돌 때 '
                  f'라이다와 차 > max({math.degrees(SG.ROT_ABS):.0f}°, {SG.ROT_REL:.0%}) → 정지·종료 15, 직선은 기록만(Claude 제안값)', flush=True)
        else:
            print('[미끄러짐] --no-lo → 감시 꺼짐', flush=True)
        if a.guard:
            GUARD['map'] = NS.GuardMap(a.guard_r, learn_s=1.0, learn_near=a.guard_learn_near and not a.guard_freeze)
            print(f'[가까운 물체] 감시 켬: 라이다 {a.guard_r:.2f} m 안 처음 보는 물체 → 바퀴 정지, {a.guard_wait:.0f} s 안에 비키면 계속', flush=True)
            guard_map_load()
        seen_prev_load()   # SEEN-KEEP-01
        if a.bin or (a.shape == 'measured' and a.orientation == 'lying'):   # O4-STRAIGHT-01(12-11 사용자): 누운 물품 실행도 본 바닥 지도
            SEEN[0] = new_seen()
        LOWOBS['on'] = not a.no_lowobs   # APPROACH-LOWOBS-01(기본 켬)
        LOWOBS['item_r'] = lowobs_item_r(a.item, a.orientation)
        if effort_ma() is None and a.bin:   # Lv3 K1: --bin은 운반 전류 감시가 필요
            print('팔 전류(joint_states effort)를 못 받음 → --bin은 운반 중 900 mA 감시가 필요해 시작 안 함'); return done(2)
        save_photo('start', 'bin' if a.bin else 'item', dict(front=round(front(), 3), mode=dict(bin=a.bin, pick=a.pick, approach=a.approach, turn=a.turn, move=a.move)))
        START[0] = tuple(float(v) for v in pose())   # BIN-RESET-01: 돌아올 출발 자세
        RTRAIL[0] = [START[0][:2]] if a.reset else None   # BIN-RESET-02
        if a.bin or a.tag_survey:   # 12-10 사용자: 태그 번호↔수거함 대응표(TAG-SURVEY-01도 — 다른 번호 기록 문구용)
            try:
                BIN_TAGS[0] = load_bin_tags(a.bin_tags)
            except (ValueError, OSError) as e:
                print(f'수거함 태그 표 {a.bin_tags} 모양이 틀림({e}) → --bin 시작 안 함'); return done(2)
            BIN_ACCEPT[0], why_tag = bin_tag_accept(BIN_TAGS[0], a.item)
            print(f'[태그 표] {BIN_TAGS[0]["source"]}: {why_tag}', flush=True)
            RUNLOG.append(dict(bin_tags=dict(source=BIN_TAGS[0]['source'], confirmed=BIN_TAGS[0]['confirmed'], provisional=BIN_TAGS[0].get('provisional', False),
                                             tags={str(k): v for k, v in BIN_TAGS[0]['tags'].items()}, accept=sorted(BIN_ACCEPT[0]), why=why_tag)))
        if (a.bin or a.bin_probe is not None or a.tag_survey) and cv2 is None:
            print('OpenCV(cv2)를 못 불러옴 → 수거함 태그를 못 보므로 --bin·--bin-probe 시작 안 함'); return done(2)
        if a.bin_probe is not None:
            return done(bin_probe(a.bin_probe))
        if a.tag_survey:
            return done(tag_survey())
        if a.home:
            return done(arm_home())
        if a.turn is not None:
            got = rotate(a.turn)
            if ROT_TO[0]:   # TIMEOUT-RC-01(Lv3 MISSION-RUN-V2 Q4b (c)): 시간 안에 명령 각을 못 채움 → 0 아님
                print(f'회전 시간 초과: {got:.1f}° (명령 {a.turn:+.0f}°) → 종료 코드 10'); return done(10)
            print(f'회전 끝: {got:.1f}° (명령 {a.turn:+.0f}°)'); return done(0)
        if a.move is not None:
            if a.move >= 0 and front() < a.move + 0.30:
                print(f'앞 {front():.2f} m라 {a.move} m 전진 안 함(Pi는 .30 m 미만이면 막음)'); return done(5)   # TIMEOUT-RC-01: K2 종료 코드 기록
            if a.move < 0 and rear_gap(-a.move) < float('inf'):   # 12-10 16시: 후진도 뒤 띠 검사(forward_back과 같은 방식)
                print(f'뒤 {rear_gap(-a.move):.2f} m에 물체 → {-a.move} m 후진 안 함'); return done(5)
            x0, y0, _ = pose(); t0 = mono(); mv_to = False
            mv_cam = a.move > 0 and LOWOBS['on']   # SEEN-MOVE-01(12-11 사용자 "처음에 확인하고 맵 먼저 만들면되지"): 전진 길을 손목 D435 깊이로 먼저 봄
            if mv_cam:
                yaw0 = pose()[2]
                mv_tgt = (x0 + a.move * math.cos(yaw0), y0 + a.move * math.sin(yaw0))
                MV_STATE[0] = dict(start=(x0, y0), target=mv_tgt, yaw=yaw0)
                if SEEN[0] is None:   # FIRSTVIEW-DETOUR-01(12-11 사용자 "낮은 장애물이 있으면 경로를 바꾸게"): 전진 길 깊이로 본 바닥 지도 → 막히면 우회
                    SEEN[0] = new_seen()
                MV_SEEN[0] = True
                seen_mark()

                def mv_look(deadline=None):
                    """우회 길 없을 때: 제자리 +MOVE_LOOK_DEG → −2× → +MOVE_LOOK_DEG(라이다 회전 궤적 검사 그대로), 각 방향에서 1.2 s 깊이를 본 바닥 지도에."""
                    got_l = []
                    for dg in (MOVE_LOOK_DEG, -2 * MOVE_LOOK_DEG, MOVE_LOOK_DEG):
                        if deadline is not None and mono() >= deadline:
                            RUNLOG.append(dict(move_look_deadline=dict(got=got_l)))
                            return False
                        got_l.append(round(rotate(dg, deadline=deadline), 1))
                        if ROT_TO[0]:
                            RUNLOG.append(dict(move_look_timeout=dict(cmd_deg=dg, got=got_l)))
                            return False
                        t_l = mono()
                        while mono() - t_l < 1.2:
                            if deadline is not None and mono() >= deadline:
                                RUNLOG.append(dict(move_look_deadline=dict(got=got_l)))
                                return False
                            spin(0.1); check(); lowobs_tick(); seen_mark()
                    RUNLOG.append(dict(move_look=dict(deg=MOVE_LOOK_DEG, got=got_l, seen_free=len(SEEN[0].F), seen_obst=len(SEEN[0].O))))
                    return True
                mv_l1x, t_tf = None, mono()   # TF-WAIT-01: 막 켠 뒤 link1 TF가 늦게 오면 5 s(Claude 제안값)까지 다시 조회
                while mv_l1x is None:
                    try:
                        mv_l1x = float(tf_pt('base_footprint', 'link1', (0.0, 0.0, 0.0))[0])
                    except Exception as e_tf:   # noqa: BLE001  tf2 LookupException 등
                        if mono() - t_tf > 5.0:
                            print(f'TF link1 없음(5 s 기다림) — 촬영 launch·robot_state_publisher 확인: {e_tf!r}', flush=True)
                            RUNLOG.append(dict(move_tf_wait=dict(ok=False, s=round(mono() - t_tf, 2), err=repr(e_tf)[:200])))
                            return done(2)
                        spin(0.1)
                if mono() - t_tf > 0.6:
                    RUNLOG.append(dict(move_tf_wait=dict(ok=True, s=round(mono() - t_tf, 2))))
                mv_n0, mv_b0 = LOWOBS['n'], LOWOBS['blocks']
                t_w = mono()
                while mono() - t_w < 3.0 and (mono() - t_w < 1.0 or LOWOBS['n'] - mv_n0 < LOWOBS_NEED):   # 가기 전 띠 깊이 쌓기(1 s, 모자라면 3 s까지)
                    spin(0.1); lowobs_tick(); seen_mark()
                mv_pre = LOWOBS['n'] - mv_n0
                x, y, _ = pose()
                mv_hits0 = lowobs_band(LOWOBS['cnt'], x, y, mv_tgt, a.move, 0.0)
                RUNLOG.append(dict(move_cam=dict(frames_before=mv_pre, hits_before=len(mv_hits0), move_m=a.move,
                                                 band_half_w=round(FOOT[3] + LOWOBS_MARGIN, 3), wait_s=round(mono() - t_w, 1))))
                print(f'[이동 길] 손목 카메라 깊이 {mv_pre}장으로 앞 {a.move:.2f} m 띠(폭 ±{FOOT[3] + LOWOBS_MARGIN:.3f} m)를 봄 — 낮은 장애물 칸 {len(mv_hits0)}개'
                      f'(범퍼 앞 ~.10 m 안·왼쪽 앞 ~.20 m 안은 카메라 사각)', flush=True)
                if mv_pre < LOWOBS_NEED:
                    print(f'[이동 길] 깊이 {mv_pre}장(< {LOWOBS_NEED})이라 길을 못 봄 → {a.move} m 전진 안 함(바퀴 0)'); return done(2)
                t0 = mono()
            while True:
                spin(0.05); check()
                x, y, _ = pose()
                if mv_cam:
                    x0, y0 = MV_STATE[0]['start']
                    mv_tgt, yaw0 = MV_STATE[0]['target'], MV_STATE[0]['yaw']
                d = math.hypot(x - x0, y - y0)
                if d >= abs(a.move) - 0.005:
                    break
                if mv_cam:   # SEEN-MOVE-01 + FIRSTVIEW-DETOUR-01: 남은 길 띠에 확인된 낮은 장애물 → 정지 → 본 바닥 칸 안 우회(목표 또는 --move-alt 안 자리) → 없으면 대기
                    lowobs_tick(); seen_mark()
                    x, y, _ = pose()
                    hits = lowobs_band(LOWOBS['cnt'], x, y, mv_tgt, abs(a.move) - d, 0.0)
                    if hits:
                        t_b = mono()
                        res_b = lowobs_blocked(hits, lambda: MV_STATE[0]['target'], -mv_l1x, '처음 보기 이동',
                                               spots=lambda: move_alt_spots(MV_STATE[0]['target'], MV_STATE[0]['yaw'], a.move_alt), look=mv_look, heading=yaw0, start_rot_free=False)
                        if res_b == 'timeout':
                            return done(10)
                        if res_b == 'detour':   # 우회로 목표(또는 근처 자리)에 옴 → 처음 방향으로 맞추고 끝
                            x, y, yaw = pose()
                            yaw0 = MV_STATE[0]['yaw']
                            dyaw = math.degrees(math.remainder(yaw0 - yaw, 2 * math.pi))
                            got_t = rotate(dyaw) if abs(dyaw) > 3.0 else 0.0
                            if abs(dyaw) > 3.0 and ROT_TO[0]:
                                return done(10)
                            x0, y0 = MV_STATE[0]['start']; mv_tgt, yaw0 = MV_STATE[0]['target'], MV_STATE[0]['yaw']
                            x, y, yaw = pose(); got_m = math.hypot(x - x0, y - y0)
                            dg = LOWOBS.get('detour_goal') or (mv_tgt[0], mv_tgt[1], 0.0)
                            off_t = math.hypot(x - mv_tgt[0], y - mv_tgt[1])
                            RUNLOG.append(dict(move_detour=dict(goal=[round(dg[0], 3), round(dg[1], 3)], goal_off_m=round(dg[2], 3),
                                                                end_off_m=round(off_t, 3), turn_deg=round(got_t, 1),
                                                                yaw_err_deg=round(math.degrees(math.remainder(yaw0 - yaw, 2 * math.pi)), 1))))
                            # FIRSTVIEW-ON-02(B, 10회차 1차: 우회 목표에서 .14 m라 종료 10 → 미션 멈춤): 우회 목표 .08 안 또는
                            # 처음 보기 목표 --move-alt 안(우회 자리 후보와 같은 범위)이고 방향 3° 안이면 통과. 아니면 종료 10(사유를 그대로 적음).
                            off_g = math.hypot(x - dg[0], y - dg[1])
                            pos_ok = off_g <= 0.08 or (a.move_alt > 0 and off_t <= a.move_alt + 0.02)
                            if not pos_ok or abs(math.remainder(yaw0-yaw, 2*math.pi)) > math.radians(3):
                                print(f'이동 끝 자리 어긋남(시간 초과 아님): 우회 목표에서 {off_g:.2f} m·처음 목표에서 {off_t:.2f} m'
                                      f'(허용 .08 또는 {a.move_alt:.2f}), 방향 차 {math.degrees(math.remainder(yaw0 - yaw, 2 * math.pi)):+.1f}°(허용 3°) → 종료 코드 10', flush=True)
                                RUNLOG.append(dict(move_detour_end_fail=dict(off_goal=round(off_g, 3), off_target=round(off_t, 3), move_alt=a.move_alt)))
                                return done(10)
                            print(f'이동 끝: {got_m:.3f} m (우회 — 목표 자리에서 {off_t:.2f} m, 방향 차 '
                                  f'{math.degrees(math.remainder(yaw0 - yaw, 2 * math.pi)):+.1f}°)')
                            return done(0)
                        t0 += mono() - t_b   # 기다린 시간은 시간 초과에서 뺌
                        continue
                if mono() - t0 > abs(a.move) / 0.04 + 3:   # TIMEOUT-RC-01: 시간 초과는 따로 표시
                    mv_to = True
                    RUNLOG.append(dict(move_timeout=dict(cmd_m=a.move, done_m=round(d, 3), s=round(mono() - t0, 1))))
                    break
                if a.move < 0 and rear_gap(abs(a.move) - d) < float('inf'):
                    stop(); print(f'[후진] {d:.2f} m 간 뒤 뒤 {rear_gap(abs(a.move) - d):.2f} m에 물체 → 멈춤'); return done(5)
                send(math.copysign(min(a.vx, 0.6 * (abs(a.move) - d) + 0.02), a.move), 0.0)
            stop(); spin(0.4)
            x, y, _ = pose(); got_m = math.hypot(x - x0, y - y0)
            if mv_to:   # TIMEOUT-RC-01(Lv3 MISSION-RUN-V2 Q4b (c))
                print(f'이동 시간 초과: {got_m:.3f} m (명령 {a.move} m) → 종료 코드 10'); return done(10)
            if mv_cam:
                RUNLOG.append(dict(move_cam_end=dict(frames=LOWOBS['n'] - mv_n0, blocks=LOWOBS['blocks'] - mv_b0, got_m=round(got_m, 3))))
            print(f'이동 끝: {got_m:.3f} m'); return done(0)
        if a.bin:
            af_begin('bin_search')   # V2: 수거함 보기 자세·회전~태그 찾음
            if getattr(a, 'mem', None):
                roam_tag_turn()   # ROAM-SEARCH-01 (a): 기억한 수거함 태그 쪽으로 먼저(힌트만, 찾기는 그대로)
                if SEEN[0] is not None:   # BIN-FACE-01: 기억 태그가 지금 자리에서 안 보일 자리(옆·뒤·멀리)면 돌기 전에 앞면 쪽으로 먼저 감
                    try:
                        seen_mark()
                        bin_tag_go(only_bad=True)
                    except Blocked as e:
                        print(f'[기억] 앞면 쪽으로 먼저 가기 막힘({e}) → 이 자리에서 돌며 찾음', flush=True)
            bres, code = find_bin_with_look()
            if code is not None:
                return done(code)
            if bres is None:
                print('수거함 못 찾음'); return done(3)
            bf = bin_from(bres)
            tids = sorted({t['tag_id'] for f in bres if f.get('ok') for t in f.get('candidates') or [] if t.get('tag_id') is not None})
            want_cat = BIN_TAGS[0]['item_category'].get(a.item)
            match = [BIN_TAGS[0]['tags'].get(t) == want_cat for t in tids]
            print(f'[태그 표] 찾은 수거함 태그 {tids} = {[BIN_TAGS[0]["tags"].get(t) for t in tids]}, 물품 종류 {want_cat} → '
                  f'{"맞음" if match and all(match) else "다름(표 확인 전이라 그대로 진행)" if not BIN_TAGS[0]["confirmed"] else "다름"}'
                  f'{"" if BIN_TAGS[0]["confirmed"] else " — 표는 임의 대응"}', flush=True)
            RUNLOG.append(dict(bin_tag_match=dict(ids=tids, cats=[BIN_TAGS[0]['tags'].get(t) for t in tids], item_cat=want_cat,
                                                  match=bool(match) and all(match), confirmed=BIN_TAGS[0]['confirmed'])))
            if bf is None:
                print('수거함 위치 계산 실패'); return done(3)
            af_end(True)
            here = pose()[:2]
            TRAIL[0] = [here]          # 여기(수거함을 본 자리)부터 지나온 길 기록 → 운반 때 거꾸로 되짚음
            B = dict(front=bf[0], n=bf[1], center=bf[2], sight=here)
            BREF[0] = B       # LO가 고침
            ref_capture(B)    # Lv3 Q4 정렬점 라이다 재고정 기준
            print(f'수거함 중심 odom ({bf[2][0]:.3f},{bf[2][1]:.3f}), 앞 끝 ({bf[0][0]:.3f},{bf[0][1]:.3f}) 기억, 본 자리 ({here[0]:.3f},{here[1]:.3f})', flush=True)
            save_photo('binseen', 'bin', dict(center=[round(v, 3) for v in bf[2]], front=[round(v, 3) for v in bf[0]]))
            af_begin('search')   # V2: 물품 찾기
            ires = search('item') if a.step_search else search_cont('item', avoid=(bf[2], 0.30))
            if ires is None:
                print('물품 못 찾음'); return done(3)
            af_end(True)
            k_rl = len(RUNLOG)
            GRASP_DEEP[0] = 0.0
            rc = pick(ires, bin_front=B)
            n_rt = 0
            empty = lambda k: any(isinstance(r, dict) and r.get('pick_empty') for r in RUNLOG[k:])  # noqa: E731  GRASP-RETRY-01: 이번 집기가 빈손 확실
            while rc == 9 and empty(k_rl) and not a.reset and n_rt < max(0, a.grasp_retry):   # GRASP-RETRY-01
                n_rt += 1
                print(f'[다시 잡기] 들어 올린 뒤 빈손 → 그리퍼를 열고 물품을 다시 찾아 잡기 ({n_rt}/{a.grasp_retry})', flush=True)
                snap_home('다시 잡기 전')   # 그리퍼는 grasp_tail이 잡은 낮은 자세에서 이미 엶(Lv3 조건 4) — 정면 높이에서 열지 않음
                save_photo('regrasp', 'item', dict(n=n_rt))
                af_begin('search')
                ires = regrasp_look(LAST_EMPTY[0])   # REGRASP-LOOK-01: 기억한 자리부터
                if ires is None:
                    ires = search_cont('item', avoid=(BREF[0]['center'], 0.30))
                RUNLOG.append(dict(grasp_retry=dict(n=n_rt, of=a.grasp_retry, found=ires is not None)))
                if ires is None:
                    print('[다시 잡기] 물품을 다시 못 찾음(넘어졌거나 밀렸을 수 있음) → 빈손으로 끝(9)', flush=True)
                    af_end(False); rc = 9; break
                af_end(True)
                k_rl = len(RUNLOG)
                GRASP_DEEP[0] = retry_deep(n_rt)   # GRASP-DEEP-01: 같은 궤적 되풀이 대신 더 깊이
                try:
                    rc = pick(ires, bin_front=BREF[0])
                finally:
                    GRASP_DEEP[0] = 0.0
            return done(rc)
        if not a.step_search:
            snap_home('물품 찾기 전')
            af_begin('search')   # V2: 물품 찾기
            res = search_cont('item')
            if res is None:
                print('못 찾음'); return done(3)
            af_end(True)
            rc = 0
            if a.pick:
                return done(pick(res))
            if a.approach:
                return done(approach(res))
            return done(0)
        steps = max(1, round(360 / a.step_deg))
        snap_home('물품 찾기 전')
        af_begin('search')   # V2: 물품 찾기(단계 회전)
        for rnd in range(a.rounds):
            for k in range(steps):
                roi, why, res = look()
                if roi is not None:
                    print(f'찾음: ROI {roi} ({why}), 회차 {rnd + 1}, 회전 {k * a.step_deg:.0f}°'); rc = 0
                    af_end(True)
                    if a.pick:
                        return done(pick(res))
                    if a.approach:
                        return done(approach(res))
                    return done(0)
                c = (res[-1]['candidates'] + res[-1]['rejected'])[:2] if res else []
                print(f'[{rnd + 1}-{k + 1}/{steps}] 없음: {why} | ' +
                      '; '.join(f"폭{x.get('width')} 거리{x.get('dist')} {x.get('why', '')}" for x in c))
                rotate(a.step_deg)
            if rnd + 1 < a.rounds:
                relocate(a.fwd)   # 12-10 사용자: 막히면 후진·회전 확인, 안 되면 종료 코드 5
                print(f'한 바퀴 없음 → {a.fwd} m 이동')
        print('못 찾음'); return done(3)
    except Abort as e:
        print('정지:', e); rc = 5 if isinstance(e, Blocked) or '회전 안 함' in str(e) else 4; RUNLOG.append(dict(abort=str(e))); return done(rc)
    except SlipStop as e:   # SLIP-GUARD-01(12-11 사용자): 차체·바퀴 문제 의심 → 정지·종료 15
        print('정지:', e); RUNLOG.append(dict(abort=str(e), slip_stop=True)); return done(15)
    except MoveTimeout as e:
        stop(); print(str(e)); return done(10)
    except KeyboardInterrupt:
        for sig in (signal.SIGINT, signal.SIGHUP, signal.SIGTERM):   # 12-10 밤(210516): 두 번째 Ctrl+C가 기록 쓰기·stop()을 끊지 않게
            signal.signal(sig, signal.SIG_IGN)
        print('Ctrl+C·연결 끊김·SIGTERM → 정지(바퀴 stop, 팔은 그 자리)'); RUNLOG.append(dict(interrupted=True)); return done(130)
    finally:
        try:
            stop()
            if True:   # 12-10 Lv3 K2: 빈 RUNLOG(회전 guard 정지 등)도 남김
                rec = dict(t=time.strftime('%Y-%m-%dT%H:%M:%S'), run=RUN_ID[0], argv=sys.argv[1:], exit_code=RCV[0], effort_available=EFFORT_OK[0],
                           console_log=CONSOLE[0], steps=RUNLOG)
                out = os.path.expanduser('~/p3_demo_search/reports'); os.makedirs(out, exist_ok=True)
                fn = os.path.join(out, f'pick_{RUN_ID[0]}.json')
                open(fn, 'w').write(json.dumps(rec, indent=1, ensure_ascii=False))   # 먼저 씀(사진에서 멈춰도 기록은 남음, K2)
                last = next((x for x in reversed(RUNLOG) if isinstance(x, dict) and ('abort' in x or 'interrupted' in x)), None)
                if save_photo('end', 'bin' if a.bin else 'item', dict(exit_code=RCV[0], last=last)):   # 12-10 사용자: 끝난 장면(정지·실패 포함)
                    rec['photos'] = PHOTO_N[0]
                    open(fn, 'w').write(json.dumps(rec, indent=1, ensure_ascii=False))
                print(f'실행 기록 {fn} (팔 전류 {"받음" if EFFORT_OK[0] else "못 받음 → dur ≥3 s 유지"}; 배터리 전압 토픽 없음 → 실행 중 11.5 V 감시 불가)')
                if AF['on']:   # V2: done()을 거치지 않은 예상 밖 오류 — 열린 단계를 닫고 episode.json을 남김
                    try:
                        af_close(RCV[0], '예상 밖 오류로 끝남')
                    except Exception as e:   # noqa: BLE001
                        print(f'[접근 장면] 닫기 실패 {e!r}', flush=True)
                if a.frames_ready and AF['dir']:
                    try:
                        nf, nb, msha = frames_ready(AF['dir'], fn)
                        print(f'[접근 장면] PC로 옮길 준비 READY: {os.path.dirname(os.path.normpath(AF["dir"]))} ({nf}개 {nb / 1e6:.1f} MB, manifest {msha[:12]}) '
                              '→ PC에서 auto_teach_pull.py', flush=True)
                    except Exception as e:   # noqa: BLE001 — 옮길 준비 실패는 자료를 지우지 않음
                        print(f'[접근 장면] READY 쓰기 실패 {e!r} → 자료는 Pi에 그대로', flush=True)
        finally:
            node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
