"""ORI-GEOM-01(12-13 7회차 사용자 "앞에 뭐가 보여 → 세운 페트병이래, 페트는 맞지만 누워 있었어"): 정면 자세 카메라 기하로 YOLO 상자의 세움/누움.
원인: 지금 판정은 상자 세로/가로 비율만 봄 → 카메라 쪽을 향해 누운 병(긴 축이 시선 방향)은 화면에서 길게 서 보여 '세움'(7회차 비율 2.24).
방법: 상자 아래 끝 = 바닥에 닿은 가장 가까운 점(바닥 평면과 광선 교점, 거리 d). 그 자리에
  세움이면 꼭대기 = (d + 지름 쪽 깊이, 높이 H_standing) → 예상 위 끝 행 v_s
  누움이면 꼭대기 높이 ≤ 누운 높이 H_lying, 먼 끝 ≤ d + 길이 L → 위 끝 행은 v_l(가장 높게 보이는 경우: 긴 축이 시선 방향) 이하
관측 위 끝 행 v_t가 v_s에 가까우면(v_t ≤ (v_s + v_l)/2) 세움, 아니면 누움. 위 끝·아래 끝이 화면 끝이면 모름.
카메라: bag 12-13 7회차 정면 자세 tf(base←camera_color_optical_frame) + search_spin cam_fix 4.35°(실물 바닥 맞춤), 컬러 640×360 공장 K."""
import math
import numpy as np

K = dict(fx=454.388, fy=454.260, cx=323.274, cy=183.854)          # D435 컬러 640×360 공장값(artifacts/meas_20261209 d435_intrinsics)
T_CAM = np.array([0.043, 0.033, 0.271])                             # base_footprint 기준 카메라 광학 원점(정면 자세, bag tf)
R_CAM = np.array([[0.0023, -0.5728, 0.8197], [-1.0, 0.0028, 0.0048], [-0.005, -0.8197, -0.5727]])   # base ← 광학 축
FIX_DEG = 4.35                                                      # search_spin CAM_PITCH_FIX_DEG(모형 카메라가 실제보다 아래로)
_c, _s = math.cos(math.radians(FIX_DEG)), math.sin(math.radians(FIX_DEG))
R = R_CAM @ np.array([[1, 0, 0], [0, _c, -_s], [0, _s, _c]])
# 물품 치수(m): 세움 높이·세움 깊이(지름/두께), 누움 높이·누움 길이 — TRACK_ITEMS_MEASURED·search_spin ITEM_TOP 값
DIM = {'coke250': dict(Hs=0.133, Ds=0.0525, Hl=0.0525, Ll=0.133),
       'pokeball_soda220_label': dict(Hs=0.170, Ds=0.0528, Hl=0.0528, Ll=0.170),
       'pokeball_soda220_nolabel': dict(Hs=0.170, Ds=0.0528, Hl=0.0528, Ll=0.170),
       'chocoemong190_choco': dict(Hs=0.118, Ds=0.037, Hl=0.050, Ll=0.118),
       'chocoemong190_matcha': dict(Hs=0.118, Ds=0.037, Hl=0.050, Ll=0.118)}
EDGE = 4
BOTTOM_EDGE = 12   # 아래 끝이 화면 바닥에서 이 안이면 바닥 닿은 점을 못 믿음 → 모름. Claude 제안값, 12-13 사진 평가 뒤 정함(185249 세운 팩: 실제로 화면 아래로 잘렸는데
                   # YOLO 상자 아래 끝 350 px → 누움 오판). 7회차 누운 페트 005·006은 아래 끝 346 px(여유 14 px)라 그대로 판정.


def ray(u, v):
    d = R @ np.array([(u - K['cx']) / K['fx'], (v - K['cy']) / K['fy'], 1.0])
    return d / np.linalg.norm(d)


def proj(p):
    q = R.T @ (np.asarray(p, float) - T_CAM)
    return K['cx'] + K['fx'] * q[0] / q[2], K['cy'] + K['fy'] * q[1] / q[2]


def orientation(item, box, w=640, h=360):
    """→ ('standing'|'lying'|None, 기록 dict). box = [x, y, w, h](px)."""
    dm = DIM.get(item)
    if dm is None or not box or box[2] <= 0:
        return None, dict(why='치수 없음')
    x, y, bw, bh = box
    if y <= EDGE or y + bh >= h - BOTTOM_EDGE:
        return None, dict(why='위·아래 끝이 화면 끝(잘림)')
    u = x + bw / 2
    r = ray(u, y + bh)
    if r[2] >= -1e-6:
        return None, dict(why='아래 끝이 수평선 위')
    P = T_CAM + r * (-T_CAM[2] / r[2])                              # 아래 끝 = 바닥 위 가장 가까운 점
    hd = np.array([P[0] - T_CAM[0], P[1] - T_CAM[1]]); hd /= np.linalg.norm(hd)
    vs = proj([P[0] + hd[0] * dm['Ds'], P[1] + hd[1] * dm['Ds'], dm['Hs']])[1]     # 세움 꼭대기 먼 가장자리
    vl = proj([P[0] + hd[0] * dm['Ll'], P[1] + hd[1] * dm['Ll'], dm['Hl']])[1]     # 누움(긴 축 시선 방향) — 누움이 가장 높게 보이는 경우
    mid = (vs + vl) / 2
    rec = dict(d=round(float(np.hypot(P[0], P[1])), 3), v_top=round(y, 1), v_stand=round(vs, 1), v_lying_max=round(vl, 1), mid=round(mid, 1))
    return ('standing' if y <= mid else 'lying'), rec
