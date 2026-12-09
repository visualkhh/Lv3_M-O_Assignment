#!/usr/bin/env python3
"""Pi 카메라 범퍼 앞 사각 촬영(12-09 17:25) → 카메라 높이·숙임·렌즈 앞뒤 위치 역산 (PC만, 로봇 명령 0).

입력: artifacts/picam_blind_2612091725/tape_C.jpg (1640×1232 전체 화각, 줄자 0점 = 범퍼 맨 앞, 가운데 선).
보정: artifacts/picam_fov_v1/fov_result_2612091212.json (fx 1297.5, 왜곡 포함) → cv2.undistort 후 핀홀 좌표.
눈금 행: 왜곡 제거 영상에서 사람이 읽은 값(빨간 10 cm 표시 + 사이 검은 1 cm 숫자, 숫자 칸 가운데).
  10 cm 표시는 화면 아래 끝에 잘려 빼고, 11~20, 30~60 cm 14점을 쓴다. 빨간 20·30은 자동 검출(886.0·774.6)과 1 px 안.
모형: 바닥점 깊이각 = atan(h / (t + s)), 행 = cy + f·tan(깊이각 − 숙임). 미지수 h(렌즈 높이), 숙임(아래 +), s(렌즈→줄자 0 수평 거리).
줄자 폭이 행에 따라 선형으로 줄어드는 영(지평선 행)과 따로 비교한다.
사용: python3 picam_blind_fit.py [out.json]
"""
import json, sys, hashlib
from pathlib import Path
import numpy as np
import cv2
from scipy.optimize import least_squares

REPO = Path(__file__).resolve().parents[2]
CAL = REPO / 'artifacts/picam_fov_v1/fov_result_2612091212.json'
IMG = REPO / 'artifacts/picam_blind_2612091725/tape_C.jpg'
# (줄자 값 m, 왜곡 제거 행 px) — 12-09 사람이 읽음(±3 px)
PTS = [(.11, 1163), (.12, 1110), (.13, 1067), (.14, 1030), (.15, 997), (.16, 967), (.17, 945), (.18, 925), (.19, 903), (.20, 885),
       (.30, 773), (.40, 717), (.50, 681), (.60, 657)]


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def main():
    d = json.loads(CAL.read_text())
    K = np.array([[d['fx'], 0, d['cx']], [0, d['fy'], d['cy']], [0, 0, 1]]); D = np.array(d['dist'])
    f, cy = d['fy'], d['cy']
    t = np.array([p[0] for p in PTS]); v = np.array([p[1] for p in PTS], float)

    def model(p, tt):
        h, phi, s = p
        return cy + f * np.tan(np.arctan2(h, tt + s) - phi)
    r = least_squares(lambda p: model(p, t) - v, [.06, np.radians(3), 0.])
    h, phi, s = r.x
    cov = np.linalg.inv(r.jac.T @ r.jac) * np.sum(r.fun ** 2) / (len(v) - 3)
    sd = np.sqrt(np.diag(cov))
    # 줄자 폭 → 지평선(독립 확인)
    u = cv2.undistort(cv2.imread(str(IMG)), K, D)
    hsv = cv2.cvtColor(u, cv2.COLOR_BGR2HSV).astype(int)
    ws = []
    for y in range(640, 1190, 5):
        white = (hsv[y, 560:1100, 2] > 175) & (hsv[y, 560:1100, 1] < 60)
        xs = np.where(white)[0]
        if len(xs) < 3:
            continue
        runs = np.split(xs, np.where(np.diff(xs) > 3)[0] + 1); rr = max(runs, key=len)
        ws.append((y, rr[-1] - rr[0] + 1, 560 + (rr[0] + rr[-1]) / 2))
    W = np.array(ws, float)
    keep = np.abs(W[:, 1] - np.polyval(np.polyfit(W[:, 0], W[:, 1], 1), W[:, 0])) < 8      # 빨간 표시 행 제외
    a, b = np.polyfit(W[keep, 0], W[keep, 1], 1)
    v_h_width = -b / a
    ax, bx = np.polyfit(W[keep, 0], W[keep, 2], 1)
    # 화면 아래 끝(가운데) → 바닥
    pu = cv2.undistortPoints(np.array([[[d['cx'], 1231.5]]]), K, D, P=K)[0, 0]
    dep = np.arctan((pu[1] - cy) / f) + phi

    def first_seen(H):        # 윗면 높이 H 물체가 화면 아래 끝에 걸리는 줄자 값
        return (h - H) / np.tan(dep) - s if H < h else 0.0
    res = dict(schema='picam_blind_fit_v1', execution_allowed=False, image=str(IMG.relative_to(REPO)), image_sha256=sha(IMG),
               calib_sha256=sha(CAL), source_sha256=sha(__file__), points=PTS,
               lens_height_m=round(h, 4), lens_height_sd_m=round(sd[0], 4),
               pitch_down_deg=round(np.degrees(phi), 2), pitch_down_sd_deg=round(np.degrees(sd[1]), 2),
               lens_to_tape0_m=round(s, 4), lens_to_tape0_sd_m=round(sd[2], 4), rms_px=round(float(np.sqrt(np.mean(r.fun ** 2))), 2),
               residuals_px=[round(x, 1) for x in r.fun],
               horizon_row_fit=round(cy - f * np.tan(phi), 1), horizon_row_from_tape_width=round(v_h_width, 1),
               tape_width_m_implied=round(a * h / np.cos(phi), 4),
               tape_vanish_x=round(ax * v_h_width + bx, 1), cx=d['cx'], yaw_deg_approx=round(np.degrees(np.arctan((ax * v_h_width + bx - d['cx']) / f)), 2),
               floor_blind_tape_m=round(h / np.tan(dep) - s, 4),
               first_seen_tape_m={str(H): round(first_seen(H), 4) for H in (0., .010, .030, .035, .037, .0525)},
               urdf20261209=dict(lens_height_m=.067, pitch_down_deg=-5.66, lens_x_base=.0738),
               limitations=['carpet floor; tape on carpet surface (same plane as cube)', 'label rows read by eye on undistorted image (±3 px)',
                            'tape line aligned to robot centre by eye (yaw/lateral ±1°/±5 mm)', 'roll not measured (single line)',
                            'number-centre vs tick offset ~+4 mm absorbed in s'])
    out = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO / 'artifacts/picam_blind_2612091725/fit_v1.json'
    out.write_text(json.dumps(res, indent=1, ensure_ascii=False))
    for k in ('lens_height_m', 'lens_height_sd_m', 'pitch_down_deg', 'pitch_down_sd_deg', 'lens_to_tape0_m', 'rms_px', 'horizon_row_fit',
              'horizon_row_from_tape_width', 'tape_width_m_implied', 'yaw_deg_approx', 'floor_blind_tape_m', 'first_seen_tape_m'):
        print(k, res[k])
    print('out', out, sha(out))


if __name__ == '__main__':
    main()
