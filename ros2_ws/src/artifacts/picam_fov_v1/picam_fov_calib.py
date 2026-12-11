#!/usr/bin/env python3
"""Pi 카메라(IMX219) 화각 측정: 모니터에 띄운 체커보드 사진 여러 장으로 OpenCV 내부 보정.
fx는 체커보드 칸 크기와 무관하므로 모니터 칸 크기를 몰라도 화각은 나온다(--square_mm는 기록용).
사용:
  board  : python3 picam_fov_calib.py board  [--out checkerboard.png]           # 모니터용 그림
  calib  : python3 picam_fov_calib.py calib  <사진 폴더> [--out result.json]
  selftest: python3 picam_fov_calib.py selftest                                  # 알려진 fx로 만든 가짜 사진 검산
"""
import argparse, glob, json, math, os, sys
import numpy as np, cv2

COLS, ROWS = 11, 7            # 칸 수 → 안쪽 모서리 10×6
INNER = (COLS - 1, ROWS - 1)
SQ_PX = 110                   # 1920×1080 화면에서 칸 한 변(px). 둘레 흰 여백을 넉넉히(검출에 필요)

def make_board(w=1920, h=1080):
    img = np.full((h, w), 255, np.uint8)
    x0, y0 = (w - COLS * SQ_PX) // 2, (h - ROWS * SQ_PX) // 2
    for r in range(ROWS):
        for c in range(COLS):
            if (r + c) % 2 == 0:
                img[y0 + r*SQ_PX:y0 + (r+1)*SQ_PX, x0 + c*SQ_PX:x0 + (c+1)*SQ_PX] = 0
    return img

def obj_points(sq=1.0):
    p = np.zeros((INNER[0]*INNER[1], 3), np.float32)
    p[:, :2] = np.mgrid[0:INNER[0], 0:INNER[1]].T.reshape(-1, 2) * sq
    return p

def detect(gray):
    ok, c = cv2.findChessboardCornersSB(gray, INNER, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE)
    if not ok:
        ok, c = cv2.findChessboardCorners(gray, INNER, cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if ok:
            c = cv2.cornerSubPix(gray, c, (5, 5), (-1, -1), (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 50, 1e-3))
    return ok, c

def calibrate(images, size, square_mm=None):
    objp, imgp, used, coverage = [], [], [], np.zeros((4, 4), int)
    for name, gray in images:
        ok, c = detect(gray)
        if not ok:
            print(f'  못 찾음: {name}'); continue
        objp.append(obj_points(square_mm or 1.0)); imgp.append(c); used.append(name)
        for x, y in c.reshape(-1, 2):
            coverage[min(3, int(4*y/size[1])), min(3, int(4*x/size[0]))] += 1
    if len(used) < 8:
        sys.exit(f'검출 {len(used)}장 < 8장: 더 찍어 주세요')
    rms, K, D, rv, tv = cv2.calibrateCamera(objp, imgp, size, None, None)
    per = []
    for o, i, r, t in zip(objp, imgp, rv, tv):
        pr, _ = cv2.projectPoints(o, r, t, K, D); per.append(float(np.sqrt(np.mean(np.sum((pr - i)**2, axis=2)))))
    W, H = size; fx, fy, cx, cy = K[0, 0], K[1, 1], K[0, 2], K[1, 2]
    hfov = 2*math.degrees(math.atan(W/(2*fx))); vfov = 2*math.degrees(math.atan(H/(2*fy)))
    # 왜곡까지 넣은 실제 가장자리 화각(좌우 끝 화소를 왜곡 보정한 뒤 각도)
    edge = cv2.undistortPoints(np.array([[[0, cy]], [[W-1, cy]], [[cx, 0]], [[cx, H-1]]], np.float32), K, D).reshape(-1, 2)
    hfov_d = math.degrees(math.atan(-edge[0, 0]) + math.atan(edge[1, 0]))
    vfov_d = math.degrees(math.atan(-edge[2, 1]) + math.atan(edge[3, 1]))
    return dict(image_size=[W, H], n_used=len(used), n_total=len(images), used=used,
                rms_px=float(rms), per_image_rms_px=dict(zip(used, per)),
                fx=float(fx), fy=float(fy), cx=float(cx), cy=float(cy), dist=D.ravel().tolist(),
                hfov_pinhole_deg=hfov, vfov_pinhole_deg=vfov, hfov_with_dist_deg=hfov_d, vfov_with_dist_deg=vfov_d,
                team_hfov_deg=62.2, diff_vs_team_deg=hfov - 62.2,
                scaled_400x300=dict(fx=fx*400/W, fy=fy*300/H, cx=cx*400/W, cy=cy*300/H),
                corner_coverage_4x4=coverage.tolist(), square_mm=square_mm)

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('cmd', choices=['board', 'calib', 'selftest'])
    ap.add_argument('folder', nargs='?'); ap.add_argument('--out'); ap.add_argument('--square_mm', type=float)
    a = ap.parse_args()
    if a.cmd == 'board':
        out = a.out or 'checkerboard_11x7_1920x1080_v2.png'; cv2.imwrite(out, make_board()); print(out); return
    if a.cmd == 'selftest':
        W, H, fx_true = 1640, 1232, 1640/(2*math.tan(math.radians(62.2/2)))
        K = np.array([[fx_true, 0, W/2+7], [0, fx_true*1.002, H/2-5], [0, 0, 1]]); D = np.array([0.15, -0.3, 0, 0, 0.1])
        rng = np.random.default_rng(0); board = make_board(); imgs = []
        bh, bw = board.shape; sq = SQ_PX
        for i in range(15):
            rv = rng.normal(0, 0.35, 3); tv = np.array([rng.uniform(-.25, .25), rng.uniform(-.15, .15), rng.uniform(.9, 1.3)])
            # 화면 평면(그림 px → m, 칸 1 = .03 m)을 사진으로 투영
            s = .03/sq; grid = np.mgrid[0:bh:4, 0:bw:4].reshape(2, -1).T[:, ::-1].astype(np.float32)
            pts3 = np.c_[(grid - [bw/2, bh/2])*s, np.zeros(len(grid))].astype(np.float32)
            pr, _ = cv2.projectPoints(pts3, rv, tv, K, D); pr = pr.reshape(-1, 2)
            img = np.full((H, W), 128, np.uint8); m = (pr[:, 0] >= 0) & (pr[:, 0] < W) & (pr[:, 1] >= 0) & (pr[:, 1] < H)
            for r in (0, 1):
                for dx in (0, 1):
                    img[np.clip(pr[m, 1].astype(int)+r, 0, H-1), np.clip(pr[m, 0].astype(int)+dx, 0, W-1)] = board[grid[m, 1].astype(int), grid[m, 0].astype(int)]
            img = cv2.medianBlur(img, 3); imgs.append((f'syn{i}', img))
        res = calibrate(imgs, (W, H))
        print(json.dumps({k: res[k] for k in ['n_used', 'rms_px', 'fx', 'hfov_pinhole_deg', 'hfov_with_dist_deg']}, ensure_ascii=False))
        err = abs(res['hfov_pinhole_deg'] - 62.2); print(f'참값 62.2°, 오차 {err:.3f}°', '통과' if err < 0.3 else '실패')
        sys.exit(0 if err < 0.3 else 1)
    if not os.path.isdir(a.folder) and os.path.isdir(os.path.join(os.path.dirname(os.path.abspath(__file__)), a.folder)):
        a.folder = os.path.join(os.path.dirname(os.path.abspath(__file__)), a.folder)   # 도구 폴더 안의 shots_* 이름만 줘도 됨
    files = sorted(glob.glob(os.path.join(a.folder, '*.jpg')) + glob.glob(os.path.join(a.folder, '*.png')))
    if not files: sys.exit(f'사진 없음: {os.path.abspath(a.folder)}')
    imgs = [(os.path.basename(f), cv2.imread(f, cv2.IMREAD_GRAYSCALE)) for f in files]
    sizes = {g.shape[::-1] for _, g in imgs}
    if len(sizes) != 1: sys.exit(f'사진 크기가 섞임: {sizes}')
    res = calibrate(imgs, sizes.pop(), a.square_mm)
    out = a.out or os.path.join(a.folder, 'fov_result.json'); json.dump(res, open(out, 'w'), indent=1, ensure_ascii=False)
    print(f"검출 {res['n_used']}/{res['n_total']}장, 재투영 {res['rms_px']:.2f} px")
    print(f"fx {res['fx']:.1f} fy {res['fy']:.1f} → 가로 화각 {res['hfov_pinhole_deg']:.2f}° (왜곡 포함 {res['hfov_with_dist_deg']:.2f}°), 세로 {res['vfov_pinhole_deg']:.2f}°, 팀값 62.2°와 차 {res['diff_vs_team_deg']:+.2f}°")
    print('모서리 분포(4×4, 0이 있으면 그 구역을 더 찍기):'); [print('  ', row) for row in res['corner_coverage_4x4']]
    print(out)

if __name__ == '__main__':
    main()
