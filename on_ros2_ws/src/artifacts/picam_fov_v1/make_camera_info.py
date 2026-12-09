#!/usr/bin/env python3
"""fov_result.json(1640×1232 전체 화각 모드 보정) → ROS camera_info YAML(camera_calibration_parsers 형식).
같은 화각 모드에서 줄인 해상도는 K만 비례로 줄이고 왜곡 계수는 그대로(정규화 좌표 기준이라 해상도와 무관).
P는 rpicam 출력(왜곡 보정 안 된 원본)에 맞춰 K와 같게 둔다(image_proc rectify 시 OpenCV 기본 동작과 같음).
사용: python3 make_camera_info.py <fov_result.json> <출력 폴더> [WxH ...]   기본: 1640x1232 400x300
"""
import json, sys, os
src, out = sys.argv[1], sys.argv[2]; sizes = sys.argv[3:] or ['1640x1232', '400x300']
r = json.load(open(src)); W0, H0 = r['image_size']; os.makedirs(out, exist_ok=True)
for wh in sizes:
    W, H = map(int, wh.split('x'))
    if abs((W / H) / (W0 / H0) - 1) > .01: sys.exit(f'{wh}: 화면비가 {W0}x{H0}와 1 % 넘게 다름(다른 화각 모드면 다시 보정)')
    # libcamera ISP는 출력 화면비에 맞춰 가운데를 살짝 잘라(ScalerCrop) 같은 배율로 줄인다고 가정
    # 예: 400x300(4:3) ← 1640x1232에서 1640x1230(위아래 1줄씩)을 잘라 400/1640배
    if W / H > W0 / H0: Wc, Hc = W0, W0 * H / W
    else: Wc, Hc = H0 * W / H, H0
    ox, oy = (W0 - Wc) / 2, (H0 - Hc) / 2; s = W / Wc
    # 화소 중심 규약(OpenCV: 화소 0의 중심 = 0.0)으로 축소: c' = (c − o + .5)·s − .5
    fx, fy = r['fx'] * s, r['fy'] * s; cx, cy = (r['cx'] - ox + .5) * s - .5, (r['cy'] - oy + .5) * s - .5
    K = [fx, 0, cx, 0, fy, cy, 0, 0, 1]; P = [fx, 0, cx, 0, 0, fy, cy, 0, 0, 0, 1, 0]
    f = lambda v: ', '.join(f'{x:.6f}' for x in v)
    txt = f"""# Pi 카메라(IMX219 V2) 실측 보정 — rpicam --mode 1640:1232(전체 화각) 기준, {W}x{H}로 환산(가운데 {Wc:.0f}x{Hc:.0f} 잘라 {s:.5f}배 가정)
# 출처: {os.path.relpath(src, out)} (모니터 체커보드 {r['n_used']}장, 재투영 {r['rms_px']:.3f} px @1640x1232)
# 가로 화각(핀홀) {r['hfov_pinhole_deg']:.2f} deg, 세로 {r['vfov_pinhole_deg']:.2f} deg (팀 상수 62.2 deg와 별개)
# 영상 방향: 센서 flip(udev, DT rotation 180) 적용 뒤의 바로 선 영상 기준
image_width: {W}
image_height: {H}
camera_name: pi_camera
camera_matrix:
  rows: 3
  cols: 3
  data: [{f(K)}]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [{f(r['dist'])}]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.000000, 0.000000, 0.000000, 0.000000, 1.000000, 0.000000, 0.000000, 0.000000, 1.000000]
projection_matrix:
  rows: 3
  cols: 4
  data: [{f(P)}]
"""
    p = os.path.join(out, f'pi_camera_{W}x{H}.yaml'); open(p, 'w').write(txt); print(p, f'fx {fx:.2f} cx {cx:.2f} cy {cy:.2f}')
