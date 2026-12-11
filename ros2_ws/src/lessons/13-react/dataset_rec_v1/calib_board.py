#!/usr/bin/env python3
"""DATASET-REC-01 R2 (12-10): checkerboard calibration -> ROS camera_info yaml (comparison value; driver camera_info is main, Q4).

    board : python3 calib_board.py board [--out board_9x6_25mm_A4.png]          # print at 100 % on A4 landscape
    snap  : python3 calib_board.py snap --topic /camera/color/image_raw/compressed --out DIR [--n 25]
            subscribe only; saves a frame when the board is found, still (< 2 px over 2 frames) and a new pose
    calib : python3 calib_board.py calib DIR --camera d435_color|picam --out calib.yaml [--convert-from-480]
            [--driver-info info.json]

Gate (Lv3 Q3): >= 15 sharp images (cv2.estimateChessboardSharpness <= 3 px), corners in >= 7 of 9 cells, rms <= 0.5 px.
Failing the gate writes <out>.REFUSED.json and no yaml. Board spec (inner corners, square mm) goes into the yaml.
--convert-from-480: the pictures are 640x480; the 640x360 yaml is the vertical crop (fx, fy, cx same, cy - 60) and the
percent differences against the driver 640x360 camera_info are written (Q4 camera_scale record).
picam: 400x300 direct calibration, compared with the user's 12-09 prior fx 316.5.
"""
import argparse
import glob
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import spec  # noqa: E402


def parse_inner(s):
    a, b = s.lower().split('x')
    return int(a), int(b)


def detect(gray, inner):
    import cv2
    ok, c = cv2.findChessboardCornersSB(gray, inner, cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_EXHAUSTIVE | cv2.CALIB_CB_ACCURACY)
    if not ok:
        return False, None, None
    try:
        sharp = float(cv2.estimateChessboardSharpness(gray, inner, c)[0][0])
    except Exception:  # noqa: BLE001
        sharp = None
    return True, c, sharp


def obj_points(inner, square_m):
    p = np.zeros((inner[0] * inner[1], 3), np.float32)
    p[:, :2] = np.mgrid[0:inner[0], 0:inner[1]].T.reshape(-1, 2) * square_m
    return p


def calibrate_images(items, size, inner, square_m):
    """items: [(name, gray)]. -> result dict (no gate) ."""
    import cv2
    objp, imgp, used, dropped = [], [], [], []
    for name, g in items:
        ok, c, sharp = detect(g, inner)
        if not ok:
            dropped.append((name, 'board not found'))
            continue
        if sharp is None or sharp > spec.SHARPNESS_MAX_PX:
            dropped.append((name, f'blurred (sharpness {sharp})'))
            continue
        objp.append(obj_points(inner, square_m))
        imgp.append(c)
        used.append(name)
    res = dict(image_size=list(size), n_total=len(items), n_used=len(used), used=used, dropped=dropped,
               board=dict(inner_corners=list(inner), square_mm=square_m * 1000))
    res['cells'] = spec.coverage_cells([c.reshape(-1, 2) for c in imgp], size)
    if len(used) < 4:
        res['rms_px'] = None
        return res
    rms, K, D, rv, tv = cv2.calibrateCamera(objp, imgp, tuple(size), None, None)
    res.update(rms_px=float(rms), K=K.tolist(), D=D.ravel().tolist(), fx=float(K[0, 0]), fy=float(K[1, 1]), cx=float(K[0, 2]),
               cy=float(K[1, 2]))
    return res


def camera_info_yaml(name, size, K, D, extra):
    fx, fy, cx, cy = K
    d = list(D) + [0.0] * (5 - len(D)) if len(D) < 5 else list(D[:5])
    y = dict(image_width=int(size[0]), image_height=int(size[1]), camera_name=name,
             camera_matrix=dict(rows=3, cols=3, data=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]),
             distortion_model='plumb_bob', distortion_coefficients=dict(rows=1, cols=5, data=d),
             rectification_matrix=dict(rows=3, cols=3, data=[1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]),
             projection_matrix=dict(rows=3, cols=4, data=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]))
    y.update(extra)
    return y


def cmd_calib(a):
    import cv2
    import yaml
    inner = parse_inner(a.inner)
    files = sorted(glob.glob(os.path.join(a.folder, '*.jpg')) + glob.glob(os.path.join(a.folder, '*.png')))
    items, size = [], None
    for f in files:
        g = cv2.imread(f, cv2.IMREAD_GRAYSCALE)
        if g is None:
            continue
        s = (g.shape[1], g.shape[0])
        if size is None:
            size = s
        if s != size:
            print(f'FAIL {f}: size {s} differs from {size}')
            return 1
        items.append((os.path.basename(f), g))
    if not items:
        print('FAIL no images')
        return 1
    res = calibrate_images(items, size, inner, a.square_mm / 1000.0)
    ok, lines = spec.judge_calib(res['n_used'], res.get('rms_px'), res['cells'])
    want = dict(d435_color=((640, 480) if a.convert_from_480 else (640, 360)), picam=(400, 300))[a.camera]
    if tuple(size) != want:
        ok = False
        lines.append(f'FAIL image size {size} (want {want} for {a.camera}{" with --convert-from-480" if a.convert_from_480 else ""})')
    res['folder'] = os.path.abspath(a.folder)
    res['files_sha256'] = {os.path.basename(f): spec.sha256_file(f) for f in files}
    print('\n'.join(lines))
    out = a.out
    if not ok:
        with open(out + '.REFUSED.json', 'w') as f:
            f.write(spec.dumps(dict(lines=lines, result=res)))
        print(f'REFUSED — no yaml. {out}.REFUSED.json')
        return 1
    K = (res['fx'], res['fy'], res['cx'], res['cy'])
    out_size = tuple(size)
    converted = None
    if a.convert_from_480:
        c = spec.crop_480_to_360(K)
        converted = dict(method='vertical crop 640x480 -> 640x360 (cy - 60)', from_K=dict(fx=K[0], fy=K[1], cx=K[2], cy=K[3]))
        K = (c['fx'], c['fy'], c['cx'], c['cy'])
        out_size = (640, 360)
    extra = dict(x_board=res['board'], x_rms_px=res['rms_px'], x_n_used=res['n_used'], x_cells_of_9=res['cells'],
                 x_tool_sha256=spec.sha256_file(os.path.abspath(__file__)), x_created=time.strftime('%Y-%m-%dT%H:%M:%S'),
                 x_converted=converted, x_note='board calibration = comparison value; driver camera_info is the main value (Lv3 Q4)')
    comp = {}
    if a.driver_info:
        with open(a.driver_info) as f:
            di = json.load(f)
        k = di['k']
        drv = dict(fx=k[0], fy=k[4], cx=k[2], cy=k[5])
        comp['driver_640x360'] = drv
        comp['diff_pct'] = {n: spec.pct_diff(v, drv[n]) for n, v in zip(('fx', 'fy', 'cx', 'cy'), K)}
    if a.camera == 'picam':
        comp['prior_fx_316.5_diff_pct'] = spec.pct_diff(K[0], spec.PICAM_FX_PRIOR)
    extra['x_compare'] = comp or None
    y = camera_info_yaml(a.camera, out_size, K, res['D'], extra)
    with open(out, 'w') as f:
        yaml.safe_dump(y, f, allow_unicode=True, sort_keys=False)
    print(f'OK {out} sha {spec.sha256_file(out)[:12]} fx {K[0]:.2f} fy {K[1]:.2f} cx {K[2]:.2f} cy {K[3]:.2f} rms {res["rms_px"]:.3f}')
    if comp:
        print('compare', json.dumps(comp, default=float))
    return 0


def cmd_board(a):
    import cv2
    inner = parse_inner(a.inner)
    dpi = 300
    pxmm = dpi / 25.4
    sq = int(round(a.square_mm * pxmm))
    W, H = int(round(297 * pxmm)), int(round(210 * pxmm))
    img = np.full((H, W), 255, np.uint8)
    cols, rows = inner[0] + 1, inner[1] + 1
    x0, y0 = (W - cols * sq) // 2, (H - rows * sq) // 2
    for r in range(rows):
        for c in range(cols):
            if (r + c) % 2 == 0:
                img[y0 + r * sq:y0 + (r + 1) * sq, x0 + c * sq:x0 + (c + 1) * sq] = 0
    cv2.putText(img, f'inner {inner[0]}x{inner[1]}  square {a.square_mm:g} mm  print 100% A4 landscape  check 1 square = {a.square_mm:g} mm',
                (x0, H - 40), cv2.FONT_HERSHEY_SIMPLEX, 1.2, 0, 2)
    cv2.imwrite(a.out, img)
    print(a.out, f'{W}x{H} px at {dpi} dpi')
    return 0


def cmd_snap(a):
    import cv2
    from ros_io import Probe, decode_to_gray
    from sensor_msgs.msg import CompressedImage
    from rclpy.qos import qos_profile_sensor_data
    inner = parse_inner(a.inner)
    os.makedirs(a.out, exist_ok=True)
    pr = Probe('dataset_rec_calib_snap')
    latest = []
    pr.node.create_subscription(CompressedImage, a.topic, lambda m: latest.append(m), qos_profile_sensor_data)
    saved, prev, keys = len(glob.glob(os.path.join(a.out, '*.jpg'))), None, []
    cells = set()
    t_end = time.monotonic() + a.max_secs
    try:
        while saved < a.n and time.monotonic() < t_end:
            pr.spin_for(0.1)
            if not latest:
                continue
            m = latest[-1]
            latest.clear()
            g = decode_to_gray(m)
            ok, c, sharp = detect(g, inner)
            if not ok:
                prev = None
                continue
            c2 = c.reshape(-1, 2)
            still = prev is not None and np.abs(c2 - prev).max() < 2.0
            prev = c2
            key = np.r_[c2.mean(0), c2.max(0) - c2.min(0)]
            new = all(np.abs(key - k).max() > 40 for k in keys)
            if still and new and sharp is not None and sharp <= spec.SHARPNESS_MAX_PX:
                f = os.path.join(a.out, f'{saved:02d}.jpg')
                with open(f, 'wb') as fh:
                    fh.write(bytes(m.data))
                saved += 1
                keys.append(key)
                for x, y in c2:
                    cells.add((min(2, int(3 * y / g.shape[0])), min(2, int(3 * x / g.shape[1]))))
                print(f'saved {f}  ({saved}/{a.n}, cells {len(cells)}/9, sharpness {sharp:.2f})', flush=True)
    except KeyboardInterrupt:
        pass
    pr.close()
    print(f'done: {saved} images in {a.out}')
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd', required=True)
    b = sub.add_parser('board')
    b.add_argument('--inner', default='9x6')
    b.add_argument('--square-mm', type=float, default=25.0)
    b.add_argument('--out', default='board_9x6_25mm_A4.png')
    s = sub.add_parser('snap')
    s.add_argument('--topic', required=True)
    s.add_argument('--out', required=True)
    s.add_argument('--inner', default='9x6')
    s.add_argument('--n', type=int, default=25)
    s.add_argument('--max-secs', type=float, default=600)
    c = sub.add_parser('calib')
    c.add_argument('folder')
    c.add_argument('--camera', required=True, choices=('d435_color', 'picam'))
    c.add_argument('--out', required=True)
    c.add_argument('--inner', default='9x6')
    c.add_argument('--square-mm', type=float, default=25.0)
    c.add_argument('--convert-from-480', action='store_true')
    c.add_argument('--driver-info', help='json with key k (9 numbers) from the 640x360 driver camera_info')
    a = ap.parse_args(argv)
    return dict(board=cmd_board, snap=cmd_snap, calib=cmd_calib)[a.cmd](a)


if __name__ == '__main__':
    sys.exit(main())
