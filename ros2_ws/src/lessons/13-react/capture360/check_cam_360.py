#!/usr/bin/env python3
"""CAPTURE-360 (12-09): read-only check that the running D435 streams are the fixed team settings.

    python3 check_cam_360.py [--secs 5]      (Pi, after start_capture_360.sh, before orbit_multi_v1.py)

Subscribes only (publishes nothing, writes nothing). Exit 0 = sizes and intrinsics are the fixed settings;
exit 1 = a size / intrinsic is wrong or a stream is missing (do not capture, report); exit 2 = ROS not available.
Rates are printed and judged separately: below RATE_WARN Hz is a warning (the orbit tool saves at 4 Hz), not a stop.

Fixed settings (user 12-09): D435 colour 640x360 @30, depth 424x240 @30 (aligned to colour -> 640x360), Pi camera 400x300 @30.
Intrinsics: factory values read on 12-09 (artifacts/meas_20261209/d435_intrinsics_20261209T155226.txt).
"""
import argparse
import sys
import time

FIXED = {
    'color': dict(topic='/camera/color/camera_info', size=(640, 360), k=(454.388061523438, 454.259918212891, 323.274353027344, 183.854370117188)),
    'depth': dict(topic='/camera/depth/camera_info', size=(424, 240), k=(212.559173583984, 212.559173583984, 212.474578857422, 119.960258483887)),
    'aligned': dict(topic='/camera/aligned_depth_to_color/camera_info', size=(640, 360), k=None),   # = colour K
}
IMAGES = {'color': '/camera/color/image_raw', 'aligned': '/camera/aligned_depth_to_color/image_raw'}
K_TOL_PX = 0.5
RATE_FPS = 30.0
RATE_WARN = 25.0


def judge(infos, rates):
    """infos: name -> (width, height, k9) or None; rates: name -> Hz. -> (ok, lines). Pure, for the tests."""
    lines, ok = [], True
    for name, f in FIXED.items():
        got = infos.get(name)
        if got is None:
            ok = False
            lines.append(f'FAIL {name}: no camera_info on {f["topic"]}')
            continue
        w, h, k = got
        want_k = f['k'] or FIXED['color']['k']
        have_k = (k[0], k[4], k[2], k[5])
        dk = max(abs(a - b) for a, b in zip(have_k, want_k))
        good = (w, h) == f['size'] and dk <= K_TOL_PX
        ok &= good
        lines.append(f'{"ok  " if good else "FAIL"} {name}: {w}x{h} (want {f["size"][0]}x{f["size"][1]}), '
                     f'fx fy cx cy {[round(v, 2) for v in have_k]} max diff {dk:.2f} px (limit {K_TOL_PX})')
    for name, topic in IMAGES.items():
        hz = rates.get(name)
        if hz is None or hz == 0:
            ok = False
            lines.append(f'FAIL {name} image: no frames on {topic}')
        else:
            lines.append(f'{"ok  " if hz >= RATE_WARN else "WARN"} {name} image: {hz:.1f} Hz (set {RATE_FPS:.0f}, warn below {RATE_WARN:.0f})')
    return ok, lines


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--secs', type=float, default=5.0)
    a = ap.parse_args()
    try:
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import CameraInfo, Image
    except ImportError as e:
        print('ROS not available:', e)
        return 2
    rclpy.init()
    node = rclpy.create_node('check_cam_360')
    infos, stamps = {}, {k: [] for k in IMAGES}
    for name, f in FIXED.items():
        node.create_subscription(CameraInfo, f['topic'], lambda m, n=name: infos.__setitem__(n, (m.width, m.height, list(m.k))),
                                 qos_profile_sensor_data)
    for name, topic in IMAGES.items():
        node.create_subscription(Image, topic, lambda m, n=name: stamps[n].append(time.monotonic()), qos_profile_sensor_data)
    t_end = time.monotonic() + a.secs
    while time.monotonic() < t_end:
        rclpy.spin_once(node, timeout_sec=0.05)
    rates = {}
    for n, ts in stamps.items():
        rates[n] = (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 and ts[-1] > ts[0] else 0.0
    node.destroy_node()
    rclpy.shutdown()
    ok, lines = judge(infos, rates)
    print('\n'.join(lines))
    print('RESULT', 'OK — fixed settings' if ok else 'FAIL — do not capture, report')
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
