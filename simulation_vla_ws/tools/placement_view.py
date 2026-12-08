#!/usr/bin/env python3
"""Live wrist D435 view with the teacher's ready-pose frame from simulation blended on top, to place the robot
beside a real item the way the student was trained (item straight ahead, between the open fingers).

Run it while the arm holds the ready pose (learning/ros_student.py ... --execute --duration 0.1), then move the
robot or the item until the real item covers the simulated one.

  python3 tools/placement_view.py --item paper_pack --pose lying

The simulated camera is wider (fx 457.6 px) than the real 640x480 colour stream, so the reference is cropped
around its centre by fx_real / 457.6 (fx_real from camera_info) before blending.
The camera jpeg_quality is set to 60 at start (it resets to 95 on every robot launch).
Keys: b blend on/off, +/- reference opacity, s save a snapshot, q quit.
"""
import argparse
import glob
import json
from pathlib import Path
import time

import cv2
import numpy as np
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage

SIM_FX = 457.6
RUNS = Path.home()/'waffle_mpx/learning_runs'


def reference_frame(item, pose, path):
    if path:
        return cv2.imread(str(path))
    for demo in sorted(glob.glob(str(RUNS/f'p3-dr/seeds-*/demos/*-{item}-{pose}'))):
        meta = json.loads(Path(demo, 'episode.json').read_text())
        if (meta.get('domain', {}).get('condition') or {}).get(item, 'intact') != 'intact':
            continue
        for line in Path(demo, 'frames.jsonl').read_text().splitlines():
            row = json.loads(line)
            if row['phase'] == 'pre':
                return cv2.imread(str(Path(demo, row['image'])))
    raise SystemExit(f'no simulated {item} {pose} demonstration under {RUNS}/p3-dr')


def match_fov(ref, fx_real):
    """Crop the wide simulated frame to the real field of view and scale it back to 640x480."""
    h, w = ref.shape[:2]
    k = max(1., fx_real/SIM_FX)
    cw, ch = int(round(w/k)), int(round(h/k))
    x0, y0 = (w - cw)//2, (h - ch)//2
    return cv2.resize(ref[y0:y0+ch, x0:x0+cw], (w, h), interpolation=cv2.INTER_LINEAR)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--item', default='paper_pack', choices=['can_slim', 'pet_bottle', 'paper_pack'])
    p.add_argument('--pose', default='lying', choices=['upright', 'lying'])
    p.add_argument('--reference', type=Path, help='Use this image instead of a simulated demonstration frame')
    p.add_argument('--topic', default='/camera/color/image_raw/compressed')
    p.add_argument('--jpeg-quality', type=int, default=60,
                   help='Set the camera node jpeg_quality (resets to 95 on every robot launch; 0 leaves it)')
    args = p.parse_args()

    ref_raw = reference_frame(args.item, args.pose, args.reference)
    rclpy.init()
    node = rclpy.create_node('placement_view')
    if args.jpeg_quality > 0:
        from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
        from rcl_interfaces.srv import SetParameters
        client = node.create_client(SetParameters, '/camera/set_parameters')
        if client.wait_for_service(timeout_sec=10.):
            future = client.call_async(SetParameters.Request(parameters=[Parameter(
                name='camera.color.image_raw.compressed.jpeg_quality',
                value=ParameterValue(type=ParameterType.PARAMETER_INTEGER, integer_value=args.jpeg_quality))]))
            rclpy.spin_until_future_complete(node, future, timeout_sec=10.)
            print('camera jpeg_quality =', args.jpeg_quality if future.result() else '(no reply)', flush=True)
        else:
            print('camera parameter service not found; jpeg_quality unchanged', flush=True)
        node.destroy_client(client)
    state = dict(frame=None, fx=None)

    def on_image(msg):
        state['frame'] = cv2.imdecode(np.frombuffer(bytes(msg.data), np.uint8), cv2.IMREAD_COLOR)

    def on_info(msg):
        state['fx'] = float(msg.k[0])

    node.create_subscription(CompressedImage, args.topic, on_image, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/color/camera_info', on_info, qos_profile_sensor_data)
    alpha, blend, ref, ref_fx = .45, True, None, None
    window = f'placement: {args.item} {args.pose} (b blend, +/- opacity, s save, q quit)'
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    print('waiting for', args.topic, flush=True)
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=.02)
        frame = state['frame']
        if frame is None:
            if cv2.waitKey(10) & 0xFF == ord('q'):
                break
            continue
        fx = state['fx'] or 610.
        if ref is None or fx != ref_fx:
            ref = cv2.resize(match_fov(ref_raw, fx), (frame.shape[1], frame.shape[0]))
            ref_fx = fx
            print(f'real fx {fx:.1f} px (sim {SIM_FX}): reference cropped by {max(1., fx/SIM_FX):.2f}x', flush=True)
        view = cv2.addWeighted(frame, 1 - alpha, ref, alpha, 0) if blend else frame.copy()
        h, w = view.shape[:2]
        cv2.line(view, (w//2, 0), (w//2, h), (0, 255, 255), 1)
        cv2.putText(view, f'{"blend" if blend else "live"}  ref {alpha:.2f}  fx {fx:.0f}', (8, 20),
                    cv2.FONT_HERSHEY_SIMPLEX, .55, (0, 255, 255), 1, cv2.LINE_AA)
        cv2.imshow(window, view)
        key = cv2.waitKey(1) & 0xFF
        if key == ord('q'):
            break
        if key == ord('b'):
            blend = not blend
        elif key in (ord('+'), ord('=')):
            alpha = min(.9, alpha + .1)
        elif key == ord('-'):
            alpha = max(.1, alpha - .1)
        elif key == ord('s'):
            out = RUNS/f'placement-{time.strftime("%m%d-%H%M%S")}.jpg'
            cv2.imwrite(str(out), view)
            print('saved', out, flush=True)
    cv2.destroyAllWindows()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
