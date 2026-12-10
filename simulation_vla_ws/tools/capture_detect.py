#!/usr/bin/env python3
"""Real detector data: save wrist D435 frames (colour + aligned depth + camera pose) while you nudge the robot.

Lay out the items, say what they are, then move the robot (teleop) or the items a little between shots. A frame is
saved by itself when the view has changed enough since the last saved one and the arm is still, so the folder
fills with different views and few duplicates. learning/label_real.py then boxes and masks the items (depth
clusters -> SAM) and names them from the --items you gave here, telling apart the item types by colour.

  source /opt/ros/lyrical/setup.bash       # domain 51 + the Fast DDS peer file, as for every real run
  python3 tools/capture_detect.py --items can=crushed_lying pet=upright pack=lying
      -> /data/detect/real/raw/<time>-<items>/{session.json, frames.jsonl, NNNNNN.jpg, NNNNNN_depth.png,
                                                NNNNNN_pi.jpg (front Pi camera, when it publishes)}
         frames.jsonl also keeps /odom (x, y, yaw) and the Pi frame's stamp offset, for the sim look comparison
         (sim realism session) as well as for the detector.

--items: one entry per item TYPE in view (can, pack, pet), each at most once: its state is upright, lying,
crushed_upright or crushed_lying (PET is never crushed). Two items of the same type (an intact and a crushed can)
cannot be told apart by colour: shoot them in separate sessions. Any other item in view becomes a frame for review,
so keep the other items out of the camera's view. A new layout = a new session (Ctrl+C, run again).

The aligned depth is switched to PNG for the session (like learning/precise_dock.py) and switched back at the end.
"""
import argparse
import io
import json
import math
import os
import sys
import time
from datetime import datetime
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'learning'), str(ROOT/'sim')]
import real_arm   # noqa: E402

TYPES = {'can': 'can_slim', 'pack': 'paper_pack', 'pet': 'pet_bottle'}
STATES = ('upright', 'lying', 'crushed_upright', 'crushed_lying')
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
COLOR_TOPIC = '/camera/color/image_raw/compressed'
DEPTH_TOPIC = '/camera/aligned_depth_to_color/image_raw/compressed'
INFO_TOPIC = '/camera/aligned_depth_to_color/camera_info'
PI_TOPIC = '/pi_camera/image_raw/compressed'
PI_INFO_TOPIC = '/pi_camera/camera_info'
FORMAT_PARAM = 'camera.aligned_depth_to_color.image_raw.compressed.format'


def parse_items(entries):
    """['can=crushed_lying', 'pet=upright'] -> {'can_slim': {'state': 'crushed', 'pose': 'lying', 'class': ...}}."""
    out = {}
    if entries == ['none']:
        return out          # background session: no item anywhere in view (wrist or Pi)
    for entry in entries:
        kind, _, state = entry.partition('=')
        if kind not in TYPES or state not in STATES:
            raise SystemExit(f'--items {entry}: use <{"|".join(TYPES)}>=<{"|".join(STATES)}>')
        if TYPES[kind] in out:
            raise SystemExit(f'--items: {kind} twice; two items of one type cannot be told apart, use two sessions')
        if kind == 'pet' and state.startswith('crushed'):
            raise SystemExit('--items: the PET bottle has no crushed state')
        crushed = state.startswith('crushed')
        pose = state.split('_')[-1]
        out[TYPES[kind]] = dict(condition='crushed' if crushed else 'intact', pose=pose,
                                cls=f'{kind}{"_crushed" if crushed else ""}_{pose}')
    return out


def small_grey(jpeg):
    """(64 x 36 grey thumbnail for the view-change test, sharpness = variance of the Laplacian at 320 x 180).
    First real session (2026-12-09): sharp frames 1100-1400, motion-blurred ones 120-600."""
    import cv2
    grey = Image.open(io.BytesIO(jpeg)).convert('L')
    sharp = float(cv2.Laplacian(np.asarray(grey.resize((320, 180), Image.BILINEAR)), cv2.CV_64F).var())
    return np.asarray(grey.resize((64, 36), Image.BILINEAR), np.float32), sharp


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--items', nargs='+', required=True, metavar='TYPE=STATE',
                   help="Items in view, e.g. can=crushed_lying pet=upright; 'none' for background frames (no item in "
                        "view of either camera: teaches the detector what is not an item)")
    p.add_argument('--out', type=Path, default=Path('/data/detect/real/raw'))
    p.add_argument('--change', type=float, default=6., help='Mean grey change (0-255) on a 64x36 thumbnail before saving again')
    p.add_argument('--min-gap', type=float, default=.5, help='Seconds between saved frames at least')
    p.add_argument('--still', type=float, default=.004, help='Arm still: joint change (rad) over 0.3 s below this')
    p.add_argument('--base-still', type=float, nargs=2, default=[.003, .01], metavar=('M', 'RAD'),
                   help='Base still: odom change over 0.3 s below this (when /odom is there)')
    p.add_argument('--sharp', type=float, default=.55,
                   help='Blur check: sharpness at least this share of the sharpest frame of the last 60 s')
    p.add_argument('--max', type=int, default=400, help='Stop after this many frames')
    p.add_argument('--note', default='', help='Free text kept in session.json (floor, light, ...)')
    p.add_argument('--arm-calibration', type=Path, default=None, help='As learning/precise_dock.py (joint2 offset)')
    args = p.parse_args()
    items = parse_items(args.items)

    # UDP only (as tools/real_mission.sh): after a ROS process on this PC was killed hard, the Fast DDS shared-memory
    # locks it left make every new node hang in create_node, and Ctrl+C cannot stop it there (2026-12-09).
    os.environ.setdefault('FASTDDS_BUILTIN_TRANSPORTS', 'UDPv4')
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rclpy.qos import qos_profile_sensor_data
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState

    rclpy.init()
    node = rclpy.create_node('project3_capture_detect')
    s = dict(color=None, depth=None, info=None, joints=[], pi=None, odom=None, odoms=[], sharp=[], pi_info=None)

    def on_odom(msg):
        p_, q = msg.pose.pose.position, msg.pose.pose.orientation
        s['odom'] = [p_.x, p_.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))]
        s['odoms'] = s['odoms'][-80:] + [(time.monotonic(), np.array(s['odom']))]

    def on_joints(msg):
        m = dict(zip(msg.name, msg.position))
        if all(j in m for j in JOINTS):
            s['joints'].append((time.monotonic(), np.array([m[j] for j in JOINTS])))
            s['joints'] = s['joints'][-60:]

    node.create_subscription(CompressedImage, COLOR_TOPIC, lambda m: s.update(color=m), qos_profile_sensor_data)
    node.create_subscription(CompressedImage, DEPTH_TOPIC, lambda m: s.update(depth=m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, INFO_TOPIC, lambda m: s.update(info=m), qos_profile_sensor_data)
    node.create_subscription(JointState, 'joint_states', on_joints, qos_profile_sensor_data)
    node.create_subscription(CompressedImage, PI_TOPIC, lambda m: s.update(pi=m), qos_profile_sensor_data)
    node.create_subscription(CameraInfo, PI_INFO_TOPIC, lambda m: s.update(pi_info=m), qos_profile_sensor_data)
    node.create_subscription(Odometry, 'odom', on_odom, qos_profile_sensor_data)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def depth_format(value=None):
        get = node.create_client(GetParameters, '/camera/get_parameters')
        if not get.wait_for_service(timeout_sec=5.):
            raise SystemExit('/camera parameters unavailable: is the robot launch (project3_cameras:=true) running?')
        future = get.call_async(GetParameters.Request(names=[FORMAT_PARAM]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        before = future.result().values[0].string_value if future.result() else None
        if value is not None and value != before:
            put = node.create_client(SetParameters, '/camera/set_parameters')
            put.wait_for_service(timeout_sec=5.)
            future = put.call_async(SetParameters.Request(parameters=[Parameter(name=FORMAT_PARAM, value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=value))]))
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        return before

    d2, d2_source = real_arm.joint2_offset(args.arm_calibration)
    chain = real_arm.UrdfChain('camera_link')
    before = depth_format('png')
    stamp = lambda m: m.header.stamp.sec + m.header.stamp.nanosec*1e-9   # noqa: E731
    out = args.out/(datetime.now().strftime('%Y%m%d-%H%M%S') + '-' + ('-'.join(v['cls'] for v in items.values()) or 'background'))
    try:
        spin(2.)
        if s['color'] is None or s['depth'] is None or s['info'] is None or not s['joints']:
            raise SystemExit('no colour / depth / camera_info / joint_states: robot launched, domain 51, peer file?')
        out.mkdir(parents=True)
        info = s['info']
        pi_info = s['pi_info']
        (out/'session.json').write_text(json.dumps(dict(
            items=items, note=args.note, started=datetime.now().isoformat(timespec='seconds'),
            K=[info.k[0], info.k[4], info.k[2], info.k[5]], size=[info.width, info.height], frame=info.header.frame_id,
            pi_K=[pi_info.k[0], pi_info.k[4], pi_info.k[2], pi_info.k[5]] if pi_info else None,
            pi_size=[pi_info.width, pi_info.height] if pi_info else None,
            joint2_offset=d2, joint2_offset_source=d2_source, cam_T='base_footprint <- camera_color_optical_frame '
            '(column vectors), from the joints (learning/real_arm.py)'), indent=1, ensure_ascii=False))
        if s['pi'] is None:
            print(f'{PI_TOPIC} 없음: Pi 카메라 프레임은 저장하지 않습니다. Pi에서 tools/pi_camera_node.py를 켜세요', flush=True)
        print(f'-> {out}\n물품: ' + ', '.join(v['cls'] for v in items.values()) +
              f'\n로봇을 조금씩 움직이세요. 화면이 바뀌고 팔이 멈춰 있으면 저장합니다 (최대 {args.max}장, Ctrl+C로 끝).', flush=True)
        frames = (out/'frames.jsonl').open('a')
        last_grey, last_time, count = None, 0., 0
        while count < args.max:
            spin(.05)
            color, depth = s['color'], s['depth']
            if color is None or depth is None or abs(stamp(color) - stamp(depth)) > .04 or len(s['joints']) < 2:
                continue
            now = time.monotonic()
            recent = [q for t, q in s['joints'] if now - t < .3]
            if now - s['joints'][-1][0] > .3 or len(recent) < 2 or np.abs(np.ptp(recent, axis=0)).max() > args.still:
                continue
            moving = [o for t, o in s['odoms'] if now - t < .3]
            if len(moving) >= 2:
                span = np.ptp(np.array(moving), axis=0)
                if math.hypot(span[0], span[1]) > args.base_still[0] or span[2] > args.base_still[1]:
                    continue
            if now - last_time < args.min_gap:
                continue
            jpeg = bytes(color.data)
            grey, sharp = small_grey(jpeg)
            s['sharp'] = [(t, v) for t, v in s['sharp'] if now - t < 60.] + [(now, sharp)]
            change = 255. if last_grey is None else float(np.abs(grey - last_grey).mean())
            if change < args.change:
                continue
            if sharp < args.sharp*max(v for _, v in s['sharp']):
                continue                    # motion blur: the camera (or the robot carried by hand) is moving
            raw = bytes(depth.data)
            k = raw.find(b'\x89PNG')
            if k < 0:
                print('aligned depth is not PNG yet; waiting', flush=True)
                spin(.5)
                continue
            q_real = s['joints'][-1][1]
            q_sim = real_arm.to_sim(q_real, d2)
            cam_T = chain.fk(dict(zip(JOINTS, q_sim))) @ real_arm.CAMERA_LINK_TO_OPTICAL
            name = f'{count:06d}'
            (out/f'{name}.jpg').write_bytes(jpeg)
            (out/f'{name}_depth.png').write_bytes(raw[k:])
            row = dict(image=f'{name}.jpg', depth=f'{name}_depth.png', stamp=stamp(color),
                       q_real=q_real.tolist(), cam_T=cam_T.round(6).tolist(), change=round(change, 1), sharp=round(sharp),
                       odom=s['odom'])
            if s['pi'] is not None:
                (out/f'{name}_pi.jpg').write_bytes(bytes(s['pi'].data))
                row.update(pi=f'{name}_pi.jpg', pi_dt_s=round(stamp(s['pi']) - stamp(color), 3))
            frames.write(json.dumps(row) + '\n')
            frames.flush()
            last_grey, last_time, count = grey, now, count + 1
            print(f'\a저장 {count:4d}장  (화면 변화 {change:5.1f}, 선명도 {sharp:5.0f})', flush=True)
    except KeyboardInterrupt:
        pass
    finally:
        if before and before != 'png':
            depth_format(before)
        node.destroy_node()
        rclpy.shutdown()
    print(f'끝: {out}  다음: learning/label_real.py {out}', flush=True)


if __name__ == '__main__':
    main()
