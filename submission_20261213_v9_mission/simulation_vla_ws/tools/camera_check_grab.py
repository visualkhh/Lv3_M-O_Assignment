#!/usr/bin/env python3
"""Real side of the camera check (tools/camera_check_render.py is the sim side): save one frame of every compressed
camera image on the robot, its camera_info and the arm joints, with the robot parked and a can at a known spot.

Setup: robot on the floor, arm in its launch pose (start_pose observe), one upright can on the robot centre line
with its centre D m ahead of the chassis front edge (the plate teeth at the front of the base; default 0.30 m).

  source /opt/ros/lyrical/setup.bash       # domain 51 + the Fast DDS peer file, as for every real run
  python3 tools/camera_check_grab.py [--distance .30] [--wait 15]
      -> learning_runs/camcheck-YYYYmmdd-HHMMSS/{<topic>.jpg, <topic>.camera_info.json, joints.json, setup.json}
         + aligned_depth_<i>.png (uint16 mm, --depth-frames of them; the robot publishes the aligned depth as PNG,
           config/d435_team.yaml) for tools/depth_check_render.py
"""
import argparse
import json
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, CompressedImage, JointState

RUNS = Path.home()/'waffle_mpx/learning_runs'


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--distance', type=float, default=.30, help='can centre ahead of the chassis front edge, m')
    p.add_argument('--item', default='can_slim')
    p.add_argument('--wait', type=float, default=15., help='seconds to wait for every stream')
    p.add_argument('--out', type=Path)
    p.add_argument('--depth-frames', type=int, default=5, help='aligned depth frames to save (0 = none)')
    args = p.parse_args()
    rclpy.init()
    node = Node('camera_check_grab')
    time.sleep(2.)                                             # discovery
    topics = dict(node.get_topic_names_and_types())
    images = [t for t, ty in topics.items() if 'sensor_msgs/msg/CompressedImage' in ty and 'depth' not in t]
    infos = [t for t, ty in topics.items() if 'sensor_msgs/msg/CameraInfo' in ty]
    print('compressed images:', images)
    print('camera_info:', infos)
    if not images:
        raise SystemExit('no CompressedImage topic: is the robot launched, domain 51 and the peer file set?')
    got = {}

    def keep(key):
        return lambda msg: got.setdefault(key, msg)
    subs = [node.create_subscription(CompressedImage, t, keep(t), qos_profile_sensor_data) for t in images]
    subs += [node.create_subscription(CameraInfo, t, keep(t), qos_profile_sensor_data) for t in infos]
    subs.append(node.create_subscription(JointState, '/joint_states', keep('joints'), 10))
    depths = []
    if args.depth_frames:
        subs.append(node.create_subscription(CompressedImage, '/camera/aligned_depth_to_color/image_raw/compressed',
                                             lambda m: len(depths) < args.depth_frames and depths.append(m),
                                             qos_profile_sensor_data))
    end = time.time() + args.wait
    wanted = set(images) | set(infos) | {'joints'}
    while time.time() < end and not (wanted <= set(got) and len(depths) >= args.depth_frames):
        rclpy.spin_once(node, timeout_sec=.1)
    out = args.out or RUNS/f'camcheck-{datetime.now():%Y%m%d-%H%M%S}'
    out.mkdir(parents=True, exist_ok=True)
    for t in images:
        if t in got:
            (out/(t.strip('/').replace('/', '__') + '.jpg')).write_bytes(bytes(got[t].data))
            print('saved', t, got[t].format, len(got[t].data), 'bytes')
        else:
            print('MISSING image', t)
    for t in infos:
        if t in got:
            m = got[t]
            (out/(t.strip('/').replace('/', '__') + '.json')).write_text(json.dumps(dict(
                frame=m.header.frame_id, width=m.width, height=m.height, k=list(m.k), d=list(m.d),
                distortion_model=m.distortion_model), indent=1))
            print('saved', t, f'{m.width}x{m.height} fx {m.k[0]:.1f} fy {m.k[4]:.1f} cx {m.k[2]:.1f} cy {m.k[5]:.1f}')
        else:
            print('MISSING camera_info', t)
    for i, m in enumerate(depths):
        raw = bytes(m.data); k = raw.find(b'\x89PNG')
        if k < 0:
            print('aligned depth is not PNG (format', m.format, '): set config/d435_team.yaml'); break
        (out/f'aligned_depth_{i}.png').write_bytes(raw[k:])
    print('saved', len(depths), 'aligned depth frames')
    if 'joints' in got:
        j = got['joints']
        (out/'joints.json').write_text(json.dumps(dict(zip(j.name, map(float, j.position))), indent=1))
    else:
        print('MISSING /joint_states')
    (out/'setup.json').write_text(json.dumps(dict(item=args.item, distance_from_front_m=args.distance, lateral_m=0.,
                                                  upright=True), indent=1))
    print('->', out)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
