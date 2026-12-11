#!/usr/bin/env python3
"""DATASET-REC-01 R4 test only: fake D435 / state publisher for MOCK domains 77/78 (LOCALHOST). Refuses any other domain.

Publishes real JPEG / 16-bit PNG CompressedImage, camera_info, /joint_states, /joint_states_urdf, /odom, /tf_static (latched),
and creates a /cmd_vel publisher that never publishes (the recorder only needs it visible).
Hosts parameters on node /camera like the realsense node, and /robot_state_publisher robot_description.
Fault options make the recorder's refuse / FAILED cases.
"""
import argparse
import math
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import synth  # noqa: E402

K_COLOR = (454.388061523438, 454.259918212891, 323.274353027344, 183.854370117188)


def guard():
    dom = os.environ.get('ROS_DOMAIN_ID')
    rng = os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')
    if dom not in ('77', '78') or rng != 'LOCALHOST':
        sys.exit(f'fake_pub refuses: ROS_DOMAIN_ID={dom} ROS_AUTOMATIC_DISCOVERY_RANGE={rng} (mock 77/78 LOCALHOST only)')


def main():
    guard()
    ap = argparse.ArgumentParser()
    ap.add_argument('--hz', type=float, default=15.0)
    ap.add_argument('--profile-fps', type=int, default=None, help='fps written in the profile params (default = --hz)')
    ap.add_argument('--size', default='640x360')
    ap.add_argument('--jpeg', type=int, default=60)
    ap.add_argument('--depth-format', default='png', choices=('png', 'rvl'))
    ap.add_argument('--no-params', action='store_true', help='camera node without parameter services')
    ap.add_argument('--no-depth-profile-param', action='store_true')
    ap.add_argument('--no-rsp', action='store_true')
    ap.add_argument('--omit', action='append', default=[])
    ap.add_argument('--stop-topic', default=None)
    ap.add_argument('--stop-after', type=float, default=0.0)
    ap.add_argument('--stamp-back-at', type=float, default=0.0)
    ap.add_argument('--picam', action='store_true')
    ap.add_argument('--j3', type=float, default=1.45, help='logical joint3 on /joint_states_urdf (folded >= 1.30)')
    ap.add_argument('--board', action='store_true', help='render a 9x6 25 mm checkerboard into the colour image')
    ap.add_argument('--board-dx-cm', type=float, default=0.0)
    ap.add_argument('--board-rot-deg', type=float, default=0.0)
    ap.add_argument('--board-noise-px', type=float, default=0.0)
    a = ap.parse_args()

    import cv2
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
    from rcl_interfaces.msg import SetParametersResult
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
    from nav_msgs.msg import Odometry
    from geometry_msgs.msg import Twist, TransformStamped
    from tf2_msgs.msg import TFMessage

    W, H = (int(x) for x in a.size.split('x'))
    pf = a.profile_fps or int(round(a.hz))
    rclpy.init()
    cam = Node('camera', start_parameter_services=not a.no_params)
    state = {'jpeg': a.jpeg}
    if not a.no_params:
        cam.declare_parameter('rgb_camera.color_profile', f'{W},{H},{pf}')
        if not a.no_depth_profile_param:
            cam.declare_parameter('depth_module.depth_profile', f'424,240,{pf}')
        cam.declare_parameter('color.image_raw.compressed.jpeg_quality', a.jpeg)
        cam.declare_parameter('color.image_raw.compressed.format', 'jpeg')
        cam.declare_parameter('aligned_depth_to_color.image_raw.compressed.format', 'png' if a.depth_format == 'png' else 'rvl')

        def on_set(params):
            for p in params:
                if p.name == 'color.image_raw.compressed.jpeg_quality':
                    state['jpeg'] = int(p.value)
            return SetParametersResult(successful=True)
        cam.add_on_set_parameters_callback(on_set)
    nodes = [cam]
    if not a.no_rsp:
        rsp = Node('robot_state_publisher')
        rsp.declare_parameter('robot_description', '<robot name="fake_r23"><link name="base_footprint"/></robot>')
        nodes.append(rsp)
    base = Node('fake_base', enable_rosout=False)
    nodes.append(base)
    if a.picam:
        pnode = Node('pi_camera')
        pnode.declare_parameter('image_raw.compressed.jpeg_quality', 60)
        nodes.append(pnode)
    sd = qos_profile_sensor_data
    pubs = {}
    for t, typ, node in (('/camera/color/image_raw/compressed', CompressedImage, cam),
                         ('/camera/aligned_depth_to_color/image_raw/compressed', CompressedImage, cam),
                         ('/camera/color/camera_info', CameraInfo, cam),
                         ('/joint_states', JointState, base), ('/joint_states_urdf', JointState, base), ('/odom', Odometry, base)):
        if t not in a.omit:
            pubs[t] = node.create_publisher(typ, t, sd)
    if a.picam:
        for t, typ in (('/pi_camera/image_raw/compressed', CompressedImage), ('/pi_camera/camera_info', CameraInfo)):
            if t not in a.omit:
                pubs[t] = base.create_publisher(typ, t, sd)
    if '/cmd_vel' not in a.omit:
        base.create_publisher(Twist, '/cmd_vel', 10)          # never publishes
    if '/tf_static' not in a.omit:
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        tfp = base.create_publisher(TFMessage, '/tf_static', latched)
        tr = TransformStamped()
        tr.header.stamp = base.get_clock().now().to_msg()
        tr.header.frame_id, tr.child_frame_id = 'base_footprint', 'camera_link'
        tr.transform.rotation.w = 1.0
        tfp.publish(TFMessage(transforms=[tr]))

    # pre-encoded frames
    rng = np.random.default_rng(0)
    K = synth.k_for_size(K_COLOR, W, H)
    color_frames = []
    for i in range(6):
        if a.board:
            g = synth.render_board(K, (W, H), dx=a.board_dx_cm / 100.0, rot_deg=a.board_rot_deg, noise_px=a.board_noise_px, seed=i)
            img = cv2.cvtColor(g, cv2.COLOR_GRAY2BGR)
        else:
            img = (rng.integers(0, 255, (H // 8, W // 8, 3), dtype=np.uint8)).repeat(8, 0).repeat(8, 1)
        color_frames.append(img)
    enc_cache = {}

    def color_bytes(i):
        key = (i, state['jpeg'])
        if key not in enc_cache:
            enc_cache[key] = cv2.imencode('.jpg', color_frames[i], [cv2.IMWRITE_JPEG_QUALITY, state['jpeg']])[1].tobytes()
        return enc_cache[key]
    depth = (500 + 50 * np.sin(np.linspace(0, 6, W))[None, :] + np.zeros((H, 1))).astype(np.uint16)
    depth_png = cv2.imencode('.png', depth)[1].tobytes()
    pic = None
    if a.picam:
        pic = cv2.imencode('.jpg', np.full((300, 400, 3), 128, np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 60])[1].tobytes()
    t0 = time.monotonic()
    n = [0]
    back_done = [False]

    def stamp():
        now = cam.get_clock().now()
        el = time.monotonic() - t0
        if a.stamp_back_at and el > a.stamp_back_at and not back_done[0]:
            back_done[0] = True
            from rclpy.time import Time
            return (now - rclpy.duration.Duration(seconds=2.0)).to_msg()
        return now.to_msg()

    def live(t):
        return t in pubs and not (a.stop_topic == t and time.monotonic() - t0 > a.stop_after)

    def tick():
        n[0] += 1
        st = stamp()
        if live('/camera/color/image_raw/compressed'):
            m = CompressedImage()
            m.header.stamp, m.header.frame_id = st, 'camera_color_optical_frame'
            m.format = 'rgb8; jpeg compressed bgr8'
            m.data = color_bytes(n[0] % len(color_frames))
            pubs['/camera/color/image_raw/compressed'].publish(m)
        if live('/camera/aligned_depth_to_color/image_raw/compressed'):
            m = CompressedImage()
            m.header.stamp, m.header.frame_id = st, 'camera_color_optical_frame'
            m.format = '16UC1; png compressed' if a.depth_format == 'png' else '16UC1; compressedDepth rvl'
            m.data = depth_png
            pubs['/camera/aligned_depth_to_color/image_raw/compressed'].publish(m)
        if live('/camera/color/camera_info'):
            m = CameraInfo()
            m.header.stamp = st
            m.width, m.height = W, H
            m.k = [K[0], 0.0, K[2], 0.0, K[1], K[3], 0.0, 0.0, 1.0]
            m.d = [0.0] * 5
            m.distortion_model = 'plumb_bob'
            pubs['/camera/color/camera_info'].publish(m)
        for t in ('/joint_states', '/joint_states_urdf'):
            if live(t):
                m = JointState()
                m.header.stamp = st
                m.name = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint']
                m.position = [0.0, -1.0, a.j3, 0.5, 0.0] if t.endswith('urdf') else [0.0, -0.4, a.j3 + 0.6, 0.5, 0.0]
                pubs[t].publish(m)
        if live('/odom'):
            m = Odometry()
            m.header.stamp, m.header.frame_id, m.child_frame_id = st, 'odom', 'base_footprint'
            m.pose.pose.orientation.w = 1.0
            pubs['/odom'].publish(m)
        if pic is not None:
            if live('/pi_camera/image_raw/compressed'):
                m = CompressedImage()
                m.header.stamp, m.format, m.data = st, 'rgb8; jpeg compressed bgr8', pic
                pubs['/pi_camera/image_raw/compressed'].publish(m)
            if live('/pi_camera/camera_info'):
                m = CameraInfo()
                m.header.stamp, m.width, m.height = st, 400, 300
                pubs['/pi_camera/camera_info'].publish(m)

    cam.create_timer(1.0 / a.hz, tick)
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    for nd in nodes:
        ex.add_node(nd)
    print('fake_pub ready', flush=True)
    try:
        ex.spin()
    except (KeyboardInterrupt, Exception):  # noqa: BLE001
        pass
    finally:
        for nd in nodes:
            nd.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
