#!/usr/bin/env python3
"""Real base step response on the arena carpet: what the base does for the small twists the student sends.

Runs ON THE PI (cmd_vel / odom over Wi-Fi lag and drop). Sends a fixed sequence of TwistStamped commands on
/cmd_vel at 20 Hz (each step held, then 2 s of zero), records /odom (twist and pose), /imu (yaw rate) and what was
sent, and writes a JSON for tools/fit_carpet_base.py (which fits sim/approach_v10.CarpetBase to it).

Sequence (default): forward steps 3, 6, 10, 15, 20, 40, 80 mm/s (2.5 s each: 0.44 m in all, never backwards), a
0 -> 25 mm/s ramp over 10 s (breakaway speed), then turns of +-0.01 .. 0.5 rad/s (2.5 s each, the pairs cancel),
then one 90 deg turn at 0.3 rad/s (IMU vs odom heading). Clear space: 0.8 m ahead, 0.4 m around. Ctrl+C stops the
base at once. Afterwards measure the forward travel with a tape (from the start mark) and pass it to the fit.

  python3 base_step_test.py OUT.json [--only linear|ramp|angular|turn90] [--scale 1.0]
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

LINEAR = [.003, .006, .010, .015, .020, .040, .080]
ANGULAR = [.01, .02, .04, .08, .15, .30, .50]


def sequence(only, hold=2.5, rest=2.):
    """[(seconds, v, w, label)]; ramps are written as many 0.05 s steps."""
    seq = [(1.5, 0., 0., 'start')]
    if only in (None, 'linear'):
        for v in LINEAR:
            seq += [(hold, v, 0., f'v{v*1000:.0f}'), (rest, 0., 0., 'rest')]
    if only in (None, 'ramp'):
        n = int(10./.05)
        seq += [(.05, .025*i/n, 0., 'ramp') for i in range(n)] + [(rest, 0., 0., 'rest')]
    if only in (None, 'angular'):
        for w in ANGULAR:
            for sign in (1, -1):
                seq += [(hold, 0., sign*w, f'w{sign*w:+.2f}'), (rest, 0., 0., 'rest')]
    if only in (None, 'turn90'):
        seq += [(math.pi/2/.3, 0., .3, 'turn90'), (3., 0., 0., 'rest')]
    return seq


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    p.add_argument('--only', choices=['linear', 'ramp', 'angular', 'turn90'])
    p.add_argument('--scale', type=float, default=1., help='Multiply every command (a quick check at .5)')
    p.add_argument('--hz', type=float, default=20.)
    args = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('base_step_test')
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    log = dict(sent=[], odom=[], imu=[], sequence=[], args=vars(args))
    now = lambda: time.monotonic()
    t0 = now()

    def on_odom(m):
        tw, po = m.twist.twist, m.pose.pose
        yaw = 2*math.atan2(po.orientation.z, po.orientation.w)
        log['odom'].append([now() - t0, tw.linear.x, tw.angular.z, po.position.x, po.position.y, yaw])

    def on_imu(m):
        log['imu'].append([now() - t0, m.angular_velocity.z])

    node.create_subscription(Odometry, 'odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(Imu, 'imu', on_imu, qos_profile_sensor_data)

    def send(v, w):
        msg = TwistStamped(); msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        pub.publish(msg)
        log['sent'].append([now() - t0, float(v), float(w)])

    end = now() + 2.
    while now() < end:                      # wait for odom
        rclpy.spin_once(node, timeout_sec=.05)
    if not log['odom']:
        raise SystemExit('no /odom: is the bringup running (ROS_DOMAIN_ID, peer file)?')
    try:
        for seconds, v, w, label in sequence(args.only):
            v, w = v*args.scale, w*args.scale
            log['sequence'].append([now() - t0, seconds, v, w, label])
            if label not in ('ramp', 'rest', 'start'):
                print(f'{now() - t0:6.1f} s  {label}', flush=True)
            end = now() + seconds
            nxt = now()
            while now() < end:
                if now() >= nxt:
                    send(v, w); nxt += 1/args.hz
                rclpy.spin_once(node, timeout_sec=.005)
    finally:
        for _ in range(5):
            send(0., 0.); time.sleep(.05)
        end = now() + 1.
        while now() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        a, o = log['odom'][0], log['odom'][-1]
        d = math.hypot(o[3] - a[3], o[4] - a[4])
        yaw = (math.degrees(o[5] - a[5]) + 180) % 360 - 180
        gyro = sum(w*(t1 - t0_) for (t0_, w), (t1, _) in zip(log['imu'], log['imu'][1:]))
        print(f'odom: {d:.3f} m from the start, heading {yaw:+.1f} deg (IMU {math.degrees(gyro):+.1f} deg)', flush=True)
        with open(args.out, 'w') as f:
            json.dump(log, f)
        print('->', args.out, flush=True)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
