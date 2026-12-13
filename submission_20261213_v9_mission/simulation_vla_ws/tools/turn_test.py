#!/usr/bin/env python3
"""Turn-in-place accuracy of the real base on the carpet, with the lidar as the truth.

Runs ON THE PI. Between turns the base stands still and 10 lidar scans are recorded; tools/fit_turns.py (PC)
matches consecutive scans (2-D ICP on the walls) to get the true rotation and compares it with the commanded
angle, the odom heading and the integrated IMU gyro. Each turn is commanded as rate x time.

Default: +90 deg at 0.30, -90 at 0.30, +90 at 0.08, -90 at 0.08, +90 at 0.50, -90 at 0.50, +45 at 0.04, -45 at 0.04
(rad/s). Clear 0.4 m around the robot; it ends where it started (in theory).

  python3 turn_test.py OUT.json
"""
import argparse
import json
import math
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, LaserScan

TURNS = [(90, .30), (-90, .30), (90, .08), (-90, .08), (90, .50), (-90, .50), (45, .04), (-45, .04)]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('out')
    args = p.parse_args()
    rclpy.init()
    node = rclpy.create_node('turn_test')
    pub = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    log = dict(odom=[], imu=[], sent=[], stops=[], turns=TURNS)
    t0 = time.monotonic()
    now = lambda: time.monotonic() - t0
    scans = []

    def on_odom(m):
        po = m.pose.pose
        log['odom'].append([now(), po.position.x, po.position.y, 2*math.atan2(po.orientation.z, po.orientation.w)])

    def on_imu(m):
        log['imu'].append([now(), m.angular_velocity.z])

    def on_scan(m):
        scans.append(dict(t=now(), angle_min=m.angle_min, angle_increment=m.angle_increment,
                          ranges=[r if math.isfinite(r) else 0. for r in m.ranges], range_min=m.range_min,
                          range_max=m.range_max))

    node.create_subscription(Odometry, 'odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(Imu, 'imu', on_imu, qos_profile_sensor_data)
    node.create_subscription(LaserScan, 'scan', on_scan, qos_profile_sensor_data)

    def spin(seconds):
        end = now() + seconds
        while now() < end:
            rclpy.spin_once(node, timeout_sec=.02)

    def send(w):
        msg = TwistStamped(); msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.angular.z = float(w)
        pub.publish(msg)
        log['sent'].append([now(), float(w)])

    def stop_record(label):
        spin(2.)                                   # settle
        scans.clear()
        end = now() + 30.
        while len(scans) < 10 and now() < end:
            rclpy.spin_once(node, timeout_sec=.05)
        if len(scans) < 10:
            raise SystemExit('no /scan (is the lidar running?)')
        log['stops'].append(dict(label=label, t=now(), scans=list(scans), odom=log['odom'][-1] if log['odom'] else None))
        print(f'{now():6.1f} s  stop {label}: {len(scans)} scans', flush=True)

    spin(2.)
    if not log['odom']:
        raise SystemExit('no /odom')
    try:
        stop_record('start')
        for deg, rate in TURNS:
            seconds = abs(math.radians(deg))/rate
            w = math.copysign(rate, deg)
            print(f'{now():6.1f} s  turn {deg:+d} deg at {rate:.2f} rad/s ({seconds:.1f} s)', flush=True)
            end = now() + seconds
            nxt = now()
            while now() < end:
                if now() >= nxt:
                    send(w); nxt += .05
                rclpy.spin_once(node, timeout_sec=.005)
            for _ in range(3):
                send(0.); time.sleep(.02)
            stop_record(f'{deg:+d}@{rate:.2f}')
    finally:
        for _ in range(5):
            send(0.); time.sleep(.05)
        with open(args.out, 'w') as f:
            json.dump(log, f)
        print('->', args.out, flush=True)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__':
    main()
