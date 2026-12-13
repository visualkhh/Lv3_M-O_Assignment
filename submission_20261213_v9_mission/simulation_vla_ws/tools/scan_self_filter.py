"""Remove the measured manipulator self-return from the Project 3 LDS scan.

/scan_filtered: every scan, self-return removed (collision_monitor).
/scan_steady:   the same scans, except while the base turns faster than --max-turn rad/s (default 0.25). The LDS
                sweeps for 0.1 s but the whole sweep carries one stamp, so at 0.8 rad/s the walls smear by 4.6 deg
                (8 cm at 1 m): ghost walls in the costmaps, AMCL jumps, and the planner flipped between two routes
                (real run 2026-12-07). Costmaps and AMCL use this topic in profile:=mission.
"""

import argparse
import math
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def filter_scan(scan):
    """Invalidate only returns in the measured pocket, expressed in base_scan metres."""
    if scan.header.frame_id.lstrip('/') != 'base_scan':
        return 0

    removed = 0
    for index, distance in enumerate(scan.ranges):
        if not math.isfinite(distance) or not scan.range_min <= distance <= min(0.075, scan.range_max):
            continue
        angle = scan.angle_min + index * scan.angle_increment
        x = distance * math.cos(angle)
        y = distance * math.sin(angle)
        # The repeated hit was x=-56 to -46 mm, y=10 to 30 mm relative to the lidar.
        # Keep the filter inside the physical base footprint, with a small measurement margin.
        if -0.066 <= x <= -0.035 and 0.005 <= y <= 0.040:
            scan.ranges[index] = math.nan
            removed += 1
    return removed


class ScanSelfFilter(Node):
    def __init__(self, max_turn=0.25):
        super().__init__('project3_scan_self_filter')
        self.max_turn = max_turn
        self.turn = (0., -1e9)     # (|wz| rad/s, monotonic time)
        self.held = 0
        self.filtered = self.create_publisher(LaserScan, '/scan_filtered', 10)
        self.steady = self.create_publisher(LaserScan, '/scan_steady', 10)
        self.raw = self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.odom = self.create_subscription(Odometry, '/odom', self.on_odom, qos_profile_sensor_data)
        self.get_logger().info('Filtering the measured base_scan self-return on /scan_filtered; '
                               f'/scan_steady skips scans while turning faster than {max_turn:.2f} rad/s')

    def on_odom(self, msg):
        self.turn = (abs(msg.twist.twist.angular.z), time.monotonic())

    def on_scan(self, scan):
        if scan.header.frame_id.lstrip('/') != 'base_scan':
            self.get_logger().warning('Unexpected scan frame; passing through the unfiltered scan', once=True)
        filter_scan(scan)
        self.filtered.publish(scan)
        wz, when = self.turn
        if wz > self.max_turn and time.monotonic() - when < 0.5:
            self.held += 1
            return
        self.steady.publish(scan)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--max-turn', type=float, default=0.25)
    args, _ = parser.parse_known_args(sys.argv[1:])
    with rclpy.init():
        node = ScanSelfFilter(args.max_turn)
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()


if __name__ == '__main__':
    main()
