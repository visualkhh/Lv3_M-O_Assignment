#!/usr/bin/env python3
"""NAV-14B-01 mock: existing lidar_explore_mock.Mock on the map-B collision grid. No new /cmd_vel publisher.

World = realmap_world_v1/B collision_grid (.02 m, unknown=blocked). Mock coordinates are the grid frame
(map - origin); truth JSONL is written in the map frame. Collision = exact Nav2 footprint polygon vs
blocked cells (Lv3 N1). Ray-cast = realmap_nav_core.scan_ranges (+ Mock's .01 m noise). Odom noise .02,
range_min .12 (existing defaults).
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time
from types import SimpleNamespace

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parents[1]))
import realmap_nav_core as core  # noqa: E402


def build(args):
    from lidar_explore_mock import Mock

    class RealmapMock(Mock):
        def __init__(self, a, world):
            super().__init__(a)
            self.grid = self.col = world['grid']
            self.origin = world['origin']
            self.x, self.y, self.th = core.to_grid(world['start_map'], self.origin)
            self.ox, self.oy, self.oth = self.x, self.y, self.th
            self.get_logger().info(f'realmap B start map={world["start_map"]} grid=({self.x:.3f},{self.y:.3f})')

        def hits(self, x, y, th):
            return core.collides(self.grid, (x, y, th))

        def pub_scan(self):
            from sensor_msgs.msg import LaserScan
            import numpy as np
            ranges = core.scan_ranges(self.grid, (self.x, self.y, self.th), self.ang, self.a.range_min)
            ranges = ranges + np.where(np.isfinite(ranges), .01 * self.rng.standard_normal(len(ranges)), 0)
            m = LaserScan()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'base_scan'
            m.angle_min, m.angle_max = float(self.ang[0]), float(self.ang[-1])
            m.angle_increment = math.radians(1.)
            m.scan_time, m.time_increment = .1, 0.
            m.range_min, m.range_max = self.a.range_min, core.RANGE_MAX
            m.ranges = [float(v) for v in ranges]
            self.scan_pub.publish(m)

    return RealmapMock


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--truth', required=True)
    a = p.parse_args()
    world = core.load_world()
    args = SimpleNamespace(world='rooms', door=.9, body='rect', odom_noise=.02, range_min=core.RANGE_MIN,
                           stuck_after=0., fake_body='', obstacle='none', no_items=False)
    import rclpy
    rclpy.init()
    node = None
    with open(a.truth, 'x', buffering=1) as out:
        try:
            node = build(args)(args, world)

            def record():
                mx, my, myaw = core.to_map((node.x, node.y, node.th), node.origin)
                out.write(json.dumps(dict(t=time.monotonic(), x=mx, y=my, yaw=myaw,
                                          distance=node.dist, collisions=node.collisions)) + '\n')
            node.create_timer(.1, record)
            rclpy.spin(node)
        except KeyboardInterrupt:
            pass
        finally:
            if node:
                node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
