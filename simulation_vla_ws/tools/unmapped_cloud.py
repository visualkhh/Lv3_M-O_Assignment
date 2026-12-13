"""Grow the lidar returns that are not on the map into small discs, for the Nav2 costmaps.

Nav2 plans for a point kept the inscribed radius (0.135 m: footprint front 0.125 + the default 1 cm padding) off
obstacles, and the mission BT keeps a path while a 0.12 m octagon along it misses them
(tools/bt/navigate_to_pose_mission.xml). The base is 0.32 m wide, so a path 12.5-15 cm beside a small obstacle passes
both checks and the base still hits it. 2026-12-10 21:40 an upright PET on the way (its top reaches the 13 cm scan
plane) held the robot through the collision monitor for 100 s, and Nav2 never replanned. Padding the whole costmap
closes the I1 stub - zone3 gap instead (0.168 m on the way to the bin survey pose with every zone kept out), so only
unmapped returns are grown: walls and bins keep their size.

/unmapped_cloud (PointCloud2 in the scan frame, scan stamp): every scan point within MAX_RANGE that is farther than
SLACK from the map's occupied cells (drive_guard.unmapped, as the lidar guard), in clusters of MIN_CLUSTER or more,
spread over a disc of GROW radius. The costmaps mark it as a second observation source (filtered_navigation.launch.py,
profile:=mission). The planner then keeps 0.195 m (GROW + 0.135) off such a return and the BT octagon 0.18 m (the
base turning in place sweeps 0.26 m, so it can still touch it there). Returns are thinned to THIN apart before growing
(a 6 cm disc is ~30 points). Every scan publishes a cloud, empty when nothing is off the map.

  python3 tools/unmapped_cloud.py --map ~/waffle_mpx/maps/project3_arena_bins.yaml
"""

import argparse
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'learning'))
import drive_guard as DG         # noqa: E402
import mission_geometry as G     # noqa: E402

GROW = .06           # m disc round each unmapped return: Nav2 keeps the base centre GROW + 0.135 = 0.195 m off it.
                     # 13 cm (0.265 m, past the 0.26 m the rear corners sweep turning in place) grew the walls too
                     # whenever AMCL drifted past SLACK, so they swelled and shrank in the costmap (patrol-1213-212456;
                     # user 2026-12-13: 5-6 cm). Known cost: with 6 cm patrol 2026-12-11 13:00 stopped 20-26 cm from an
                     # upright PET and the turn and the spin / backup recoveries all hit it for 2 minutes.
SLACK = DG.MAP_SLACK  # 0.07 m: returns this close to a mapped wall / bin are the map's (AMCL error)
MIN_CLUSTER = 3      # unmapped returns within CLUSTER_GAP of each other (single returns are noise)
CLUSTER_GAP = .05    # m
MAX_RANGE = 1.5      # m from the lidar (the global costmap marks to 1.2 m)
RING_STEP = .02      # m between rings and between points on a ring (the costmap cells are 2.5 cm)
THIN = .02           # m: returns closer than this to the last kept one are dropped before growing (lidar returns on
                     # a PET 0.5 m away are ~0.5 cm apart; the union of the discs loses < 1 mm at its edge)


def disc_offsets(radius=GROW, step=RING_STEP):
    """(K, 2) offsets filling a disc: the centre and rings every `step` out to `radius`, about `step` apart."""
    out = [np.zeros((1, 2))]
    for r in np.arange(step, radius + 1e-9, step):
        k = max(6, int(math.ceil(2*math.pi*r/step)))
        a = np.arange(k)*2*math.pi/k
        out.append(np.c_[r*np.cos(a), r*np.sin(a)])
    return np.concatenate(out)


def clustered(points, gap=CLUSTER_GAP, least=MIN_CLUSTER):
    """Mask of the points with at least least - 1 others within gap."""
    if len(points) < least:
        return np.zeros(len(points), bool)
    d = np.linalg.norm(points[:, None, :] - points[None, :, :], axis=2)
    return (d < gap).sum(1) - 1 >= least - 1


def thinned(points, gap=THIN):
    """Points (in scan order) at least gap from the last kept one, plus the last point of every run (the next point
    gap or more away), so a run's discs still reach as far as its ends."""
    n = len(points)
    step = np.hypot(*np.diff(points, axis=0).T) if n > 1 else np.zeros(0)
    keep, last = [], None
    for i in range(n):
        end = i == n - 1 or step[i] >= gap
        if last is None or end or np.hypot(*(points[i] - last)) >= gap:
            keep.append(i)
            last = points[i]
    return points[keep]


def grown(points, map_from_scan, m, field, slack=SLACK, max_range=MAX_RANGE, offsets=None):
    """Scan-frame points to publish: the unmapped returns within max_range that form clusters, each spread over
    offsets (disc_offsets()). map_from_scan: G.SE2 of the scan frame in the map frame."""
    points = np.asarray(points, float).reshape(-1, 2)
    p = points[np.hypot(points[:, 0], points[:, 1]) < max_range]
    if len(p):
        p = p[DG.unmapped(map_from_scan.point(p), m, field, slack)]
    p = thinned(p[clustered(p)])
    if not len(p):
        return np.zeros((0, 2))
    off = disc_offsets() if offsets is None else offsets
    return (p[:, None, :] + off[None, :, :]).reshape(-1, 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('--map', required=True, help='map YAML Nav2 runs on (walls and bins)')
    parser.add_argument('--grow', type=float, default=GROW)
    parser.add_argument('--topic', default='/scan_filtered')
    args, _ = parser.parse_known_args(sys.argv[1:])

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs_py import point_cloud2
    import tf2_ros

    class UnmappedCloud(Node):
        def __init__(self):
            super().__init__('project3_unmapped_cloud')
            self.m = G.load_map(args.map)
            self.field = G.distance_field(self.m)
            self.offsets = disc_offsets(args.grow)
            self.tf = tf2_ros.Buffer()
            self.listener = tf2_ros.TransformListener(self.tf, self)
            self.pub = self.create_publisher(PointCloud2, '/unmapped_cloud', 10)
            self.create_subscription(LaserScan, args.topic, self.on_scan, qos_profile_sensor_data)
            self.get_logger().info(f'{args.topic} returns off {args.map} (> {SLACK*100:.0f} cm, clusters of '
                                   f'{MIN_CLUSTER}) grown {args.grow*100:.0f} cm on /unmapped_cloud')

        def on_scan(self, scan):
            try:
                t = self.tf.lookup_transform('map', scan.header.frame_id, Time())
            except Exception:   # noqa: BLE001 (tf2 raises several types): no map frame yet, nothing to mark
                pts = np.zeros((0, 2))
            else:
                p, q = t.transform.translation, t.transform.rotation
                T = G.SE2(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)), p.x, p.y)
                pts = grown(DG.scan_points(scan), T, self.m, self.field, offsets=self.offsets)
            xyz = np.c_[pts, np.zeros(len(pts))].astype(np.float32)
            self.pub.publish(point_cloud2.create_cloud_xyz32(scan.header, xyz.tolist()))

    with rclpy.init():
        node = UnmappedCloud()
        try:
            rclpy.spin(node)
        except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
            pass
        finally:
            node.destroy_node()


if __name__ == '__main__':
    main()
