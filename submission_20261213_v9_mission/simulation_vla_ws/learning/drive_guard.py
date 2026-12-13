"""Lidar corridor check for the odometry drives (mission.go_odom / retrace / straight, precise_dock.go).

These drives publish cmd_vel directly, so Nav2's collision_monitor (cmd_vel_smoothed -> cmd_vel) never sees them.
collision_monitor would not do here anyway: the last bin approach ends 3-5 cm from the bin, which the lidar sees.

Check (2026-12-10): lidar points in the corridor the base is about to sweep -- remaining distance + CLEAR_AHEAD in
the driving direction, footprint half-width + SIDE_MARGIN to each side -- that are farther than MAP_SLACK from any
occupied cell of the map Nav2 runs on (walls and bins are drawn there; AMCL is a few cm off). Floor items are below
the scan plane (~13 cm; but an upright PET, 17 cm, is not -- precise_dock passes the item it drives to as `ignore`)
and the folded arm (STOW fingertips ~0.40 m, OBSERVE / LOOK ~0.22-0.25 m) is above it, so
neither shows up. MIN_POINTS or more such points stop the base; it waits up to `wait` s for CLEAR_SCANS clean scans
in a row and carries on, otherwise Blocked is raised.

  guard = LidarGuard(node, tf, map_yaml)            # subscribes 'scan'
  guard.hold(v, remaining, spin, stop, label)       # each control step, before publishing v; returns seconds waited
"""
import math
import time

import numpy as np

import mission_geometry as G

CLEAR_AHEAD = .10        # m beyond the remaining distance
SIDE_MARGIN = .03        # m beyond the footprint's half width
MAP_SLACK = .07          # m: points this close to a mapped wall / bin are the map's (AMCL error, bin survey error)
MIN_POINTS = 3           # unmapped points in the corridor that stop the base (single returns are noise)
CLEAR_SCANS = 3          # clean scans in a row before driving on
SCAN_AGE = 1.0           # s: an older scan does not count
STALE_WAIT = 3.          # s to wait for the scan to come back
FRONT = float(G.FOOTPRINT[:, 0].max())       # 0.125: footprint front (Nav2's, with margin over the bumper)
BODY_FRONT = G.FRONT_X                       # 0.069: base front face; the corridor starts here going forward
REAR = float(-G.FOOTPRINT[:, 0].min())       # 0.205
HALF_WIDTH = float(G.FOOTPRINT[:, 1].max())  # 0.16
IGNORE_RADIUS = .10      # m round the item being docked to (PET radius 27 mm + item estimate error, TRACK_RADIUS 8 cm)
SCAN_IN_BASE = (-.024, 0., 0.)               # URDF scan_joint (base_link = base_footprint + 1 cm up) if TF lacks it


class Blocked(RuntimeError):
    pass


def corridor(points, direction, remaining, ahead=CLEAR_AHEAD, side=SIDE_MARGIN):
    """Mask of base_footprint points (N, 2) inside the strip the footprint sweeps driving `remaining` m forward
    (direction +1) or backward (-1), plus `ahead`."""
    x, y = points[:, 0]*direction, points[:, 1]
    near, far = (BODY_FRONT, FRONT) if direction > 0 else (REAR, REAR)
    return (x > near) & (x < far + max(remaining, 0.) + ahead) & (np.abs(y) < HALF_WIDTH + side)


def unmapped(points_map, m, field, slack=MAP_SLACK):
    """Mask of map-frame points (N, 2) farther than slack from every occupied cell (field: G.distance_field(m)).
    Points off the map count as mapped."""
    c, r = G.map_to_pixel(m, points_map)
    inside = (c >= 0) & (r >= 0) & (c < m['shape'][1]) & (r < m['shape'][0])
    out = np.zeros(len(points_map), bool)
    out[inside] = field[r[inside], c[inside]] > slack
    return out


def scan_points(msg):
    """(N, 2) points of a LaserScan in its own frame (valid returns only)."""
    r = np.asarray(msg.ranges, np.float32)
    a = msg.angle_min + msg.angle_increment*np.arange(len(r))
    ok = np.isfinite(r) & (r > max(msg.range_min, .02)) & (r < msg.range_max)
    return np.stack([r[ok]*np.cos(a[ok]), r[ok]*np.sin(a[ok])], 1)


def _se2(t):
    p, q = t.transform.translation, t.transform.rotation
    return G.SE2(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)), p.x, p.y)


class LidarGuard:
    def __init__(self, node, tf, map_yaml=None, wait=10., topic='scan', log=print):
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import LaserScan
        self.tf, self.wait, self.log = tf, wait, log
        self.scan = None                          # (arrival monotonic, msg)
        self.m = G.load_map(map_yaml) if map_yaml else None
        self.field = G.distance_field(self.m) if self.m is not None else None
        self.warned = set()
        node.create_subscription(LaserScan, topic, lambda msg: setattr(self, 'scan', (time.monotonic(), msg)),
                                 qos_profile_sensor_data)

    def _warn(self, key, text):
        if key not in self.warned:
            self.warned.add(key)
            self.log(text)

    def _transform(self, target, source):
        from rclpy.time import Time
        try:
            return _se2(self.tf.lookup_transform(target, source, Time()))
        except Exception:   # noqa: BLE001 (tf2 raises several types)
            return None

    def hits(self, direction, remaining, ignore=None):
        """Unmapped lidar points (base_footprint frame) in the corridor, or None without a fresh scan. ignore: a
        base_footprint (x, y) whose IGNORE_RADIUS surroundings do not count (the item being docked to)."""
        if self.scan is None or time.monotonic() - self.scan[0] > SCAN_AGE:
            return None
        msg = self.scan[1]
        pts = scan_points(msg)
        if not len(pts):
            return pts
        base = self._transform('base_footprint', msg.header.frame_id)
        if base is None:
            self._warn('base', f'  [라이다 보호] TF base_footprint <- {msg.header.frame_id} 없음: URDF 장착 위치 사용')
            base = G.SE2(SCAN_IN_BASE[2], SCAN_IN_BASE[0], SCAN_IN_BASE[1])
        pb = base.point(pts)
        keep = corridor(pb, direction, remaining)
        if ignore is not None:
            keep &= np.hypot(pb[:, 0] - ignore[0], pb[:, 1] - ignore[1]) > IGNORE_RADIUS
        if self.m is not None and keep.any():
            to_map = self._transform('map', msg.header.frame_id)
            if to_map is None:
                self._warn('map', '  [라이다 보호] TF map 없음: 지도에 있는 벽·수거함도 장애물로 봅니다')
            else:
                idx = np.flatnonzero(keep)
                keep[idx] = unmapped(to_map.point(pts[idx]), self.m, self.field)
        return pb[keep]

    def hold(self, v, remaining, spin, stop, label, ignore=None):
        """Call before publishing v (remaining: m left to the target along the heading, either sign). Stops and
        waits while the corridor is blocked; returns the seconds waited, raises Blocked when it stays blocked.
        ignore: base_footprint (x, y) of the item being driven to (see hits)."""
        if abs(v) < 1e-4:
            return 0.
        if self.scan is None:
            self._warn('none', '  [라이다 보호] /scan을 아직 못 받음: 라이다 검사 없이 주행')
            return 0.
        direction = 1 if v > 0 else -1
        p = self.hits(direction, abs(remaining), ignore)
        if p is not None and len(p) < MIN_POINTS:
            return 0.
        start = time.monotonic()
        stop()
        if p is None:
            self.log(f'  [라이다 보호] {label}: /scan 끊김 - 멈춰서 기다립니다')
            limit = STALE_WAIT
        else:
            near = float(np.min(np.abs(p[:, 0]) - (BODY_FRONT if direction > 0 else REAR)))
            self.log(f"  [라이다 보호] {label}: {'앞' if direction > 0 else '뒤'} {near*100:.0f} cm에 지도에 없는 물체 "
                     f'({len(p)}점) - 멈춰서 최대 {self.wait:.0f}초 기다립니다')
            limit = self.wait
        clean, last = 0, None
        while time.monotonic() - start < limit:
            spin(.05)
            stop()
            if self.scan is None or self.scan[1] is last:
                continue
            last = self.scan[1]
            p = self.hits(direction, abs(remaining), ignore)
            if p is None:
                continue
            if len(p) < MIN_POINTS:
                clean += 1
                if clean >= CLEAR_SCANS:
                    waited = time.monotonic() - start
                    self.log(f'  [라이다 보호] {label}: 길이 열림 ({waited:.1f}초 대기) - 이어서 주행')
                    return waited
            else:
                clean = 0
                limit = max(limit, self.wait)     # the scan came back and shows something: full wait
        what = '/scan이 돌아오지 않음' if p is None else f'{len(p)}점이 {limit:.0f}초 넘게 남아 있음'
        raise Blocked(f'{label}: 라이다 통로 막힘 ({what})')
