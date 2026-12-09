#!/usr/bin/env python3
"""True rotation of each turn of tools/turn_test.py from the lidar (2-D point-to-point ICP between the median scans
at consecutive stops), against the commanded angle, the odom heading and the integrated IMU gyro.

  python3 tools/fit_turns.py turn_test_....json
"""
import argparse
import json
import math

import numpy as np
from scipy.spatial import cKDTree


def points(stop, bin_deg=.5):
    """Median range per 0.5 deg bin over the stop's scans (the LDS scans differ in length) -> (N, 2) points."""
    angles, ranges = [], []
    for x in stop['scans']:
        r = np.asarray(x['ranges'], float)
        a = x['angle_min'] + x['angle_increment']*np.arange(len(r))
        ok = (r > max(x['range_min'], .15)) & (r < min(x['range_max'], 3.5))
        angles.append(a[ok]); ranges.append(r[ok])
    a, r = np.concatenate(angles), np.concatenate(ranges)
    k = np.floor(np.degrees(a % math.tau)/bin_deg).astype(int)
    out = []
    for b in np.unique(k):
        m = k == b
        if m.sum() >= len(stop['scans'])//2:
            rr, aa = np.median(r[m]), np.radians((b + .5)*bin_deg)
            out.append([rr*math.cos(aa), rr*math.sin(aa)])
    return np.array(out)


def icp(src, dst, theta0, iters=60):
    """R(theta) src + t ~ dst; returns theta (rad), t, median residual (m)."""
    tree = cKDTree(dst)
    th, t = theta0, np.zeros(2)
    for _ in range(iters):
        c, s = math.cos(th), math.sin(th)
        moved = src @ np.array([[c, s], [-s, c]]) + t
        d, j = tree.query(moved)
        keep = d < max(.05, np.percentile(d, 80))
        a, b = src[keep], dst[j[keep]]
        ma, mb = a.mean(0), b.mean(0)
        h = (a - ma).T @ (b - mb)
        th = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
        c, s = math.cos(th), math.sin(th)
        t = mb - ma @ np.array([[c, s], [-s, c]])
    c, s = math.cos(th), math.sin(th)
    d, _ = tree.query(src @ np.array([[c, s], [-s, c]]) + t)
    return th, t, float(np.median(d))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('log')
    args = p.parse_args()
    L = json.load(open(args.log))
    stops = L['stops']
    imu = np.array(L['imu'])
    rows = []
    for (deg, rate), a, b in zip(L['turns'], stops, stops[1:]):
        pa, pb = points(a), points(b)
        odom = math.degrees((b['odom'][3] - a['odom'][3] + math.pi) % math.tau - math.pi)
        m = (imu[:, 0] >= a['t']) & (imu[:, 0] <= b['t'])
        gyro = math.degrees(np.sum(imu[m][1:, 1]*np.diff(imu[m][:, 0])))
        # the scan of the turned robot, rotated by the turn, matches the earlier scan: src = b, dst = a
        th, t, res = icp(pb, pa, math.radians(odom))
        true = math.degrees(th)
        rows.append((deg, rate, true, odom, gyro))
        print(f'{deg:+4d} deg at {rate:.2f} rad/s: lidar {true:+6.1f} (x{true/deg:.3f}), odom {odom:+6.1f} '
              f'(x{odom/deg:.3f}), IMU {gyro:+6.1f} (x{gyro/deg:.3f}); ICP residual {res*1000:.0f} mm, '
              f'shift {np.linalg.norm(t)*1000:.0f} mm')
    r = np.array(rows)
    for lo, hi, name in ((.2, 1, 'fast (0.3-0.5 rad/s)'), (.05, .2, '0.08 rad/s'), (0, .05, '0.04 rad/s')):
        m = (r[:, 1] > lo) & (r[:, 1] <= hi)
        if m.any():
            print(f'{name}: lidar/command {np.mean(r[m, 2]/r[m, 0]):.3f}, odom/command {np.mean(r[m, 3]/r[m, 0]):.3f}, '
                  f'IMU/command {np.mean(r[m, 4]/r[m, 0]):.3f}, lidar/odom {np.mean(r[m, 2]/r[m, 3]):.3f}')
    print(f'net heading after all turns (lidar): {r[:, 2].sum():+.1f} deg')


if __name__ == '__main__':
    main()
