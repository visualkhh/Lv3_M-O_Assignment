"""Find the floor item in a wrist D435 frame and plan the docking pose for the grasp student (no Isaac needed).

Precise docking for the A plan: the VLA only grasps from the pose it was trained at (item straight ahead,
lying items approached along their axis), so a rule-based step measures the item and moves the base there.

  locate(points, ...)  points: N x 3 in a ground-aligned frame (z up, floor at z = 0), e.g. depth pixels mapped
                       through the camera pose (sim: USD camera, real: TF camera_color_optical_frame -> odom).
                       Returns the item's pose class (upright / lying), floor origin (bottom-centre as in the round
                       JSON), axis, size and the carton roll.
  dock_poses(...)      Base poses (x, y, heading) from which the arm points at the grasp point, same geometry as
                       sim/project3_teacher.py dock(): lying items and cartons from either end, round items from
                       any of 12 headings. Sorted by how far the base has to turn.
"""
import math

import numpy as np
from scipy import ndimage

import floor_grasp as F

MIN_Z, MAX_Z = .006, .21          # above the floor and the tape, below the folded-up fingertips
GRID = .01                        # m, footprint grid for clustering
UPRIGHT_MIN_H = .075              # taller than any lying item (PET lying 53 mm, can 52.5, carton 50)


def depth_to_points(depth, fx, fy, cx, cy, cam_to_world, step=2, usd=True):
    """Pixels with depth (m, distance to the image plane) -> world points. cam_to_world: 4 x 4 row-vector matrix
    (USD convention p_world = p_cam @ M). usd=True: camera looks down -Z with +Y up (Isaac); False: ROS optical
    frame (+Z forward, +Y down) with column-vector convention p_world = M @ p_cam."""
    h, w = depth.shape
    v, u = np.mgrid[0:h:step, 0:w:step]
    d = depth[::step, ::step]
    ok = np.isfinite(d) & (d > .05) & (d < 3.)
    u, v, d = u[ok] + .5, v[ok] + .5, d[ok]
    x, y = (u - cx)/fx*d, (v - cy)/fy*d
    if usd:
        cam = np.stack([x, -y, -d, np.ones_like(d)], 1)
        return (cam @ np.asarray(cam_to_world))[:, :3]
    cam = np.stack([x, y, d, np.ones_like(d)], 0)
    return (np.asarray(cam_to_world) @ cam)[:3].T


def level_floor(points, cam_xyz, rng=None, iters=120, tol=.005):
    """Correct the camera tilt with the floor seen in the depth image.

    The real arm sags under its own weight (about 0.04 rad at joint2 and joint3 in the ready pose, more when
    stretched), and the gears and printed bracket add play the encoders do not see. At the observation pose a
    0.04 rad pitch error moves floor points about 2.5 cm. Fit the floor plane (RANSAC on points near z = 0),
    rotate everything about the camera so the plane becomes level, then shift it to z = 0.
    Returns (points, info) with the correction angle in degrees and the fitted floor height before shifting."""
    rng = rng or np.random.default_rng(0)
    cand = points[np.abs(points[:, 2]) < .05]
    if len(cand) < 200:
        return points, dict(floor_points=len(cand), tilt_deg=0., shift_m=0.)
    best, best_n = None, 0
    for _ in range(iters):
        a, b, c = cand[rng.choice(len(cand), 3, replace=False)]
        n = np.cross(b - a, c - a)
        if np.linalg.norm(n) < 1e-9:
            continue
        n /= np.linalg.norm(n)
        if n[2] < 0:
            n = -n
        if n[2] < .9:                      # not a floor-like plane (wall, item side)
            continue
        inl = np.abs((cand - a) @ n) < tol
        if inl.sum() > best_n:
            best, best_n = (n, a), inl.sum()
    if best is None:
        return points, dict(floor_points=len(cand), tilt_deg=0., shift_m=0.)
    n, a = best
    inl = cand[np.abs((cand - a) @ n) < tol]
    # Least-squares refinement z = px + qy + r on the inliers.
    A = np.c_[inl[:, :2], np.ones(len(inl))]
    pq, *_ = np.linalg.lstsq(A, inl[:, 2], rcond=None)
    n = np.array([-pq[0], -pq[1], 1.]); n /= np.linalg.norm(n)
    k = np.cross(n, [0, 0, 1.]); s = np.linalg.norm(k); cth = n[2]
    if s > 1e-9:
        k /= s
        K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
        R = np.eye(3) + s*K + (1 - cth)*K@K
    else:
        R = np.eye(3)
    cam = np.asarray(cam_xyz, float)
    out = (points - cam) @ R.T + cam
    floor = np.median(((inl - cam) @ R.T + cam)[:, 2])
    out[:, 2] -= floor
    return out, dict(floor_points=int(len(inl)), tilt_deg=float(math.degrees(math.asin(min(1., s)))), shift_m=float(floor))


def floor_clusters(points, expect_xy, search_radius=.30, keep_out=None, *, max_span=.24, bridge_gaps=True):
    """Point indices of separate floor clusters, nearest expect_xy first. Keep the indices for aligned RGB."""
    indices = np.flatnonzero((points[:, 2] > MIN_Z) & (points[:, 2] < MAX_Z))
    p = points[indices]
    in_range = np.linalg.norm(p[:, :2] - expect_xy, axis=1) < search_radius + .15
    indices, p = indices[in_range], p[in_range]
    if keep_out is not None and len(p):
        outside = ~keep_out(p[:, :2])
        indices, p = indices[outside], p[outside]
    if len(p) < 30:
        return []
    lo = p[:, :2].min(0)
    ij = np.floor((p[:, :2] - lo)/GRID).astype(int)
    grid = np.zeros(ij.max(0) + 1, bool)
    grid[ij[:, 0], ij[:, 1]] = True
    if bridge_gaps:
        labels, _ = ndimage.label(ndimage.binary_closing(grid, iterations=1) | grid)
    else:
        labels, _ = ndimage.label(grid, structure=ndimage.generate_binary_structure(2, 2))
    point_labels = labels[ij[:, 0], ij[:, 1]]
    clusters = []
    for k in np.flatnonzero(np.bincount(point_labels) >= 30):
        m = point_labels == k
        c = p[m]
        span = np.ptp(c[:, :2], 0)
        if max_span is not None and max(span) > max_span:  # wall, bin or merged items
            continue
        dist = np.linalg.norm(c[:, :2].mean(0) - expect_xy)
        if dist < search_radius:
            clusters.append((dist, indices[m]))
    clusters.sort(key=lambda entry: entry[0])
    return [indices for _, indices in clusters]


def locate(points, expect_xy, search_radius=.30, keep_out=None):
    """The item cluster nearest expect_xy. keep_out(xy) -> bool mask of points to ignore (the robot itself)."""
    clusters = floor_clusters(points, expect_xy, search_radius, keep_out)
    return estimate_item(points[clusters[0]]) if clusters else None


def estimate_item(c):
    """Estimate pose and dimensions from the ground-aligned points of one floor cluster."""
    height = float(np.percentile(c[:, 2], 97))
    xy = c[:, :2]
    centre = xy.mean(0)
    evals, evecs = np.linalg.eigh(np.cov((xy - centre).T))
    axis = evecs[:, 1] / np.linalg.norm(evecs[:, 1])
    along = (xy - centre) @ axis
    across = (xy - centre) @ np.array([-axis[1], axis[0]])
    length = float(np.percentile(along, 98) - np.percentile(along, 2))
    width = float(np.percentile(across, 98) - np.percentile(across, 2))
    top = c[c[:, 2] > height - .012, :2]           # cap / top face / top ridge: not biased toward the camera
    pose = 'upright' if height > UPRIGHT_MIN_H or length < 1.35*width else 'lying'
    out = dict(pose=pose, height=height, length=length, width=width, points=len(c))
    if pose == 'upright':
        out.update(origin=top.mean(0), axis=axis, yaw=math.atan2(axis[1], axis[0]))
        return out
    # Lying: the axis line runs through the top ridge; the two ends from the extent along the axis.
    mid = top.mean(0)
    t = (xy - mid) @ axis
    a, b = np.percentile(t, 1), np.percentile(t, 99)
    ends = [mid + a*axis, mid + b*axis]
    # The bottom end is the taller one (a bottle's neck and cap are lower than its body).
    near = [c[np.abs(t - e) < .025, 2] for e in (a, b)]
    tall = [np.percentile(z, 90) if len(z) else 0. for z in near]
    bottom = 0 if tall[0] >= tall[1] else 1
    origin, other = ends[bottom], ends[1 - bottom]
    axis = (other - origin) / max(np.linalg.norm(other - origin), 1e-6)
    out.update(origin=origin, axis=axis, yaw=math.atan2(axis[1], axis[0]), length=float(b - a),
               roll=0. if height > .044 else 90.)
    return out


def dock_poses(item, est, heading_now):
    """Base poses for the grasp of the located item: [(x, y, heading, plan)], least turning first."""
    pose = est['pose']
    height = est['height'] if pose == 'upright' and est['height'] < .09 else (est['length'] if pose == 'lying' else None)
    plan = F.plan(item, pose, est.get('roll', 0.), height)
    grip_xy = np.asarray(est['origin']) + plan['along']*np.asarray(est['axis'])
    out = []
    for heading in F.headings(item, pose, math.degrees(est['yaw'])):
        u = np.array([math.cos(heading), math.sin(heading)])
        base = grip_xy - plan['grip'][0]*u - F.JOINT1_X*u
        turn = abs((heading - heading_now + math.pi) % math.tau - math.pi)
        out.append((turn, float(base[0]), float(base[1]), float(heading), plan))
    out.sort(key=lambda o: o[0])
    return [o[1:] for o in out], grip_xy
