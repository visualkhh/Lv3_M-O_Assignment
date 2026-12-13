"""Clearance between the wrist (D435, its bracket, the gripper body) and an upright item during the side grasp.

The camera is fixed to link5, so relative to the fingertip centre (end_effector_link, which sits on the item axis
at the close) its position depends only on the tool pitch. The reach r only changes the arm shape (joint limits,
sag). For each pitch / grip height this sweeps the vertical descent from `pre` (grip + 55 mm) down to the grip
and reports the smallest gap between any wrist collider and the item (PET: octagon taken at its circumscribed
radius, carton: its box held across the 37 mm faces), plus joint margins and the lowest finger point.

Why (2026-12-07, v9-real-1207-143645): the upright PET plan (z 65 mm, pitch 0.45) leaves the D435 a few mm from
the bottle; on the real arm the pitch ran 0.1 rad steeper while closing and the PET cap touched the camera.

  python3 tools/upright_clearance.py [--pitch-error 0.10]
"""
import argparse
import itertools
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'learning'), str(ROOT/'sim')]
import floor_grasp as F     # noqa: E402
import real_arm as R        # noqa: E402

TOOL_X = .126               # end_effector_link along link5 from joint4

# PET (tools/build_usd.py, octagon measured 2026-12-07): body to 95 mm (circumscribed radius 26.4), shoulder to
# 115 (neck radius 15), neck to 120, collar 120-128 r 18, red cap 128-153 r 17.5, nozzle 153-173 r 11.5.
PET_R = .0528 / 2
PET = [(0., PET_R), (.095, PET_R), (.105, .55*.015 + .45*PET_R), (.115, .015), (.120, .015), (.120, .018), (.128, .018),
       (.128, .0175), (.153, .0175), (.153, .0115), (.173, .0115)]
CAN = [(0., .02625), (.133, .02625)]
CARTON = (.050, .037, .118)  # x (toward the robot), y (between the jaws), height


def link5_boxes():
    """Wrist colliders as (centre, half sizes, rotation) in the link5 frame (x along link5, z up at pitch 0)."""
    zero = dict(joint1=0., joint2=0., joint3=0., joint4=0.)
    T = np.linalg.inv(R.UrdfChain('link5').fk(zero)) @ R.UrdfChain('camera_link').fk(zero)
    cam_c = (T @ np.r_[-.008225, -.0175, 0., 1.])[:3]
    boxes = {'D435': (cam_c, np.array([.02505, .09, .025])/2, T[:3, :3])}
    # Merged bracket and screws, axis-aligned bounds in link5 from the converted robot (waffle.usda colliders).
    for name, lo, hi in (('bracket', (.0160, -.041, .0378), (.0465, .041, .0870)),
                         ('screws', (.0204, -.026, .0328), (.0420, .026, .0811)),
                         ('gripper body', (-.0200, -.0643, -.023), (.0684, .0643, .0378))):
        lo, hi = np.array(lo), np.array(hi)
        boxes[name] = ((lo + hi)/2, (hi - lo)/2, np.eye(3))
    return boxes


def surface(centre, half, rot, step=.003):
    pts = []
    for axis in range(3):
        others = [i for i in range(3) if i != axis]
        g = [np.linspace(-half[i], half[i], max(2, int(2*half[i]/step) + 1)) for i in others]
        for sign in (-1, 1):
            for a, b in itertools.product(*g):
                p = np.zeros(3); p[axis] = sign*half[axis]; p[others[0]] = a; p[others[1]] = b
                pts.append(p)
    return centre + np.array(pts) @ rot.T


def radius(profile, z):
    zs, rs = zip(*profile)
    return np.interp(z, zs, rs, left=np.nan, right=np.nan)


def gap_round(h, y, z, profile):
    """Distance from points (h along the reach from the item axis, y lateral, z above the floor) to a round item."""
    top = profile[-1][0]
    rho = np.hypot(h, y)
    r = radius(profile, np.clip(z, 0., top))
    d_side = rho - r
    above = z > top
    return np.where(above, np.hypot(np.maximum(0., rho - profile[-1][1]), z - top), d_side)


def gap_box(h, y, z, box):
    sx, sy, sz = box[0]/2, box[1]/2, box[2]
    dx = np.maximum(np.abs(h) - sx, 0.); dy = np.maximum(np.abs(y) - sy, 0.); dz = np.maximum(z - sz, 0.)
    inside = (np.abs(h) <= sx) & (np.abs(y) <= sy) & (z <= sz)
    return np.where(inside, -np.minimum.reduce([sx - np.abs(h), sy - np.abs(y), sz - z]), np.sqrt(dx*dx + dy*dy + dz*dz))


def clearance(pitch, grip_z, item, boxes, offset=0., pre=.055):
    """Smallest gap (m) and which part, over the descent from grip_z + pre to grip_z (item axis at tool + offset)."""
    best = (np.inf, None, None)
    for name, (c, half, rot) in boxes.items():
        p = surface(c, half, rot)
        h0 = (p[:, 0] - TOOL_X)*math.cos(pitch) + p[:, 2]*math.sin(pitch) - offset
        v = -(p[:, 0] - TOOL_X)*math.sin(pitch) + p[:, 2]*math.cos(pitch)
        for lift in np.linspace(0., pre, 12):
            z = grip_z + lift + v
            g = gap_box(h0, p[:, 1], z, CARTON) if item == 'carton' else gap_round(h0, p[:, 1], z, PET if item == 'pet' else CAN)
            i = int(np.nanargmin(g))
            if g[i] < best[0]:
                best = (float(g[i]), name, lift)
    return best


def joints(r, grip_z, pitch):
    q = F.ik(r, grip_z - F.SHOULDER_Z, pitch)
    if q is None:
        return None, -np.inf
    margin = float(np.min(np.minimum(q - F.LIMITS[:, 0], F.LIMITS[:, 1] - q)))
    return q, margin


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pitch-error', type=float, default=.10, help='Real wrist pitch excess while closing, rad')
    ap.add_argument('--low-error', type=float, default=.020, help='Real fingertip drop below the plan while closing, m')
    ap.add_argument('--near-error', type=float, default=.010, help='Item axis nearer the robot than the tool point, m')
    args = ap.parse_args()
    boxes = link5_boxes()
    cam = {'D435': boxes['D435']}
    print('D435 / wrist gap: smallest distance (mm) to the item over the descent (pre +55 mm -> grip).')
    print(f'real: wrist pitched +{args.pitch_error:.2f} rad, tip {args.low_error*1000:.0f} mm lower, item '
          f'{args.near_error*1000:.0f} mm nearer (v9-real-1207-143645 while closing). '
          'Joint margin: best of r 0.29 / 0.30 / 0.31 (0.05 needed).\n')
    for item, z0, zs in (('pet', .065, (.055, .065, .075)), ('carton', .075, (.065, .075, .085)),
                         ('can', .065, (.055, .065, .075))):
        print(f'== {item} (plan now: z {z0*1000:.0f} mm, pitch 0.45) ==')
        print(' pitch grip z | D435 plan | D435 real | wrist real (part)   | joint margin (r) | finger low mm')
        for pitch in (.25, .30, .35, .40, .45):
            for grip_z in zs:
                d_plan = clearance(pitch, grip_z, item, cam)[0]
                d_real = clearance(pitch + args.pitch_error, grip_z - args.low_error, item, cam, -args.near_error)[0]
                w_real, part, _ = clearance(pitch + args.pitch_error, grip_z - args.low_error, item, boxes,
                                            -args.near_error)
                margin, r_best, q_best = max((joints(r, grip_z, pitch)[1], r, joints(r, grip_z, pitch)[0])
                                             for r in (.29, .30, .31))
                low = F.finger_lowest(*q_best[1:4])[1]*1000 if q_best is not None else float('nan')
                mark = ' <- now' if abs(pitch - .45) < 1e-9 and abs(grip_z - z0) < 1e-9 else ''
                print(f' {pitch:.2f}  {grip_z*1000:4.0f}  | {d_plan*1000:+6.1f}    | {d_real*1000:+6.1f}    |'
                      f' {w_real*1000:+6.1f} ({part:<12}) | {margin:+.3f} ({r_best:.2f})    | {low:5.1f}{mark}')
        print()


if __name__ == '__main__':
    main()
