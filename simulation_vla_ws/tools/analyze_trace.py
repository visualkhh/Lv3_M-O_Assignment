#!/usr/bin/env python3
"""Clearances in a real student run (learning/ros_student.py --trace DIR), from the measured joint states.

For a run with the item placed where the student was trained (tools/placement_view.py), reports
  - the lowest finger-end height above the floor and when it happened,
  - the smallest gap between the wrist D435 body and the item top while the camera is over the item,
  - when the gripper was told to close, how far it closed, joint1 travel, skipped decisions and floor-guard hits.
The joint states already contain the sag the encoders see; gear play and bracket flex are not seen (about
+-6 mm at the fingertips), so treat finger gaps under 10 mm as contact risk. The camera body is a 25 mm box
approximation: a run the user saw the D435 touch an upright carton (real-1203-2019) reads +14 mm, so camera
gaps under 20 mm count as contact.

  python3 tools/analyze_trace.py --item paper_pack --pose upright          # newest run
  python3 tools/analyze_trace.py ~/waffle_mpx/learning_runs/real-1204-1530 --item paper_pack --pose upright
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'sim'))
import floor_grasp as F   # noqa: E402

# (top height, half extent across the arm plane, half extent along it) of each item as the student meets it
SIZE = {('can_slim', 'upright'): (.133, .026, .026), ('pet_bottle', 'upright'): (.173, .026, .026),
        ('paper_pack', 'upright'): (.118, .019, .025), ('can_slim', 'lying'): (.0525, .026, .067),
        ('pet_bottle', 'lying'): (.049, .026, .087), ('paper_pack', 'lying'): (.050, .019, .059)}


def camera_corners(j2, j3, j4):
    """Wrist D435 body (25 x 25 mm in the arm plane) corners as (r, z): same geometry as the grasp planner."""
    p = j2 + j3 + j4
    w = np.array([.024*math.cos(j2) + .128*math.sin(j2) + .124*math.cos(j2 + j3),
                  F.SHOULDER_Z - .024*math.sin(j2) + .128*math.cos(j2) - .124*math.sin(j2 + j3)])
    x5, z5 = np.array([math.cos(p), -math.sin(p)]), np.array([math.sin(p), math.cos(p)])
    q = p + .5236
    cx, cz = np.array([math.cos(q), -math.sin(q)]), np.array([math.sin(q), math.cos(q)])
    cam = w + .0431*x5 + .0706*z5
    return [cam + a*cx + b*cz for a in (-.0125, .0125) for b in (-.0125, .0125)]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('trace', type=Path, nargs='?', help='Trace folder (default: the newest one in ~/waffle_mpx/learning_runs)')
    p.add_argument('--item', required=True, choices=['can_slim', 'pet_bottle', 'paper_pack'])
    p.add_argument('--pose', required=True, choices=['upright', 'lying'])
    p.add_argument('--lying-height', type=float, help='Carton lying on its 50 mm face: 0.037 (default 0.050)')
    args = p.parse_args()
    if args.trace is None:
        runs = [d.parent for d in (Path.home()/'waffle_mpx/learning_runs').glob('*/trace.jsonl')]
        args.trace = max(runs, key=lambda d: (d/'trace.jsonl').stat().st_mtime)
    rows = [json.loads(line) for line in (args.trace/'trace.jsonl').read_text().splitlines()]
    top, half_across, half_along = SIZE[(args.item, args.pose)]
    if args.lying_height:
        top = args.lying_height
    centre_r = F.plan(args.item, args.pose, 90. if args.lying_height and args.lying_height < .044 else 0.)['grip'][0]
    t = np.array([r['real_elapsed'] if 'real_elapsed' in r else r['elapsed'] for r in rows])
    q = np.array([r['state'][2:7] for r in rows])
    tips = np.array([F.finger_end(*j[1:4]) for j in q])
    k = int(tips[:, 1].argmin())
    cam_gap = []
    for j in q:
        over = [c[1] - top for c in camera_corners(*j[1:4]) if centre_r - half_along - .01 < c[0] < centre_r + half_along + .01]
        cam_gap.append(min(over) if over else np.nan)
    cam_gap = np.array(cam_gap)
    close = next((i for i, r in enumerate(rows) if r['sent'] and r['sent'][6] < 0), None)
    print(f'{args.trace.name}: {len(rows)} decisions over {t[-1]:.1f} s, skipped {sum(r["sent"] is None for r in rows)}, '
          f'floor guard {sum(bool(r.get("floor_guard")) for r in rows)}, slowest student clock {min(r.get("clock_rate", 1) for r in rows):.2f}')
    print(f'  lowest finger ends: {tips[k, 1]*1000:+.0f} mm above the floor at {t[k]:.1f} s (r {tips[k, 0]*1000:.0f} mm)'
          + ('   <- CONTACT RISK' if tips[k, 1] < .010 else ''))
    if np.isfinite(cam_gap).any():
        i = int(np.nanargmin(cam_gap))
        print(f'  camera body over the item: smallest gap {cam_gap[i]*1000:+.0f} mm at {t[i]:.1f} s (item top {top*1000:.0f} mm)'
              + ('   <- CONTACT RISK' if cam_gap[i] < .010 else ''))
    else:
        print('  camera body never over the item')
    if close is not None:
        print(f'  close commanded at {t[close]:.1f} s with the finger ends {tips[close, 1]*1000:.0f} mm up, r {tips[close, 0]*1000:.0f} mm '
              f'(item centre planned at r {centre_r*1000:.0f} mm); final gripper {q[-1, 4]*1000:+.1f} mm')
    else:
        print('  the gripper was never told to close')
    print(f'  joint1 range {q[:, 0].min():+.3f} .. {q[:, 0].max():+.3f} rad')


if __name__ == '__main__':
    main()
