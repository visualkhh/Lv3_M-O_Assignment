"""Shared starts and scoring for prompt-only changes in the v9 approach evaluation."""
from itertools import combinations
import math

import numpy as np

import floor_grasp as F

START = (.55, .92, 0.)
SLOTS = ((.36, -.105), (.385, .105))   # grasp points relative to the common base start


def layout(seed, items, records):
    """Cycle through item pairs and swap their sides on every other pass."""
    pairs = list(combinations(items, 2))
    selected = pairs[seed % len(pairs)]
    if (seed // len(pairs)) % 2:
        selected = selected[::-1]
    records = {name: record.copy() for name, record in records.items()}
    for name, record in records.items():
        if name in selected:
            dx, dy = SLOTS[selected.index(name)]
            heading = math.atan2(dy, dx)
            plan = F.plan(name, record['pose'], record['roll_deg'])
            record.update(x_m=START[0] + dx - plan['along']*math.cos(heading),
                          y_m=START[1] + dy - plan['along']*math.sin(heading), yaw_deg=math.degrees(heading))
        else:
            record.update(x_m=1.45, y_m=1.35)
    return selected, records


def visible_pixel(point, camera_to_world, fx, fy, cx=320., cy=240., w=640, h=480):
    """Project a world-space point in Isaac's row-vector, -Z camera convention (None: outside, 20 px margin)."""
    x, y, z, _ = np.append(point, 1.) @ np.linalg.inv(camera_to_world)
    if z >= -1e-3:
        return None
    u, v = cx + fx*x/-z, cy - fy*y/-z
    return [float(u), float(v)] if 20 <= u <= w - 20 and 20 <= v <= h - 20 else None


def same_start(first, second):
    """Compare measured robot, wrist and object poses before reusing the first input."""
    for (p0, q0), (p1, q1) in zip(first, second, strict=True):
        if np.linalg.norm(p0 - p1) > .005 or min(np.linalg.norm(q0 - q1), np.linalg.norm(q0 + q1)) > .012:
            return False
    return True


def approach_choice(base_xy, heading, grasp_points, plans):
    """Which item was in the jaw's expected reach at the end of the drive?"""
    forward = np.array([math.cos(heading), math.sin(heading)])
    errors = {name: float(np.linalg.norm(point - base_xy - (F.JOINT1_X + plans[name]['grip'][0])*forward))
              for name, point in grasp_points.items()}
    best, runner_up = sorted(errors, key=errors.get)[:2]
    selected = best if errors[best] <= .075 and errors[runner_up] - errors[best] >= .025 else None
    return selected, errors


def summarize(results):
    by_seed = {}
    for row in results:
        by_seed.setdefault(row['seed'], []).append(row)
    complete = [rows for rows in by_seed.values() if len(rows) == 2
                and {row['item'] for row in rows} == set(rows[0]['pair']['items'])
                and all(row['pair'].get('scored') for row in rows)
                and rows[0]['pair']['start_rgb'] == rows[1]['pair']['start_rgb']]
    return dict(pairs=len(by_seed), scored_pairs=len(complete),
                both_approached=sum(all(row['pair']['approached_item'] == row['item'] for row in rows) for rows in complete),
                both_grasps_succeeded=sum(all(row['success'] and row['pair']['lifted_items'] == [row['item']]
                                              for row in rows) for rows in complete),
                wrong_item_lifts=sum(any(item != row['item'] for item in row['pair']['lifted_items'])
                                     for rows in complete for row in rows))
