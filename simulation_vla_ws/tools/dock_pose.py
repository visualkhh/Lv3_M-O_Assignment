"""Print the docking pose (base_footprint x, y, heading) the teacher uses for one item of a round.

Use it to start sim/project3_scene.py beside an item (--start X Y YAW_DEG) when testing
learning/ros_student.py over ROS, or as the Nav2 / docking goal on the real robot.

  ~/isaacsim6_venv/bin/python tools/dock_pose.py --seed 280 --item can_slim
"""
import argparse
import json
import math
from pathlib import Path
import sys

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'tools'), str(ROOT/'sim')]
import floor_grasp as F                       # noqa: E402
from build_usd import WALL_SEGMENTS, WALL_T   # noqa: E402
from draw_round import draw                   # noqa: E402

ITEM_RADIUS = {'can_slim': .072, 'pet_bottle': .090, 'paper_pack': .064}
BASE_CENTER, BASE_RADIUS = -.064, .19


def segment_distance(p, a, b):
    ab, ap = b - a, p - a
    t = np.clip(ap @ ab / (ab @ ab), 0, 1)
    return float(np.linalg.norm(ap - t * ab))


def dock(records, item):
    record = records[item]
    plan = F.plan(item, record['pose'], record['roll_deg'])
    yaw = math.radians(record['yaw_deg'])
    axis = np.array([math.cos(yaw), math.sin(yaw)]) if record['pose'] == 'lying' else np.zeros(2)
    grip = np.array([record['x_m'], record['y_m']]) + plan['along'] * axis
    others = [(n, np.array([r['x_m'], r['y_m']])) for n, r in records.items() if n != item]
    best = None
    for heading in F.headings(item, record['pose'], record['yaw_deg']):
        u = np.array([math.cos(heading), math.sin(heading)])
        base = grip - plan['grip'][0] * u - F.JOINT1_X * u
        centre = base + BASE_CENTER * u
        walls = min(segment_distance(centre, np.array([x1, y1]) / 1000, np.array([x2, y2]) / 1000)
                    for _, x1, y1, x2, y2 in WALL_SEGMENTS) - WALL_T / 2000
        near = min((np.linalg.norm(centre - p) - ITEM_RADIUS[n] for n, p in others), default=9.)
        clearance = min(walls, near) - BASE_RADIUS
        if best is None or clearance > best[0]:
            best = (clearance, heading, base)
    return record, plan, best


if __name__ == '__main__':
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--seed', type=int, required=True)
    p.add_argument('--item', choices=['can_slim', 'pet_bottle', 'paper_pack'], required=True)
    args = p.parse_args()
    records = {r['item']: r for r in draw(args.seed)}
    record, plan, (clearance, heading, base) = dock(records, args.item)
    item_ko = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩'}[args.item]
    pose_ko = {'upright': '세워진', 'lying': '누워 있는'}[record['pose']]
    print(json.dumps(dict(seed=args.seed, item=args.item, pose=record['pose'], clearance_m=round(clearance, 3),
                          start=[round(float(base[0]), 4), round(float(base[1]), 4), round(math.degrees(heading), 2)],
                          instruction=f'{pose_ko} {item_ko}을 집어 들어 올려'), ensure_ascii=False))
