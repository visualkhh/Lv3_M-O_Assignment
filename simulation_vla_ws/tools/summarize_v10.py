#!/usr/bin/env python3
"""Summary of the v10 pipeline (tools/run_v10_pipeline.sh): teacher chunks, training report, student tests.

  python3 tools/summarize_v10.py ~/waffle_mpx/learning_runs/p3-v10 <test results.json ...> <training log>
"""
import collections
import json
from pathlib import Path
import re
import sys

import numpy as np


def pct(values, q):
    return float(np.percentile(values, q)) if len(values) else float('nan')


def teacher(out):
    rows = []
    for f in sorted(out.glob('*/results.json')):
        rows += json.loads(f.read_text())['results']
    if not rows:
        print('teacher: no finished chunk')
        return
    c = collections.defaultdict(lambda: [0, 0])
    skips = collections.Counter()
    absent = pairs = 0
    for r in rows:
        if r.get('absent'):
            absent += bool(r['success'])
            continue
        key = (r['item'], r.get('settled_pose') or r['pose'])
        c[key][1] += 1
        c[key][0] += bool(r['success'])
        if not r['success']:
            skips[re.sub(r'[\d.-]+ ?(mm|deg|s)\b', '#', r.get('reason') or '?')[:70]] += 1
        if (r.get('approach') or {}).get('scene_pair', {}).get('shared_start') and r['success']:
            pairs += 1
    ok = sum(a for a, _ in c.values())
    print(f'teacher: {ok}/{sum(b for _, b in c.values())} grasp demos, {absent} absent demos, {pairs} grasp demos from a shared '
          f'two-item start')
    print('   ' + ', '.join(f'{i} {p} {a}/{b}' for (i, p), (a, b) in sorted(c.items())))
    print('   failures / skips: ' + '; '.join(f'{k} x{n}' for k, n in skips.most_common(8)))
    gaps = [r['camera_gap_m'] for r in rows if r.get('camera_gap_m') is not None and r['success']]
    if gaps:
        print(f'   teacher D435 gap (upright, mm): min {min(gaps)*1000:.1f}, p10 {pct(gaps, 10)*1000:.1f}, median {pct(gaps, 50)*1000:.1f}')


def test(path):
    d = json.loads(path.read_text())
    res = d['results']
    name = path.parent.name
    graspable = [r for r in res if not r.get('absent')]
    absent = [r for r in res if r.get('absent')]
    c = collections.defaultdict(lambda: [0, 0])
    for r in graspable:
        key = (r['item'], r.get('settled_pose') or r['pose'])
        c[key][1] += 1
        c[key][0] += bool(r['success'])
    scored = [r for r in graspable if r.get('frames')]
    print(f'{name}: grasp {sum(r["success"] for r in scored)}/{len(scored)}'
          + (f', absent stayed {sum(r["success"] for r in absent)}/{len(absent)}' if absent else ''))
    print('   ' + ', '.join(f'{i} {p} {a}/{b}' for (i, p), (a, b) in sorted(c.items())))
    false_stop = [r for r in scored if r.get('student_stop')]
    other = [r for r in scored if set(r.get('lifted_items') or []) - {r['item']}]
    print(f'   false stops (said none with the item in view) {len(false_stop)}/{len(scored)}; lifted the other item '
          f'{len(other)}/{len(scored)}')
    if absent:
        missed = [r for r in absent if not r['success']]
        print(f'   missed stops {len(missed)}/{len(absent)}: ' + '; '.join(f'{r["seed"]} "{r.get("instruction", "")}" '
                                                                         f'({r.get("reason", "")})' for r in missed[:6]))
    pairs = [r for r in scored if (r.get('approach') or {}).get('scene_pair', {}).get('shared_start')]
    if pairs:
        print(f'   shared two-item starts: {sum(r["success"] for r in pairs)}/{len(pairs)} grasped the named item')
    up = [r for r in scored if (r.get('settled_pose') or r['pose']) == 'upright' and r.get('camera_gap_m') is not None]
    if up:
        g = [r['camera_gap_m']*1000 for r in up]
        push = [r.get('pushed_before_close_m', 0)*1000 for r in up]
        tilt = [r.get('tilted_before_close_deg', 0) for r in up]
        print(f'   upright D435 gap mm: min {min(g):.1f}, p10 {pct(g, 10):.1f}, median {pct(g, 50):.1f}; '
              f'pushed before close mm p90 {pct(push, 90):.1f} max {max(push):.1f}; tilt deg p90 {pct(tilt, 90):.1f}')
    a = [r['approach']['student_arrival'] for r in scored if (r.get('approach') or {}).get('student_arrival')]
    if a:
        print(f'   where the student stopped: reach error mm median {np.median([x["reach_error_m"] for x in a])*1000:.0f}, '
              f'|.| p90 {pct([abs(x["reach_error_m"]) for x in a], 90)*1000:.0f}; |bearing| deg median '
              f'{np.median([abs(x["bearing_deg"]) for x in a]):.1f}, p90 {pct([abs(x["bearing_deg"]) for x in a], 90):.1f}')
    b = [(abs(r['approach'].get('heading_deg', 0.)), r['success']) for r in scored if r.get('approach')]
    if b:
        print('   success by |start heading offset|: ' + ', '.join(
            f'{lo}-{hi} deg {sum(ok for x, ok in b if lo <= x < hi)}/{sum(lo <= x < hi for x, _ in b)}'
            for lo, hi in ((0, 10), (10, 25), (25, 35), (35, 90))))


def main():
    out = Path(sys.argv[1])
    teacher(out)
    for arg in sys.argv[2:]:
        p = Path(arg)
        if p.suffix == '.log' and p.exists():
            for line in p.read_text().splitlines():
                if line.startswith(('final chunk error', 'absent frames', 'saved')) or 'demonstrations:' in line:
                    print(line[:3000])
        elif p.name == 'results.json' and p.exists():
            test(p)


if __name__ == '__main__':
    main()
