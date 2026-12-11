#!/usr/bin/env python3
"""CRUSHED-INDEX C9 (a) M2: gripper mask for the 12-09 crushed captures (gripper open +.0145 rad).

Same method as the 12-07 mask (orbit_train_index_v1.gripper_mask): every 25th rgb PNG of the source lap (sorted, all phases),
V (HSV) < 70, dark in >= 95 % of them. Source = ONE folder only (run_1209_1814, Lv3 M2); the other folders are checked
against this mask by crushed_index_v2.py draft (C9 limits unchanged), never used to build it.
M3: every frame of the three 12-09 folders must have gripper joint within .0145 +- .002 rad, else stop.
Writes artifacts/crushed_index_v2/gripper_mask_1209_open.png + .json once (no overwrite).
    python3 lessons/13-react/make_gripper_mask_1209.py
"""
import hashlib, json, sys
from pathlib import Path
import numpy as np
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
MULTI = REPO / 'artifacts/orbit_multi_v1'
OUT = REPO / 'artifacts/crushed_index_v2'
SRC = 'run_1209_1814'
CHECK = ('run_1209_1814', 'run_1209_1826', 'run_1209_1838')
STEP, V_DARK, FRAC = 25, 70, .95                 # orbit_train_index_v1.gripper_mask
GRIP, GRIP_TOL = .0145, .002                     # Lv3 M3


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def lap_dir(run):
    ds = [d for d in (MULTI / run).iterdir() if d.is_dir()]
    if len(ds) != 1:
        sys.exit(f'stop: {run} has {len(ds)} lap folders')
    return ds[0]


def main():
    png, meta = OUT / 'gripper_mask_1209_open.png', OUT / 'gripper_mask_1209_open.json'
    if png.exists() or meta.exists():
        sys.exit('stop: mask exists (no overwrite)')
    grip = {}
    for run in CHECK:
        g = [json.loads(x)['joints'][4] for x in (lap_dir(run) / 'frames.jsonl').read_text().splitlines() if x.strip()]
        grip[run] = dict(n=len(g), min=round(min(g), 5), max=round(max(g), 5), ok=all(abs(v - GRIP) <= GRIP_TOL for v in g))
    if not all(v['ok'] for v in grip.values()):
        sys.exit(f'stop: gripper joint outside {GRIP} +- {GRIP_TOL} (M3): {grip}')
    d = lap_dir(SRC)
    files = sorted((d / 'rgb').glob('*.png'))[::STEP]
    acc = None
    for p in files:
        v = np.asarray(Image.open(p).convert('HSV'))[..., 2] < V_DARK
        acc = v.astype(np.int32) if acc is None else acc + v
    m = acc >= FRAC * len(files)
    OUT.mkdir(parents=True, exist_ok=True)
    Image.fromarray((m * 255).astype(np.uint8)).save(png)
    a = np.argwhere(m)
    meta.write_text(json.dumps(dict(
        schema='gripper_mask_1209_open_v1', lv3='CRUSHED C9 (a) M2/M3 12-09', source_run=SRC, source_lap=d.name,
        method=dict(step=STEP, v_dark=V_DARK, frac=FRAC, same_as='orbit_train_index_v1.gripper_mask'), n_frames=len(files),
        frames=[p.name for p in files], mask_px=int(m.sum()), bbox_rc=[a.min(0).tolist(), a.max(0).tolist()] if len(a) else None,
        gripper_joint=grip, mask_sha256=sha(png), script_sha256=sha(__file__),
        note='the source lap is not evidence for its own mask (M2); 1826/1838 are checked in crushed_index_v2 draft'),
        indent=1, ensure_ascii=False))
    print('mask', png, sha(png)[:8], 'px', int(m.sum()), 'frames', len(files), 'grip', {k: (v['min'], v['max']) for k, v in grip.items()})


if __name__ == '__main__':
    main()
