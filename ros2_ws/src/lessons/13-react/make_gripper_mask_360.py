#!/usr/bin/env python3
"""CAPTURE-360: gripper mask for the REAL 640x360 crushed captures (artifacts/orbit_multi_360). Same method as the 12-07 and
12-09 masks (every 25th rgb PNG of the source lap, sorted, all phases; V (HSV) < 70; dark in >= 95 % of them).

Source = ONE lap, chosen by rule (not by eye): the usable lap (crushed_index_v3_360.collect, I2 checks) that started first.
Lv3 M2: that lap is not evidence for its own mask; crushed_index_v3_360 draft checks every other lap against it (C9).
M3: every frame of every usable lap must have its gripper joint within .002 rad of the source lap median, else stop.
Writes artifacts/crushed_index_v3_360/gripper_mask_360.png + .json once (no overwrite). Run after ALL photos are copied.
    python3 lessons/13-react/make_gripper_mask_360.py
"""
import hashlib, json, sys
from pathlib import Path
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crushed_index_v3_360 as CI   # noqa: E402

STEP, V_DARK, FRAC = 25, 70, .95     # orbit_train_index_v1.gripper_mask / make_gripper_mask_1209


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def choose(good):
    """good = [(dir, info)] -> (dir, info) of the earliest started lap (ties: run name, lap name)."""
    return min(good, key=lambda x: (str(x[1].get('started') or '9999'), x[0].parent.name, x[0].name))


def main():
    png, meta = CI.MASK, CI.MASK_META
    if png.exists() or meta.exists():
        raise CI.Stop('mask exists (no overwrite)')
    good, bad, _ = CI.collect()
    for b in bad:
        print('not usable', b['run'], b['lap'], b['why'])
    if len(good) < 2:
        raise CI.Stop(f'{len(good)} usable 360 lap(s): the source lap plus at least one other lap are needed (M2)')
    d, info = choose(good)
    g_src = [json.loads(x)['joints'][4] for x in (d / 'frames.jsonl').read_text().splitlines() if x.strip()]
    med = float(np.median(g_src))
    grip = {}
    for dd, _ in good:
        g = [json.loads(x)['joints'][4] for x in (dd / 'frames.jsonl').read_text().splitlines() if x.strip()]
        grip[f'{dd.parent.name}/{dd.name}'] = dict(n=len(g), min=round(min(g), 5), max=round(max(g), 5),
                                                   ok=all(abs(v - med) <= CI.GRIP_TOL for v in g))
    if not all(v['ok'] for v in grip.values()):
        raise CI.Stop(f'gripper joint outside {med:.5f} +- {CI.GRIP_TOL} (M3): {grip}')
    files = sorted((d / 'rgb').glob('*.png'))[::STEP]
    acc = None
    for p in files:
        im = Image.open(p)
        if im.size != CI.SIZE:
            raise CI.Stop(f'{p} is {im.size}, not {CI.SIZE}')
        v = np.asarray(im.convert('HSV'))[..., 2] < V_DARK
        acc = v.astype(np.int32) if acc is None else acc + v
    m = acc >= FRAC * len(files)
    png.parent.mkdir(parents=True, exist_ok=True)
    Image.fromarray((m * 255).astype(np.uint8)).save(png)
    a = np.argwhere(m)
    meta.write_text(json.dumps(dict(
        schema='gripper_mask_360_v1', why='CAPTURE-360: 640x360 shows 80 px more on each side than 640x480 -> new mask from the 360 photos',
        source_run=d.parent.name, source_lap=d.name, source_started=info.get('started'), rule='earliest started usable lap',
        gripper_median=round(med, 6), gripper_joint=grip, gripper_1209_open=.0145,
        method=dict(step=STEP, v_dark=V_DARK, frac=FRAC, same_as='orbit_train_index_v1.gripper_mask'), n_frames=len(files),
        frames=[p.name for p in files], mask_px=int(m.sum()), bbox_rc=[a.min(0).tolist(), a.max(0).tolist()] if len(a) else None,
        mask_sha256=sha(png), script_sha256=sha(__file__), index_code_sha256=sha(CI.__file__),
        not_usable=[dict(run=b['run'], lap=b['lap'], why=b['why']) for b in bad],
        note='the source lap is not evidence for its own mask (M2); every other usable lap is checked in crushed_index_v3_360 draft'),
        indent=1, ensure_ascii=False))
    print('mask', png, sha(png)[:8], 'px', int(m.sum()), 'frames', len(files), 'source', d.parent.name, d.name,
          'grip median', round(med, 5))


if __name__ == '__main__':
    main()
