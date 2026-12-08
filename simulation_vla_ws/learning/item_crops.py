"""Cut every floor object out of the saved real observation frames (dock-*/look*.npz) for a labelled item dataset.

Each look holds the wrist D435 colour frame and aligned depth at the observation pose. The objects are found the
same way as precise_dock.target_scene (floor clusters in depth), then cropped from the colour frame with the
rule classifier's answer (item_identity.decide) as a first guess. That guess is not ground truth: a person checks
the contact sheet and corrects labels.json before anything learns from it.

  python3 learning/item_crops.py [--runs ~/waffle_mpx/learning_runs] [--out ~/waffle_mpx/learning_runs/real-item-crops]

Writes OUT/crops/NNN.jpg, OUT/labels.json and OUT/sheet-*.jpg (numbered tiles: auto label, then source).
"""
import argparse
import json
import math
from pathlib import Path
import sys
import warnings

import numpy as np
from PIL import Image, ImageDraw, ImageFont

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
import item_locator as L        # noqa: E402
import item_identity as I       # noqa: E402
import precise_dock as D        # noqa: E402

FONT = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
TILE, COLS, ROWS = 200, 6, 5
KOREAN = {**I.KOREAN, None: '?'}


def objects(look, line):
    """[(bbox (u0, v0, u1, v1), identity or None, est)] for one saved look."""
    depths, K, cam_T, pose, rgb = look['depth'], look['K'], look['cam_T'], look['pose'], look['rgb']
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        depth = np.nanmedian(depths, 0) if len(depths) > 1 else depths[0]
    d0 = np.nan_to_num(depth, nan=0.)
    pts = L.depth_to_points(d0, *K, cam_T, usd=False)
    v, u = np.mgrid[0:d0.shape[0]:2, 0:d0.shape[1]:2]
    sub = d0[::2, ::2]
    ok = np.isfinite(sub) & (sub > .05) & (sub < 3.)
    pixels = np.stack([u[ok], v[ok]], 1)
    pts, _ = L.level_floor(pts, cam_T[:3, 3])
    x, y, yaw = pose
    centre = np.array([x, y]) + D.BASE_CENTER*np.array([math.cos(yaw), math.sin(yaw)])
    keep_out = lambda xy: np.linalg.norm(xy - centre, axis=1) < D.BASE_RADIUS + .02   # noqa: E731
    xy = pts[:, :2] - pose[:2]
    forward = xy @ np.array([math.cos(yaw), math.sin(yaw)])
    lateral = xy @ np.array([-math.sin(yaw), math.cos(yaw)])
    keep = ~((forward > .17) & (forward < D.VIEW_NEAR) & (np.abs(lateral) < .10) & (pts[:, 2] > .17))   # near finger
    pts, pixels = pts[keep], pixels[keep]
    out = []
    expect = np.asarray(line.get('expect_xy') or (np.array([x, y]) + .45*np.array([math.cos(yaw), math.sin(yaw)])))
    for indices in L.floor_clusters(pts, expect, np.inf, keep_out, max_span=None, bridge_gaps=False):
        if len(indices) < D.MIN_POINTS:
            continue
        cloud = pts[indices]
        est = L.estimate_item(cloud)
        if est['height'] < D.MIN_HEIGHT or (est['width'] < D.MIN_WIDTH and est['length'] < .06):
            continue
        identity = None
        if D.MIN_WIDTH <= est['width'] <= D.JAW_OPEN and max(np.ptp(cloud[:, :2], axis=0)) <= .24 and I.whole_item(est):
            sample = cloud[:, 2] > .010
            su, sv = pixels[indices[sample]].T
            identity = I.decide(est, rgb[sv, su], sample_z=cloud[sample, 2], image_rows=sv)
        pu, pv = pixels[indices].T
        out.append(((int(pu.min()), int(pv.min()), int(pu.max()) + 2, int(pv.max()) + 2), identity, est))
    return out


def square(bbox, shape, pad=.25):
    u0, v0, u1, v1 = bbox
    side = max(u1 - u0, v1 - v0) * (1 + 2*pad)
    cu, cv = (u0 + u1)/2, (v0 + v1)/2
    h, w = shape[:2]
    side = min(side, h, w)
    a = int(np.clip(cu - side/2, 0, w - side)); b = int(np.clip(cv - side/2, 0, h - side))
    return a, b, a + int(side), b + int(side)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--runs', type=Path, default=Path.home()/'waffle_mpx/learning_runs')
    p.add_argument('--out', type=Path, default=Path.home()/'waffle_mpx/learning_runs/real-item-crops')
    args = p.parse_args()
    (args.out/'crops').mkdir(parents=True, exist_ok=True)
    labels, n_looks = [], 0
    for run in sorted(args.runs.glob('dock-*')):
        lines = {}
        if (run/'dock.jsonl').exists():
            for text in (run/'dock.jsonl').read_text().splitlines():
                row = json.loads(text)
                lines.setdefault(row.get('tag'), row)
        for path in sorted(run.glob('look*.npz')):
            look = np.load(path)
            if 'rgb' not in look.files or look['rgb'].ndim != 3:   # one look saved an empty colour frame
                continue
            n_looks += 1
            line = lines.get(path.stem, {})
            rgb = look['rgb']
            for k, (bbox, ident, est) in enumerate(objects(look, line)):
                n = len(labels)
                Image.fromarray(rgb).crop(square(bbox, rgb.shape)).save(args.out/'crops'/f'{n:03d}.jpg', quality=92)
                labels.append(dict(
                    id=n, source=f'{run.name}/{path.name}', object=k, bbox=bbox,
                    requested=line.get('item'), instruction=line.get('requested_instruction'),
                    auto=dict(item=ident['item'], pose=ident['pose'], p=round(ident['p'], 3), sure=bool(ident['sure']))
                    if ident else None,
                    size_mm=dict(height=round(est['height']*1000), length=round(est['length']*1000),
                                 width=round(est['width']*1000), pose=est['pose']),
                    label=None))     # filled in by a person: {"item": ..., "pose": ...} or "not_item"
    (args.out/'labels.json').write_text(json.dumps(labels, ensure_ascii=False, indent=1) + '\n')

    font, small = ImageFont.truetype(FONT, 17), ImageFont.truetype(FONT, 12)
    per = COLS*ROWS
    for s in range(0, len(labels), per):
        sheet = Image.new('RGB', (COLS*TILE, ROWS*(TILE + 44)), 'white')
        draw = ImageDraw.Draw(sheet)
        for j, rec in enumerate(labels[s:s + per]):
            c, r = j % COLS, j // COLS
            x0, y0 = c*TILE, r*(TILE + 44)
            sheet.paste(Image.open(args.out/'crops'/f"{rec['id']:03d}.jpg").resize((TILE - 6, TILE - 6)), (x0 + 3, y0 + 3))
            a = rec['auto']
            text = f"#{rec['id']} " + (f"{KOREAN[a['pose']]} {KOREAN[a['item']]} {a['p']:.2f}" + ('' if a['sure'] else ' ?')
                                       if a else '판별 없음')
            colour = 'black' if a and a['sure'] else '#c0392b'
            draw.text((x0 + 4, y0 + TILE - 1), text, font=font, fill=colour)
            z = rec['size_mm']
            draw.text((x0 + 4, y0 + TILE + 22), f"{rec['source'][5:20]} 높이{z['height']} 길이{z['length']}",
                      font=small, fill='#555')
        sheet.save(args.out/f'sheet-{s//per + 1}.jpg', quality=90)
    print(f'{n_looks} looks with colour, {len(labels)} objects -> {args.out}')


if __name__ == '__main__':
    main()
