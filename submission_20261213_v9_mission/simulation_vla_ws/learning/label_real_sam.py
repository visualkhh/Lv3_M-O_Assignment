"""Label real frames from tools/capture_detect.py with SAM 2 'segment everything' first, depth second
(2026-12-09: learning/label_real.py found items as depth clusters, so items touching each other merged into one
cluster and 0 of 47 frames passed; SAM's whole-scene masks keep touching items apart).

Per frame:
  1. SAM 2 segments the whole image (no prompts): floor, gripper fingers, boxes and each item get their own mask
  2. depth -> base_footprint points, floor levelled (label_real.frame_points); per mask: height above the floor
     (p95) and floor footprint. Item = 15-190 mm tall with a 25-200 mm footprint; bigger (cardboard boxes, walls),
     flat (carpet patches) and depthless dark masks at the image bottom (fingers) are dropped
  3. masks mostly inside a bigger item mask (a PET cap, a label) are merged into it
  4. the session's item types are assigned by colour (red can, yellow carton, pale PET), best overall assignment
  5. pose from the height (upright > 85 mm) is checked against the session's pose
A frame is kept only when the count, colours and poses all fit; otherwise it goes to review with the reason.

  PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/label_real_sam.py \
      /data/detect/real/raw/* [--out /data/detect/real/labeled_sam]
      -> <out>/<session>/{images, labels, review/{ok,bad}, sheet_ok_NN.jpg, sheet_bad.jpg, summary.json}
"""
import argparse
import json
import sys
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
from detect_dataset import CLASSES, link, polygon   # noqa: E402
from label_real import frame_points, sheet           # noqa: E402

# colour features: fractions of the mask's pixels (OpenCV HSV, H 0-180)
PROTO = {'can_slim': np.array([.55, .02, .20, .02]), 'paper_pack': np.array([.15, .40, .15, .02]),
         'pet_bottle': np.array([.08, .01, .60, .10])}
UPRIGHT_H = .085


def features(hsv, mask):
    h, s, v = [c[mask].astype(np.float32) for c in cv2.split(hsv)]
    n = max(1, len(h))
    red = ((h < 9) | (h > 168)) & (s > 110) & (v > 50)
    yellow = (h >= 20) & (h <= 34) & (s > 110) & (v > 90)     # cardboard boxes are H 14-17
    pale = (s < 60) & (v > 115)
    blue = (h >= 85) & (h <= 115) & (s > 40) & (v > 80)
    return np.array([red.sum(), yellow.sum(), pale.sum(), blue.sum()], np.float32)/n


def score(f, t):
    return float(np.exp(-np.sum((f - PROTO[t])**2)/(2*.12**2)))


def label_frame(rgb, depth_m, K, cam_T, items, sam, args):
    h, w = rgb.shape[:2]
    pts, pixels, _ = frame_points(depth_m, K, cam_T)
    owner = np.full((h, w), -1, np.int32)
    res = sam(rgb[:, :, ::-1], verbose=False)[0]
    masks = res.masks.data.cpu().numpy().astype(bool) if res.masks is not None else np.zeros((0, h, w), bool)
    if masks.shape[1:] != (h, w):
        masks = np.stack([cv2.resize(m.astype(np.uint8), (w, h), interpolation=cv2.INTER_NEAREST) > 0 for m in masks])
    hsv = cv2.cvtColor(rgb, cv2.COLOR_RGB2HSV)
    u, v = pixels[:, 0].astype(int), pixels[:, 1].astype(int)
    cands, reasons = [], []
    for k, m in enumerate(sorted(masks, key=lambda a: -a.sum())):
        area = int(m.sum())
        if area < args.min_area or area > .25*h*w:
            continue
        inside = m[v, u]
        p = pts[inside]
        ys, xs = np.nonzero(m)
        border = xs.min() <= 1 or ys.min() <= 1 or xs.max() >= w - 2 or ys.max() >= h - 2
        if len(p) < max(20, .05*area):
            continue                                     # fingers (too near for depth), black shadows
        height = float(np.percentile(p[:, 2], 95))
        # p5-p95 extent: flying depth pixels at the item edges reach far behind it (ptp 270 mm on a 48 mm carton)
        span = float(max(np.percentile(p[:, 0], 95) - np.percentile(p[:, 0], 5),
                         np.percentile(p[:, 1], 95) - np.percentile(p[:, 1], 5)))
        if not (.015 < height < .19 and .025 < span < .20):
            continue
        cands.append(dict(mask=m, height=height, span=span, border=border, f=features(hsv, m)))
    # SAM gives several levels: a group of touching items, an item, its parts (cap, label). A mask covering two or
    # more separate candidate masks is a group (dropped); a mask inside a bigger single item is a part (dropped).
    for c in cands:
        c['area'] = int(c['mask'].sum())
    inside = lambda a, b: (a['mask'] & b['mask']).sum() > .8*a['area']      # noqa: E731  a inside b
    group = set()
    for i, a in enumerate(cands):
        parts = [b for b in cands if b is not a and b['area'] > .2*a['area'] and inside(b, a)]
        disjoint = [(x, y) for x in parts for y in parts if x is not y and (x['mask'] & y['mask']).sum() < .2*min(x['area'], y['area'])]
        if disjoint:
            group.add(i)
    singles = [c for i, c in enumerate(cands) if i not in group]
    kept = [c for c in singles if not any(c is not b and b['area'] > c['area'] and inside(c, b) for b in singles)]
    best_type = lambda c: max(score(c['f'], t) for t in items)              # noqa: E731
    # an edge-cut mask matters only when it looks like one of the session's items (not a box, a wall, a cable)
    if any(c['border'] and best_type(c) > .3 for c in kept):
        reasons.append('border')
    whole = [c for c in kept if not c['border']]
    types = list(items)
    if len(whole) != len(types):
        reasons.append(f'count {len(whole)}/{len(types)}')
    objects = []
    if whole and len(whole) <= len(types):
        best, best_s = None, -1.
        for perm in permutations(types, len(whole)):
            s = float(np.prod([score(c['f'], t) for c, t in zip(whole, perm)]))
            if s > best_s:
                best, best_s = perm, s
        for c, t in zip(whole, best):
            p_t = score(c['f'], t)
            p_rel = p_t/max(1e-9, sum(score(c['f'], o) for o in types))
            pose = 'upright' if c['height'] > UPRIGHT_H else 'lying'
            poly = polygon(c['mask'], args.min_area)
            ys, xs = np.nonzero(c['mask'])
            objects.append(dict(type=t, cls=items[t]['cls'], p=round(p_rel, 3), est_pose=pose, poly=poly,
                                box=[int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())],
                                height_mm=round(c['height']*1000), mask=c['mask']))
            if p_rel < args.min_colour:
                reasons.append(f'colour {t} {p_rel:.2f}')
            if items[t]['condition'] == 'intact' and pose != items[t]['pose']:
                reasons.append(f'pose {t} {pose} ({c["height"]*1000:.0f} mm)')
            if poly is None:
                reasons.append(f'mask {t}')
    return dict(ok=not reasons, reasons=reasons, objects=objects)


def overlay(rgb, result, title):
    img = rgb[:, :, ::-1].copy()
    colours = {'can_slim': (40, 40, 230), 'paper_pack': (30, 200, 240), 'pet_bottle': (230, 160, 40)}
    for o in result['objects']:
        c = colours[o['type']]
        img[o['mask']] = (.55*img[o['mask']] + .45*np.array(c)).astype(np.uint8)
        x0, y0, x1, y1 = o['box']
        cv2.rectangle(img, (x0, y0), (x1, y1), c, 2)
        cv2.putText(img, f"{o['cls']} {o['p']:.2f} {o['height_mm']}mm", (x0, max(12, y0 - 4)), 0, .45, c, 1)
    cv2.putText(img, title, (6, 18), 0, .5, (0, 255, 0) if result['ok'] else (0, 0, 255), 1)
    return img


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('sessions', nargs='+', type=Path)
    p.add_argument('--out', type=Path, default=Path('/data/detect/real/labeled_sam'))
    p.add_argument('--sam', default='/data/detect/weights/sam2.1_b.pt')
    p.add_argument('--min-area', type=int, default=250)
    p.add_argument('--min-colour', type=float, default=.6, help='colour share of the assigned type among the session types')
    p.add_argument('--sheet', type=int, default=48)
    args = p.parse_args()
    from ultralytics import SAM
    sam = SAM(args.sam)
    for session in args.sessions:
        meta = json.loads((session/'session.json').read_text())
        items = meta['items']
        out = args.out/session.name
        for sub in ('images', 'labels', 'review/ok', 'review/bad'):
            (out/sub).mkdir(parents=True, exist_ok=True)
        report, counts, why = [], {}, {}
        for line in (session/'frames.jsonl').read_text().splitlines():
            row = json.loads(line)
            rgb = cv2.imread(str(session/row['image']))[:, :, ::-1]
            depth = cv2.imread(str(session/row['depth']), cv2.IMREAD_UNCHANGED).astype(np.float32)/1000.
            depth[depth <= 0] = np.nan
            r = label_frame(rgb, depth, meta['K'], np.array(row['cam_T']), items, sam, args)
            name = Path(row['image']).stem
            title = name + (' OK' if r['ok'] else ' ' + ', '.join(r['reasons']))
            cv2.imwrite(str(out/'review'/('ok' if r['ok'] else 'bad')/f'{name}.jpg'), overlay(rgb, r, title),
                        [cv2.IMWRITE_JPEG_QUALITY, 85])
            if r['ok']:
                lines = [f"{CLASSES.index(o['cls'])} " + ' '.join(f'{x:.5f}' for x in (o['poly']/[rgb.shape[1], rgb.shape[0]])
                                                                .clip(0, 1).reshape(-1)) for o in r['objects']]
                if not (out/'images'/f'{name}.jpg').exists():
                    link(session/row['image'], out/'images'/f'{name}.jpg')
                (out/'labels'/f'{name}.txt').write_text('\n'.join(lines) + '\n')
                for o in r['objects']:
                    counts[o['cls']] = counts.get(o['cls'], 0) + 1
            for reason in r['reasons']:
                why[reason.split()[0]] = why.get(reason.split()[0], 0) + 1
            report.append(dict(frame=name, ok=r['ok'], reasons=r['reasons'],
                               objects=[dict(cls=o['cls'], p=o['p'], est_pose=o['est_pose'], height_mm=o['height_mm'],
                                             box=o['box']) for o in r['objects']]))
        ok = sorted((out/'review'/'ok').glob('*.jpg'))
        for i in range(0, len(ok), args.sheet):
            sheet(ok[i:i+args.sheet], out/f'sheet_ok_{i//args.sheet:02d}.jpg')
        sheet(sorted((out/'review'/'bad').glob('*.jpg'))[:args.sheet], out/'sheet_bad.jpg')
        (out/'summary.json').write_text(json.dumps(dict(items=items, frames=len(report), ok=sum(r['ok'] for r in report),
                                                        instances=counts, reasons=why, per_frame=report), indent=1))
        print(f"{session.name}: {sum(r['ok'] for r in report)}/{len(report)} ok, review {why}, instances {counts} -> {out}",
              flush=True)


if __name__ == '__main__':
    main()
