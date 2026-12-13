"""Label the front Pi frames of tools/capture_detect.py sessions without the wrist camera.

learning/label_real.py labels a Pi frame only when the wrist depth found every item, then projects them. Items far
ahead or next to a cardboard box (2026-12-10 end-on lying packs: 4 of 80 frames) never pass the wrist step though
the Pi sees them well. Here the session's own item list is the truth and the Pi frame alone is used:

  1. the current detector (learning/item_detector.py) proposes objects at a low score, class ignored (one per
     object, item_detector.dedupe); proposals below --min-score are left out
  2. the count must equal the session's items (else review 'count': an item missed, or something else in view).
     With more proposals than items, ones touching the left/right image edge are dropped first (a gold sandal at
     the edge was taken for a crushed pack, 2026-12-10): those frames keep it unlabelled, a background example;
     their sheet title says 'edge-dropped' so they get a look
  3. heights from the Pi floor projection (item_detector.floor_position) tell upright (>= UPRIGHT_MIN) from lying;
     the session's items are assigned to the proposals so every pose fits, ties broken by the detector's item type
     (else review 'pose')
  4. SAM (box prompt) draws the mask; it must agree with the detector's mask (IoU >= --min-iou, else 'pi-mask'):
     two independent outlines
  5. an item cut by the image bottom (contact out of view) or the side goes to review ('pi-cut')
Frames listed in <out>/<session>/rejected.txt (one name a line, '# why' allowed) are never labelled: frames a
person took out after looking at the sheets (a hand holding the item).

Writes next to label_real.py's output (<out>/<session>/images, labels, review/{ok,bad}/<frame>_pi.jpg, the
sheets sheet_pi_ok_NN.jpg / sheet_pi_bad.jpg, summary_pi.json). Pi frames label_real.py already labelled are kept.

  PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/label_real_pi.py \\
      /data/detect/real/raw/20261210-* --device cpu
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
import item_detector as D                                    # noqa: E402
from detect_dataset import CLASSES, link, polygon            # noqa: E402
from label_real import Masker, overlay, sheet                # noqa: E402


def label(rgb, items, det, masker, T, K, args):
    """dict(ok, reasons, objects) for one Pi frame (objects: cls, p, est_pose, box, poly)."""
    found = [d for d in det.detect(rgb) if d['conf'] >= args.min_score]
    props = []
    for d in found:
        fp = D.floor_position(d, K, T)
        x0, y0, x1, y1 = d['box']
        side = x0 <= 2 or x1 >= rgb.shape[1] - 3
        props.append(dict(d=d, fp=fp, side=side))
    reasons, objects, notes = [], [], []
    while len(props) > len(items) and any(p['side'] for p in props):
        drop = min((p for p in props if p['side']), key=lambda p: p['d']['conf'])
        props.remove(drop)
        notes.append(f"edge-dropped {drop['d']['name']} {drop['d']['conf']:.2f}")
    if len(props) != len(items):
        reasons.append(f'count {len(props)}/{len(items)}')
        return dict(ok=False, reasons=reasons, objects=[
            dict(cls=p['d']['name'], p=p['d']['conf'], est_pose='?', box=p['d']['box'], poly=None) for p in props])
    if any(p['fp'] is None or p['fp']['cut'] or p['side'] for p in props):
        reasons.append('pi-cut')
    names = list(items)
    best = None
    for perm in permutations(range(len(props))):
        fits, agree = True, 0.
        for name, k in zip(names, perm):
            p, want = props[k], items[name]['pose']
            if p['fp'] is None:
                fits = False
                break
            pose = 'upright' if p['fp']['height'] >= D.UPRIGHT_MIN else 'lying'
            if pose != want:
                fits = False
                break
            cands = [(p['d']['name'], p['d']['conf'])] + list(p['d']['others'])
            agree += max([c for n, c in cands if D.parse(n)[0] == name] or [0.])
        if fits and (best is None or agree > best[0]):
            best = (agree, perm)
    if best is None:
        reasons.append('pose ' + ', '.join(f"{p['fp']['height']*100:.0f}cm" if p['fp'] else '?' for p in props))
        return dict(ok=False, reasons=reasons, objects=[
            dict(cls=p['d']['name'], p=p['d']['conf'], est_pose='?', box=p['d']['box'], poly=None) for p in props])
    boxes = []
    for name, k in zip(names, best[1]):
        x0, y0, x1, y1 = props[k]['d']['box']
        boxes.append([max(0, x0 - args.pad), max(0, y0 - args.pad),
                      min(rgb.shape[1] - 1, x1 + args.pad), min(rgb.shape[0] - 1, y1 + args.pad)])
    masks = masker(rgb, boxes)
    for (name, k), mask in zip(zip(names, best[1]), masks):
        p = props[k]
        dm = p['d']['mask']
        if dm.shape != mask.shape:
            dm = cv2.resize(dm.astype(np.uint8), mask.shape[::-1], interpolation=cv2.INTER_NEAREST) > 0
        union = np.logical_or(dm, mask).sum()
        iou = np.logical_and(dm, mask).sum()/union if union else 0.
        poly = polygon(mask, 40)
        if iou < args.min_iou or poly is None:
            reasons.append(f'pi-mask {name} iou {iou:.2f}')
        objects.append(dict(cls=items[name]['cls'], p=round(float(iou), 2), est_pose=items[name]['pose'],
                            box=p['d']['box'], poly=poly, height=p['fp']['height']))
    return dict(ok=not reasons, reasons=reasons, objects=objects, notes=notes)


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('sessions', nargs='+', type=Path)
    parser.add_argument('--out', type=Path, default=Path('/data/detect/real/labeled'))
    parser.add_argument('--weights', type=Path, default=D.WEIGHTS)
    parser.add_argument('--sam', default='sam2.1_b.pt')
    parser.add_argument('--device', default=None, help='cpu / 0 (detector and SAM)')
    parser.add_argument('--min-score', type=float, default=.15, help='Lowest detector score counted as an object')
    parser.add_argument('--min-iou', type=float, default=.6, help='SAM mask vs detector mask agreement needed')
    parser.add_argument('--pad', type=int, default=4, help='Pixels around the box for the SAM prompt')
    parser.add_argument('--sheet', type=int, default=60)
    args = parser.parse_args()

    det = D.Detector(args.weights, device='cpu' if args.device == 'cpu' else None, conf=args.min_score)
    masker = Masker(args.sam, args.device)
    T = D.pi_T()
    for session in args.sessions:
        if not (session/'session.json').exists():
            continue
        meta = json.loads((session/'session.json').read_text())
        items = meta['items']
        if not items:
            continue                         # background sessions: label_real.py handles them
        K = tuple(meta.get('pi_K') or D.PI_K)
        out = args.out/session.name
        for sub in ('images', 'labels', 'review/ok', 'review/bad'):
            (out/sub).mkdir(parents=True, exist_ok=True)
        report, counts, why = [], {}, {}
        rejected = set()
        if (out/'rejected.txt').exists():
            rejected = {l.split('#')[0].strip() for l in (out/'rejected.txt').read_text().splitlines()} - {''}
        for line in (session/'frames.jsonl').read_text().splitlines():
            row = json.loads(line)
            if not row.get('pi'):
                continue
            name = f"{Path(row['image']).stem}_pi"
            if name in rejected:
                report.append(dict(frame=name, ok=False, reasons=['rejected']))
                continue
            if (out/'labels'/f'{name}.txt').exists():
                report.append(dict(frame=name, ok=True, reasons=['label_real']))
                continue
            rgb = cv2.imread(str(session/row['pi']))[:, :, ::-1]
            if rgb.shape[1] != 400:
                s = rgb.shape[1]/400
                K = (K[0]*s, K[1]*s, K[2]*s, K[3]*s)
            result = label(rgb, items, det, masker, T, K, args)
            title = ('OK' if result['ok'] else ', '.join(result['reasons'])) + ''.join(
                f" [{n}]" for n in result.get('notes', []))
            (out/'review'/'bad'/f'{name}.jpg').unlink(missing_ok=True)
            cv2.imwrite(str(out/'review'/('ok' if result['ok'] else 'bad')/f'{name}.jpg'),
                        overlay(rgb, result, f'{name} {title}'), [cv2.IMWRITE_JPEG_QUALITY, 85])
            if result['ok']:
                h, w = rgb.shape[:2]
                lines = [f"{CLASSES.index(o['cls'])} " + ' '.join(f'{v:.5f}' for v in (o['poly']/[w, h]).clip(0, 1).reshape(-1))
                         for o in result['objects']]
                if not (out/'images'/f'{name}.jpg').exists():
                    link(session/row['pi'], out/'images'/f'{name}.jpg')
                (out/'labels'/f'{name}.txt').write_text('\n'.join(lines) + '\n')
                for o in result['objects']:
                    counts[o['cls']] = counts.get(o['cls'], 0) + 1
            for reason in result['reasons']:
                why[reason.split()[0]] = why.get(reason.split()[0], 0) + 1
            report.append(dict(frame=name, ok=result['ok'], reasons=result['reasons'], notes=result.get('notes', []),
                               objects=[dict(cls=o['cls'], p=o['p'], box=[int(v) for v in o['box']],
                                             height=round(o.get('height', 0.), 3)) for o in result['objects']]))
        ok = sorted((out/'review'/'ok').glob('*_pi.jpg'))
        for i in range(0, len(ok), args.sheet):
            sheet(ok[i:i+args.sheet], out/f'sheet_pi_ok_{i//args.sheet:02d}.jpg')
        sheet(sorted((out/'review'/'bad').glob('*_pi.jpg'))[:args.sheet], out/'sheet_pi_bad.jpg')
        (out/'summary_pi.json').write_text(json.dumps(dict(items=items, frames=len(report),
                                                           ok=sum(r['ok'] for r in report), instances=counts,
                                                           reasons=why, per_frame=report), indent=1))
        print(f"{session.name}: Pi {sum(r['ok'] for r in report)}/{len(report)} ok, review {why}, instances {counts}",
              flush=True)


if __name__ == '__main__':
    main()
