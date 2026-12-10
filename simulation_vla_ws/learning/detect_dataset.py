"""Teacher recordings with --seg-labels -> YOLO segmentation dataset (Ultralytics layout).

The teacher (sim/project3_teacher.py --seg-labels) saves next to every wrist frame an instance mask
(<frame>_seg.png: 0 background, 1 can, 2 PET, 3 carton) and, in frames.jsonl, row["seg"] with each visible
item's damage condition, pose and whether the gripper holds it; with --v11-sensors the front Pi frame too
(<frame>_pi.jpg, row["seg_pi"]), so one detector learns both cameras. Here every item mask becomes one polygon
with one of ten classes: item (can / carton / PET) x state (intact / crushed; PET is never damaged) x pose.

  ~/IsaacLab-course/.venv/bin/python learning/detect_dataset.py /data/detect/sim/run-* --out /data/detect/datasets/sim-v1

Split by seed (all trials of a seed, i.e. the same item layout, go to the same split) so that val frames are
not near-copies of train frames. Images are hard-linked when the output is on the same file system.
Real labelled frames (learning/label_real.py output, or a CVAT / Roboflow YOLO-seg export with the same class
names) are merged with --real: the last --real-val share of each real folder's frames (wrist and Pi of one moment
together; neighbouring frames are near-copies, so a tail split instead of a random one) goes to val, and is also
listed in val_real.txt with data_real.yaml, to score the detector on real frames alone. --real-repeat links each
real train frame several times (a few hundred real frames next to tens of thousands of sim frames).
"""
import argparse
import json
import os
import random
import shutil
from pathlib import Path

import cv2
import numpy as np

CLASSES = ['can_upright', 'can_lying', 'can_crushed_upright', 'can_crushed_lying',
           'pack_upright', 'pack_lying', 'pack_crushed_upright', 'pack_crushed_lying',
           'pet_upright', 'pet_lying']
ITEM_SHORT = {'can_slim': 'can', 'paper_pack': 'pack', 'pet_bottle': 'pet'}


def class_name(obj, dented='intact'):
    """Class of one row["seg"]["objects"] entry, or None to drop the frame (dented='drop')."""
    condition = obj['condition']
    if condition.startswith('dented'):
        if dented == 'drop':
            return None
        condition = dented
    state = '_crushed' if condition.startswith('crushed') else ''
    if obj['item'] == 'pet_bottle':
        state = ''
    return f"{ITEM_SHORT[obj['item']]}{state}_{obj['pose']}"


def polygon(mask, min_area):
    """One closed polygon (N x 2 pixel coordinates) for a binary mask, or None when it is too small.
    Pieces split by the gripper fingers are chained into one outline (thin bridges, as Ultralytics' merge)."""
    contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    contours = [c.reshape(-1, 2) for c in contours if cv2.contourArea(c) >= 4 and len(c) >= 3]
    if not contours or int(mask.sum()) < min_area:
        return None
    contours.sort(key=lambda c: -cv2.contourArea(c))
    out = contours[0]
    for c in contours[1:]:
        # Join at the closest pair of points: go out to the piece, around it, and back.
        d = np.linalg.norm(out[:, None, :].astype(float) - c[None, :, :].astype(float), axis=2)
        i, j = np.unravel_index(np.argmin(d), d.shape)
        piece = np.roll(c, -j, axis=0)
        out = np.concatenate([out[:i+1], piece, piece[:1], out[i:]])
    return out


def link(src, dst):
    try:
        os.link(src, dst)
    except OSError:
        shutil.copy2(src, dst)


def seed_of(trial):
    """Item layout seed of a teacher trial (episode.json teacher.seed), else the folder name."""
    episode = trial/'episode.json'
    return json.loads(episode.read_text()).get('teacher', {}).get('seed', trial.name) if episode.exists() else trial.name


def trials(roots):
    for root in roots:
        for frames in sorted(Path(root).rglob('frames.jsonl')):
            yield frames.parent


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('runs', nargs='+', type=Path, help='Teacher output folders (searched for */frames.jsonl)')
    parser.add_argument('--out', type=Path, required=True)
    parser.add_argument('--every', type=int, default=5, help='Keep every N-th recorded frame (10 Hz teacher: 5 -> 2 Hz)')
    parser.add_argument('--min-area', type=int, default=80, help='Smallest item mask (pixels) that gets a label')
    parser.add_argument('--dented', choices=['intact', 'crushed', 'drop'], default='intact',
                        help='Class of the lightly dented shapes (2-3 dents of 3-7 mm): as intact, as crushed, or leave '
                             'those frames out')
    parser.add_argument('--keep-held', action='store_true',
                        help='Keep frames with an item in the gripper (default: left out, the pose of a held item is '
                             'not the floor pose the detector reports)')
    parser.add_argument('--no-pi', action='store_true', help='Leave the Pi camera frames (row["seg_pi"]) out')
    parser.add_argument('--empty', type=float, default=.1,
                        help='Fraction of frames without any item to keep as background examples')
    parser.add_argument('--val', type=float, default=.15, help='Fraction of seeds for validation')
    parser.add_argument('--real', type=Path, nargs='*', default=[],
                        help='Real labelled YOLO-seg folders (images/ + labels/, same class names); a folder named '
                             '*val* goes to val whole')
    parser.add_argument('--real-val', type=float, default=.2,
                        help='Last share of the frames of each other real folder that goes to val')
    parser.add_argument('--real-repeat', type=int, default=1, help='Each real train frame is linked this many times')
    parser.add_argument('--seed', type=int, default=0)
    args = parser.parse_args()
    if args.out.exists():
        parser.error(f'{args.out} exists')
    rng = random.Random(args.seed)
    folders = list(trials(args.runs))
    seeds = sorted({seed_of(t) for t in folders}, key=str)
    val_seeds = set(rng.sample(seeds, max(1, round(len(seeds)*args.val)))) if len(seeds) > 1 else set()
    for split in ('train', 'val'):
        (args.out/'images'/split).mkdir(parents=True)
        (args.out/'labels'/split).mkdir(parents=True)
    counts = {split: {c: 0 for c in CLASSES} for split in ('train', 'val')}
    frames_kept = {'train': 0, 'val': 0}
    skipped = dict(no_seg=0, held=0, dented=0, empty=0, small=0)
    for trial in folders:
        split = 'val' if seed_of(trial) in val_seeds else 'train'
        rows = [json.loads(line) for line in (trial/'frames.jsonl').read_text().splitlines() if line.strip()]
        for k, row in enumerate(rows):
            if k % args.every:
                continue
            views = [(row['image'], row.get('seg'))]
            if row.get('pi') and not args.no_pi:
                views.append((row['pi'], row.get('seg_pi')))     # front Pi camera (teacher --v11-sensors)
            for image, seg in views:
                if seg is None:
                    skipped['no_seg'] += 1
                    continue
                if not args.keep_held and any(o['held'] for o in seg['objects']):
                    skipped['held'] += 1
                    continue
                mask = np.asarray(cv2.imread(str(trial/seg['mask']), cv2.IMREAD_UNCHANGED))
                h, w = mask.shape[:2]
                lines, drop = [], False
                for obj in seg['objects']:
                    name = class_name(obj, args.dented)
                    if name is None:
                        drop = True
                        break
                    poly = polygon(mask == obj['id'], args.min_area*w*h/(640*360))   # same share of the image
                    if poly is None:
                        skipped['small'] += 1
                        continue
                    xy = (poly / np.array([w, h], float)).clip(0, 1).reshape(-1)
                    lines.append(f'{CLASSES.index(name)} ' + ' '.join(f'{v:.5f}' for v in xy))
                    counts[split][name] += 1
                if drop:
                    skipped['dented'] += 1
                    continue
                if not lines and rng.random() >= args.empty:
                    skipped['empty'] += 1
                    continue
                stem = f"{trial.parent.parent.name}-{trial.name}-{Path(image).stem}"
                link(trial/image, args.out/'images'/split/f'{stem}.jpg')
                (args.out/'labels'/split/f'{stem}.txt').write_text('\n'.join(lines) + ('\n' if lines else ''))
                frames_kept[split] += 1
    real_val = []
    for folder in args.real:
        images = [i for i in sorted((folder/'images').rglob('*')) if i.suffix.lower() in ('.jpg', '.jpeg', '.png')]
        # One moment = the wrist frame and its Pi frame (<stem>_pi): split by moment, in recording order.
        moments = sorted({i.stem.removesuffix('_pi') for i in images})
        cut = len(moments) - round(len(moments)*args.real_val)
        val_moments = set(moments) if 'val' in folder.name else set(moments[cut:])
        for image in images:
            split = 'val' if image.stem.removesuffix('_pi') in val_moments else 'train'
            label = folder/'labels'/image.relative_to(folder/'images').with_suffix('.txt')
            text = label.read_text() if label.exists() else ''
            for k in range(args.real_repeat if split == 'train' else 1):
                stem = f'real-{folder.name}-{image.stem}' + (f'-r{k}' if k else '')
                link(image, args.out/'images'/split/f'{stem}{image.suffix.lower()}')
                (args.out/'labels'/split/f'{stem}.txt').write_text(text)
                for line in text.splitlines():
                    if line.strip():
                        counts[split][CLASSES[int(line.split()[0])]] += 1
                frames_kept[split] += 1
                if split == 'val':
                    real_val.append(f'./images/val/{stem}{image.suffix.lower()}')
    names = 'names:\n' + ''.join(f'  {i}: {c}\n' for i, c in enumerate(CLASSES))
    if real_val:
        (args.out/'val_real.txt').write_text('\n'.join(real_val) + '\n')
        (args.out/'data_real.yaml').write_text(
            f'path: {args.out.resolve()}\ntrain: images/train\nval: val_real.txt\n' + names)
    (args.out/'data.yaml').write_text(
        f'path: {args.out.resolve()}\ntrain: images/train\nval: images/val\n' + names)
    report = dict(real_val_frames=len(real_val), trials=len(folders), seeds=len(seeds), val_seeds=sorted(val_seeds, key=str), frames=frames_kept,
                  skipped=skipped, instances=counts, args={k: str(v) for k, v in vars(args).items()})
    (args.out/'summary.json').write_text(json.dumps(report, indent=1, ensure_ascii=False))
    print(json.dumps(dict(frames=frames_kept, skipped=skipped,
                          train={k: v for k, v in counts['train'].items() if v},
                          val={k: v for k, v in counts['val'].items() if v}), ensure_ascii=False))


if __name__ == '__main__':
    main()
