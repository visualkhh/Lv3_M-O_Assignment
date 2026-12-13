"""Label real frames from tools/capture_detect.py without drawing boxes: depth finds the items, SAM masks them,
colour tells the item types apart and the session's --items give their class.

Per frame (aligned depth -> base_footprint points, floor levelled as in learning/precise_dock.py):
  1. floor clusters the size of an item (item_locator.floor_clusters); walls, bins and the robot are left out
  2. every whole item cluster gets an item type: the session's types assigned by colour (item_identity), best
     overall assignment; the class (crushed or not, pose) is what the session said for that type
  3. box around the cluster's pixels -> SAM (Ultralytics, box prompt) -> mask -> YOLO-seg polygon
The frame is kept only when everything checks out; otherwise it goes to review with the reason:
  count      fewer whole item clusters than items in the session (an item cut by the image border, hidden, or
             out of view). Clusters at the border or fragments are not counted.
  border / partial / extra
             a cluster left over after the assignment (at the border, a fragment, or one more whole one) that looks
             like an item: item colour >= 0.8 and at most 20 cm long. It would stay unlabelled. Cardboard edges,
             tape measures, cables do not count (too long or no item colour).
  colour     the colour does not fit the assignment well enough (p < --min-colour among the session's types)
  identity   the assigned type's colour score among all three types (size only without colour) < --min-identity
  pose       an intact item measured upright/lying against the session's pose (crushed items are not checked:
             a crushed can is about as long as it is wide)
  mask       SAM's mask does not cover the depth pixels (or spills far beyond the box)

  PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/label_real.py /data/detect/real/raw/*
      -> /data/detect/real/labeled/<session>/{images, labels, review/{ok,bad}/*.jpg, sheet_ok.jpg, summary.json}

Pi camera (front, no depth): when the session saved Pi frames (<frame>_pi.jpg) and the wrist frame found every item,
each item's wrist depth points (and their footprint on the floor) are projected into the Pi image through the URDF
mount (robot/project3.urdf pi_camera_optical_frame, measured 2026-12-09) and the Pi intrinsics; the box goes to SAM on
the Pi image. Pi frames go to review for: pi-out (item 5-40 % inside the Pi view; more is labelled clipped at the edge), pi-overlap (items hide each
other from the low Pi viewpoint), pi-arm (the gripper is in front of an item), pi-mask (SAM mask unlike the box).
Pi frames are saved as <frame>_pi.jpg next to the wrist ones.

Look through sheet_ok.jpg (or review/ok); to drop a wrongly labelled frame delete its images/<name>.jpg.
Then: learning/detect_dataset.py <sim runs> --real /data/detect/real/labeled/* --out ...
"""
import argparse
import json
import math
import os
import sys
from itertools import permutations
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
import item_identity as I      # noqa: E402
import real_arm                # noqa: E402
import item_locator as L       # noqa: E402
from detect_dataset import CLASSES, link, polygon   # noqa: E402

BASE_CENTER, BASE_RADIUS = -.064, .19   # learning/precise_dock.py: base footprint circle
MIN_POINTS, MIN_HEIGHT, MIN_WIDTH = 100, .022, .012
MAX_ITEM_WIDTH, MAX_ITEM_SPAN = .08, .24
CARDBOARD_BROWN = .7               # brown share of a cardboard box seen by the D435 (session 20261209-221937)
CRUSHED_WIDTH, CRUSHED_SPAN, CRUSHED_HEIGHT = .15, .20, .09   # m: limits for a wide (crushed) item cluster
CORE_Z = .015                       # m: points above this give the item size (see item_clusters)
ITEM_COLOUR, ITEM_LENGTH = .8, .20  # a left-over cluster this sure of an item colour and this short looks like an item
PI_K_NOMINAL = (331.0, 330.5, 200., 150.)   # tools/pi_camera_node.py camera_info at 400 x 300
JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
TIP = .147                                    # m along link5 to the finger ends (tools/arm_pose.py)
COLOURS = [(0, 220, 255), (255, 120, 0), (0, 255, 0), (255, 0, 255)]


def frame_points(depth_m, K, cam_T):
    """(level ground points, their pixels (u, v)) on the step-2 grid, as precise_dock.observe."""
    fx, fy, cx, cy = K
    d0 = np.nan_to_num(depth_m, nan=0.)
    pts = L.depth_to_points(d0, fx, fy, cx, cy, cam_T, usd=False)
    v, u = np.mgrid[0:d0.shape[0]:2, 0:d0.shape[1]:2]
    sub = d0[::2, ::2]
    ok = np.isfinite(sub) & (sub > .05) & (sub < 3.)
    pixels = np.stack([u[ok], v[ok]], 1)
    pts, level = L.level_floor(pts, cam_T[:3, 3])
    return pts, pixels, level


def item_clusters(pts, pixels, rgb, border=4):
    """Item-sized floor clusters: [dict(est, pixels, cloud, partial, border, colour, item_like)]. Walls etc. skipped.

    Sizes come from the points 15 mm or more above the floor: at 0.5-0.7 m the depth bleeds into the floor around an
    item (real lying can, 133 x 52 mm, measured 160-204 x 67-86 mm with all points, 138-163 x 36-71 above 15 mm;
    session 20261209-221937). Colour (item_identity.colour_scores) is the reliable cue there."""
    shape = rgb.shape[:2]
    centre = np.array([BASE_CENTER, 0.])
    keep_out = lambda xy: np.linalg.norm(xy - centre, axis=1) < BASE_RADIUS + .02   # noqa: E731
    out = []
    for idx in L.floor_clusters(pts, np.array([.5, 0.]), np.inf, keep_out, max_span=None, bridge_gaps=False):
        if len(idx) < MIN_POINTS:
            continue
        cloud = pts[idx]
        core = cloud[cloud[:, 2] > CORE_Z]
        if len(core) < 30:
            continue
        est = L.estimate_item(core)
        if est['height'] < MIN_HEIGHT or (est['width'] < MIN_WIDTH and est['length'] < .06):
            continue                                  # depth noise, finger-silhouette strips
        span = max(np.ptp(core[:, :2], axis=0))
        if span > MAX_ITEM_SPAN:
            continue                                  # wall, bin, box: background
        u, v = pixels[idx].T
        at_border = bool(u.min() < border or v.min() < border or u.max() >= shape[1] - border or v.max() >= shape[0] - border)
        sample = cloud[:, 2] > .010
        su, sv = pixels[idx][sample].T
        colour, fractions = I.colour_scores(rgb[sv, su]) if len(su) else (None, None)
        if fractions and fractions['brown'] >= CARDBOARD_BROWN and fractions['red'] < .05:
            continue      # cardboard box (brown .8-.95, no red); the real carton has red print (.14-.22), brown .28-.46
        if est['width'] > MAX_ITEM_WIDTH:
            # A crushed can splays sideways: 105-124 mm wide at 0.8 m with the depth bleed, 45 mm high
            # (20261209-224713). Wide is fine for a low, short cluster in a clear item colour; else background.
            crushed_like = (colour and max(colour.values()) >= ITEM_COLOUR and est['width'] <= CRUSHED_WIDTH
                            and span <= CRUSHED_SPAN and est['height'] <= CRUSHED_HEIGHT)
            if not crushed_like:
                continue
        item_like = bool(colour and max(colour.values()) >= ITEM_COLOUR and est['length'] <= ITEM_LENGTH)
        out.append(dict(est=est, idx=idx, cloud=cloud, pixels=pixels[idx], partial=I.partial(est), border=at_border,
                        colour=colour, item_like=item_like))
    return out


def assign(clusters, rgb, types):
    """Best assignment of the session's item types to clusters by colour (size only when there is no colour).
    More clusters than types: the types pick their best clusters. Returns [(cluster index, type, p among the
    session's types, p of that type among all three)]."""
    scores, absolute = [], []
    for c in clusters:
        if c['colour']:
            every = c['colour']
        else:
            sample = c['cloud'][:, 2] > .010
            u, v = c['pixels'][sample].T
            every = I.decide(c['est'], None, sample_z=c['cloud'][sample, 2], image_rows=v)['scores']
        s = np.array([every[t] for t in types]) + 1e-9
        scores.append(s / s.sum())
        absolute.append(s)
    best, best_score = None, -1.
    if len(clusters) >= len(types):
        for pick in permutations(range(len(clusters)), len(types)):
            score = math.prod(scores[i][j] for j, i in enumerate(pick))
            if score > best_score:
                best, best_score = [(i, j) for j, i in enumerate(pick)], score
    else:
        for perm in permutations(range(len(types)), len(clusters)):
            score = math.prod(scores[i][j] for i, j in enumerate(perm))
            if score > best_score:
                best, best_score = list(enumerate(perm)), score
    return [(i, types[j], float(scores[i][j]), float(absolute[i][j])) for i, j in best]


def depth_mask(pixels, shape):
    m = np.zeros(shape, np.uint8)
    m[pixels[:, 1].clip(0, shape[0]-1), pixels[:, 0].clip(0, shape[1]-1)] = 1
    m = cv2.dilate(m, np.ones((3, 3), np.uint8))
    return cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((7, 7), np.uint8)).astype(bool)


class Masker:
    """SAM with box prompts; None model -> the depth pixels themselves."""

    def __init__(self, name, device=None):
        self.model, self.device = None, device
        if name != 'none':
            weights = Path('/data/detect/weights'); weights.mkdir(parents=True, exist_ok=True)
            here = os.getcwd(); os.chdir(weights)
            from ultralytics import SAM
            self.model = SAM(name)
            os.chdir(here)

    def __call__(self, rgb, boxes):
        if self.model is None:
            return None
        result = self.model(rgb[:, :, ::-1].copy(), bboxes=[list(map(float, b)) for b in boxes], verbose=False,
                            **({'device': self.device} if self.device else {}))[0]
        if result.masks is None or len(result.masks.data) != len(boxes):
            return np.zeros((len(boxes), *rgb.shape[:2]), bool)     # SAM found nothing: empty masks, sent to review
        return result.masks.data.cpu().numpy().astype(bool)


def label_frame(rgb, depth_m, K, cam_T, items, masker, args):
    """-> dict(ok, reasons, objects [dict(cls, type, p, box, poly, est_pose)])."""
    pts, pixels, level = frame_points(depth_m, K, cam_T)
    found = item_clusters(pts, pixels, rgb)
    whole = [c for c in found if not c['border'] and not c['partial']]
    reasons = []
    if len(whole) < len(items):
        reasons.append(f'count {len(whole)}/{len(items)}')
    types = list(items)
    objects = []
    pairs = assign(whole, rgb, types) if whole else []
    used = {i for i, *_ in pairs}
    # Every other cluster (at the border, a fragment, or one more whole one) must not look like an item: an item
    # left unlabelled would teach the detector that it is background. Cardboard edges are longer than any item.
    for c in found:
        if not any(c is whole[i] for i in used) and c['item_like']:
            kind = 'border' if c['border'] else 'partial' if c['partial'] else 'extra'
            reasons.append(f"{kind} {max(c['colour'], key=c['colour'].get)}")
    if pairs:
        for i, t, p, p_all in pairs:
            c = whole[i]
            u, v = c['pixels'].T
            box = [max(0, u.min()-args.pad), max(0, v.min()-args.pad),
                   min(rgb.shape[1]-1, u.max()+args.pad), min(rgb.shape[0]-1, v.max()+args.pad)]
            objects.append(dict(type=t, cls=items[t]['cls'], p=round(p, 3), box=box, est_pose=c['est']['pose'],
                                depth=depth_mask(c['pixels'], rgb.shape[:2]), cloud=c['cloud']))
            if p < args.min_colour:
                reasons.append(f'colour {t} {p:.2f}')
            if p_all < args.min_identity:
                reasons.append(f'identity {t} {p_all:.2f}')
            if items[t]['condition'] == 'intact' and c['est']['pose'] != items[t]['pose']:
                reasons.append(f"pose {t} {c['est']['pose']}")
    masks = masker(rgb, [o['box'] for o in objects]) if objects else None
    for k, o in enumerate(objects):
        mask = o['depth'] if masks is None else masks[k]
        if masks is not None:
            covered = (mask & o['depth']).sum() / max(o['depth'].sum(), 1)
            x0, y0, x1, y1 = o['box']
            spill = mask.sum() / max((x1-x0+1)*(y1-y0+1), 1)
            if covered < args.min_cover or spill > 1.2:
                reasons.append(f"mask {o['type']} cover {covered:.2f}")
        o['mask'] = mask
        o['poly'] = polygon(mask, 80)
        if o['poly'] is None:
            reasons.append(f"mask {o['type']} empty")
    return dict(ok=not reasons, reasons=reasons, objects=objects, level=level)


class PiView:
    """base_footprint -> Pi optical frame (URDF, fixed) and the arm chain for the gripper occlusion test."""

    def __init__(self):
        self.T = np.linalg.inv(real_arm.UrdfChain('pi_camera_optical_frame').fk({}))
        self.arm = real_arm.UrdfChain('link5')

    def project(self, xyz, K):
        cam = (self.T[:3, :3] @ np.asarray(xyz, float).T).T + self.T[:3, 3]
        fx, fy, cx, cy = K
        z = cam[:, 2]
        with np.errstate(divide='ignore', invalid='ignore'):
            return np.stack([fx*cam[:, 0]/z + cx, fy*cam[:, 1]/z + cy], 1), z

    def gripper(self, q_sim):
        """Points along link5 from the wrist to the finger ends (base_footprint)."""
        T = self.arm.fk(dict(zip(JOINTS, q_sim)))
        return np.array([T[:3, 3] + T[:3, 0]*t for t in np.linspace(-.03, TIP, 12)])


def attached(wide, mask):
    """The part of the grown-box mask that continues the item: speckles opened away, then only the pieces that
    touch the projected-box mask (SAM adds scattered bits of cardboard texture around a carton)."""
    extra = cv2.morphologyEx((wide & ~mask).astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)).astype(bool)
    n, comp = cv2.connectedComponents((mask | extra).astype(np.uint8))
    keep = np.unique(comp[mask & (comp > 0)])
    return np.isin(comp, keep) & (comp > 0)


def label_pi(pi_rgb, objects, view, K, q_sim, masker, args):
    """Pi labels from the wrist objects -> dict(ok, reasons, objects) like label_frame."""
    h, w = pi_rgb.shape[:2]
    reasons, out = [], []
    arm_uv, arm_z = view.project(view.gripper(q_sim), K) if q_sim is not None else (np.zeros((0, 2)), np.zeros(0))
    for o in objects:
        cloud = o['cloud']
        solid = np.vstack([cloud, cloud*[1, 1, 0]])          # the item down to the floor (wrist sees it from above)
        uv, z = view.project(solid, K)
        if (z <= .05).any():
            reasons.append(f"pi-out {o['type']}")
            continue
        x0, y0 = uv.min(0) - args.pi_pad
        x1, y1 = uv.max(0) + args.pi_pad
        full = max((x1 - x0)*(y1 - y0), 1.)
        cx0, cy0, cx1, cy1 = max(x0, 0), max(y0, 0), min(x1, w - 1), min(y1, h - 1)
        inside = max(cx1 - cx0, 0)*max(cy1 - cy0, 0) / full
        if inside < args.pi_inside:
            if inside > .05:
                reasons.append(f"pi-out {o['type']} {inside:.2f}")
            continue                                          # not in the Pi view at all: nothing to label
        box = [cx0, cy0, cx1, cy1]
        near = float(np.percentile(z, 5))
        in_box = (arm_uv[:, 0] > x0) & (arm_uv[:, 0] < x1) & (arm_uv[:, 1] > y0) & (arm_uv[:, 1] < y1)
        if (in_box & (arm_z < near)).any():
            reasons.append(f"pi-arm {o['type']}")
        out.append(dict(type=o['type'], cls=o['cls'], p=o['p'], box=box, est_pose=o['est_pose'], near=near))
    for i, a in enumerate(out):
        for b in out[i+1:]:
            ix = max(0., min(a['box'][2], b['box'][2]) - max(a['box'][0], b['box'][0]))
            iy = max(0., min(a['box'][3], b['box'][3]) - max(a['box'][1], b['box'][1]))
            small = min((a['box'][2]-a['box'][0])*(a['box'][3]-a['box'][1]), (b['box'][2]-b['box'][0])*(b['box'][3]-b['box'][1]))
            if ix*iy > .25*small:
                reasons.append(f"pi-overlap {a['type']} {b['type']}")
    masks = masker(pi_rgb, [o['box'] for o in out]) if out else None
    # The projected box can be smaller than the item in the Pi image (the wrist saw only part of it, or the item
    # moved between the two frames: 20261209-221937 000015/000017). SAM again in a box grown by --pi-grow on
    # every side: an item mask that reaches well past the projected box means the label would be cut.
    grown = []
    for o in out:
        x0, y0, x1, y1 = o['box']
        gx, gy = args.pi_grow*(x1 - x0), args.pi_grow*(y1 - y0)
        grown.append([max(x0 - gx, 0), max(y0 - gy, 0), min(x1 + gx, w - 1), min(y1 + gy, h - 1)])
    wide = masker(pi_rgb, grown) if out and masks is not None else None
    for k, o in enumerate(out):
        x0, y0, x1, y1 = o['box']
        if masks is None:
            mask = np.zeros((h, w), bool); mask[int(y0):int(y1)+1, int(x0):int(x1)+1] = True
        else:
            mask = masks[k]
            inside_box = np.zeros((h, w), bool); inside_box[int(y0):int(y1)+1, int(x0):int(x1)+1] = True
            fill = (mask & inside_box).sum() / max((x1 - x0 + 1)*(y1 - y0 + 1), 1)
            spill = (mask & ~inside_box).sum() / max(mask.sum(), 1)
            if not .2 <= fill <= 1.05 or spill > .1:
                reasons.append(f"pi-mask {o['type']} fill {fill:.2f} spill {spill:.2f}")
            ys, xs = np.nonzero(attached(wide[k], mask))
            my, mx = np.nonzero(mask)
            if len(xs) and len(mx):
                # A side counts only where the box mask already runs into the projected box edge (the pad leaves a
                # few pixels around a whole item) and the grown-box mask goes on past it: the item was cut there.
                bw, bh, edge = max(x1 - x0, 1), max(y1 - y0, 1), args.pi_pad/2
                sides = [(mx.min() - x0 <= edge and x0 > 0, (x0 - xs.min())/bw),
                         (x1 - mx.max() <= edge and x1 < w - 1, (xs.max() - x1)/bw),
                         (my.min() - y0 <= edge and y0 > 0, (y0 - ys.min())/bh),
                         (y1 - my.max() <= edge and y1 < h - 1, (ys.max() - y1)/bh)]
                over = max([o_ for touch, o_ in sides if touch], default=0.)
                if over > args.pi_clip:
                    reasons.append(f"pi-clip {o['type']} {over:.2f}")
        o['poly'] = polygon(mask, 40)
        if o['poly'] is None:
            reasons.append(f"pi-mask {o['type']} empty")
    return dict(ok=not reasons and bool(out), reasons=reasons or ([] if out else ['pi-none']), objects=out)


def overlay(rgb, result, title):
    img = rgb[:, :, ::-1].copy()
    for k, o in enumerate(result['objects']):
        colour = COLOURS[k % len(COLOURS)]
        if o.get('poly') is not None:
            cv2.polylines(img, [o['poly'].astype(np.int32)], True, colour, 2)
        x0, y0, x1, y1 = map(int, o['box'])
        cv2.rectangle(img, (x0, y0), (x1, y1), colour, 1)
        cv2.putText(img, f"{o['cls']} {o['p']:.2f}", (x0, max(14, y0 - 4)), 0, .5, colour, 2)
    cv2.putText(img, title, (6, img.shape[0] - 8), 0, .5, (0, 255, 0) if result['ok'] else (0, 0, 255), 2)
    return img


def sheet(paths, out, cols=6, width=320):
    tiles = [cv2.imread(str(p)) for p in paths]
    if not tiles:
        return
    h = round(tiles[0].shape[0]*width/tiles[0].shape[1])
    tiles = [cv2.resize(t, (width, h)) for t in tiles]
    rows = [np.hstack(tiles[i:i+cols] + [np.zeros_like(tiles[0])]*(cols - len(tiles[i:i+cols])))
            for i in range(0, len(tiles), cols)]
    cv2.imwrite(str(out), np.vstack(rows), [cv2.IMWRITE_JPEG_QUALITY, 80])


def main():
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('sessions', nargs='+', type=Path, help='Folders from tools/capture_detect.py')
    parser.add_argument('--out', type=Path, default=Path('/data/detect/real/labeled'))
    parser.add_argument('--sam', default='sam2.1_b.pt', help="Ultralytics SAM weights, or 'none' for depth masks")
    parser.add_argument('--device', default=None, help="SAM device: cpu, 0 (GPU); default GPU if 1.5 GB is free")
    parser.add_argument('--pad', type=int, default=8, help='Pixels added around the depth box for the SAM prompt')
    parser.add_argument('--min-colour', type=float, default=.6, help='Assignment probability needed per item')
    parser.add_argument('--min-identity', type=float, default=.3,
                        help='item_identity probability (size + colour, all three types) needed for the assigned type')
    parser.add_argument('--min-cover', type=float, default=.6, help='Share of the depth pixels SAM must cover')
    parser.add_argument('--no-pi', action='store_true', help='Leave the Pi camera frames out')
    parser.add_argument('--pi-pad', type=float, default=6., help='Pixels added around the projected box (Pi)')
    parser.add_argument('--pi-grow', type=float, default=.3,
                        help='Pi check: SAM again in the projected box grown by this share on every side')
    parser.add_argument('--pi-clip', type=float, default=.2,
                        help='Pi check: that mask may reach this share of the box size past the projected box')
    parser.add_argument('--pi-inside', type=float, default=.4,
                        help='Share of the projected box inside the Pi image needed to label it (clipped at the edge)')
    parser.add_argument('--pi-dt', type=float, default=.35, help='Largest Pi - wrist stamp difference (s) to use a Pi frame')
    parser.add_argument('--sheet', type=int, default=60, help='Frames per contact sheet')
    args = parser.parse_args()
    device = args.device
    if device is None:
        # Isaac often holds most of the 8 GB GPU: SAM needs ~1 GB, otherwise run it on the CPU (slower, same masks).
        import torch
        device = 'cpu' if not torch.cuda.is_available() or torch.cuda.mem_get_info()[0] < 1.5e9 else 0
        print('SAM device:', device, flush=True)
    masker = Masker(args.sam, device)
    for session in args.sessions:
        meta = json.loads((session/'session.json').read_text())
        items = meta['items']
        assert all(v['cls'] in CLASSES for v in items.values()), items
        out = args.out/session.name
        for sub in ('images', 'labels', 'review/ok', 'review/bad'):
            (out/sub).mkdir(parents=True, exist_ok=True)
        K = meta['K']
        pi_view = PiView()
        report, counts = [], {}
        for line in (session/'frames.jsonl').read_text().splitlines():
            row = json.loads(line)
            rgb = cv2.imread(str(session/row['image']))[:, :, ::-1]
            depth = cv2.imread(str(session/row['depth']), cv2.IMREAD_UNCHANGED).astype(np.float32) / 1000.
            depth[depth <= 0] = np.nan
            result = label_frame(rgb, depth, K, np.array(row['cam_T']), items, masker, args)
            stem = Path(row['image']).stem

            def save(name, source, image, result):
                title = 'OK' if result['ok'] else ', '.join(result['reasons'])
                cv2.imwrite(str(out/'review'/('ok' if result['ok'] else 'bad')/f'{name}.jpg'),
                            overlay(image, result, f'{name} {title}'), [cv2.IMWRITE_JPEG_QUALITY, 85])
                if result['ok']:
                    h, w = image.shape[:2]
                    lines = [f"{CLASSES.index(o['cls'])} " + ' '.join(f'{v:.5f}' for v in (o['poly']/[w, h]).clip(0, 1).reshape(-1))
                             for o in result['objects']]
                    if not (out/'images'/f'{name}.jpg').exists():
                        link(source, out/'images'/f'{name}.jpg')
                    (out/'labels'/f'{name}.txt').write_text('\n'.join(lines) + '\n')
                    for o in result['objects']:
                        counts[o['cls']] = counts.get(o['cls'], 0) + 1
                report.append(dict(frame=name, ok=result['ok'], reasons=result['reasons'],
                                   objects=[dict(cls=o['cls'], p=o['p'], est_pose=o['est_pose'], box=list(map(int, o['box'])))
                                            for o in result['objects']]))

            save(stem, session/row['image'], rgb, result)
            # The Pi frame needs every item located in the wrist frame (mask problems there are wrist-only).
            wrist_found = all(reason.startswith('mask') for reason in result['reasons'])
            if row.get('pi') and not args.no_pi and wrist_found and abs(row.get('pi_dt_s', 0.)) <= args.pi_dt:
                pi_rgb = cv2.imread(str(session/row['pi']))[:, :, ::-1]
                if not items:      # background session (capture_detect --items none): the Pi frame has no item either
                    save(f'{stem}_pi', session/row['pi'], pi_rgb, dict(ok=True, reasons=[], objects=[]))
                    continue
                pi_K = meta.get('pi_K') or PI_K_NOMINAL
                q_sim = real_arm.to_sim(np.array(row['q_real']), meta.get('joint2_offset', 0.)) if row.get('q_real') else None
                save(f'{stem}_pi', session/row['pi'], pi_rgb, label_pi(pi_rgb, result['objects'], pi_view, pi_K, q_sim, masker, args))
        ok = sorted((out/'review'/'ok').glob('*.jpg'))
        for i in range(0, len(ok), args.sheet):
            sheet(ok[i:i+args.sheet], out/f'sheet_ok_{i//args.sheet:02d}.jpg')
        bad = sorted((out/'review'/'bad').glob('*.jpg'))
        sheet(bad[:args.sheet], out/'sheet_bad.jpg')
        why = {}
        for r in report:
            for reason in r['reasons']:
                key = reason.split()[0]
                why[key] = why.get(key, 0) + 1
        (out/'summary.json').write_text(json.dumps(dict(items=items, frames=len(report), ok=sum(r['ok'] for r in report),
                                                        instances=counts, reasons=why, per_frame=report), indent=1))
        print(f"{session.name}: {sum(r['ok'] for r in report)}/{len(report)} ok, review {why}, instances {counts} -> {out}",
              flush=True)


if __name__ == '__main__':
    main()
