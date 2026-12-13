"""Item detector for the real robot: the YOLO-seg model of learning/train_detector.py (ten classes = can / carton /
PET x intact / crushed x upright / lying) on the wrist D435 or the front Pi camera.

  det = Detector()                     # /data/detect/runs/v1/weights/best.pt, GPU when there is one
  found = det.detect(rgb)              # [dict(name, item, crushed, pose, conf, box, mask)], rgb H x W x 3 uint8

Where an item is (base_footprint or map frame, the frame of T_cam):
  depth_position(found[k], depth, K, T_cam)   wrist D435: median of the mask's aligned depth points above the floor
  floor_position(found[k], K, T_cam)          no depth (Pi camera, 6.7 cm above the floor): the lowest mask rows are
                                              where the item touches the floor; ray -> floor plane, then half the
                                              item's depth further along the view. Good to ~1 m (at 1 m one image row
                                              is 4.5 cm of floor), so these are candidates to look at with the wrist.
  match(found, uv, shape)                     the detection covering a depth cluster's pixels (learning/patrol.py)

Serve mode for the system-python mission (one JSON line in, one out, as student_worker.py):
  PYTHONPATH=~/waffle_mpx/.detect-deps ~/IsaacLab-course/.venv/bin/python learning/item_detector.py serve
  in  {"image": "/path/view3.jpg"}
  out {"found": [{"name", "item", "crushed", "pose", "conf", "box", "mask_png"}]}   mask_png: path of a 0/255 PNG
"""
import json
import math
from pathlib import Path
import sys

import numpy as np

CLASSES = ['can_upright', 'can_lying', 'can_crushed_upright', 'can_crushed_lying',
           'pack_upright', 'pack_lying', 'pack_crushed_upright', 'pack_crushed_lying',
           'pet_upright', 'pet_lying']                      # = learning/detect_dataset.py CLASSES
ITEM_LONG = {'can': 'can_slim', 'pack': 'paper_pack', 'pet': 'pet_bottle'}
KOREAN = {'can_slim': '캔', 'paper_pack': '종이팩', 'pet_bottle': '페트병'}
WEIGHTS = Path('/data/detect/runs/v1/weights/best.pt')
CONF = .40                 # lowest score kept
ALT_CONF = .10             # other classes of a kept object are listed in its 'others' down to this score
UPRIGHT_MIN = .095         # m: a Pi 'upright' item lower than this is lying. Pi heights (2026-12-10 tests, conf > .8):
                           # upright can / pack / pet 13.7 / 12.8 / 15.5 cm (5th pct), lying can 6.4, lying pack
                           # 5-7.4; a lying pack seen end on was 'can_upright' 0.56 at 5.9 cm (pack_crushed_lying 0.15)
SAME_IOU = .6              # masks overlapping this much are one object: the model (no NMS across classes) can give
                           # one can both 'crushed' and 'intact' boxes (12-07 patrol frames); the best score stays and
                           # the other classes go to its 'others'
FLOOR_BAND = 3             # px: mask rows this close to the lowest one are the floor contact
BOTTOM_CUT = 2             # px: a mask this close to the image bottom is cut (the contact is out of view)
HALF_DEPTH = .03           # m: contact line -> item centre for upright items and lying ones seen from the side
HALF_DEPTH_END = .065      # ... lying items seen end on (narrow on the floor)
SIDE_ON = .10              # m: a lying item's contact line at least this wide is seen from the side
DEPTH_MIN = .28            # m: closer wrist depth is the gripper fingers (learning/patrol.py FINGER_DEPTH)
TOP_Z = .015               # m: depth points above this are the item (below: floor spill at the mask edge)
# Pi floor positions against the wrist depth positions of the same items (131 pairs, 18 capture sessions, 2026-12-10):
# with the URDF mount the Pi put every item 6 cm (0.4 m) to 21 cm (1 m) too far, never to the side. Turning the
# camera 1.25 deg further down fits (median 2.2 cm within 0.5 m, 3.4 cm at 0.5-0.8 m; half/half cross-check 2.8-3.0
# cm). Only for the floor projection here: the URDF (shared with the team and the sim) keeps the image-matched mount.
PI_PITCH_FIX = math.radians(1.25)
PI_MAX_RANGE = .85         # m: farther Pi positions are off by 25 cm and more (one row ~ 4.5 cm of floor at 1 m)
PI_K = (331.0, 330.5, 200., 150.)   # tools/pi_camera_node.py camera_info at 400 x 300


def parse(name):
    """'can_crushed_lying' -> ('can_slim', True, 'lying')."""
    short, *rest = name.split('_')
    return ITEM_LONG[short], 'crushed' in rest, rest[-1]


def describe(d):
    """Korean label of one detection, e.g. '찌그러진 캔 누움 0.83'."""
    return (f"{'찌그러진 ' if d['crushed'] else ''}{KOREAN[d['item']]} {'누움' if d['pose'] == 'lying' else '세움'} "
            f"{d['conf']:.2f}")


class Detector:
    def __init__(self, weights=WEIGHTS, device=None, conf=CONF, imgsz=640):
        from ultralytics import YOLO
        import torch
        self.model = YOLO(str(weights), task='segment')
        self.device = device or ('cuda:0' if torch.cuda.is_available() else 'cpu')
        self.conf, self.imgsz = conf, imgsz
        self.names = [self.model.names[i] for i in range(len(self.model.names))]
        if self.names != CLASSES:
            raise ValueError(f'{weights}: classes {self.names} are not the detector classes')

    def detect(self, rgb):
        rgb = np.asarray(rgb)
        r = self.model.predict(np.ascontiguousarray(rgb[:, :, ::-1]), conf=min(self.conf, ALT_CONF), imgsz=self.imgsz,
                               device=self.device, retina_masks=True, verbose=False)[0]
        if r.masks is None or not len(r.boxes):
            return []
        masks = r.masks.data.cpu().numpy() > .5
        out = []
        for k, (box, conf, cls) in enumerate(zip(r.boxes.xyxy.cpu().numpy(), r.boxes.conf.cpu().numpy(),
                                                 r.boxes.cls.cpu().numpy().astype(int))):
            item, crushed, pose = parse(self.names[cls])
            out.append(dict(name=self.names[cls], item=item, crushed=crushed, pose=pose, conf=float(conf),
                            box=[float(v) for v in box], mask=masks[k], others=[]))
        return [d for d in dedupe(out) if d['conf'] >= self.conf]


def fix_pose(det, fp):
    """A Pi detection called upright but lower than UPRIGHT_MIN (floor_position height) is lying: take its best
    lying class from 'others', else the same item lying. Returns det itself when nothing changes, else a new dict
    with 'was' (the model's class); the score stays the model's."""
    if det['pose'] != 'upright' or fp is None or fp['cut'] or fp['top_cut'] or fp['height'] >= UPRIGHT_MIN:
        return det
    lying = [(n, c) for n, c in det['others'] if parse(n)[2] == 'lying']
    name = max(lying, key=lambda e: e[1])[0] if lying else det['name'].rsplit('_', 1)[0] + '_lying'
    item, crushed, pose = parse(name)
    return dict(det, name=name, item=item, crushed=crushed, pose=pose, was=det['name'],
                others=[(det['name'], round(det['conf'], 3))] + [o for o in det['others'] if o[0] != name])


def dedupe(found, iou=SAME_IOU):
    """One detection per object (see SAME_IOU), best score first."""
    kept = []
    for d in sorted(found, key=lambda d: -d['conf']):
        for k in kept:
            inter = np.logical_and(k['mask'], d['mask']).sum()
            union = np.logical_or(k['mask'], d['mask']).sum()
            if union and inter/union >= iou:
                k['others'].append((d['name'], round(d['conf'], 3)))
                break
        else:
            kept.append(d)
    return kept


# ---------------------------------------------------------------- positions
def pi_T():
    """4 x 4 base_footprint <- pi_camera_optical_frame for floor positions (URDF mount + PI_PITCH_FIX)."""
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import real_arm
    T = real_arm.UrdfChain('pi_camera_optical_frame').fk({})
    c, s = math.cos(PI_PITCH_FIX), math.sin(PI_PITCH_FIX)
    T[:3, :3] = np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]]) @ T[:3, :3]     # about the base y axis: down
    return T


def _rays(uv, K, T_cam):
    fx, fy, cx, cy = K
    d = np.stack([(uv[:, 0] - cx)/fx, (uv[:, 1] - cy)/fy, np.ones(len(uv))], 1)
    return np.asarray(T_cam)[:3, 3], d @ np.asarray(T_cam)[:3, :3].T


def floor_position(det, K, T_cam, floor_z=0.):
    """Item centre on the floor from a camera without depth. T_cam: frame <- optical frame (z up in that frame).
    Returns dict(xy, range, contact, width, cut, height, top_cut) or None when the contact rows look above the
    horizon. height: the mask's top row on the vertical plane through the contact line (top_cut: top at the image
    edge, so the height is only a lower bound)."""
    mask = det['mask']
    rows = np.flatnonzero(mask.any(1))
    if not len(rows):
        return None
    h = mask.shape[0]
    bottom = rows.max()
    v, u = np.nonzero(mask[bottom - FLOOR_BAND:bottom + 1])
    v = v + bottom - FLOOR_BAND
    uv = np.stack([u, v], 1).astype(float) + .5
    origin, rays = _rays(uv, K, T_cam)
    down = rays[:, 2] < -1e-4
    if down.sum() < 2:
        return None
    t = (floor_z - origin[2])/rays[down, 2]
    pts = origin[:2] + t[:, None]*rays[down, :2]
    contact = np.median(pts, 0)
    look = contact - origin[:2]
    rng = float(np.linalg.norm(look))
    across = np.array([-look[1], look[0]])/max(rng, 1e-9)
    width = float(np.ptp(pts @ across))           # contact line across the view
    half = HALF_DEPTH if det['pose'] == 'upright' or width >= SIDE_ON else HALF_DEPTH_END
    centre = contact + half*look/max(rng, 1e-9)
    top = rows.min()
    tu = np.flatnonzero(mask[top])
    _, tray = _rays(np.array([[tu.mean() + .5, top + .5]]), K, T_cam)
    height = float(origin[2] + rng*tray[0, 2]/max(np.linalg.norm(tray[0, :2]), 1e-9) - floor_z)
    return dict(xy=centre, range=float(np.linalg.norm(centre - origin[:2])), contact=contact, width=width,
                cut=bool(bottom >= h - 1 - BOTTOM_CUT), height=height, top_cut=bool(top <= BOTTOM_CUT))


def depth_position(det, depth, K, T_cam, floor_z=0.):
    """Item centre from the aligned depth inside the mask (wrist D435). depth: metres on the colour grid (0 = none).
    Returns dict(xy, top, points) or None with too few depth points on the item."""
    import cv2
    mask = cv2.erode(det['mask'].astype(np.uint8), np.ones((5, 5), np.uint8)).astype(bool)
    d = np.asarray(depth, np.float32)
    if d.shape != mask.shape:
        mask = cv2.resize(mask.astype(np.uint8), (d.shape[1], d.shape[0]), interpolation=cv2.INTER_NEAREST) > 0
        sx, sy = d.shape[1]/det['mask'].shape[1], d.shape[0]/det['mask'].shape[0]
        K = (K[0]*sx, K[1]*sy, K[2]*sx, K[3]*sy)
    ok = mask & np.isfinite(d) & (d > DEPTH_MIN) & (d < 3.)
    v, u = np.nonzero(ok)
    if len(v) < 20:
        return None
    origin, rays = _rays(np.stack([u, v], 1).astype(float), K, T_cam)
    pts = origin + rays*d[v, u, None]
    top = pts[:, 2] > floor_z + TOP_Z
    if top.sum() < 20:
        return None
    return dict(xy=np.median(pts[top, :2], 0), top=float(np.percentile(pts[top, 2] - floor_z, 95)),
                points=int(top.sum()))


def match(found, uv, shape, share=.5):
    """The detection whose mask covers at least `share` of a cluster's pixels (uv: N x 2 column, row on a grid of
    `shape`), best covered first; None if no mask does."""
    best, best_share = None, share
    uv = np.asarray(uv, int)
    for d in found or ():
        m = d['mask']
        if m.shape != tuple(shape):
            sy, sx = m.shape[0]/shape[0], m.shape[1]/shape[1]
            cols = np.clip((uv[:, 0]*sx).astype(int), 0, m.shape[1] - 1)
            rows = np.clip((uv[:, 1]*sy).astype(int), 0, m.shape[0] - 1)
        else:
            cols, rows = np.clip(uv[:, 0], 0, m.shape[1] - 1), np.clip(uv[:, 1], 0, m.shape[0] - 1)
        s = float(m[rows, cols].mean()) if len(uv) else 0.
        if s >= best_share:
            best, best_share = d, s
    return best


# ---------------------------------------------------------------- drawing
COLOURS = {'can_slim': (230, 60, 60), 'paper_pack': (60, 160, 240), 'pet_bottle': (80, 210, 90)}


def draw(rgb, found, notes=None):
    """Copy of rgb with the masks, boxes and labels (notes[k]: extra text under detection k)."""
    import cv2
    out = np.asarray(rgb).copy()
    placed = []                      # label rectangles so far: a label that would cover one moves up a line
    for k in sorted(range(len(found)), key=lambda k: found[k]['box'][0]):
        d = found[k]
        c = COLOURS[d['item']]
        out[d['mask']] = (.55*out[d['mask']] + .45*np.array(c)).astype(np.uint8)
        x0, y0, x1, y1 = (int(round(v)) for v in d['box'])
        cv2.rectangle(out, (x0, y0), (x1, y1), c, 1)
        text = f"{d['name']} {d['conf']:.2f}" + (f" {notes[k]}" if notes and notes[k] else '')
        (tw, th), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, .38, 1)
        tx = min(x0, out.shape[1] - tw - 1)
        ty = max(10, y0 - 3)
        while any(tx < a1 and a0 < tx + tw and ty - th - 2 < b1 and b0 < ty + 2 for a0, b0, a1, b1 in placed) and ty > 10:
            ty -= th + 4
        ty = max(10, ty)
        placed.append((tx, ty - th - 2, tx + tw, ty + 2))
        cv2.line(out, (tx, ty + 2), (x0, y0), c, 1) if ty < y0 - 6 else None
        cv2.putText(out, text, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, .38, (0, 0, 0), 3, cv2.LINE_AA)
        cv2.putText(out, text, (tx, ty), cv2.FONT_HERSHEY_SIMPLEX, .38, (255, 255, 255), 1, cv2.LINE_AA)
    return out


# ---------------------------------------------------------------- serve
def serve(weights):
    """JSON lines on stdin/stdout for learning/mission.py (system python without torch)."""
    import cv2
    det = Detector(weights)
    print(json.dumps(dict(ready=True, device=det.device)), flush=True)
    for line in sys.stdin:
        if not line.strip():
            continue
        try:
            req = json.loads(line)
            image = Path(req['image'])
            rgb = cv2.imread(str(image))[:, :, ::-1]
            found = det.detect(rgb)
            rows = []
            for k, d in enumerate(found):
                png = image.with_name(f'{image.stem}_det{k}.png')
                cv2.imwrite(str(png), d['mask'].astype(np.uint8)*255)
                rows.append(dict({key: d[key] for key in ('name', 'item', 'crushed', 'pose', 'conf', 'box', 'others')},
                                 mask_png=str(png)))
            if req.get('draw'):
                cv2.imwrite(str(req['draw']), draw(rgb, found)[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 85])
            print(json.dumps(dict(found=rows)), flush=True)
        except Exception as exc:     # noqa: BLE001 -- one bad request must not end the worker
            print(json.dumps(dict(error=f'{type(exc).__name__}: {exc}')), flush=True)


class Client:
    """learning/mission.py side of serve(): starts the worker under the venv python, detect(path) -> list of dicts
    with the mask read back as a bool image."""

    def __init__(self, weights=WEIGHTS, python=Path.home()/'IsaacLab-course/.venv/bin/python',
                 deps=Path.home()/'waffle_mpx/.detect-deps'):
        import os
        import subprocess
        env = dict(os.environ)
        env['PYTHONPATH'] = ':'.join(filter(None, [str(deps), env.get('PYTHONPATH')]))
        self.proc = subprocess.Popen([str(python), str(Path(__file__).resolve()), 'serve', '--weights', str(weights)],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, env=env)
        hello = json.loads(self.proc.stdout.readline() or '{}')
        if not hello.get('ready'):
            raise RuntimeError(f'탐지기 worker가 뜨지 않았습니다 ({weights})')
        self.device = hello['device']

    def detect(self, image, draw=None):
        from PIL import Image
        self.proc.stdin.write(json.dumps(dict(image=str(image), draw=str(draw) if draw else None)) + '\n')
        self.proc.stdin.flush()
        reply = json.loads(self.proc.stdout.readline() or '{"error": "worker ended"}')
        if 'error' in reply:
            raise RuntimeError(f"탐지기: {reply['error']}")
        for d in reply['found']:
            with Image.open(d['mask_png']) as m:
                d['mask'] = np.asarray(m) > 127
        return reply['found']

    def close(self):
        try:
            self.proc.stdin.close()
            self.proc.wait(5.)
        except Exception:            # noqa: BLE001
            self.proc.kill()


if __name__ == '__main__':
    import argparse
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('command', choices=['serve', 'image'])
    p.add_argument('images', nargs='*', type=Path, help='image: draw the detections next to each image (*_det.jpg)')
    p.add_argument('--weights', type=Path, default=WEIGHTS)
    a = p.parse_args()
    if a.command == 'serve':
        serve(a.weights)
    else:
        import cv2
        detector = Detector(a.weights)
        for path in a.images:
            rgb = cv2.imread(str(path))[:, :, ::-1]
            found = detector.detect(rgb)
            cv2.imwrite(str(path.with_name(path.stem + '_det.jpg')), draw(rgb, found)[:, :, ::-1])
            print(path.name, '; '.join(describe(d) for d in found) or '-')
