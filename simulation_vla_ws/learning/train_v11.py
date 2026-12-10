"""Student v11: the v10 student with the real robot's three streams (user, 2026-12-08: "RGB + depth + Pi camera").

Inputs (sim/project3_teacher.py --v11-sensors on simulation/project3_v11, the scene built from robot/project3_full.urdf):
  - wrist D435 colour 640x360 (real camera_info) -> frozen SmolVLM2 (as v10) and the eye;
  - wrist aligned depth 640x360 (u16 mm; the sim adds the real D435 look, sim/depth_look.py: 424x240 blocks, stereo
    shadow left of near objects, nothing closer than 10 cm, noise) -> two more eye channels (depth, has-depth);
  - front Pi camera 400x300 -> a second small eye (the item while the base drives in, the gripper and item at the grasp).
Everything else is v10: 8 modes incl. "none" (named item not in view), the named item conditions the eyes (FiLM), the
auxiliary target-pixel loss (wrist image), --max-still, absent-share, 7-dim chunks (twist + joints + gripper in real
gripper units, floor_grasp.real_gripper).

  ~/IsaacLab-course/.venv/bin/python learning/train_v11.py ~/waffle_mpx/learning_runs/p3-v11 \
      ~/waffle_mpx/learning_runs/p3-student-v11.pt --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3 --max-still 4
  # encode only (while the teacher still runs):  ... train_v11.py <roots...> --encode-only
"""
import argparse
import hashlib
import json
from multiprocessing import Pool
from pathlib import Path
import sys
import time

import numpy as np
import torch
from torch import nn
from torch.nn import functional as Fn
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(Path.home()/'waffle_mpx/src/learning')]
from actions import SCHEMA, normalized, LOW, HIGH     # noqa: E402
from policy import REV, Encoder                        # noqa: E402
from train_chunk import augment, recompress, to_commands   # noqa: E402
from train_v8 import SpatialSoftmax                    # noqa: E402
from train_v10 import ITEMS, MODES, NONE, PHASES, mode_of, named_item   # noqa: E402
from instructions_v10 import paraphrase_v10, parse_target   # noqa: E402

KIND = 'project3-v11'
COLOR = (640, 360)                 # wrist colour / aligned depth stream
PI = (400, 300)                    # front Pi camera stream
EYE_W, EYE_H = 96, 54              # wrist eye input (16:9 like the stream)
PI_W, PI_H = 80, 60                # Pi eye input
NEAR, FAR = .07, 1.0               # depth range coded in the eye (m); 0 = no depth
# Depth the policy is allowed to trust (2026-12-09, user: the D435 depth breaks below some distance; it must not mislead
# the policy). Real: nothing valid under 10 cm, and the black fingers read wrong far values (0.34-0.46 m behind them,
# camcheck-20261209-155609). Same rule for sim and real frames: no depth under TRUST_NEAR, none on dark pixels.
TRUST_NEAR, DARK = .12, 40
DEPTH_DROP = .15                   # training: whole depth channel dropped in this share of samples (RGB alone must do)
PI_JPEG = 80                       # tools/pi_camera_node.py default


def depth_code(depth_m):
    """(H, W) metres (0 = none) -> uint8: 0 none, 1-255 NEAR..FAR."""
    d = np.asarray(depth_m, np.float32)
    q = np.clip(np.round((d - NEAR)/(FAR - NEAR)*254) + 1, 1, 255)
    return np.where(d > 0, q, 0).astype(np.uint8)


def wrist_small(image, depth_m, quality=0):
    """PIL colour frame + aligned depth (H, W metres or None) -> (4, EYE_H, EYE_W) uint8 (RGB, depth code).
    The depth is sampled (nearest), not averaged: a blend of a finger and the floor behind it is neither."""
    rgb = np.asarray(recompress(image.convert('RGB'), quality).resize((EYE_W, EYE_H), Image.BILINEAR), np.uint8)
    if depth_m is None:
        code = np.zeros((EYE_H, EYE_W), np.uint8)
    else:
        d = np.asarray(depth_m, np.float32)
        full = np.asarray(image.convert('L').resize((d.shape[1], d.shape[0]), Image.BILINEAR), np.float32)
        d = np.where((d < TRUST_NEAR) | (full < DARK), 0., d)
        code = np.asarray(Image.fromarray(depth_code(d)).resize((EYE_W, EYE_H), Image.NEAREST), np.uint8)
    return np.concatenate([rgb.transpose(2, 0, 1), code[None]], 0)


def pi_small(image, quality=PI_JPEG):
    if image is None:
        return np.zeros((3, PI_H, PI_W), np.uint8)
    return np.asarray(recompress(image.convert('RGB'), quality).resize((PI_W, PI_H), Image.BILINEAR),
                      np.uint8).transpose(2, 0, 1).copy()


def read_depth(path):
    with Image.open(path) as im:
        return np.asarray(im, np.float32) / 1000.


def _frame_job(job):
    episode, row, quality = job
    with Image.open(episode/row['image']) as im:
        wrist = wrist_small(im, read_depth(episode/row['depth']) if row.get('depth') else None, quality)
    if row.get('pi'):
        with Image.open(episode/row['pi']) as im:
            pi = pi_small(im)
    else:
        pi = pi_small(None)
    return wrist, pi


def wrist_input(x):
    """(N, 4, H, W) float, raw uint8 values -> (N, 5, H, W): RGB - .5, depth in [0, 1], has-depth."""
    rgb = x[:, :3] / 255 - .5
    code = x[:, 3:4]
    valid = (code > 0).to(x.dtype)
    return torch.cat([rgb, valid*(code - 1)/254, valid], 1)


class FilmEyeV11(nn.Module):
    """v10 FilmEye (CoordConv, FiLM by the named item, spatial soft-argmax) for `channels` input channels."""

    def __init__(self, channels, keypoints=64, out=128, items=len(ITEMS), pixel=True):
        super().__init__()
        def block(i, o, k, s):
            return nn.Sequential(nn.Conv2d(i, o, k, s, k // 2), nn.GroupNorm(8, o), nn.SiLU())
        self.b1, self.b2, self.b3 = block(channels + 2, 32, 5, 2), block(32, 64, 3, 2), block(64, 64, 3, 1)
        self.key = nn.Conv2d(64, keypoints, 3, 1, 1)
        self.film = nn.Linear(items, 2 * 64)
        nn.init.zeros_(self.film.weight); nn.init.zeros_(self.film.bias)
        self.soft = SpatialSoftmax()
        self.out = nn.Sequential(nn.Linear(3 * keypoints, out), nn.SiLU())
        self.pixel = nn.Sequential(nn.Linear(3 * keypoints + items, 128), nn.SiLU(), nn.Linear(128, 3)) if pixel else None

    def forward(self, x, item):
        n, _, h, w = x.shape
        ys = torch.linspace(-1, 1, h, device=x.device).view(1, 1, h, 1).expand(n, 1, h, w)
        xs = torch.linspace(-1, 1, w, device=x.device).view(1, 1, 1, w).expand(n, 1, h, w)
        f = self.b2(self.b1(torch.cat([x, xs, ys], 1)))
        gamma, beta = self.film(item).chunk(2, -1)
        f = self.key(self.b3(f * (1 + gamma[:, :, None, None]) + beta[:, :, None, None]))
        k = torch.cat([self.soft(f), f.mean((2, 3))], -1)
        return self.out(k), (self.pixel(torch.cat([k, item], -1)) if self.pixel is not None else None)


class V11Head(nn.Module):
    def __init__(self, vlm_width, chunk, modes=len(MODES), items=len(ITEMS), hidden=512, eye=128, pi_eye=64, dims=7):
        super().__init__()
        self.chunk, self.dims, self.modes = chunk, dims, modes
        self.eye = FilmEyeV11(5, out=eye, items=items)
        self.pi_eye = FilmEyeV11(3, keypoints=32, out=pi_eye, items=items, pixel=False)
        self.vlm_in = nn.Sequential(nn.LayerNorm(vlm_width), nn.Linear(vlm_width, 128), nn.SiLU())
        seen = 128 + eye + pi_eye + items
        self.classifier = nn.Sequential(nn.LayerNorm(seen), nn.Linear(seen, 256), nn.SiLU(), nn.Linear(256, modes))
        width = 7 + seen + modes
        self.net = nn.Sequential(nn.LayerNorm(width), nn.Linear(width, hidden), nn.SiLU(),
                                 nn.Linear(hidden, hidden), nn.SiLU(), nn.Linear(hidden, chunk * dims))

    def forward(self, state, vlm, wrist, pi, item, mode=None):
        """state (N, 7) normalized (measured twist zeroed, as v9/v10), vlm (N, W), wrist (N, 5, EYE_H, EYE_W) from
        wrist_input, pi (N, 3, PI_H, PI_W) in [0, 1], item (N, 3) one-hot, mode one-hot or None (argmax)."""
        state = torch.cat([torch.zeros_like(state[:, :2]), state[:, 2:]], -1)
        v = self.vlm_in(vlm)
        e, pixel = self.eye(wrist, item)
        pe, _ = self.pi_eye(pi - .5, item)
        seen = torch.cat([v, e, pe, item], -1)
        logits = self.classifier(seen)
        if mode is None:
            mode = Fn.one_hot(logits.argmax(-1), self.modes).to(v.dtype)
        return self.net(torch.cat([state, seen, mode], -1)).reshape(-1, self.chunk, self.dims), logits, pixel


class V11Policy:
    """Inference for ros_student / the simulation tests: predict(image, task, state, elapsed, depth=, pi=).
    image: PIL wrist colour 640x360, depth: aligned depth (H, W) metres (0 = none), pi: PIL Pi frame.
    last_mode['item'] == 'none': stop (target not in view)."""

    def __init__(self, path, device):
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data['kind'] != KIND or data['encoder_revision'] != REV:
            raise ValueError('not a Project 3 v11 checkpoint')
        self.encoder = Encoder('vla', device)
        self.modes = [tuple(m) for m in data['modes']]
        self.head = V11Head(data['vlm_width'], data['chunk'], len(self.modes)).to(device).eval()
        self.head.load_state_dict(data['weights'])
        self.device, self.drives_base, self.last_mode = device, True, None
        self.start = 'look'
        self.jpeg_quality = int(data.get('jpeg_quality', 0))
        self.pi_jpeg_quality = int(data.get('pi_jpeg_quality', PI_JPEG))
        self.none_threshold = float(data.get('none_threshold', .5))
        self.needs = ('depth', 'pi')

    @torch.inference_mode()
    def predict(self, image, task, state, elapsed=None, depth=None, pi=None):
        if depth is None or pi is None:
            raise ValueError('the v11 student needs the aligned depth and the Pi camera frame')
        state = np.asarray(state, float)
        target = parse_target(task)
        item = torch.zeros(1, len(ITEMS), device=self.device); item[0, ITEMS.index(target.item)] = 1
        vlm = torch.tensor(self.encoder(image, task, state)[7:].cpu().numpy()[None], dtype=torch.float32, device=self.device)
        wrist = wrist_input(torch.tensor(wrist_small(image, depth)[None], device=self.device).float())
        pim = torch.tensor(pi_small(pi, 0)[None], device=self.device).float() / 255
        s = torch.tensor(normalized(state)[None], dtype=torch.float32, device=self.device)
        _, logits, pixel = self.head(s, vlm, wrist, pim, item)
        prob = torch.softmax(logits[0], -1).cpu().numpy()
        grasp = prob.copy(); grasp[NONE] = -1.
        # The instruction names the item and maybe its pose: only those grasp modes may be chosen. Real run 6
        # (2026-12-10) picked lying_cap_near for '세워진 페트병' and closed with a top-down wrist beside the bottle.
        for j, (it, po) in enumerate(self.modes):
            if j != NONE and (it != target.item or (target.pose and not po.startswith(target.pose))):
                grasp[j] = -1.
        k = NONE if prob[NONE] >= self.none_threshold else int(grasp.argmax())
        mode = Fn.one_hot(torch.tensor([k], device=self.device), len(self.modes)).float()
        chunk = self.head(s, vlm, wrist, pim, item, mode)[0][0].cpu().numpy()
        px = pixel[0].cpu().numpy()
        self.last_mode = dict(item=self.modes[k][0], pose=self.modes[k][1], p=round(float(prob[k]), 3),
                              p_none=round(float(prob[NONE]), 3), named=target.item,
                              pixel=[round(float((px[0] + 1) * COLOR[0] / 2), 1), round(float((px[1] + 1) * COLOR[1] / 2), 1)],
                              p_visible=round(float(torch.sigmoid(pixel[0, 2])), 3))
        return to_commands(state, chunk)


def geometric(n, gen, device, w, h, shift_px=8):
    """Camera mount and calibration error: +-shift px, +-3 deg roll, +-5 % zoom -> affine theta (N, 2, 3)."""
    a = (torch.rand(n, device=device, generator=gen) - .5) * np.radians(6)
    s = 1 + (torch.rand(n, device=device, generator=gen) - .5) * .1
    t = (torch.rand(n, 2, device=device, generator=gen) - .5) * 2 * torch.tensor([shift_px / w, shift_px / h], device=device)
    return torch.stack([torch.stack([s * torch.cos(a), -s * torch.sin(a), t[:, 0]], -1),
                        torch.stack([s * torch.sin(a), s * torch.cos(a), t[:, 1]], -1)], 1)


def photometric(x, gen):
    n = len(x)
    u = lambda lo, hi: lo + (hi - lo) * torch.rand(n, 1, 1, 1, device=x.device, generator=gen)
    x = x * u(.6, 1.4)
    mean = x.mean((1, 2, 3), keepdim=True)
    x = (x - mean) * u(.7, 1.3) + mean
    gray = x.mean(1, keepdim=True)
    x = gray + (x - gray) * u(.5, 1.5)
    x = x * (1 + .08 * (torch.rand(n, 3, 1, 1, device=x.device, generator=gen) - .5))
    return x


def jitter_wrist(raw, gen):
    """(N, 4, H, W) raw uint8 values (float) -> augmented (N, 5, H, W) wrist input. Colour: photometric + noise;
    colour and depth share one geometric transform (depth resampled nearest); depth: +-3 % scale, and in 30 % of
    the samples a random block of depth is lost (reflections, dark items)."""
    n, _, h, w = raw.shape
    dev = raw.device
    theta = geometric(n, gen, dev, w, h)
    grid = Fn.affine_grid(theta, (n, 1, h, w), align_corners=False)
    rgb = photometric(raw[:, :3] / 255, gen)
    rgb = Fn.grid_sample(rgb, grid, padding_mode='border', align_corners=False)
    rgb = (rgb + .02 * torch.randn(rgb.shape, device=dev, generator=gen)).clamp(0, 1)
    code = Fn.grid_sample(raw[:, 3:4], grid, mode='nearest', padding_mode='zeros', align_corners=False)
    valid = code > 0
    metres = NEAR + (code - 1) / 254 * (FAR - NEAR)
    metres = metres * (1 + .03 * (2 * torch.rand(n, 1, 1, 1, device=dev, generator=gen) - 1))
    ys = torch.arange(h, device=dev).view(1, 1, h, 1); xs = torch.arange(w, device=dev).view(1, 1, 1, w)
    c = torch.rand(n, 4, device=dev, generator=gen)
    y0, x0 = (c[:, 0] * h).view(n, 1, 1, 1), (c[:, 1] * w).view(n, 1, 1, 1)
    hole = (ys >= y0) & (ys < y0 + (.1 + .3 * c[:, 2]).view(n, 1, 1, 1) * h) & (xs >= x0) \
        & (xs < x0 + (.1 + .3 * c[:, 3]).view(n, 1, 1, 1) * w)
    hole &= (torch.rand(n, 1, 1, 1, device=dev, generator=gen) < .3)
    valid &= ~hole
    valid &= torch.rand(n, 1, 1, 1, device=dev, generator=gen) >= DEPTH_DROP
    depth = torch.where(valid, ((metres - NEAR) / (FAR - NEAR)).clamp(0, 1), torch.zeros_like(metres))
    return torch.cat([rgb - .5, depth, valid.to(rgb.dtype)], 1)


def jitter_pi(image, gen):
    n, _, h, w = image.shape
    x = photometric(image, gen)
    x = Fn.grid_sample(x, Fn.affine_grid(geometric(n, gen, image.device, w, h, 6), x.shape, align_corners=False),
                       padding_mode='border', align_corners=False)
    return (x + .02 * torch.randn(x.shape, device=image.device, generator=gen)).clamp(0, 1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('roots', type=Path, nargs='+', help='Folders searched for */demos/seed*, then the output .pt')
    p.add_argument('--cache', type=Path, default=Path.home()/'waffle_mpx/learning_runs/p3-feature-cache')
    p.add_argument('--eval-seeds', type=int, nargs='+', default=[280, 299], metavar='SEED')
    p.add_argument('--chunk', type=int, default=10)
    p.add_argument('--epochs', type=int, default=30)
    p.add_argument('--batch-size', type=int, default=512)
    p.add_argument('--lr', type=float, default=1e-3)
    p.add_argument('--state-noise', type=float, default=.02)
    p.add_argument('--max-still', type=int, default=0,
                   help='Train on only the last N zero-twist drive frames before the arm starts (0 = keep all)')
    p.add_argument('--encode-batch', type=int, default=12)
    p.add_argument('--jpeg-quality', type=int, default=0, help='Wrist colour JPEG quality of the real stream (0: none)')
    p.add_argument('--variants', type=int, default=1)
    p.add_argument('--mode-weight', type=float, default=.2)
    p.add_argument('--pixel-weight', type=float, default=.2)
    p.add_argument('--absent-share', type=float, default=.08)
    p.add_argument('--workers', type=int, default=12)
    p.add_argument('--base-weight', type=float, default=3.)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--encode-only', action='store_true', help='Fill the eye / VLM caches and exit (no output .pt)')
    p.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    p.add_argument('--images-on-device', action='store_true',
                   help='Keep all wrist / Pi images on the device (default: host memory, batches copied over; the '
                        '8 GB GPU is shared with the Isaac teachers)')
    args = p.parse_args()
    output = None
    if not args.encode_only:
        output = args.roots.pop()
        if output.suffix != '.pt':
            p.error('end the arguments with the checkpoint path (.pt)')

    episodes = sorted({e.parent for r in args.roots for e in r.glob('**/demos/seed*/episode.json')})
    meta = {e: json.loads((e/'episode.json').read_text()) for e in episodes}
    old = [e for e in episodes if (meta[e].get('sensors') or {}).get('kind') != 'v11' or mode_of(meta[e]['teacher']) is None]
    episodes = [e for e in episodes if e not in old]
    if old:
        print(f'{len(old)} demonstrations without v11 sensors or a mode label are left out', flush=True)
    seed_of = {e: meta[e]['teacher']['seed'] for e in episodes}
    ranges = list(zip(args.eval_seeds[::2], args.eval_seeds[1::2]))
    held = lambda s: any(lo <= s <= hi for lo, hi in ranges)
    train_seeds = sorted({s for s in seed_of.values() if not held(s)})
    rng = np.random.default_rng(args.seed)
    val_seeds = set(rng.choice(train_seeds, max(1, len(train_seeds)//10), replace=False).tolist()) if train_seeds else set()
    split = {e: 'eval' if held(seed_of[e]) else 'val' if seed_of[e] in val_seeds else 'train' for e in episodes}
    print(f'{len(episodes)} demonstrations: ' + ', '.join(f'{k} {sum(v == k for v in split.values())}'
                                                        for k in ('train', 'val', 'eval'))
          + f'; absent {sum(bool(meta[e]["teacher"].get("absent")) for e in episodes)}', flush=True)
    args.cache.mkdir(parents=True, exist_ok=True)
    encoder = None
    start = time.time()

    def instruction_of(episode, variant):
        teacher = meta[episode]['teacher']
        if not variant:
            return meta[episode]['instruction']
        r = np.random.default_rng([seed_of[episode], variant, 11, ITEMS.index(teacher['item'])])
        if teacher.get('absent'):
            return paraphrase_v10(named_item(teacher), ['upright', 'lying'][int(r.integers(2))], r, meta[episode].get('domain'))
        return paraphrase_v10(teacher['item'], teacher.get('settled_pose') or teacher['pose'], r, meta[episode].get('domain'))

    def encode(episode, rows, instruction, variant):
        """Last-token VLM hidden state per frame of the wrist colour (same key scheme as v10)."""
        nonlocal encoder
        tag = f':jpeg{args.jpeg_quality}' if args.jpeg_quality else ''
        if variant:
            tag += f':aug1-v{variant}'
        tag += ':' + hashlib.sha1(instruction.encode()).hexdigest()[:12]
        key = hashlib.sha1(f'{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:{REV}{tag}'.encode()).hexdigest()[:20]
        path = args.cache/f'{key}.npy'
        if path.exists():
            return np.load(path)
        if encoder is None:
            encoder = Encoder('vla', args.device)
        rng = np.random.default_rng([seed_of[episode], variant, 7])
        message = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': instruction}]}]
        prompt = encoder.processor.apply_chat_template(message, add_generation_prompt=True, tokenize=False)
        out = []
        with torch.inference_mode():
            for i in range(0, len(rows), args.encode_batch):
                images = []
                for row in rows[i:i+args.encode_batch]:
                    with Image.open(episode/row['image']) as im:
                        images.append([augment(im, rng) if variant else recompress(im.convert('RGB'), args.jpeg_quality)])
                batch = encoder.processor(text=[prompt]*len(images), images=images, return_tensors='pt').to(args.device)
                h = encoder.model(**batch.to(dtype=encoder.model.dtype), use_cache=False).last_hidden_state[:, -1]
                out.append(h.float().cpu().numpy().astype(np.float16))
        hidden = np.concatenate(out)
        tmp = path.with_suffix('.tmp.npy')
        np.save(tmp, hidden); tmp.replace(path)
        return hidden

    def eye_paths(episode):
        key = hashlib.sha1(f'v11eye{EYE_W}x{EYE_H}+pi{PI_W}x{PI_H}:{NEAR}-{FAR}:trust{TRUST_NEAR}/{DARK}:{episode.resolve()}:'
                           f'{(episode/"frames.jsonl").stat().st_size}:{args.jpeg_quality}:{PI_JPEG}'.encode()).hexdigest()[:20]
        return args.cache/f'{key}.eye11.npy', args.cache/f'{key}.pi11.npy'

    todo = [e for e in episodes if not all(p.exists() for p in eye_paths(e))]
    if todo:
        with Pool(args.workers) as pool:
            for n, episode in enumerate(todo, 1):
                rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
                out = pool.map(_frame_job, [(episode, r, args.jpeg_quality) for r in rows], chunksize=8)
                for arr, path in ((np.stack([o[0] for o in out]), eye_paths(episode)[0]),
                                  (np.stack([o[1] for o in out]), eye_paths(episode)[1])):
                    tmp = path.with_suffix('.tmp.npy')
                    np.save(tmp, arr); tmp.replace(path)
                if n % 100 == 0 or n == len(todo):
                    print(f'eye images {n}/{len(todo)} episodes ({time.time()-start:.0f} s)', flush=True)

    cols = {k: [] for k in ('state', 'vlm', 'eye', 'y', 'mode', 'item', 'pixel', 'variant', 'phase', 'split', 'frame')}
    wrists, pis, n_images, dropped_still = [], [], 0, 0
    for n, episode in enumerate(episodes, 1):
        rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
        teacher = meta[episode]['teacher']
        mode, item = mode_of(teacher), ITEMS.index(named_item(teacher))
        if args.encode_only:
            for variant in range(args.variants):
                encode(episode, rows, instruction_of(episode, variant), variant)
            if n % 50 == 0 or n == len(episodes):
                print(f'encoded {n}/{len(episodes)} episodes ({time.time()-start:.0f} s)', flush=True)
            continue
        w_path, p_path = eye_paths(episode)
        wrist, pi = np.load(w_path), np.load(p_path)
        assert len(wrist) == len(rows) == len(pi), episode
        wrists.append(wrist); pis.append(pi)
        states = np.array([r['state'] for r in rows], np.float64)
        commands = np.array([r['action'] for r in rows], np.float64)
        s_norm, c_norm = normalized(states), normalized(commands)
        future = np.minimum(np.arange(len(rows))[:, None] + np.arange(1, args.chunk + 1)[None], len(rows) - 1)
        y = np.concatenate([c_norm[future][..., 0:2], c_norm[future][..., 2:6] - s_norm[:, None, 2:6], c_norm[future][..., 6:7]], -1).astype(np.float32)
        phase = np.array([PHASES.index(r['phase']) if r['phase'] in PHASES else -1 for r in rows])
        keep = np.ones(len(rows), bool)
        if args.max_still and (phase == PHASES.index('ready')).any():
            j = int(np.argmax(phase == PHASES.index('ready')))
            still = j
            while still > 0 and phase[still - 1] == PHASES.index('drive') and np.abs(commands[still - 1, :2]).max() < 1e-4:
                still -= 1
            keep[still:max(still, j - args.max_still)] = False
            dropped_still += int((~keep).sum())
        pixel = np.full((len(rows), 3), np.nan, np.float32)
        name = named_item(teacher)
        for i, r in enumerate(rows):
            if 'item_pixels' not in r:
                continue
            px = r['item_pixels'].get(name)
            inside = px is not None and 0 <= px[0] <= COLOR[0] and 0 <= px[1] <= COLOR[1]
            pixel[i] = [px[0]/(COLOR[0]/2) - 1, px[1]/(COLOR[1]/2) - 1, 1.] if inside else [0., 0., 0.]
        k, m = keep, int(keep.sum())
        for variant in range(args.variants):
            hidden = encode(episode, rows, instruction_of(episode, variant), variant)
            cols['state'].append(s_norm.astype(np.float32)[k]); cols['vlm'].append(hidden[k])
            cols['eye'].append((n_images + np.arange(len(rows)))[k]); cols['y'].append(y[k])
            cols['mode'].append(np.full(m, mode)); cols['item'].append(np.full(m, item))
            cols['pixel'].append(pixel[k]); cols['variant'].append(np.full(m, variant))
            cols['phase'].append(phase[k]); cols['split'].append(np.full(m, ('train', 'val', 'eval').index(split[episode])))
            cols['frame'].append(np.arange(len(rows))[k])
        n_images += len(rows)
        if n % 100 == 0 or n == len(episodes):
            print(f'loaded {n}/{len(episodes)} episodes ({time.time()-start:.0f} s)', flush=True)
    if args.max_still:
        print(f'--max-still {args.max_still}: dropped {dropped_still} early still frames before the arm start', flush=True)
    if args.encode_only:
        print('encode-only: done', flush=True)
        return
    if encoder is not None:
        del encoder
        torch.cuda.empty_cache()
    dev = args.device
    on_dev = args.images_on_device or dev == 'cpu'
    keep = lambda a: torch.tensor(a, device=dev) if on_dev else torch.from_numpy(a).pin_memory()
    wrist_all, pi_all = keep(np.concatenate(wrists)), keep(np.concatenate(pis))
    images = lambda a, e: a[e] if on_dev else a[e.cpu()].to(dev, non_blocking=True)
    print(f'wrist {tuple(wrist_all.shape)}, pi {tuple(pi_all.shape)} '
          f'({(wrist_all.numel() + pi_all.numel())/1e9:.2f} GB)', flush=True)
    col = {k: torch.tensor(np.concatenate(v)) for k, v in cols.items()}
    col['vlm'] = col['vlm'].to(dev, torch.float16)
    for k in ('state', 'y', 'pixel'):
        col[k] = col[k].to(dev)
    for k in ('eye', 'mode', 'item', 'variant', 'phase', 'split', 'frame'):
        col[k] = col[k].to(dev, torch.long)
    idx = {name: torch.nonzero(col['split'] == i).squeeze(1) for i, name in enumerate(('train', 'val', 'eval'))}

    if not len(idx['train']):
        sys.exit('no training frames (all seeds are eval or val)')
    torch.manual_seed(args.seed)
    gen = torch.Generator(device=dev); gen.manual_seed(args.seed)
    model = V11Head(col['vlm'].shape[1], args.chunk).to(dev)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    scale = torch.tensor((HIGH - LOW) / 2, dtype=torch.float32, device=dev)
    weight = torch.tensor([args.base_weight]*2 + [1.]*5, device=dev)
    onehot_item = lambda i: Fn.one_hot(i, len(ITEMS)).float()

    def batch(i, train):
        s, v, y = col['state'][i], col['vlm'][i].float(), col['y'][i]
        e = col['eye'][i]
        raw, pim = images(wrist_all, e).float(), images(pi_all, e).float() / 255
        if train:
            w, pim = jitter_wrist(raw, gen), jitter_pi(pim, gen)
            if args.state_noise:
                noise = args.state_noise * torch.randn(s[:, 2:6].shape, device=dev, generator=gen)
                s = s.clone(); s[:, 2:6] += noise
                y = y.clone(); y[..., 2:6] -= noise[:, None]
        else:
            w = wrist_input(raw)
        return s, v, w, pim, y, col['mode'][i], onehot_item(col['item'][i]), col['pixel'][i]

    def pixel_loss(out, label):
        known = ~torch.isnan(label[:, 2])
        if not known.any():
            return out.sum() * 0
        out, label = out[known], label[known]
        loss = Fn.binary_cross_entropy_with_logits(out[:, 2], label[:, 2])
        seen = label[:, 2] > .5
        if seen.any():
            loss = loss + Fn.smooth_l1_loss(out[seen, :2], label[seen, :2], beta=.05)
        return loss

    @torch.no_grad()
    def evaluate(name, shuffle=None, keep=None, swap_item=False):
        """shuffle: None, 'wrist' (colour and depth from other frames), 'depth', 'pi' -- how much each input matters."""
        i = idx[name]
        if keep is not None:
            i = i[keep(i)]
        if not len(i):
            return None
        errs, correct, none_pred, px_err, seen_ok, seen_n = [], 0, [], [], 0, 0
        for b in i.split(2 * args.batch_size):
            s, v, w, pim, y, m, it, lab = batch(b, False)
            perm = torch.randperm(len(b), device=dev)
            if shuffle == 'wrist':
                w = w[perm]
            elif shuffle == 'depth':
                w = torch.cat([w[:, :3], w[perm, 3:]], 1)
            elif shuffle == 'pi':
                pim = pim[perm]
            if swap_item:
                it = onehot_item((col['item'][b] + 1 + (col['item'][b] * 7 + b) % 2) % len(ITEMS))
            pred, logits, pixel = model(s, v, w, pim, it, Fn.one_hot(m, len(MODES)).float())
            errs.append(((pred - y).abs() * scale).mean(1))
            correct += int((logits.argmax(-1) == m).sum())
            none_pred.append(torch.softmax(logits, -1)[:, NONE] >= .5)
            known = ~torch.isnan(lab[:, 2])
            seen_ok += int(((pixel[known, 2] > 0) == (lab[known, 2] > .5)).sum()); seen_n += int(known.sum())
            vis = known & (lab[:, 2] > .5)
            if vis.any():
                px_err.append(((pixel[vis, :2] - lab[vis, :2]) * torch.tensor([COLOR[0]/2, COLOR[1]/2], device=dev)).norm(dim=-1))
        err = torch.cat(errs).mean(0).cpu().numpy()
        none_pred = torch.cat(none_pred)
        absent = col['mode'][i] == NONE
        out = dict(twist=[round(float(err[0]) * 1000, 1), round(float(np.degrees(err[1])), 2)],
                   error=[*np.degrees(err[2:6]).round(2).tolist(), round(float(err[6]) * 1000, 2)],
                   mode_accuracy=round(correct / len(i), 4))
        if absent.any():
            out['missed_stop'] = round(float((~none_pred[absent]).float().mean()), 4)
        if (~absent).any():
            out['false_stop'] = round(float(none_pred[~absent].float().mean()), 4)
        if seen_n:
            out['in_view_accuracy'] = round(seen_ok / seen_n, 4)
        if px_err:
            px = torch.cat(px_err)
            out['pixel_error_px'] = [round(float(px.median()), 1), round(float(torch.quantile(px, .9)), 1)]
        return out

    first_frames = lambda i: col['frame'][i] == 0
    approach = lambda i: (col['phase'][i] == PHASES.index('pre')) | (col['phase'][i] == PHASES.index('approach'))
    drive = lambda i: col['phase'][i] == PHASES.index('drive')
    absent_frames = idx['train'][col['mode'][idx['train']] == NONE]
    repeat = 0
    if len(absent_frames):
        share = len(absent_frames) / len(idx['train'])
        repeat = max(0, int(round(args.absent_share * (1 - share) / max(share, 1e-9) / (1 - args.absent_share))) - 1)
        print(f'absent frames {len(absent_frames)} ({share:.1%} of training frames), each drawn {repeat + 1}x', flush=True)
    steps = args.epochs * ((len(idx['train']) + repeat*len(absent_frames)) // args.batch_size + 1)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, args.lr, total_steps=steps, pct_start=.05)
    model.train()
    for epoch in range(1, args.epochs + 1):
        pool_idx = torch.cat([idx['train'], absent_frames.repeat(repeat)]) if repeat else idx['train']
        order = pool_idx[torch.randperm(len(pool_idx), device=dev, generator=gen)]
        for b in order.split(args.batch_size):
            s, v, w, pim, y, m, it, lab = batch(b, True)
            pred, logits, pixel = model(s, v, w, pim, it, Fn.one_hot(m, len(MODES)).float())
            loss = (Fn.smooth_l1_loss(pred, y, beta=.01, reduction='none') * weight).mean() \
                + args.mode_weight * Fn.cross_entropy(logits, m) + args.pixel_weight * pixel_loss(pixel, lab)
            optimizer.zero_grad(); loss.backward(); optimizer.step(); schedule.step()
        if epoch % 5 == 0 or epoch == args.epochs:
            model.eval()
            print(f'epoch {epoch}: loss {loss.item():.4f}, val {evaluate("val")}, val drive {evaluate("val", keep=drive)}'
                  f' / other pi {evaluate("val", "pi", drive)} / other item {evaluate("val", keep=drive, swap_item=True)}'
                  f', val pre/approach {evaluate("val", keep=approach)} / other depth {evaluate("val", "depth", approach)}'
                  f' ({time.time()-start:.0f} s)', flush=True)
            model.train()
    model.eval()
    report = {k: evaluate(k) for k in idx if len(idx[k])}
    for k in [k for k in idx if len(idx[k])]:
        report[f'{k} pre/approach'] = evaluate(k, keep=approach)
        for what in ('wrist', 'depth', 'pi'):
            report[f'{k} pre/approach, other {what}'] = evaluate(k, what, approach)
            report[f'{k} drive, other {what}'] = evaluate(k, what, drive)
        report[f'{k} drive'] = evaluate(k, keep=drive)
        report[f'{k} drive, other item named'] = evaluate(k, keep=drive, swap_item=True)
        report[f'{k} first decision'] = evaluate(k, keep=first_frames)
    print('final chunk error (twist mm/s, deg/s; joint1-4 deg / gripper mm):', json.dumps(report, ensure_ascii=False), flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(schema=SCHEMA, kind=KIND, modes=MODES, items=ITEMS, encoder_revision=REV, weights=model.state_dict(),
                    dims=7, base_weight=args.base_weight, vlm_width=int(col['vlm'].shape[1]), chunk=args.chunk,
                    eye=(EYE_W, EYE_H), pi_eye=(PI_W, PI_H), depth_range=(NEAR, FAR), color=COLOR, pi=PI,
                    eval_seeds=args.eval_seeds, jpeg_quality=args.jpeg_quality, pi_jpeg_quality=PI_JPEG,
                    variants=args.variants, none_threshold=.5, roots=[str(r) for r in args.roots], error_deg_mm=report,
                    episodes={k: int(sum(v == k for v in split.values())) for k in ('train', 'val', 'eval')}),
               output)
    print('saved', output, flush=True)


if __name__ == '__main__':
    main()
