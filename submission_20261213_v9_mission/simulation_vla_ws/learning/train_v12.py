"""Student v12: the v11 student (wrist colour + aligned depth + front Pi camera) with the v12 changes of
docs/versions/v12-plan.md (items 1, 2 and 5):

  1. Pi camera: the whole Pi input is dropped (zero image) in --pi-drop of the training samples, and the Pi
     augmentation is stronger (brightness, contrast, colour, colour cast, gamma, blur, noise, mount error).
     Real lying cans (combo-161232 .. -162712): v11 kept the arm up on unfamiliar Pi frames.
  2. SmolVLM2 features: the augmented variants are encoded with augment_v12, which matches the wrist CNN
     augmentation (photometric ranges, colour cast, noise, the same mount error), and the VLM feature gets
     element dropout (--vlm-dropout) while training.
  5. Item and pose are inputs: the named item (as v11) and its pose (upright / lying / unknown). Training uses the
     teacher's settled pose (unknown in --pose-unknown of the samples); at run time the pose comes from the
     instruction, which precise_dock writes from its YOLO detection (or predict(..., pose=)). The action head no
     longer takes the predicted grasp mode; the mode classifier stays as an auxiliary loss and for "none" (the named
     item is not in view).

Data, caches and checkpoint layout are v11's (sim/project3_teacher.py --v11-sensors). Eye caches are shared with
train_v11.py; the VLM cache of the augmented variants is new (tag :aug12-vN), variant 0 (no augmentation) is shared.

  ~/IsaacLab-course/.venv/bin/python learning/train_v12.py ~/waffle_mpx/learning_runs/p3-v12 \
      ~/waffle_mpx/learning_runs/p3-student-v12.pt --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3 --max-still 4
  # encode only (while the teacher still runs):  ... train_v12.py <roots...> --encode-only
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
from PIL import Image, ImageEnhance, ImageFilter

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(Path.home()/'waffle_mpx/src/learning')]
from actions import SCHEMA, normalized, LOW, HIGH     # noqa: E402
from policy import REV, Encoder                        # noqa: E402
from train_chunk import recompress, to_commands        # noqa: E402
from train_v10 import ITEMS, MODES, NONE, PHASES, mode_of, named_item   # noqa: E402
from instructions_v10 import paraphrase_v10, parse_target   # noqa: E402
from train_v11 import (COLOR, PI, EYE_W, EYE_H, PI_W, PI_H, NEAR, FAR, TRUST_NEAR, DARK, PI_JPEG,   # noqa: E402
                       FilmEyeV11, _frame_job, geometric, jitter_wrist, pi_small, wrist_input, wrist_small)

KIND = 'project3-v12'
POSES = ['upright', 'lying', 'unknown']
UNKNOWN = POSES.index('unknown')
PI_DROP = .15                      # training: whole Pi input dropped (zero image) in this share of samples
VLM_DROPOUT = .2                   # training: element dropout on the frozen VLM feature
POSE_UNKNOWN = .15                 # training: pose input "unknown" in this share of samples


def pose_index(pose):
    """'upright' / 'lying' (or a lying sub-mode such as 'lying_cap_near') / None -> index into POSES."""
    if not pose:
        return UNKNOWN
    return POSES.index('lying') if str(pose).startswith('lying') else POSES.index('upright') if pose == 'upright' else UNKNOWN


def input_pose(teacher, instruction):
    """Pose input of a demo: the settled pose; for a "target absent" demo the pose the instruction names (if any)."""
    if teacher.get('absent'):
        try:
            return pose_index(parse_target(instruction).pose)
        except ValueError:
            return UNKNOWN
    return pose_index(teacher.get('settled_pose') or teacher['pose'])


def augment_v12(image, rng):
    """VLM training variant with the wrist CNN's augmentation (train_v11.photometric, geometric, jitter_wrist):
    brightness .6-1.4, contrast .7-1.3, saturation .5-1.5, colour cast +-4 % per channel, mount error (+-3 deg roll,
    +-5 % zoom, +-4 % shift, border pixels repeated), noise .02, plus v1's blur (30 %) and JPEG 35-85."""
    im = image.convert('RGB')
    im = ImageEnhance.Brightness(im).enhance(rng.uniform(.6, 1.4))
    im = ImageEnhance.Contrast(im).enhance(rng.uniform(.7, 1.3))
    im = ImageEnhance.Color(im).enhance(rng.uniform(.5, 1.5))
    x = torch.from_numpy(np.asarray(im, np.float32) / 255).permute(2, 0, 1)[None]
    x = x * torch.from_numpy((1 + .08 * (rng.random(3) - .5)).astype(np.float32)).view(1, 3, 1, 1)
    gen = torch.Generator().manual_seed(int(rng.integers(2**62)))
    _, _, h, w = x.shape
    theta = geometric(1, gen, 'cpu', EYE_W, EYE_H)
    x = Fn.grid_sample(x, Fn.affine_grid(theta, x.shape, align_corners=False), padding_mode='border', align_corners=False)
    x = (x + .02 * torch.randn(x.shape, generator=gen)).clamp(0, 1)
    im = Image.fromarray((x[0].permute(1, 2, 0).numpy() * 255 + .5).astype(np.uint8))
    if rng.random() < .3:
        im = im.filter(ImageFilter.GaussianBlur(rng.uniform(.5, 1.5)))
    return recompress(im, int(rng.integers(35, 85)))


def jitter_pi_v12(image, gen, drop=PI_DROP):
    """(N, 3, PI_H, PI_W) in [0, 1] -> augmented. Stronger than v11's jitter_pi: brightness .45-1.6, contrast .6-1.4,
    saturation .4-1.6, colour cast +-12 %, gamma .7-1.4, blur (40 %), noise .01-.05, mount error (+-10 px of the
    80 px eye, +-3 deg, +-5 %). In `drop` of the samples the whole frame is 0 (what pi_small(None) gives)."""
    n, _, h, w = image.shape
    dev = image.device
    u = lambda lo, hi, c=1: lo + (hi - lo) * torch.rand(n, c, 1, 1, device=dev, generator=gen)
    x = image * u(.45, 1.6)
    mean = x.mean((1, 2, 3), keepdim=True)
    x = (x - mean) * u(.6, 1.4) + mean
    gray = x.mean(1, keepdim=True)
    x = gray + (x - gray) * u(.4, 1.6)
    x = (x * u(.88, 1.12, 3)).clamp(0, 1) ** u(.7, 1.4)
    blur = Fn.avg_pool2d(x, 3, 1, 1, count_include_pad=False)
    mix = u(0., 1.) * (torch.rand(n, 1, 1, 1, device=dev, generator=gen) < .4)
    x = x + (blur - x) * mix
    x = Fn.grid_sample(x, Fn.affine_grid(geometric(n, gen, dev, w, h, 10), x.shape, align_corners=False),
                       padding_mode='border', align_corners=False)
    x = (x + u(.01, .05) * torch.randn(x.shape, device=dev, generator=gen)).clamp(0, 1)
    if drop:
        x = x * (torch.rand(n, 1, 1, 1, device=dev, generator=gen) >= drop)
    return x


class V12Head(nn.Module):
    """v11 head with the pose as an input and without the grasp mode in the action head.
    classifier (auxiliary, and "none"): VLM, wrist eye, Pi eye, item -> mode logits.
    action head: state, VLM, eyes, item, pose -> chunk of 7-dim commands."""

    def __init__(self, vlm_width, chunk, modes=len(MODES), items=len(ITEMS), poses=len(POSES), hidden=512, eye=128,
                 pi_eye=64, dims=7):
        super().__init__()
        self.chunk, self.dims, self.modes = chunk, dims, modes
        self.eye = FilmEyeV11(5, out=eye, items=items)
        self.pi_eye = FilmEyeV11(3, keypoints=32, out=pi_eye, items=items, pixel=False)
        self.vlm_in = nn.Sequential(nn.LayerNorm(vlm_width), nn.Linear(vlm_width, 128), nn.SiLU())
        seen = 128 + eye + pi_eye + items
        self.classifier = nn.Sequential(nn.LayerNorm(seen), nn.Linear(seen, 256), nn.SiLU(), nn.Linear(256, modes))
        width = 7 + seen + poses
        self.net = nn.Sequential(nn.LayerNorm(width), nn.Linear(width, hidden), nn.SiLU(),
                                 nn.Linear(hidden, hidden), nn.SiLU(), nn.Linear(hidden, chunk * dims))

    def forward(self, state, vlm, wrist, pi, item, pose):
        """state (N, 7) normalized (measured twist zeroed), vlm (N, W), wrist (N, 5, EYE_H, EYE_W) from wrist_input,
        pi (N, 3, PI_H, PI_W) in [0, 1], item (N, 3) and pose (N, 3) one-hot."""
        state = torch.cat([torch.zeros_like(state[:, :2]), state[:, 2:]], -1)
        v = self.vlm_in(vlm)
        e, pixel = self.eye(wrist, item)
        pe, _ = self.pi_eye(pi - .5, item)
        seen = torch.cat([v, e, pe, item], -1)
        logits = self.classifier(seen)
        chunk = self.net(torch.cat([state, seen, pose], -1)).reshape(-1, self.chunk, self.dims)
        return chunk, logits, pixel


class V12Policy:
    """Inference for ros_student / the simulation tests: predict(image, task, state, elapsed, depth=, pi=, pose=).
    image: PIL wrist colour 640x360, depth: aligned depth (H, W) metres (0 = none), pi: PIL Pi frame (None: no Pi
    frame, trained by --pi-drop). pose: 'upright' / 'lying' (default: the pose the instruction names, else unknown).
    last_mode['item'] == 'none': stop (target not in view)."""

    def __init__(self, path, device):
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data['kind'] != KIND or data['encoder_revision'] != REV:
            raise ValueError('not a Project 3 v12 checkpoint')
        self.encoder = Encoder('vla', device)
        self.modes = [tuple(m) for m in data['modes']]
        self.head = V12Head(data['vlm_width'], data['chunk'], len(self.modes)).to(device).eval()
        self.head.load_state_dict(data['weights'])
        self.device, self.drives_base, self.last_mode = device, True, None
        self.start = 'look'
        self.jpeg_quality = int(data.get('jpeg_quality', 0))
        self.pi_jpeg_quality = int(data.get('pi_jpeg_quality', PI_JPEG))
        self.none_threshold = float(data.get('none_threshold', .5))
        self.needs = ('depth', 'pi')

    @torch.inference_mode()
    def predict(self, image, task, state, elapsed=None, depth=None, pi=None, pose=None):
        if depth is None:
            raise ValueError('the v12 student needs the aligned depth')
        state = np.asarray(state, float)
        target = parse_target(task)
        item = torch.zeros(1, len(ITEMS), device=self.device); item[0, ITEMS.index(target.item)] = 1
        k_pose = pose_index(pose or target.pose)
        pose_1h = torch.zeros(1, len(POSES), device=self.device); pose_1h[0, k_pose] = 1
        vlm = torch.tensor(self.encoder(image, task, state)[7:].cpu().numpy()[None], dtype=torch.float32, device=self.device)
        wrist = wrist_input(torch.tensor(wrist_small(image, depth)[None], device=self.device).float())
        pim = torch.tensor(pi_small(pi, 0)[None], device=self.device).float() / 255
        s = torch.tensor(normalized(state)[None], dtype=torch.float32, device=self.device)
        chunk, logits, pixel = self.head(s, vlm, wrist, pim, item, pose_1h)
        prob = torch.softmax(logits[0], -1).cpu().numpy()
        none = prob[NONE] >= self.none_threshold
        # Reported mode: the named item, the given pose; the classifier's best sub-mode of that item and pose.
        allowed = [j for j, (it, po) in enumerate(self.modes) if j != NONE and it == target.item
                   and (k_pose == UNKNOWN or pose_index(po) == k_pose)] or [NONE]
        k = NONE if none else max(allowed, key=lambda j: prob[j])
        px = pixel[0].cpu().numpy()
        self.last_mode = dict(item=self.modes[k][0], pose=self.modes[k][1], p=round(float(prob[k]), 3),
                              p_none=round(float(prob[NONE]), 3), named=target.item, pose_input=POSES[k_pose],
                              pixel=[round(float((px[0] + 1) * COLOR[0] / 2), 1), round(float((px[1] + 1) * COLOR[1] / 2), 1)],
                              p_visible=round(float(torch.sigmoid(pixel[0, 2])), 3), pi=pi is not None)
        return to_commands(state, chunk[0].cpu().numpy())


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
    p.add_argument('--pi-drop', type=float, default=PI_DROP, help='Share of training samples without the Pi frame')
    p.add_argument('--vlm-dropout', type=float, default=VLM_DROPOUT, help='Element dropout on the VLM feature (training)')
    p.add_argument('--pose-unknown', type=float, default=POSE_UNKNOWN, help='Share of training samples with pose "unknown"')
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
        """Last-token VLM hidden state per frame of the wrist colour (v11 key scheme; augmented variants: aug12)."""
        nonlocal encoder
        tag = f':jpeg{args.jpeg_quality}' if args.jpeg_quality else ''
        if variant:
            tag += f':aug12-v{variant}'
        tag += ':' + hashlib.sha1(instruction.encode()).hexdigest()[:12]
        key = hashlib.sha1(f'{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:{REV}{tag}'.encode()).hexdigest()[:20]
        path = args.cache/f'{key}.npy'
        if path.exists():
            return np.load(path)
        if encoder is None:
            encoder = Encoder('vla', args.device)
        rng = np.random.default_rng([seed_of[episode], variant, 12])
        message = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': instruction}]}]
        prompt = encoder.processor.apply_chat_template(message, add_generation_prompt=True, tokenize=False)
        out = []
        with torch.inference_mode():
            for i in range(0, len(rows), args.encode_batch):
                images = []
                for row in rows[i:i+args.encode_batch]:
                    with Image.open(episode/row['image']) as im:
                        images.append([augment_v12(im, rng) if variant else recompress(im.convert('RGB'), args.jpeg_quality)])
                batch = encoder.processor(text=[prompt]*len(images), images=images, return_tensors='pt').to(args.device)
                h = encoder.model(**batch.to(dtype=encoder.model.dtype), use_cache=False).last_hidden_state[:, -1]
                out.append(h.float().cpu().numpy().astype(np.float16))
        hidden = np.concatenate(out)
        tmp = path.with_suffix('.tmp.npy')
        np.save(tmp, hidden); tmp.replace(path)
        return hidden

    def eye_paths(episode):
        # Same key as train_v11.py: the eye inputs did not change, so v11 caches are reused.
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

    cols = {k: [] for k in ('state', 'vlm', 'eye', 'y', 'mode', 'item', 'pose', 'pixel', 'variant', 'phase', 'split', 'frame')}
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
            instruction = instruction_of(episode, variant)
            hidden = encode(episode, rows, instruction, variant)
            cols['state'].append(s_norm.astype(np.float32)[k]); cols['vlm'].append(hidden[k])
            cols['eye'].append((n_images + np.arange(len(rows)))[k]); cols['y'].append(y[k])
            cols['mode'].append(np.full(m, mode)); cols['item'].append(np.full(m, item))
            cols['pose'].append(np.full(m, input_pose(teacher, instruction)))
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
    for k in ('eye', 'mode', 'item', 'pose', 'variant', 'phase', 'split', 'frame'):
        col[k] = col[k].to(dev, torch.long)
    idx = {name: torch.nonzero(col['split'] == i).squeeze(1) for i, name in enumerate(('train', 'val', 'eval'))}

    if not len(idx['train']):
        sys.exit('no training frames (all seeds are eval or val)')
    torch.manual_seed(args.seed)
    gen = torch.Generator(device=dev); gen.manual_seed(args.seed)
    model = V12Head(col['vlm'].shape[1], args.chunk).to(dev)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    scale = torch.tensor((HIGH - LOW) / 2, dtype=torch.float32, device=dev)
    weight = torch.tensor([args.base_weight]*2 + [1.]*5, device=dev)
    onehot_item = lambda i: Fn.one_hot(i, len(ITEMS)).float()
    onehot_pose = lambda i: Fn.one_hot(i, len(POSES)).float()

    def batch(i, train):
        s, v, y = col['state'][i], col['vlm'][i].float(), col['y'][i]
        e = col['eye'][i]
        raw, pim = images(wrist_all, e).float(), images(pi_all, e).float() / 255
        pose = col['pose'][i]
        if train:
            w, pim = jitter_wrist(raw, gen), jitter_pi_v12(pim, gen, args.pi_drop)
            if args.vlm_dropout:
                v = Fn.dropout(v, args.vlm_dropout, True)
            if args.pose_unknown:
                pose = torch.where(torch.rand(len(i), device=dev, generator=gen) < args.pose_unknown,
                                   torch.full_like(pose, UNKNOWN), pose)
            if args.state_noise:
                noise = args.state_noise * torch.randn(s[:, 2:6].shape, device=dev, generator=gen)
                s = s.clone(); s[:, 2:6] += noise
                y = y.clone(); y[..., 2:6] -= noise[:, None]
        else:
            w = wrist_input(raw)
        return s, v, w, pim, y, col['mode'][i], onehot_item(col['item'][i]), onehot_pose(pose), col['pixel'][i]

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
    def evaluate(name, shuffle=None, keep=None, swap_item=False, pose_as=None):
        """shuffle: None, 'wrist' (colour and depth from other frames), 'depth', 'pi', 'no pi' (zero Pi frame) -- how
        much each input matters. pose_as: 'unknown' or 'other' (the other of upright / lying) instead of the true pose."""
        i = idx[name]
        if keep is not None:
            i = i[keep(i)]
        if not len(i):
            return None
        errs, correct, none_pred, px_err, seen_ok, seen_n = [], 0, [], [], 0, 0
        for b in i.split(2 * args.batch_size):
            s, v, w, pim, y, m, it, po, lab = batch(b, False)
            perm = torch.randperm(len(b), device=dev)
            if shuffle == 'wrist':
                w = w[perm]
            elif shuffle == 'depth':
                w = torch.cat([w[:, :3], w[perm, 3:]], 1)
            elif shuffle == 'pi':
                pim = pim[perm]
            elif shuffle == 'no pi':
                pim = torch.zeros_like(pim)
            if swap_item:
                it = onehot_item((col['item'][b] + 1 + (col['item'][b] * 7 + b) % 2) % len(ITEMS))
            if pose_as == 'unknown':
                po = onehot_pose(torch.full_like(col['pose'][b], UNKNOWN))
            elif pose_as == 'other':
                k_ = col['pose'][b]
                po = onehot_pose(torch.where(k_ == UNKNOWN, k_, 1 - k_))
            pred, logits, pixel = model(s, v, w, pim, it, po)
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
            s, v, w, pim, y, m, it, po, lab = batch(b, True)
            pred, logits, pixel = model(s, v, w, pim, it, po)
            loss = (Fn.smooth_l1_loss(pred, y, beta=.01, reduction='none') * weight).mean() \
                + args.mode_weight * Fn.cross_entropy(logits, m) + args.pixel_weight * pixel_loss(pixel, lab)
            optimizer.zero_grad(); loss.backward(); optimizer.step(); schedule.step()
        if epoch % 5 == 0 or epoch == args.epochs:
            model.eval()
            print(f'epoch {epoch}: loss {loss.item():.4f}, val {evaluate("val")}, val drive {evaluate("val", keep=drive)}'
                  f' / no pi {evaluate("val", "no pi", drive)} / other item {evaluate("val", keep=drive, swap_item=True)}'
                  f', val pre/approach {evaluate("val", keep=approach)} / other pose {evaluate("val", keep=approach, pose_as="other")}'
                  f' ({time.time()-start:.0f} s)', flush=True)
            model.train()
    model.eval()
    report = {k: evaluate(k) for k in idx if len(idx[k])}
    for k in [k for k in idx if len(idx[k])]:
        report[f'{k} pre/approach'] = evaluate(k, keep=approach)
        for what in ('wrist', 'depth', 'pi', 'no pi'):
            report[f'{k} pre/approach, other {what}'] = evaluate(k, what, approach)
            report[f'{k} drive, other {what}'] = evaluate(k, what, drive)
        report[f'{k} pre/approach, pose unknown'] = evaluate(k, keep=approach, pose_as='unknown')
        report[f'{k} pre/approach, other pose'] = evaluate(k, keep=approach, pose_as='other')
        report[f'{k} drive'] = evaluate(k, keep=drive)
        report[f'{k} drive, other item named'] = evaluate(k, keep=drive, swap_item=True)
        report[f'{k} first decision'] = evaluate(k, keep=first_frames)
    print('final chunk error (twist mm/s, deg/s; joint1-4 deg / gripper mm):', json.dumps(report, ensure_ascii=False), flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(schema=SCHEMA, kind=KIND, modes=MODES, items=ITEMS, poses=POSES, encoder_revision=REV,
                    weights=model.state_dict(), dims=7, base_weight=args.base_weight, vlm_width=int(col['vlm'].shape[1]),
                    chunk=args.chunk, eye=(EYE_W, EYE_H), pi_eye=(PI_W, PI_H), depth_range=(NEAR, FAR), color=COLOR, pi=PI,
                    eval_seeds=args.eval_seeds, jpeg_quality=args.jpeg_quality, pi_jpeg_quality=PI_JPEG,
                    variants=args.variants, none_threshold=.5, roots=[str(r) for r in args.roots], error_deg_mm=report,
                    pi_drop=args.pi_drop, vlm_dropout=args.vlm_dropout, pose_unknown=args.pose_unknown,
                    episodes={k: int(sum(v == k for v in split.values())) for k in ('train', 'val', 'eval')}),
               output)
    print('saved', output, flush=True)


if __name__ == '__main__':
    main()
