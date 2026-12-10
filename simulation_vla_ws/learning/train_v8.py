"""Student v8: frozen SmolVLM2 (what / which grasp) + a small trained CNN on the wrist image (where) -> 1 s chunks.

Why (real tests 2026-12-05): v7 grasped 55/60 in the simulation but on the real robot it went straight down even
with the can 2-3 cm to the right, because nothing in its training made the image matter for *where*:
  - the simulated docking left the item within ~2 cm, so a fixed motion was almost always right;
  - the student also got the time since the grasp started, so it could replay the teacher's timing blind;
  - the last-token VLM feature carries little position (linear probe R^2 0.19 for joint1).
v8 changes the data and the student together:
  - data (sim/project3_teacher.py): plain docking noise (std 2 cm, 3 deg) instead of perception docking, and a
    strong DART offset on joint1 (--dart-joint1) through ready / pre / approach with the clean label, so the
    correct joint1 depends on where the item is in the image, not on the state;
  - no time input (kind project3-v8): stage comes from the arm and gripper state and the image;
  - an "eye": a small CNN with a spatial soft-argmax (keypoint positions) on a 96 x 72 copy of the wrist frame,
    trained with the chunk head, next to the VLM feature. The VLM still picks the grasp mode (item x pose) from
    image + instruction, as in v7.

  ~/IsaacLab-course/.venv/bin/python learning/train_v8.py ~/waffle_mpx/learning_runs/p3-v8 \
      ~/waffle_mpx/learning_runs/p3-student-v8.pt --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3

Reports, besides the chunk error, the joint1 error in the pre / approach stages with the real image and with the
image of another trial: if the two are close the eye is not being used.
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
from train_chunk import MODES, augment, paraphrase, recompress, to_commands, ChunkPolicy   # noqa: E402

KIND = 'project3-v8'
EYE_W, EYE_H = 96, 72
PHASES = ['ready', 'pre', 'approach', 'close', 'lift', 'return', 'hold']


def small(image, quality=0):
    """PIL frame -> (3, EYE_H, EYE_W) uint8, after the same JPEG re-encoding the real stream gets."""
    im = recompress(image.convert('RGB'), quality).resize((EYE_W, EYE_H), Image.BILINEAR)
    return np.asarray(im, np.uint8).transpose(2, 0, 1).copy()


def _small_file(job):
    path, quality = job
    with Image.open(path) as im:
        return small(im, quality)


class SpatialSoftmax(nn.Module):
    """Expected (x, y) of each channel's softmax over the image (Levine et al. 2016), in [-1, 1]."""

    def forward(self, f):
        n, c, h, w = f.shape
        p = torch.softmax(f.flatten(2), -1).view(n, c, h, w)
        xs = torch.linspace(-1, 1, w, device=f.device, dtype=f.dtype)
        ys = torch.linspace(-1, 1, h, device=f.device, dtype=f.dtype)
        return torch.cat([(p.sum(2) * xs).sum(-1), (p.sum(3) * ys).sum(-1)], -1)


class Eye(nn.Module):
    def __init__(self, keypoints=64, out=128):
        super().__init__()
        def block(i, o, k, s):
            return [nn.Conv2d(i, o, k, s, k // 2), nn.GroupNorm(8, o), nn.SiLU()]
        self.conv = nn.Sequential(*block(5, 32, 5, 2), *block(32, 64, 3, 2), *block(64, 64, 3, 1),
                                  nn.Conv2d(64, keypoints, 3, 1, 1))
        self.soft = SpatialSoftmax()
        self.out = nn.Sequential(nn.Linear(3 * keypoints, out), nn.SiLU())

    def forward(self, image):
        """image: (N, 3, H, W) float in [0, 1]. CoordConv: x / y channels are appended."""
        n, _, h, w = image.shape
        ys = torch.linspace(-1, 1, h, device=image.device).view(1, 1, h, 1).expand(n, 1, h, w)
        xs = torch.linspace(-1, 1, w, device=image.device).view(1, 1, 1, w).expand(n, 1, h, w)
        f = self.conv(torch.cat([image - .5, xs, ys], 1))
        return self.out(torch.cat([self.soft(f), f.mean((2, 3))], -1))


class V8Head(nn.Module):
    def __init__(self, vlm_width, chunk, modes, hidden=512, eye=128, dims=5):
        super().__init__()
        self.chunk, self.dims, self.modes = chunk, dims, modes
        self.eye = Eye(out=eye)
        self.classifier = nn.Sequential(nn.LayerNorm(vlm_width), nn.Linear(vlm_width, 256), nn.SiLU(), nn.Linear(256, modes))
        self.vlm_in = nn.Sequential(nn.LayerNorm(vlm_width), nn.Linear(vlm_width, 128), nn.SiLU())
        width = 7 + 128 + eye + modes
        self.net = nn.Sequential(nn.LayerNorm(width), nn.Linear(width, hidden), nn.SiLU(),
                                 nn.Linear(hidden, hidden), nn.SiLU(), nn.Linear(hidden, chunk * dims))

    def mode_logits(self, vlm):
        return self.classifier(vlm)

    def forward(self, state, vlm, image, mode=None):
        """state: (N, 7) normalized; vlm: (N, W); image: (N, 3, H, W) in [0, 1]; mode: one-hot or None."""
        if mode is None:
            mode = Fn.one_hot(self.mode_logits(vlm).argmax(-1), self.modes).to(vlm.dtype)
        x = torch.cat([state, self.vlm_in(vlm), self.eye(image), mode], -1)
        return self.net(x).reshape(-1, self.chunk, self.dims)


def jitter(image, gen):
    """Photometric and geometric augmentation on the GPU: (N, 3, H, W) float [0, 1]."""
    n = len(image)
    u = lambda lo, hi: lo + (hi - lo) * torch.rand(n, 1, 1, 1, device=image.device, generator=gen)
    x = image * u(.6, 1.4)                                            # brightness
    mean = x.mean((1, 2, 3), keepdim=True)
    x = (x - mean) * u(.7, 1.3) + mean                                # contrast
    gray = x.mean(1, keepdim=True)
    x = gray + (x - gray) * u(.5, 1.5)                                # saturation
    x = x * (1 + .08 * (torch.rand(n, 3, 1, 1, device=image.device, generator=gen) - .5))   # white balance
    # Camera mount and calibration error: +-4 px shift, +-3 deg roll, +-5 % zoom.
    a = (torch.rand(n, device=image.device, generator=gen) - .5) * np.radians(6)
    s = 1 + (torch.rand(n, device=image.device, generator=gen) - .5) * .1
    t = (torch.rand(n, 2, device=image.device, generator=gen) - .5) * 2 * torch.tensor([8 / EYE_W, 8 / EYE_H], device=image.device)
    theta = torch.stack([torch.stack([s * torch.cos(a), -s * torch.sin(a), t[:, 0]], -1),
                         torch.stack([s * torch.sin(a), s * torch.cos(a), t[:, 1]], -1)], 1)
    x = Fn.grid_sample(x, Fn.affine_grid(theta, x.shape, align_corners=False), padding_mode='border', align_corners=False)
    x = x + .02 * torch.randn(x.shape, device=image.device, generator=gen)
    return x.clamp(0, 1)


class V8Policy:
    def __init__(self, path, device):
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data['kind'] != KIND or data['encoder_revision'] != REV:
            raise ValueError('not a Project 3 v8 checkpoint')
        self.encoder = Encoder('vla', device)
        self.modes = [tuple(m) for m in data['modes']]
        self.head = V8Head(data['vlm_width'], data['chunk'], len(self.modes)).to(device).eval()
        self.head.load_state_dict(data['weights'])
        self.device, self.drives_base, self.last_mode = device, False, None
        self.jpeg_quality = int(data.get('jpeg_quality', 0))

    @torch.inference_mode()
    def predict(self, image, task, state, elapsed=None):
        """elapsed is accepted for the v7 interface and ignored."""
        state = np.asarray(state, float)
        vlm = torch.tensor(self.encoder(image, task, state)[7:].cpu().numpy()[None], dtype=torch.float32, device=self.device)
        eye = torch.tensor(small(image)[None], device=self.device).float() / 255
        s = torch.tensor(normalized(state)[None], dtype=torch.float32, device=self.device)
        prob = torch.softmax(self.head.mode_logits(vlm)[0], -1).cpu().numpy()
        k = int(prob.argmax())
        self.last_mode = dict(item=self.modes[k][0], pose=self.modes[k][1], p=round(float(prob[k]), 3))
        return to_commands(state, self.head(s, vlm, eye)[0].cpu().numpy())


def load_policy(path, device):
    """v12, v11, v10, v9, v8 or v1-v3 chunk checkpoint, same predict(image, task, state, elapsed) interface."""
    kind = torch.load(path, map_location='cpu', weights_only=False)['kind']
    if kind == 'project3-v9':
        from train_v9 import V9Policy
        return V9Policy(path, device)
    if kind == 'project3-v10':
        from train_v10 import V10Policy
        return V10Policy(path, device)
    if kind == 'project3-v11':        # predict(..., depth=, pi=): needs the aligned depth and the Pi frame too
        from train_v11 import V11Policy
        return V11Policy(path, device)
    if kind == 'project3-v12':        # as v11, plus the pose input (from the instruction or predict(..., pose=))
        from train_v12 import V12Policy
        return V12Policy(path, device)
    return V8Policy(path, device) if kind == KIND else ChunkPolicy(path, device)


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
    p.add_argument('--encode-batch', type=int, default=12)
    p.add_argument('--jpeg-quality', type=int, default=0)
    p.add_argument('--variants', type=int, default=1)
    p.add_argument('--mode-weight', type=float, default=.2)
    p.add_argument('--workers', type=int, default=12, help='Processes that load the small eye images')
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    args = p.parse_args()
    output = args.roots.pop()
    if output.suffix != '.pt':
        p.error('end the arguments with the checkpoint path (.pt)')

    episodes = sorted({e.parent for r in args.roots for e in r.glob('**/demos/seed*/episode.json')})
    meta = {e: json.loads((e/'episode.json').read_text()) for e in episodes}
    seed_of = {e: meta[e]['teacher']['seed'] for e in episodes}
    ranges = list(zip(args.eval_seeds[::2], args.eval_seeds[1::2]))
    held = lambda s: any(lo <= s <= hi for lo, hi in ranges)
    train_seeds = sorted({s for s in seed_of.values() if not held(s)})
    rng = np.random.default_rng(args.seed)
    val_seeds = set(rng.choice(train_seeds, max(1, len(train_seeds)//10), replace=False).tolist())
    split = {e: 'eval' if held(seed_of[e]) else 'val' if seed_of[e] in val_seeds else 'train' for e in episodes}
    print(f'{len(episodes)} demonstrations: ' + ', '.join(f'{k} {sum(v == k for v in split.values())}'
                                                        for k in ('train', 'val', 'eval')), flush=True)
    args.cache.mkdir(parents=True, exist_ok=True)
    encoder = None
    start = time.time()

    def encode(episode, rows, instruction, variant):
        """Last-token VLM hidden state per frame (same cache as train_chunk.py)."""
        nonlocal encoder
        tag = f':jpeg{args.jpeg_quality}' if args.jpeg_quality else ''
        if variant:
            tag += f':aug1-v{variant}'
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
        np.save(path, hidden)
        return hidden

    def eye_path(episode):
        key = hashlib.sha1(f'eye{EYE_W}x{EYE_H}:{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:'
                           f'{args.jpeg_quality}'.encode()).hexdigest()[:20]
        return args.cache/f'{key}.eye.npy'

    # Eye images first, in worker processes, before CUDA is initialised by the VLM.
    todo = [e for e in episodes if not eye_path(e).exists()]
    if todo:
        with Pool(args.workers) as pool:
            for n, episode in enumerate(todo, 1):
                rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
                np.save(eye_path(episode), np.stack(pool.map(_small_file, [(episode/r['image'], args.jpeg_quality) for r in rows],
                                                             chunksize=8)))
                if n % 100 == 0 or n == len(todo):
                    print(f'eye images {n}/{len(todo)} episodes ({time.time()-start:.0f} s)', flush=True)

    cols = {k: [] for k in ('state', 'vlm', 'eye', 'y', 'mode', 'variant', 'phase', 'split')}
    images, n_images = [], 0
    for n, episode in enumerate(episodes, 1):
        rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
        teacher = meta[episode]['teacher']
        # The item can settle in the other pose (3 % of the v8 demos); the teacher then plans, grasps and words the
        # instruction for the settled pose, so that is the label (teacher['pose'] is the requested one).
        pose = teacher.get('settled_pose') or teacher['pose']
        mode = MODES.index((teacher['item'], pose))
        eyes = np.load(eye_path(episode))
        assert len(eyes) == len(rows), episode
        images.append(eyes)
        states = np.array([r['state'] for r in rows], np.float64)
        commands = np.array([r['action'] for r in rows], np.float64)
        s_norm, c_norm = normalized(states), normalized(commands)
        future = np.minimum(np.arange(len(rows))[:, None] + np.arange(1, args.chunk + 1)[None], len(rows) - 1)
        y = np.concatenate([c_norm[future][..., 2:6] - s_norm[:, None, 2:6], c_norm[future][..., 6:7]], -1).astype(np.float32)
        phase = np.array([PHASES.index(r['phase']) if r['phase'] in PHASES else -1 for r in rows])
        for variant in range(args.variants):
            if variant:
                instruction = paraphrase(teacher['item'], pose, np.random.default_rng([seed_of[episode], variant, 11]))
            else:
                instruction = meta[episode]['instruction']
            hidden = encode(episode, rows, instruction, variant)
            cols['state'].append(s_norm.astype(np.float32)); cols['vlm'].append(hidden)
            cols['eye'].append(n_images + np.arange(len(rows))); cols['y'].append(y)
            cols['mode'].append(np.full(len(rows), mode)); cols['variant'].append(np.full(len(rows), variant))
            cols['phase'].append(phase); cols['split'].append(np.full(len(rows), ('train', 'val', 'eval').index(split[episode])))
        n_images += len(rows)
        if n % 100 == 0 or n == len(episodes):
            print(f'loaded {n}/{len(episodes)} episodes ({time.time()-start:.0f} s)', flush=True)
    if encoder is not None:
        del encoder
        torch.cuda.empty_cache()
    dev = args.device
    eye_all = torch.tensor(np.concatenate(images), device=dev)                 # uint8 on the GPU
    print(f'eye images {tuple(eye_all.shape)} ({eye_all.numel()/1e9:.2f} GB)', flush=True)
    col = {k: torch.tensor(np.concatenate(v)) for k, v in cols.items()}
    col['vlm'] = col['vlm'].to(dev, torch.float16)
    for k in ('state', 'y'):
        col[k] = col[k].to(dev)
    for k in ('eye', 'mode', 'variant', 'phase', 'split'):
        col[k] = col[k].to(dev, torch.long)
    idx = {name: torch.nonzero(col['split'] == i).squeeze(1) for i, name in enumerate(('train', 'val', 'eval'))}

    torch.manual_seed(args.seed)
    gen = torch.Generator(device=dev); gen.manual_seed(args.seed)
    model = V8Head(col['vlm'].shape[1], args.chunk, len(MODES)).to(dev)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    steps = args.epochs * (len(idx['train']) // args.batch_size + 1)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, args.lr, total_steps=steps, pct_start=.05)
    scale = torch.tensor(((HIGH - LOW) / 2)[2:], dtype=torch.float32, device=dev)

    def batch(i, train):
        s, v, e, y, m = col['state'][i], col['vlm'][i].float(), eye_all[col['eye'][i]].float() / 255, col['y'][i], col['mode'][i]
        if train:
            e = jitter(e, gen)
            if args.state_noise:
                noise = args.state_noise * torch.randn(s[:, 2:6].shape, device=dev, generator=gen)
                s = s.clone(); s[:, 2:6] += noise
                y = y.clone(); y[..., :4] -= noise[:, None]
        return s, v, e, y, m

    @torch.no_grad()
    def evaluate(name, shuffle_images=False, keep=None):
        i = idx[name]
        if keep is not None:
            i = i[keep(i)]
        if not len(i):
            return None
        errs, correct, j1 = [], 0, []
        for b in i.split(4096):
            s, v, e, y, m = batch(b, False)
            if shuffle_images:
                e = e[torch.randperm(len(e), device=dev)]
            pred = model(s, v, e)
            errs.append(((pred - y).abs() * scale).mean(1))
            correct += int((model.mode_logits(v).argmax(-1) == m).sum())
        err = torch.cat(errs).mean(0).cpu().numpy()
        return dict(error=[*np.degrees(err[:4]).round(2).tolist(), round(float(err[4]) * 1000, 2)],
                    mode_accuracy=round(correct / len(i), 4))

    approach = lambda i: (col['phase'][i] == PHASES.index('pre')) | (col['phase'][i] == PHASES.index('approach'))
    model.train()
    for epoch in range(1, args.epochs + 1):
        order = idx['train'][torch.randperm(len(idx['train']), device=dev, generator=gen)]
        for b in order.split(args.batch_size):
            s, v, e, y, m = batch(b, True)
            pred = model(s, v, e, Fn.one_hot(m, len(MODES)).float())
            loss = Fn.smooth_l1_loss(pred, y, beta=.01) + args.mode_weight * Fn.cross_entropy(model.mode_logits(v), m)
            optimizer.zero_grad(); loss.backward(); optimizer.step(); schedule.step()
        if epoch % 5 == 0 or epoch == args.epochs:
            model.eval()
            print(f'epoch {epoch}: loss {float(loss):.4f}, val {evaluate("val")}, val pre/approach {evaluate("val", keep=approach)}'
                  f' / other image {evaluate("val", True, approach)} ({time.time()-start:.0f} s)', flush=True)
            model.train()
    model.eval()
    report = {k: evaluate(k) for k in idx if len(idx[k])}
    report.update({f'{k} pre/approach': evaluate(k, keep=approach) for k in idx if len(idx[k])})
    report.update({f'{k} pre/approach, other image': evaluate(k, True, approach) for k in idx if len(idx[k])})
    print('final chunk error joint1-4 deg / gripper mm:', json.dumps(report, ensure_ascii=False), flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(schema=SCHEMA, kind=KIND, modes=MODES, encoder_revision=REV, weights=model.state_dict(),
                    vlm_width=int(col['vlm'].shape[1]), chunk=args.chunk, eye=(EYE_W, EYE_H), eval_seeds=args.eval_seeds,
                    jpeg_quality=args.jpeg_quality, variants=args.variants, roots=[str(r) for r in args.roots],
                    error_deg_mm=report, episodes={k: int(sum(v == k for v in split.values())) for k in ('train', 'val', 'eval')}),
               output)
    print('saved', output, flush=True)


if __name__ == '__main__':
    main()
