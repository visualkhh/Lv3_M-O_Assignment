"""Student v9: the v8 student (frozen SmolVLM2 + trained CNN eye, no time input) that also drives the base.

Why (user, 2026-12-05): the VLA should do more than a scripted grasp. It now takes over where navigation leaves the
robot, 10-25 cm short of the docking pose with the item in view (arm in floor_grasp.LOOK, camera ~59 deg down,
floor r 0.27-0.63 m), turns and drives in by itself, then grasps. The precise-docking stage is no longer needed.
  - data: sim/project3_teacher.py --approach (closed-loop drive-in teacher) with --base-dart (OU offset on the
    executed twist, clean label) and the v8 arm DART; v8 grasp-only demos can be mixed in (their twist label is 0);
  - output: absolute base twist (linear, yaw rate) + joint offsets 1-4 + absolute gripper, 1 s chunks (kind
    project3-v9). The measured twist is not an input (zeroed), so the student cannot replay its last command:
    where to drive has to come from the image.
Reports the twist error in the drive stage with the real image and with the image of another trial.

  ~/IsaacLab-course/.venv/bin/python learning/train_v9.py ~/waffle_mpx/learning_runs/p3-v9 \
      ~/waffle_mpx/learning_runs/p3-student-v9.pt --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3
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
from train_chunk import MODES, augment, recompress, to_commands, ChunkPolicy   # noqa: E402
from instructions_v9 import paraphrase_v9   # noqa: E402

KIND = 'project3-v9'
EYE_W, EYE_H = 96, 72
PHASES = ['drive', 'ready', 'pre', 'approach', 'close', 'lift', 'return', 'hold']


from train_v8 import small, _small_file, SpatialSoftmax, Eye, V8Head, jitter   # noqa: E402


class V9Head(V8Head):
    """V8 head with 7 outputs per step (twist first). The measured twist (state[:, :2]) is zeroed."""

    def __init__(self, vlm_width, chunk, modes, **kw):
        super().__init__(vlm_width, chunk, modes, dims=7, **kw)

    def forward(self, state, vlm, image, mode=None):
        state = torch.cat([torch.zeros_like(state[:, :2]), state[:, 2:]], -1)
        return super().forward(state, vlm, image, mode)


class V9Policy:
    def __init__(self, path, device):
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data['kind'] != KIND or data['encoder_revision'] != REV:
            raise ValueError('not a Project 3 v9 checkpoint')
        self.encoder = Encoder('vla', device)
        self.modes = [tuple(m) for m in data['modes']]
        self.head = V9Head(data['vlm_width'], data['chunk'], len(self.modes)).to(device).eval()
        self.head.load_state_dict(data['weights'])
        self.device, self.drives_base, self.last_mode = device, True, None
        self.start = 'look'          # starts from floor_grasp.LOOK (ros_student.py)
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
    p.add_argument('--base-weight', type=float, default=3., help='Loss weight of the twist outputs')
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
        y = np.concatenate([c_norm[future][..., 0:2], c_norm[future][..., 2:6] - s_norm[:, None, 2:6], c_norm[future][..., 6:7]], -1).astype(np.float32)
        phase = np.array([PHASES.index(r['phase']) if r['phase'] in PHASES else -1 for r in rows])
        for variant in range(args.variants):
            if variant:
                instruction = paraphrase_v9(teacher['item'], pose, np.random.default_rng([seed_of[episode], variant, 11]),
                                            meta[episode].get('domain'))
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
    model = V9Head(col['vlm'].shape[1], args.chunk, len(MODES)).to(dev)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    steps = args.epochs * (len(idx['train']) // args.batch_size + 1)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, args.lr, total_steps=steps, pct_start=.05)
    scale = torch.tensor((HIGH - LOW) / 2, dtype=torch.float32, device=dev)
    weight = torch.tensor([args.base_weight]*2 + [1.]*5, device=dev)

    def batch(i, train):
        s, v, e, y, m = col['state'][i], col['vlm'][i].float(), eye_all[col['eye'][i]].float() / 255, col['y'][i], col['mode'][i]
        if train:
            e = jitter(e, gen)
            if args.state_noise:
                noise = args.state_noise * torch.randn(s[:, 2:6].shape, device=dev, generator=gen)
                s = s.clone(); s[:, 2:6] += noise
                y = y.clone(); y[..., 2:6] -= noise[:, None]
        return s, v, e, y, m

    @torch.no_grad()
    def evaluate(name, shuffle_images=False, keep=None):
        i = idx[name]
        if keep is not None:
            i = i[keep(i)]
        if not len(i):
            return None
        errs, correct, j1 = [], 0, []
        # 4096 ran out of GPU memory with the v9 data (2026-12-06: 4.9 GB of eye images already on the GPU)
        for b in i.split(2 * args.batch_size):
            s, v, e, y, m = batch(b, False)
            if shuffle_images:
                e = e[torch.randperm(len(e), device=dev)]
            pred = model(s, v, e)
            errs.append(((pred - y).abs() * scale).mean(1))
            correct += int((model.mode_logits(v).argmax(-1) == m).sum())
        err = torch.cat(errs).mean(0).cpu().numpy()
        return dict(twist=[round(float(err[0]) * 1000, 1), round(float(np.degrees(err[1])), 2)],
                    error=[*np.degrees(err[2:6]).round(2).tolist(), round(float(err[6]) * 1000, 2)],
                    mode_accuracy=round(correct / len(i), 4))

    approach = lambda i: (col['phase'][i] == PHASES.index('pre')) | (col['phase'][i] == PHASES.index('approach'))
    drive = lambda i: col['phase'][i] == PHASES.index('drive')
    model.train()
    for epoch in range(1, args.epochs + 1):
        order = idx['train'][torch.randperm(len(idx['train']), device=dev, generator=gen)]
        for b in order.split(args.batch_size):
            s, v, e, y, m = batch(b, True)
            pred = model(s, v, e, Fn.one_hot(m, len(MODES)).float())
            loss = (Fn.smooth_l1_loss(pred, y, beta=.01, reduction='none') * weight).mean() \
                + args.mode_weight * Fn.cross_entropy(model.mode_logits(v), m)
            optimizer.zero_grad(); loss.backward(); optimizer.step(); schedule.step()
        if epoch % 5 == 0 or epoch == args.epochs:
            model.eval()
            print(f'epoch {epoch}: loss {loss.item():.4f}, val {evaluate("val")}, val drive {evaluate("val", keep=drive)}'
                  f' / other image {evaluate("val", True, drive)}, val pre/approach {evaluate("val", keep=approach)}'
                  f' / other image {evaluate("val", True, approach)} ({time.time()-start:.0f} s)', flush=True)
            model.train()
    model.eval()
    report = {k: evaluate(k) for k in idx if len(idx[k])}
    report.update({f'{k} pre/approach': evaluate(k, keep=approach) for k in idx if len(idx[k])})
    report.update({f'{k} pre/approach, other image': evaluate(k, True, approach) for k in idx if len(idx[k])})
    report.update({f'{k} drive': evaluate(k, keep=drive) for k in idx if len(idx[k])})
    report.update({f'{k} drive, other image': evaluate(k, True, drive) for k in idx if len(idx[k])})
    print('final chunk error (twist mm/s, deg/s; joint1-4 deg / gripper mm):', json.dumps(report, ensure_ascii=False), flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(schema=SCHEMA, kind=KIND, modes=MODES, encoder_revision=REV, weights=model.state_dict(), dims=7, base_weight=args.base_weight,
                    vlm_width=int(col['vlm'].shape[1]), chunk=args.chunk, eye=(EYE_W, EYE_H), eval_seeds=args.eval_seeds,
                    jpeg_quality=args.jpeg_quality, variants=args.variants, roots=[str(r) for r in args.roots],
                    error_deg_mm=report, episodes={k: int(sum(v == k for v in split.values())) for k in ('train', 'val', 'eval')}),
               output)
    print('saved', output, flush=True)


if __name__ == '__main__':
    main()
