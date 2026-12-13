"""Student v10: the v9 student (frozen SmolVLM2 + trained CNN eye, base twist + arm chunks) for two-item scenes and
"target absent" (user, 2026-12-07: "네, 시작해", "네, 넣어줘", "비율은 10%로 해").

Changes from v9:
  - the eye is told which item to look for: the item named in the instruction (instructions_v10.parse_target, the
    same parser ros_student uses; the training text always parses to the true item) modulates the eye features
    (FiLM after the second conv block). With two items in view the keypoints have to land on the named one;
  - auxiliary target-position loss: from its keypoints the eye predicts the named item's grasp-point pixel and
    whether it is in the image (sim/project3_teacher.py records every item's pixel per frame);
  - 8 modes: can / carton upright or lying, PET upright, PET lying with the cap away from or towards the robot
    (the jaws hold it 60 mm from the bottom, so the two ends need different motions), and none (the named item is
    not in view: the robot stays). The classifier reads the VLM feature, the eye feature and the named item;
  - absent demos (10 % of the trials) are short, so their frames are drawn more often (--absent-share);
  - VLM cache key includes the instruction text (v10 variants are new sentences);
  - --max-still N (2026-12-09): the teacher stands still 1-2 s (median 16 frames lying, 12 upright) between the end of
    the drive and the arm start. With a 10-frame chunk the early still frames are labelled "stay", and a stopped
    student sees exactly those frames again, so it waited forever (sim eval: lying 5/36, arm never left the drive
    pose). Only the last N still frames before 'ready' are trained on (their chunks always contain the arm start).

  ~/IsaacLab-course/.venv/bin/python learning/train_v10.py ~/waffle_mpx/learning_runs/p3-v10 \
      ~/waffle_mpx/learning_runs/p3-student-v10.pt --eval-seeds 280 299 440 449 --jpeg-quality 60 --variants 3
  # encode only (while the teacher still runs):  ... train_v10.py <roots...> --encode-only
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
from train_v8 import small, _small_file, SpatialSoftmax, jitter, EYE_W, EYE_H   # noqa: E402
from instructions_v10 import paraphrase_v10, parse_target   # noqa: E402
from instructions_v9 import paraphrase_v9   # noqa: E402

KIND = 'project3-v10'
ITEMS = ['can_slim', 'pet_bottle', 'paper_pack']
MODES = [('can_slim', 'upright'), ('can_slim', 'lying'), ('pet_bottle', 'upright'), ('pet_bottle', 'lying_cap_near'),
         ('pet_bottle', 'lying_cap_far'), ('paper_pack', 'upright'), ('paper_pack', 'lying'), ('none', 'none')]
NONE = MODES.index(('none', 'none'))
PHASES = ['absent', 'drive', 'ready', 'pre', 'approach', 'close', 'lift', 'return', 'hold']


def mode_of(teacher):
    """Mode index of a demo, or None when it cannot be labelled (lying PET recorded before lying_end)."""
    if teacher.get('absent'):
        return NONE
    pose = teacher.get('settled_pose') or teacher['pose']
    if teacher['item'] == 'pet_bottle' and pose == 'lying':
        end = teacher.get('lying_end')
        return MODES.index(('pet_bottle', f'lying_{end}')) if end else None
    return MODES.index((teacher['item'], pose))


def named_item(teacher):
    return teacher['absent']['named_item'] if teacher.get('absent') else teacher['item']


class FilmEye(nn.Module):
    """v8 eye (CoordConv, spatial soft-argmax keypoints) whose features are scaled and shifted by the named item."""

    def __init__(self, keypoints=64, out=128, items=len(ITEMS)):
        super().__init__()
        def block(i, o, k, s):
            return nn.Sequential(nn.Conv2d(i, o, k, s, k // 2), nn.GroupNorm(8, o), nn.SiLU())
        self.b1, self.b2, self.b3 = block(5, 32, 5, 2), block(32, 64, 3, 2), block(64, 64, 3, 1)
        self.key = nn.Conv2d(64, keypoints, 3, 1, 1)
        self.film = nn.Linear(items, 2 * 64)
        nn.init.zeros_(self.film.weight); nn.init.zeros_(self.film.bias)
        self.soft = SpatialSoftmax()
        self.out = nn.Sequential(nn.Linear(3 * keypoints, out), nn.SiLU())
        self.pixel = nn.Sequential(nn.Linear(3 * keypoints + items, 128), nn.SiLU(), nn.Linear(128, 3))

    def forward(self, image, item):
        """image (N, 3, H, W) in [0, 1], item (N, items) one-hot -> features (N, out), (x, y, visible logit)."""
        n, _, h, w = image.shape
        ys = torch.linspace(-1, 1, h, device=image.device).view(1, 1, h, 1).expand(n, 1, h, w)
        xs = torch.linspace(-1, 1, w, device=image.device).view(1, 1, 1, w).expand(n, 1, h, w)
        f = self.b2(self.b1(torch.cat([image - .5, xs, ys], 1)))
        gamma, beta = self.film(item).chunk(2, -1)
        f = self.b3(f * (1 + gamma[:, :, None, None]) + beta[:, :, None, None])
        f = self.key(f)
        k = torch.cat([self.soft(f), f.mean((2, 3))], -1)
        return self.out(k), self.pixel(torch.cat([k, item], -1))


class V10Head(nn.Module):
    def __init__(self, vlm_width, chunk, modes=len(MODES), items=len(ITEMS), hidden=512, eye=128, dims=7):
        super().__init__()
        self.chunk, self.dims, self.modes = chunk, dims, modes
        self.eye = FilmEye(out=eye, items=items)
        self.vlm_in = nn.Sequential(nn.LayerNorm(vlm_width), nn.Linear(vlm_width, 128), nn.SiLU())
        self.classifier = nn.Sequential(nn.LayerNorm(128 + eye + items), nn.Linear(128 + eye + items, 256), nn.SiLU(),
                                        nn.Linear(256, modes))
        width = 7 + 128 + eye + items + modes
        self.net = nn.Sequential(nn.LayerNorm(width), nn.Linear(width, hidden), nn.SiLU(),
                                 nn.Linear(hidden, hidden), nn.SiLU(), nn.Linear(hidden, chunk * dims))

    def forward(self, state, vlm, image, item, mode=None):
        """state (N, 7) normalized (the measured twist is zeroed, as v9), vlm (N, W), image (N, 3, H, W) in [0, 1],
        item (N, 3) one-hot, mode one-hot or None (argmax). -> chunk (N, chunk, 7), mode logits, pixel output."""
        state = torch.cat([torch.zeros_like(state[:, :2]), state[:, 2:]], -1)
        v = self.vlm_in(vlm)
        e, pixel = self.eye(image, item)
        logits = self.classifier(torch.cat([v, e, item], -1))
        if mode is None:
            mode = Fn.one_hot(logits.argmax(-1), self.modes).to(v.dtype)
        x = torch.cat([state, v, e, item, mode], -1)
        return self.net(x).reshape(-1, self.chunk, self.dims), logits, pixel


class V10Policy:
    """Inference for ros_student / the simulation tests. last_mode['item'] == 'none': stop (target not in view)."""

    def __init__(self, path, device):
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data['kind'] != KIND or data['encoder_revision'] != REV:
            raise ValueError('not a Project 3 v10 checkpoint')
        self.encoder = Encoder('vla', device)
        self.modes = [tuple(m) for m in data['modes']]
        self.head = V10Head(data['vlm_width'], data['chunk'], len(self.modes)).to(device).eval()
        self.head.load_state_dict(data['weights'])
        self.device, self.drives_base, self.last_mode = device, True, None
        self.start = 'look'
        self.jpeg_quality = int(data.get('jpeg_quality', 0))
        self.none_threshold = float(data.get('none_threshold', .5))

    @torch.inference_mode()
    def predict(self, image, task, state, elapsed=None):
        state = np.asarray(state, float)
        target = parse_target(task)                  # ValueError for an instruction the student does not support
        item = torch.zeros(1, len(ITEMS), device=self.device); item[0, ITEMS.index(target.item)] = 1
        vlm = torch.tensor(self.encoder(image, task, state)[7:].cpu().numpy()[None], dtype=torch.float32, device=self.device)
        eye = torch.tensor(small(image)[None], device=self.device).float() / 255
        s = torch.tensor(normalized(state)[None], dtype=torch.float32, device=self.device)
        _, logits, pixel = self.head(s, vlm, eye, item)
        prob = torch.softmax(logits[0], -1).cpu().numpy()
        grasp = prob.copy(); grasp[NONE] = -1.
        k = NONE if prob[NONE] >= self.none_threshold else int(grasp.argmax())
        mode = Fn.one_hot(torch.tensor([k], device=self.device), len(self.modes)).float()
        chunk = self.head(s, vlm, eye, item, mode)[0][0].cpu().numpy()
        px = pixel[0].cpu().numpy()
        self.last_mode = dict(item=self.modes[k][0], pose=self.modes[k][1], p=round(float(prob[k]), 3),
                              p_none=round(float(prob[NONE]), 3), named=target.item,
                              pixel=[round(float((px[0] + 1) * 320), 1), round(float((px[1] + 1) * 240), 1)],
                              p_visible=round(float(torch.sigmoid(pixel[0, 2])), 3))
        return to_commands(state, chunk)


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
    p.add_argument('--jpeg-quality', type=int, default=0)
    p.add_argument('--variants', type=int, default=1)
    p.add_argument('--mode-weight', type=float, default=.2)
    p.add_argument('--pixel-weight', type=float, default=.2, help='Weight of the target pixel / in-view loss')
    p.add_argument('--absent-share', type=float, default=.08,
                   help='Draw absent-demo frames this often in training (they are ~2 %% of the frames)')
    p.add_argument('--workers', type=int, default=12)
    p.add_argument('--base-weight', type=float, default=3.)
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--encode-only', action='store_true', help='Fill the eye / VLM caches and exit (no output .pt)')
    p.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    args = p.parse_args()
    output = None
    if not args.encode_only:
        output = args.roots.pop()
        if output.suffix != '.pt':
            p.error('end the arguments with the checkpoint path (.pt)')

    episodes = sorted({e.parent for r in args.roots for e in r.glob('**/demos/seed*/episode.json')})
    meta = {e: json.loads((e/'episode.json').read_text()) for e in episodes}
    skipped = [e for e in episodes if mode_of(meta[e]['teacher']) is None]
    episodes = [e for e in episodes if e not in skipped]
    if skipped:
        print(f'{len(skipped)} demonstrations without a mode label (lying PET before v10) are left out', flush=True)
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
    v10_episode = lambda e: 'lying_end' in meta[e]['teacher']

    def instruction_of(episode, variant):
        teacher = meta[episode]['teacher']
        if not variant:
            return meta[episode]['instruction']
        if not v10_episode(episode):   # older demos: the v9 sentences already in the cache
            return paraphrase_v9(teacher['item'], teacher.get('settled_pose') or teacher['pose'],
                                 np.random.default_rng([seed_of[episode], variant, 11]), meta[episode].get('domain'))
        r = np.random.default_rng([seed_of[episode], variant, 11, ITEMS.index(teacher['item'])])
        if teacher.get('absent'):
            return paraphrase_v10(named_item(teacher), ['upright', 'lying'][int(r.integers(2))], r, meta[episode].get('domain'))
        return paraphrase_v10(teacher['item'], teacher.get('settled_pose') or teacher['pose'], r, meta[episode].get('domain'))

    def encode(episode, rows, instruction, variant):
        """Last-token VLM hidden state per frame. v10 demos: the key includes the sentence."""
        nonlocal encoder
        tag = f':jpeg{args.jpeg_quality}' if args.jpeg_quality else ''
        if variant:
            tag += f':aug1-v{variant}'
        if v10_episode(episode):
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
        np.save(tmp, hidden); tmp.replace(path)          # an encode-only run and training may share the cache
        return hidden

    def eye_path(episode):
        key = hashlib.sha1(f'eye{EYE_W}x{EYE_H}:{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:'
                           f'{args.jpeg_quality}'.encode()).hexdigest()[:20]
        return args.cache/f'{key}.eye.npy'

    todo = [e for e in episodes if not eye_path(e).exists()]
    if todo:
        with Pool(args.workers) as pool:
            for n, episode in enumerate(todo, 1):
                rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
                eyes = np.stack(pool.map(_small_file, [(episode/r['image'], args.jpeg_quality) for r in rows], chunksize=8))
                tmp = eye_path(episode).with_suffix('.tmp.npy')
                np.save(tmp, eyes); tmp.replace(eye_path(episode))
                if n % 100 == 0 or n == len(todo):
                    print(f'eye images {n}/{len(todo)} episodes ({time.time()-start:.0f} s)', flush=True)

    cols = {k: [] for k in ('state', 'vlm', 'eye', 'y', 'mode', 'item', 'pixel', 'variant', 'phase', 'split', 'frame')}
    images, n_images, dropped_still = [], 0, 0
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
        eyes = np.load(eye_path(episode))
        assert len(eyes) == len(rows), episode
        images.append(eyes)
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
        # Pixel label of the named item: (x, y) in [-1, 1], in view (0/1); NaN where the demo has no pixels.
        pixel = np.full((len(rows), 3), np.nan, np.float32)
        name = named_item(teacher)
        for i, r in enumerate(rows):
            if 'item_pixels' not in r:
                continue
            px = r['item_pixels'].get(name)
            inside = px is not None and 0 <= px[0] <= 640 and 0 <= px[1] <= 480
            pixel[i] = [px[0]/320 - 1, px[1]/240 - 1, 1.] if inside else [0., 0., 0.]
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
    eye_all = torch.tensor(np.concatenate(images), device=dev)
    print(f'eye images {tuple(eye_all.shape)} ({eye_all.numel()/1e9:.2f} GB)', flush=True)
    col = {k: torch.tensor(np.concatenate(v)) for k, v in cols.items()}
    col['vlm'] = col['vlm'].to(dev, torch.float16)
    for k in ('state', 'y', 'pixel'):
        col[k] = col[k].to(dev)
    for k in ('eye', 'mode', 'item', 'variant', 'phase', 'split', 'frame'):
        col[k] = col[k].to(dev, torch.long)
    idx = {name: torch.nonzero(col['split'] == i).squeeze(1) for i, name in enumerate(('train', 'val', 'eval'))}

    torch.manual_seed(args.seed)
    gen = torch.Generator(device=dev); gen.manual_seed(args.seed)
    model = V10Head(col['vlm'].shape[1], args.chunk).to(dev)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    scale = torch.tensor((HIGH - LOW) / 2, dtype=torch.float32, device=dev)
    weight = torch.tensor([args.base_weight]*2 + [1.]*5, device=dev)
    onehot_item = lambda i: Fn.one_hot(i, len(ITEMS)).float()

    def batch(i, train):
        s, v, e, y = col['state'][i], col['vlm'][i].float(), eye_all[col['eye'][i]].float() / 255, col['y'][i]
        if train:
            e = jitter(e, gen)
            if args.state_noise:
                noise = args.state_noise * torch.randn(s[:, 2:6].shape, device=dev, generator=gen)
                s = s.clone(); s[:, 2:6] += noise
                y = y.clone(); y[..., 2:6] -= noise[:, None]
        return s, v, e, y, col['mode'][i], onehot_item(col['item'][i]), col['pixel'][i]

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
    def evaluate(name, shuffle_images=False, keep=None, swap_item=False):
        i = idx[name]
        if keep is not None:
            i = i[keep(i)]
        if not len(i):
            return None
        errs, correct, none_pred, px_err, seen_ok, seen_n = [], 0, [], [], 0, 0
        for b in i.split(2 * args.batch_size):
            s, v, e, y, m, it, lab = batch(b, False)
            if shuffle_images:
                e = e[torch.randperm(len(e), device=dev)]
            if swap_item:     # another item named: does the drive change?
                it = onehot_item((col['item'][b] + 1 + (col['item'][b] * 7 + b) % 2) % len(ITEMS))
            pred, logits, pixel = model(s, v, e, it, Fn.one_hot(m, len(MODES)).float())
            errs.append(((pred - y).abs() * scale).mean(1))
            correct += int((logits.argmax(-1) == m).sum())
            none_pred.append(torch.softmax(logits, -1)[:, NONE] >= .5)
            known = ~torch.isnan(lab[:, 2])
            seen_ok += int(((pixel[known, 2] > 0) == (lab[known, 2] > .5)).sum()); seen_n += int(known.sum())
            vis = known & (lab[:, 2] > .5)
            if vis.any():
                px_err.append(((pixel[vis, :2] - lab[vis, :2]) * torch.tensor([320., 240.], device=dev)).norm(dim=-1))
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

    # Episode starts (first decision): in a pair scene the instruction alone decides the motion there.
    first_frames = lambda i: col['frame'][i] == 0

    approach = lambda i: (col['phase'][i] == PHASES.index('pre')) | (col['phase'][i] == PHASES.index('approach'))
    drive = lambda i: col['phase'][i] == PHASES.index('drive')
    absent_frames = idx['train'][col['mode'][idx['train']] == NONE]
    repeat = 0
    if len(absent_frames):
        share = len(absent_frames) / len(idx['train'])
        repeat = max(0, int(round(args.absent_share * (1 - share) / max(share, 1e-9) / (1 - args.absent_share))) - 1)
        print(f'absent frames {len(absent_frames)} ({share:.1%} of training frames), each drawn {repeat + 1}x', flush=True)
    # Total optimizer steps include the repeated absent frames.
    steps = args.epochs * ((len(idx['train']) + repeat*len(absent_frames)) // args.batch_size + 1)
    schedule = torch.optim.lr_scheduler.OneCycleLR(optimizer, args.lr, total_steps=steps, pct_start=.05)
    model.train()
    for epoch in range(1, args.epochs + 1):
        pool_idx = torch.cat([idx['train'], absent_frames.repeat(repeat)]) if repeat else idx['train']
        order = pool_idx[torch.randperm(len(pool_idx), device=dev, generator=gen)]
        for b in order.split(args.batch_size):
            s, v, e, y, m, it, lab = batch(b, True)
            pred, logits, pixel = model(s, v, e, it, Fn.one_hot(m, len(MODES)).float())
            loss = (Fn.smooth_l1_loss(pred, y, beta=.01, reduction='none') * weight).mean() \
                + args.mode_weight * Fn.cross_entropy(logits, m) + args.pixel_weight * pixel_loss(pixel, lab)
            optimizer.zero_grad(); loss.backward(); optimizer.step(); schedule.step()
        if epoch % 5 == 0 or epoch == args.epochs:
            model.eval()
            print(f'epoch {epoch}: loss {loss.item():.4f}, val {evaluate("val")}, val drive {evaluate("val", keep=drive)}'
                  f' / other image {evaluate("val", True, drive)} / other item {evaluate("val", keep=drive, swap_item=True)}'
                  f', val pre/approach {evaluate("val", keep=approach)} ({time.time()-start:.0f} s)', flush=True)
            model.train()
    model.eval()
    report = {k: evaluate(k) for k in idx if len(idx[k])}
    for k in [k for k in idx if len(idx[k])]:
        report[f'{k} pre/approach'] = evaluate(k, keep=approach)
        report[f'{k} pre/approach, other image'] = evaluate(k, True, approach)
        report[f'{k} drive'] = evaluate(k, keep=drive)
        report[f'{k} drive, other image'] = evaluate(k, True, drive)
        report[f'{k} drive, other item named'] = evaluate(k, keep=drive, swap_item=True)
        report[f'{k} first decision'] = evaluate(k, keep=first_frames)
    print('final chunk error (twist mm/s, deg/s; joint1-4 deg / gripper mm):', json.dumps(report, ensure_ascii=False), flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    torch.save(dict(schema=SCHEMA, kind=KIND, modes=MODES, items=ITEMS, encoder_revision=REV, weights=model.state_dict(),
                    dims=7, base_weight=args.base_weight, vlm_width=int(col['vlm'].shape[1]), chunk=args.chunk,
                    eye=(EYE_W, EYE_H), eval_seeds=args.eval_seeds, jpeg_quality=args.jpeg_quality, variants=args.variants,
                    none_threshold=.5, roots=[str(r) for r in args.roots], error_deg_mm=report,
                    episodes={k: int(sum(v == k for v in split.values())) for k in ('train', 'val', 'eval')}),
               output)
    print('saved', output, flush=True)


if __name__ == '__main__':
    main()
