"""Student v3: frozen SmolVLM2 features + joint state + elapsed time -> a 1 s chunk of joint commands.

Why not learning/policy.py's single-step head: on the Project 3 demonstrations that head learned to copy the
measured joint state, so the student stopped after closing the gripper (the teacher starts each stage slowly)
and mixed up the upright and lying wrist poses. Following ACT (action chunking), this head predicts the next
--chunk commands (10 x 0.1 s) as offsets from the current joints (gripper: absolute), and takes the time
since the grasp skill started. At run time overlapping chunks are averaged (temporal ensembling,
sim/project3_teacher.py --student). The VLM features come from the cache written by train_student.py.

  ~/IsaacLab-course/.venv/bin/python learning/train_chunk.py ~/waffle_mpx/learning_runs/p3-dr \
      ~/waffle_mpx/learning_runs/p3-student-v3.pt --eval-seeds 280 299
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch
from torch import nn
from PIL import Image

sys.path.insert(0, str(Path.home()/'waffle_mpx/src/learning'))
from actions import SCHEMA, normalized, LOW, HIGH   # noqa: E402
from policy import REV, Encoder                      # noqa: E402

KIND = 'project3-chunk-v1'          # joints 1-4 (offsets) + gripper
KIND_BASE = 'project3-chunk-v2'     # + base twist: the student also drives the base (docking error)
KIND_MODE = 'project3-chunk-v3'     # + grasp-mode classifier (item x pose) that conditions the chunk head
# v6 averaged the upright and lying grasps (real 2026-12-04: "세워진 종이팩" -> wrist 38 deg, z 46 mm, between the
# upright 26 deg / 75 mm and the lying 52 deg / 30 mm). A discrete mode, read from the VLM feature by a classifier
# and fed to the chunk head as a one-hot, keeps the two grasps apart.
MODES = [(i, p) for i in ('can_slim', 'pet_bottle', 'paper_pack') for p in ('upright', 'lying')]
ITEM_WORDS = {'can_slim': ['캔', '음료 캔', '알루미늄 캔', '깡통'],
              'pet_bottle': ['페트병', '플라스틱 병', '물병', '음료수 병'],
              'paper_pack': ['종이팩', '우유팩', '음료 팩', '종이 팩']}
POSE_WORDS = {'upright': ['세워진', '서 있는', '서있는', '똑바로 선', '세워져 있는', '바로 선'],
              'lying': ['누워 있는', '누워있는', '쓰러진', '넘어진', '옆으로 누운', '눕혀진']}
POSE_STATE = {'upright': ['세워져', '서'], 'lying': ['누워', '쓰러져']}
TEMPLATES = ['{pose} {item}을 집어 들어 올려', '{pose} {item}을 집어 줘', '{pose} {item} 하나를 들어 올려',
             '바닥에 {pose} {item}을 잡아서 들어 올려', '{item}이 {state} 있어. 집어 들어 올려',
             '{pose} {item}을 잡아', '앞에 있는 {pose} {item}을 들어 줘', '{pose} {item} 좀 집어서 올려 줘']


def paraphrase(item, pose, rng):
    """A random Korean instruction for the item and pose (every item word ends in a consonant: 을 / 이)."""
    t = TEMPLATES[int(rng.integers(len(TEMPLATES)))]
    return t.format(pose=POSE_WORDS[pose][int(rng.integers(len(POSE_WORDS[pose])))],
                    item=ITEM_WORDS[item][int(rng.integers(len(ITEM_WORDS[item])))],
                    state=POSE_STATE[pose][int(rng.integers(len(POSE_STATE[pose])))])


def augment(image, rng):
    """Photometric change of a training frame: brightness, contrast, colour, blur and JPEG quality."""
    from PIL import ImageEnhance, ImageFilter
    im = image.convert('RGB')
    im = ImageEnhance.Brightness(im).enhance(rng.uniform(.6, 1.4))
    im = ImageEnhance.Contrast(im).enhance(rng.uniform(.7, 1.3))
    im = ImageEnhance.Color(im).enhance(rng.uniform(.6, 1.4))
    if rng.random() < .3:
        im = im.filter(ImageFilter.GaussianBlur(rng.uniform(.5, 1.5)))
    return recompress(im, int(rng.integers(35, 85)))
TIME_SCALE = 12.   # seconds; the teacher's grasp takes about 10.5 s


def recompress(image, quality):
    """Re-encode as JPEG: the real wrist stream arrives as camera JPEG (quality 60 over Wi-Fi), the
    simulated frames are saved at quality 90-95."""
    if not quality:
        return image
    import io
    buf = io.BytesIO()
    image.convert('RGB').save(buf, format='JPEG', quality=int(quality))
    buf.seek(0)
    return Image.open(buf).convert('RGB')


class ChunkHead(nn.Module):
    def __init__(self, width, chunk, hidden=512, dims=5, modes=0):
        super().__init__()
        self.chunk, self.dims, self.modes = chunk, dims, modes
        self.net = nn.Sequential(nn.LayerNorm(width + modes), nn.Linear(width + modes, hidden), nn.SiLU(),
                                 nn.Linear(hidden, hidden), nn.SiLU(), nn.Linear(hidden, chunk * dims))
        if modes:
            # Grasp mode from the VLM feature only (image + instruction), not from the joint state or the time.
            self.classifier = nn.Sequential(nn.LayerNorm(width - 8), nn.Linear(width - 8, 256), nn.SiLU(),
                                            nn.Linear(256, modes))

    def mode_logits(self, x):
        return self.classifier(x[:, 8:])

    def forward(self, x, mode=None):
        """mode: one-hot (N, modes); None = the classifier's own choice (run time)."""
        if self.modes:
            if mode is None:
                mode = nn.functional.one_hot(self.mode_logits(x).argmax(-1), self.modes).to(x.dtype)
            x = torch.cat([x, mode], -1)
        return self.net(x).reshape(-1, self.chunk, self.dims)


def features(state, elapsed, hidden):
    """Input vector: normalized state (7), elapsed time / 12 s, last-token VLM hidden state."""
    return np.concatenate([normalized(state).astype(np.float32), np.float32([elapsed / TIME_SCALE]),
                           hidden.astype(np.float32)], -1)


def to_commands(state, out):
    """Chunk output -> physical 7-vectors. 5 dims: joint offsets 1-4 and absolute gripper (parked base).
    7 dims: absolute base twist first, then the same five (all normalized)."""
    s = normalized(state)
    norm = np.repeat(s[None], len(out), 0)
    base = out[:, :2] if out.shape[1] == 7 else np.zeros((len(out), 2))
    arm = out[:, -5:]
    norm[:, :2] = base
    norm[:, 2:6] = s[2:6] + arm[:, :4]
    norm[:, 6] = arm[:, 4]
    commands = LOW + (np.clip(norm, -1, 1) + 1) * (HIGH - LOW) / 2
    if out.shape[1] == 5:
        commands[:, :2] = 0.
    return commands


class ChunkPolicy:
    def __init__(self, path, device):
        data = torch.load(path, map_location='cpu', weights_only=False)
        if data['kind'] not in (KIND, KIND_BASE, KIND_MODE) or data['encoder_revision'] != REV:
            raise ValueError('not a Project 3 chunk checkpoint')
        self.encoder = Encoder('vla', device)
        self.drives_base = data.get('base', data['kind'] == KIND_BASE)
        self.modes = [tuple(m) for m in data.get('modes', [])]
        self.head = ChunkHead(data['width'], data['chunk'], dims=7 if self.drives_base else 5,
                              modes=len(self.modes)).to(device).eval()
        self.last_mode = None
        self.head.load_state_dict(data['weights'])
        self.device = device
        self.jpeg_quality = int(data.get('jpeg_quality', 0))

    @torch.inference_mode()
    def predict(self, image, task, state, elapsed):
        hidden = self.encoder(image, task, state)[7:].cpu().numpy()
        x = torch.tensor(features(np.asarray(state, float), elapsed, hidden)[None], device=self.device)
        if self.modes:
            prob = torch.softmax(self.head.mode_logits(x)[0], -1).cpu().numpy()
            k = int(prob.argmax())
            self.last_mode = dict(item=self.modes[k][0], pose=self.modes[k][1], p=round(float(prob[k]), 3))
        return to_commands(np.asarray(state, float), self.head(x)[0].cpu().numpy())


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('roots', type=Path, nargs='+', help='Folders searched for */demos/seed*, then the output .pt')
    p.add_argument('--cache', type=Path, default=Path.home()/'waffle_mpx/learning_runs/p3-feature-cache')
    p.add_argument('--eval-seeds', type=int, nargs='+', default=[280, 299], metavar='SEED',
                   help='Inclusive FIRST LAST pairs kept out of training, e.g. 280 299 440 449')
    p.add_argument('--chunk', type=int, default=10)
    p.add_argument('--base', action='store_true', help='Also predict the base twist (kind project3-chunk-v2)')
    p.add_argument('--base-weight', type=float, default=10.,
                   help='Weight of the squared base-twist error. With an L1 loss the base output collapsed to 0, the '
                        'median: the base moves only in the first seconds of the alignment demonstrations.')
    p.add_argument('--epochs', type=int, default=60)
    p.add_argument('--batch-size', type=int, default=512)
    p.add_argument('--lr', type=float, default=1e-3)
    p.add_argument('--state-noise', type=float, default=.02)
    p.add_argument('--encode-batch', type=int, default=12)
    p.add_argument('--jpeg-quality', type=int, default=0,
                   help='Re-encode every training frame as JPEG at this quality before the VLM (0: as saved). The '
                        'real robot sends quality 60; sim tests re-encode the same way (student_worker.py)')
    p.add_argument('--variants', type=int, default=1,
                   help='Encodings per demonstration: the recorded instruction and frames, plus VARIANTS-1 copies with a '
                        'random paraphrase (train_chunk.paraphrase) and photometric augmentation of every frame')
    p.add_argument('--modes', action='store_true',
                   help='Grasp-mode classifier (item x pose) conditioning the chunk head (kind project3-chunk-v3)')
    p.add_argument('--mode-weight', type=float, default=.2, help='Weight of the mode cross-entropy')
    p.add_argument('--seed', type=int, default=42)
    p.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
    args = p.parse_args()
    output = args.roots.pop()
    if output.suffix != '.pt':
        p.error('end the arguments with the checkpoint path (.pt)')

    episodes = sorted({e.parent for r in args.roots for e in r.glob('**/demos/seed*/episode.json')})
    meta = {e: json.loads((e/'episode.json').read_text()) for e in episodes}
    seed_of = {e: meta[e]['teacher']['seed'] for e in episodes}
    if len(args.eval_seeds) % 2:
        p.error('--eval-seeds takes FIRST LAST pairs')
    ranges = list(zip(args.eval_seeds[::2], args.eval_seeds[1::2]))
    held = lambda s: any(lo <= s <= hi for lo, hi in ranges)
    train_seeds = sorted({s for s in seed_of.values() if not held(s)})
    rng = np.random.default_rng(args.seed)
    val_seeds = set(rng.choice(train_seeds, max(1, len(train_seeds)//10), replace=False).tolist())
    split = {e: 'eval' if held(seed_of[e]) else 'val' if seed_of[e] in val_seeds else 'train' for e in episodes}
    print(f'{len(episodes)} demonstrations: ' + ', '.join(f'{k} {sum(v == k for v in split.values())}'
                                                        for k in ('train', 'val', 'eval')), flush=True)
    encoder = None
    args.cache.mkdir(parents=True, exist_ok=True)
    data = {k: ([], [], [], []) for k in ('train', 'val', 'eval')}    # x, y, mode, variant
    start = time.time()

    def encode(episode, rows, instruction, variant):
        nonlocal encoder
        tag = f':jpeg{args.jpeg_quality}' if args.jpeg_quality else ''
        if variant:
            tag += f':aug1-v{variant}'
        key = hashlib.sha1(f'{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:{REV}{tag}'.encode()).hexdigest()[:20]
        path = args.cache/f'{key}.npy'
        if path.exists():
            return np.load(path)
        # Same cache format as train_student.py: last-token hidden state per frame, float16.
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

    def add_samples(episode, rows, hidden, mode, variant):
        states = np.array([r['state'] for r in rows], np.float64)
        commands = np.array([r['action'] for r in rows], np.float64)
        t0 = rows[0]['time']
        x = np.stack([features(states[i], rows[i]['time'] - t0, hidden[i]) for i in range(len(rows))])
        s_norm, c_norm = normalized(states), normalized(commands)
        future = np.minimum(np.arange(len(rows))[:, None] + np.arange(1, args.chunk + 1)[None], len(rows) - 1)
        parts = [c_norm[future][..., 0:2]] if args.base else []
        y = np.concatenate(parts + [c_norm[future][..., 2:6] - s_norm[:, None, 2:6], c_norm[future][..., 6:7]], -1)
        d = data[split[episode]]
        d[0].append(x); d[1].append(y.astype(np.float32))
        d[2].append(np.full(len(x), mode, np.int64)); d[3].append(np.full(len(x), variant, np.int64))

    for n, episode in enumerate(episodes, 1):
        rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
        teacher = meta[episode]['teacher']
        mode = MODES.index((teacher['item'], teacher['pose']))
        for variant in range(args.variants):
            if variant:
                rng = np.random.default_rng([seed_of[episode], variant, 11])
                instruction = paraphrase(teacher['item'], teacher['pose'], rng)
            else:
                instruction = meta[episode]['instruction']
            hidden = encode(episode, rows, instruction, variant)
            add_samples(episode, rows, hidden, mode, variant)
        if n % 100 == 0 or n == len(episodes):
            print(f'loaded {n}/{len(episodes)} episodes ({time.time()-start:.0f} s)', flush=True)
    tensors = {k: tuple(torch.tensor(np.concatenate(v)) for v in d) for k, d in data.items() if d[0]}

    torch.manual_seed(args.seed)
    x_train, y_train, m_train, _ = tensors['train']
    dims = 7 if args.base else 5
    n_modes = len(MODES) if args.modes else 0
    model = ChunkHead(x_train.shape[1], args.chunk, dims=dims, modes=n_modes).to(args.device)
    optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
    schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.epochs)
    scale = torch.tensor(((HIGH - LOW) / 2)[:] if args.base else ((HIGH - LOW) / 2)[2:], dtype=torch.float32)

    def error(name, variant=None):
        """Mean chunk error with the model's own mode choice, and the mode accuracy (variant None: all)."""
        x, y, m, v = tensors[name]
        if variant is not None:
            keep = v == 0 if variant == 0 else v > 0
            x, y, m = x[keep], y[keep], m[keep]
        if not len(x):
            return None
        with torch.no_grad():
            pred = torch.cat([model(b.to(args.device)).cpu() for b in x.split(8192)])
            acc = (torch.cat([model.mode_logits(b.to(args.device)).argmax(-1).cpu() for b in x.split(8192)]) == m
                   ).float().mean().item() if n_modes else None
        e = ((pred - y).abs() * scale).mean((0, 1)).numpy()     # physical: [m/s, rad/s,] rad x4, m
        base = [round(float(e[0]) * 1000, 1), round(float(np.degrees(e[1])), 2)] if args.base else []
        e = e[-5:]
        out = base + [*np.degrees(e[:4]).round(2).tolist(), round(float(e[4]) * 1000, 2)]
        return out if acc is None else dict(error=out, mode_accuracy=round(acc, 4))

    for epoch in range(1, args.epochs + 1):
        model.train()
        for x, y, m in torch.utils.data.DataLoader(torch.utils.data.TensorDataset(x_train, y_train, m_train),
                                                   batch_size=args.batch_size, shuffle=True):
            x, y, m = x.to(args.device), y.to(args.device), m.to(args.device)
            if args.state_noise:
                noise = args.state_noise * torch.randn_like(x[:, 2:6])
                x = x.clone(); x[:, 2:6] += noise
                y = y.clone(); y[..., dims-5:dims-1] -= noise[:, None]     # offsets stay relative to the noisy state
            onehot = nn.functional.one_hot(m, n_modes).float() if n_modes else None
            pred = model(x, onehot)
            if args.base:
                loss = (nn.functional.smooth_l1_loss(pred[..., 2:], y[..., 2:], beta=.01)
                        + args.base_weight * nn.functional.mse_loss(pred[..., :2], y[..., :2]))
            else:
                loss = nn.functional.smooth_l1_loss(pred, y, beta=.01)
            if n_modes:
                loss = loss + args.mode_weight * nn.functional.cross_entropy(model.mode_logits(x), m)
            optimizer.zero_grad(); loss.backward(); optimizer.step()
        schedule.step()
        if epoch % 10 == 0 or epoch == args.epochs:
            model.eval()
            print(f'epoch {epoch}: loss {float(loss):.4f}, val {error("val")}', flush=True)
    report = {k: error(k) for k in tensors}
    if args.variants > 1:
        report.update({f'{k}-recorded': error(k, 0) for k in tensors}, **{f'{k}-paraphrased': error(k, 1) for k in tensors})
    print('final chunk error joint1-4 deg / gripper mm:', report, flush=True)
    output.parent.mkdir(parents=True, exist_ok=True)
    kind = KIND_MODE if n_modes else KIND_BASE if args.base else KIND
    torch.save(dict(schema=SCHEMA, kind=kind, base=bool(args.base), modes=MODES if n_modes else [], encoder_revision=REV,
                    image_preprocessing='single-512', weights=model.state_dict(), width=x_train.shape[1], chunk=args.chunk,
                    time_scale=TIME_SCALE, eval_seeds=args.eval_seeds, jpeg_quality=args.jpeg_quality, variants=args.variants,
                    roots=[str(r) for r in args.roots], error_deg_mm=report,
                    episodes={k: sum(v == k for v in split.values()) for k in ('train', 'val', 'eval')}), output)
    print('saved', output, flush=True)


if __name__ == '__main__':
    main()
