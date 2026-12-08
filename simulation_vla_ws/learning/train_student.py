"""Train the student VLA on the Project 3 teacher demonstrations (frozen SmolVLM2 + discrete action head).

The checkpoint has the same format as waffle-mpx-lyrical learning/policy.py, so learning/ros_policy.py and
learning/pick_place_worker.py load it unchanged. Differences from policy.py, for ~1000 demonstrations:
  * VLM features are cached per episode on disk (new episodes are the only ones encoded on a re-run),
    and frames of one episode are encoded in batches (same prompt, so no padding).
  * Episodes are split by round seed: --eval-seeds are never trained on and are kept for the closed-loop
    student test in sim/project3_teacher.py --student; 10 % of the remaining seeds give the validation loss.
  * The arm target is the teacher's command --horizon frames ahead (0.5 s at 10 Hz), the gripper target
    --gripper-horizon frames ahead. The teacher starts every stage slowly (smoothstep), so a near target is
    almost the measured state: the first student (0.3 s) stopped after closing and never lifted.
    Looking further ahead only for the gripper would close it during the approach.
  * Gaussian noise on the joint state while training, so the head does not just copy it.
  * Soft (Gaussian) bin targets keep the 257-bin classification ordinal.

Run with the Python that has torch + transformers (e.g. ~/IsaacLab-course/.venv/bin/python):
  python learning/train_student.py ~/waffle_mpx/learning_runs/p3-dr ~/waffle_mpx/learning_runs/p3-student.pt \
      --eval-seeds 280 299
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

REPO = Path.home()/'waffle_mpx/src/learning'
sys.path.insert(0, str(REPO))
from actions import SCHEMA, normalized, physical, LOW, HIGH   # noqa: E402
from policy import BINS, REV, Encoder, head                    # noqa: E402

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument('roots', type=Path, nargs='+', help='Folders searched for */demos/seed*/episode.json (or a last .pt output)')
p.add_argument('--output', type=Path, help='Checkpoint path (default: the last positional argument if it ends in .pt)')
p.add_argument('--cache', type=Path, default=Path.home()/'waffle_mpx/learning_runs/p3-feature-cache')
p.add_argument('--eval-seeds', type=int, nargs=2, default=[280, 299], metavar=('FIRST', 'LAST'))
p.add_argument('--horizon', type=int, default=5, help='Predict the arm command this many frames ahead')
p.add_argument('--gripper-horizon', type=int, default=1, help='Frames ahead for the gripper command')
p.add_argument('--state-noise', type=float, default=.03,
               help='Std of Gaussian noise on the normalized joint state while training (against copying the state)')
p.add_argument('--epochs', type=int, default=40)
p.add_argument('--batch-size', type=int, default=256)
p.add_argument('--encode-batch', type=int, default=12)
p.add_argument('--lr', type=float, default=1e-3)
p.add_argument('--sigma', type=float, default=1.5, help='Gaussian width of the soft bin targets, in bins')
p.add_argument('--seed', type=int, default=42)
p.add_argument('--device', default='cuda' if torch.cuda.is_available() else 'cpu')
args = p.parse_args()
if args.output is None:
    if args.roots[-1].suffix != '.pt':
        p.error('give --output or end the arguments with the checkpoint path')
    args.output = args.roots.pop()

episodes = sorted({e.parent for r in args.roots for e in r.glob('**/demos/seed*/episode.json')})
if not episodes:
    p.error('no demonstrations found')
meta = {e: json.loads((e/'episode.json').read_text()) for e in episodes}
for e, m in meta.items():
    if m['schema'] != SCHEMA:
        raise ValueError(f'incompatible episode {e}')
seed_of = {e: meta[e]['teacher']['seed'] for e in episodes}
lo, hi = args.eval_seeds
train_seeds = sorted({s for s in seed_of.values() if not lo <= s <= hi})
rng = np.random.default_rng(args.seed)
val_seeds = set(rng.choice(train_seeds, max(1, len(train_seeds)//10), replace=False).tolist())
split = {e: 'eval' if lo <= seed_of[e] <= hi else 'val' if seed_of[e] in val_seeds else 'train' for e in episodes}
print(f'{len(episodes)} demonstrations: ' + ', '.join(f'{k} {sum(v == k for v in split.values())}'
                                                    for k in ('train', 'val', 'eval')), flush=True)

encoder = Encoder('vla', args.device)
args.cache.mkdir(parents=True, exist_ok=True)


@torch.inference_mode()
def encode(episode):
    """Last-token hidden state of every frame (float16), cached by episode path and file size."""
    rows = [json.loads(line) for line in (episode/'frames.jsonl').read_text().splitlines()]
    key = hashlib.sha1(f'{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:{REV}'.encode()).hexdigest()[:20]
    path = args.cache/f'{key}.npy'
    if path.exists():
        return rows, np.load(path)
    instruction = meta[episode]['instruction']
    message = [{'role': 'user', 'content': [{'type': 'image'}, {'type': 'text', 'text': instruction}]}]
    prompt = encoder.processor.apply_chat_template(message, add_generation_prompt=True, tokenize=False)
    out = []
    for i in range(0, len(rows), args.encode_batch):
        images = []
        for row in rows[i:i+args.encode_batch]:
            with Image.open(episode/row['image']) as im:
                images.append([im.convert('RGB')])
        batch = encoder.processor(text=[prompt]*len(images), images=images, return_tensors='pt').to(args.device)
        hidden = encoder.model(**batch.to(dtype=encoder.model.dtype), use_cache=False).last_hidden_state[:, -1]
        out.append(hidden.float().cpu().numpy().astype(np.float16))
    features = np.concatenate(out)
    np.save(path, features)
    return rows, features


data = {k: ([], [], []) for k in ('train', 'val', 'eval')}
start = time.time()
for n, episode in enumerate(episodes, 1):
    rows, hidden = encode(episode)
    states = np.array([r['state'] for r in rows], np.float32)
    commands = np.array([r['action'] for r in rows], np.float32)
    index = np.arange(len(rows))
    ahead = commands[np.minimum(index + args.horizon, len(rows) - 1)].copy()
    ahead[:, 6] = commands[np.minimum(index + args.gripper_horizon, len(rows) - 1), 6]
    x, y, ids = data[split[episode]]
    x.append(np.concatenate([normalized(states).astype(np.float32), hidden.astype(np.float32)], 1))
    y.append(normalized(ahead).astype(np.float32))
    ids.append(np.full(len(rows), n))
    if n % 50 == 0 or n == len(episodes):
        print(f'encoded {n}/{len(episodes)} episodes ({time.time()-start:.0f} s)', flush=True)
tensors = {k: (torch.tensor(np.concatenate(x)), torch.tensor(np.concatenate(y))) for k, (x, y, _) in data.items() if x}

torch.manual_seed(args.seed)
x_train, y_train = tensors['train']
constant_mask = (y_train.max(0).values - y_train.min(0).values) < 1e-6
constant_value = y_train[0].clone()
model = head(x_train.shape[1], 'vla').to(args.device)
optimizer = torch.optim.AdamW(model.parameters(), lr=args.lr, weight_decay=1e-4)
schedule = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, args.epochs)
centres = torch.arange(BINS, device=args.device, dtype=torch.float32)


def soft_targets(y):
    position = (y + 1) * (BINS - 1) / 2
    logits = -(centres - position[..., None])**2 / (2*args.sigma**2)
    return torch.softmax(logits, -1)


def evaluate(name):
    """Mean absolute error of the decoded action, in normalized units and in deg / mm."""
    x, y = tensors[name]
    with torch.no_grad():
        pred = torch.cat([model(b.to(args.device)).reshape(-1, 7, BINS).softmax(-1).cpu() for b in x.split(4096)])
    decoded = (pred * torch.arange(BINS)).sum(-1) * 2/(BINS-1) - 1       # expected bin (smooth)
    decoded[:, constant_mask] = constant_value[constant_mask]
    err = (decoded - y).abs().mean(0).numpy()
    scale = (HIGH - LOW)/2
    phys = err*scale
    return err, [*(np.degrees(phys[2:6])).round(2).tolist(), round(float(phys[6])*1000, 2)]


for epoch in range(1, args.epochs + 1):
    model.train()
    total = 0.
    for x, y in torch.utils.data.DataLoader(torch.utils.data.TensorDataset(x_train, y_train),
                                            batch_size=args.batch_size, shuffle=True):
        x, y = x.to(args.device), y.to(args.device)
        if args.state_noise:
            x = x.clone(); x[:, 2:7] += args.state_noise * torch.randn_like(x[:, 2:7])
        logits = model(x).reshape(-1, 7, BINS)[:, ~constant_mask.to(args.device)]
        loss = -(soft_targets(y[:, ~constant_mask.to(args.device)]) * logits.log_softmax(-1)).sum(-1).mean()
        optimizer.zero_grad(); loss.backward(); optimizer.step()
        total += float(loss)*len(x)
    schedule.step()
    if epoch % 5 == 0 or epoch == args.epochs:
        model.eval()
        _, val = evaluate('val')
        print(f'epoch {epoch}: train loss {total/len(x_train):.3f}, val error joint1-4 deg / gripper mm {val}', flush=True)

report = {name: evaluate(name)[1] for name in tensors}
print('final error joint1-4 deg / gripper mm:', report, flush=True)
args.output.parent.mkdir(parents=True, exist_ok=True)
torch.save(dict(schema=SCHEMA, kind='vla', weights=model.state_dict(), encoder_revision=REV,
                image_preprocessing='single-512', constant_mask=constant_mask, constant_value=constant_value,
                web_source=None, holdout=[e.name for e in episodes if split[e] != 'train'],
                project3=dict(horizon=args.horizon, gripper_horizon=args.gripper_horizon, state_noise=args.state_noise, eval_seeds=args.eval_seeds, sigma=args.sigma,
                              episodes={k: sum(v == k for v in split.values()) for k in ('train', 'val', 'eval')},
                              error_deg_mm=report, roots=[str(r) for r in args.roots])), args.output)
print('saved', args.output, flush=True)
