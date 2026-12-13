"""Does the student's VLM input carry where the item is? Linear probe on teacher demonstrations.

For every demonstration, take the wrist frame at the very start (arm in the ready pose, joint1 not yet turned)
and regress the joint1 angle the teacher needed at the grasp (the item's bearing seen from the arm) from:
  last-token : the 960-d last-token hidden state the chunk student uses (train_chunk.py cache, JPEG 60)
  patches    : the 64 image tokens after SmolVLM2's connector, average-pooled to a 4 x 4 grid (15 360-d)
Ridge regression, 5-fold cross-validation grouped by round seed. R^2 near 0 means the feature cannot tell left
from right, whatever the training data.

  PYTHONPATH=~/waffle_mpx/.learning-deps HF_HUB_OFFLINE=1 ~/IsaacLab-course/.venv/bin/python \
      learning/feature_probe.py ~/waffle_mpx/learning_runs/p3-v6
"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
sys.path.insert(0, str(Path.home()/'waffle_mpx/src/learning'))
from policy import REV, Encoder              # noqa: E402
from train_chunk import recompress           # noqa: E402


def cache_key(episode, jpeg):
    tag = f':jpeg{jpeg}' if jpeg else ''
    return hashlib.sha1(f'{episode.resolve()}:{(episode/"frames.jsonl").stat().st_size}:{REV}{tag}'.encode()).hexdigest()[:20]


def ridge_cv(x, y, groups, alphas=(1e-2, 1e-1, 1, 10, 100, 1e3, 1e4)):
    from sklearn.linear_model import Ridge
    from sklearn.model_selection import GroupKFold
    from sklearn.preprocessing import StandardScaler
    best = None
    for a in alphas:
        pred = np.zeros_like(y)
        for tr, te in GroupKFold(5).split(x, y, groups):
            s = StandardScaler().fit(x[tr])
            pred[te] = Ridge(alpha=a).fit(s.transform(x[tr]), y[tr]).predict(s.transform(x[te]))
        r2 = 1 - ((pred - y)**2).sum()/((y - y.mean())**2).sum()
        if best is None or r2 > best[0]:
            best = (r2, a, pred)
    return best


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('roots', nargs='+', type=Path)
    p.add_argument('--cache', type=Path, default=Path.home()/'waffle_mpx/learning_runs/p3-feature-cache')
    p.add_argument('--jpeg-quality', type=int, default=60)
    args = p.parse_args()
    episodes = sorted({e.parent for r in args.roots for e in r.glob('**/demos/*/episode.json')})
    enc = Encoder('vla', 'cuda')
    last, patches, y, seeds, poses, j1_0 = [], [], [], [], [], []
    for ep in episodes:
        meta = json.loads((ep/'episode.json').read_text())
        rows = [json.loads(line) for line in (ep/'frames.jsonl').read_text().splitlines()]
        close = next((r for r in rows if r['phase'] == 'close'), None)
        cached = args.cache/f'{cache_key(ep, args.jpeg_quality)}.npy'
        if close is None or not cached.exists():
            continue
        last.append(np.load(cached)[0].astype(np.float32))
        with Image.open(ep/rows[0]['image']) as im:
            image = recompress(im.convert('RGB'), args.jpeg_quality)
        batch = enc.processor.image_processor([[image]], return_tensors='pt')
        with torch.inference_mode():
            feats = enc.model.get_image_features(
                pixel_values=batch['pixel_values'].to('cuda', enc.model.dtype),
                pixel_attention_mask=batch['pixel_attention_mask'].to('cuda'))
            feats = getattr(feats, 'pooler_output', feats)
            if isinstance(feats, (list, tuple)):
                feats = feats[0]
            tok = feats.reshape(-1, feats.shape[-1]).float()                 # 64 x 960 (8 x 8 grid)
            side = int(round(tok.shape[0]**.5))
            grid = tok.reshape(side, side, -1).permute(2, 0, 1)[None]
            pooled = torch.nn.functional.adaptive_avg_pool2d(grid, 4)[0].permute(1, 2, 0).reshape(-1)
        patches.append(pooled.cpu().numpy())
        y.append(close['state'][2]); j1_0.append(rows[0]['state'][2])
        seeds.append(meta['teacher']['seed']); poses.append(meta['teacher'].get('settled_pose', meta['teacher']['pose']))
    y, seeds, poses = np.array(y), np.array(seeds), np.array(poses)
    print(f'{len(y)} demonstrations, target joint1 at the grasp: std {y.std():.3f} rad')
    for name, x in (('last-token (student input)', np.array(last)), ('image patches 4x4', np.array(patches)),
                    ('joint1 state at frame 0 (leak)', np.array(j1_0)[:, None])):
        r2, a, pred = ridge_cv(x, y, seeds)
        line = f'{name:32s} R^2 {r2:+.2f} (alpha {a:g}), error {np.abs(pred - y).mean():.3f} rad'
        for pose in ('upright', 'lying'):
            m = poses == pose
            line += f' | {pose} R^2 {1 - ((pred[m]-y[m])**2).sum()/((y[m]-y[m].mean())**2).sum():+.2f}'
        print(line, flush=True)


if __name__ == '__main__':
    main()
