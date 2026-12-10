"""learning/train_v12.py without data or the VLM (CPU): pose input, Pi dropout and augmentation, VLM-variant
augmentation, head shapes and the inference wrapper with a stand-in encoder.

  env PYTHONPATH=$HOME/waffle_mpx/.learning-deps HF_HUB_OFFLINE=1 ~/IsaacLab-course/.venv/bin/python learning/test_train_v12.py
"""
from pathlib import Path
import sys
import tempfile

import numpy as np
import torch
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import train_v12 as T   # noqa: E402


def test_pose_index():
    assert T.pose_index('upright') == 0
    assert T.pose_index('lying') == 1 and T.pose_index('lying_cap_near') == 1
    assert T.pose_index(None) == T.UNKNOWN and T.pose_index('') == T.UNKNOWN


def test_input_pose():
    assert T.input_pose(dict(item='can_slim', pose='upright', settled_pose='lying'), '캔') == 1
    assert T.input_pose(dict(item='can_slim', pose='upright'), '캔') == 0
    absent = dict(item='can_slim', pose='upright', absent=dict(named_item='pet_bottle'))
    assert T.input_pose(absent, '누워 있는 페트병 집어') == 1
    assert T.input_pose(absent, '페트병 집어') == T.UNKNOWN


def test_jitter_pi_v12():
    gen = torch.Generator().manual_seed(0)
    x = torch.rand(4000, 3, T.PI_H, T.PI_W)
    y = T.jitter_pi_v12(x, gen, .15)
    assert y.shape == x.shape and float(y.min()) >= 0 and float(y.max()) <= 1
    dropped = (y.flatten(1).abs().sum(1) == 0).float().mean().item()
    assert .12 < dropped < .18, dropped
    y0 = T.jitter_pi_v12(x[:500], gen, 0.)
    assert (y0.flatten(1).abs().sum(1) > 0).all()
    # stronger than v11: the per-frame brightness spread is wider
    from train_v11 import jitter_pi
    m11 = jitter_pi(x[:2000] * 0 + .5, gen).mean((1, 2, 3))
    m12 = T.jitter_pi_v12(x[:2000] * 0 + .5, gen, 0.).mean((1, 2, 3))
    assert float(m12.std()) > float(m11.std())


def test_augment_v12():
    rng = np.random.default_rng(1)
    a = np.zeros((360, 640, 3), np.uint8); a[:, :320] = 200; a[100:200, 400:500] = (180, 30, 30)
    im = Image.fromarray(a)
    out = [T.augment_v12(im, rng) for _ in range(8)]
    assert all(o.size == im.size and o.mode == 'RGB' for o in out)
    # the mount error moves the edge between the bright and dark halves by a few % of the width
    edges = [int(np.argmax(np.asarray(o.convert('L'))[180] < 100)) for o in out]
    assert max(edges) - min(edges) > 4 and all(abs(e - 320) < 60 for e in edges), edges
    # deterministic for the same seed (the VLM cache is keyed by seed and variant)
    r1, r2 = np.random.default_rng(5), np.random.default_rng(5)
    assert np.array_equal(np.asarray(T.augment_v12(im, r1)), np.asarray(T.augment_v12(im, r2)))


def test_head_shapes_and_pose():
    torch.manual_seed(0)
    head = T.V12Head(64, 10).eval()
    n = 5
    state = torch.zeros(n, 7); vlm = torch.randn(n, 64)
    wrist = T.wrist_input(torch.randint(0, 255, (n, 4, T.EYE_H, T.EYE_W)).float())
    pi = torch.rand(n, 3, T.PI_H, T.PI_W)
    item = torch.nn.functional.one_hot(torch.tensor([0, 1, 2, 0, 1]), 3).float()
    up = torch.nn.functional.one_hot(torch.zeros(n, dtype=torch.long), 3).float()
    lying = torch.nn.functional.one_hot(torch.ones(n, dtype=torch.long), 3).float()
    with torch.no_grad():
        c1, logits, pixel = head(state, vlm, wrist, pi, item, up)
        c2, logits2, _ = head(state, vlm, wrist, pi, item, lying)
    assert c1.shape == (n, 10, 7) and logits.shape == (n, len(T.MODES)) and pixel.shape == (n, 3)
    assert not torch.allclose(c1, c2)                 # the pose reaches the action head
    assert torch.allclose(logits, logits2)            # ... not the mode classifier


class FakeEncoder:
    def __init__(self, *_):
        pass

    def __call__(self, image, task, state):
        return torch.zeros(7 + 64)


def test_policy_predict():
    torch.manual_seed(0)
    head = T.V12Head(64, 10)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'v12.pt'
        torch.save(dict(kind=T.KIND, encoder_revision=T.REV, modes=T.MODES, vlm_width=64, chunk=10,
                        weights=head.state_dict(), jpeg_quality=60), path)
        real = T.Encoder
        T.Encoder = FakeEncoder
        try:
            policy = T.V12Policy(path, 'cpu')
        finally:
            T.Encoder = real
    image = Image.new('RGB', (640, 360), (90, 90, 90))
    depth = np.full((360, 640), .3, np.float32)
    out = policy.predict(image, '세워진 캔 집어', np.zeros(7), 0., depth=depth, pi=None)
    assert out.shape == (10, 7)
    assert policy.last_mode['pose_input'] == 'upright' and policy.last_mode['pi'] is False
    assert policy.last_mode['item'] in ('can_slim', 'none')
    policy.predict(image, '캔 집어', np.zeros(7), 0., depth=depth, pi=Image.new('RGB', (400, 300)), pose='lying')
    assert policy.last_mode['pose_input'] == 'lying'
    if policy.last_mode['item'] != 'none':
        assert policy.last_mode['pose'] == 'lying'
    policy.predict(image, '캔 집어', np.zeros(7), 0., depth=depth, pi=Image.new('RGB', (400, 300)))
    assert policy.last_mode['pose_input'] == 'unknown'


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name, flush=True)
