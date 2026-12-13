#!/usr/bin/env python3
"""Tileable carpet textures from the real arena carpet (top-down patches of tools/measure_real_look.py).

Each 200 x 200 mm patch (1 mm/px) loses its lighting (divided by a 25 mm blur, mean set to 1) and its colour cast
(the real white balance varies between runs; sim/real_look.py gives the tint and brightness per trial from the
measured spread), then is made seamless by blending it with its half-shifted copy. The result is a detail map
around 1.0, written as 8-bit at 128 = 1.0 (texture albedo = scale x value/128, scale set per trial).

  ~/IsaacLab-course/.venv/bin/python tools/make_real_carpet.py     # textures/realcarpet_NN.png
"""
import glob
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
SRC = Path.home()/'waffle_mpx/learning_runs/real-look-patches'


def blur(img, r):
    """Box blur (3 passes ~ Gaussian) along both axes, wrapping (the patch is not periodic, edges barely matter)."""
    out = img.astype(float)
    k = 2*r + 1
    for _ in range(3):
        for axis in (0, 1):
            c = np.cumsum(np.concatenate([np.take(out, range(-r - 1, 0), axis), out, np.take(out, range(r), axis)], axis), axis)
            out = (np.take(c, range(k, c.shape[axis]), axis) - np.take(c, range(0, c.shape[axis] - k), axis))/k
    return out


def main():
    for old in (ROOT/'textures').glob('realcarpet_*.png'):
        old.unlink()
    kept = 0
    for path in sorted(glob.glob(str(SRC/'patch_*.png'))):
        rgb = np.asarray(Image.open(path).convert('RGB')).astype(float)
        sat = rgb.max(2) - rgb.min(2)
        if blur(sat, 1).max() > 40:            # an item edge or tape line in the square
            print('skip (colour line)', Path(path).name)
            continue
        grey = rgb.mean(2)
        detail = grey/np.maximum(blur(grey, 12), 1)
        n = detail.shape[0]
        w = np.sin(np.pi*(np.arange(n) + .5)/n)
        w = np.outer(w, w)**.5                   # 1 in the middle, 0 at the edges
        shifted = np.roll(detail, (n//2, n//2), (0, 1))
        tile = w*detail + (1 - w)*shifted
        # The oblique wrist view smears the patch along the viewing direction (vertical streaks); the carpet itself
        # has no direction, so add the transposed copy (the renderer foreshortens the texture again anyway).
        tile = tile + tile.T
        tile = 1 + (tile - tile.mean())*(detail.std()/tile.std())    # blending lowers the contrast: restore it
        out = np.clip(tile*128, 0, 255).astype(np.uint8)
        kept += 1
        name = ROOT/'textures'/f'realcarpet_{kept:02d}.png'
        Image.fromarray(np.repeat(out[..., None], 3, 2)).save(name)
        print(name, f'contrast {detail.std():.3f}')
    print(kept, 'textures')


if __name__ == '__main__':
    main()
