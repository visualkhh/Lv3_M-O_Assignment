#!/usr/bin/env python3
"""Tileable floor textures for the teacher's domain randomization (sim/project3_teacher.py --randomize).

The course arena floor is not specified and the first real trials ran on office carpet, while the simulated
floor was a flat grey. These textures (carpet, concrete, wood, tile, speckled vinyl) are drawn from periodic
noise, so they repeat without seams.

  python3 tools/make_floor_textures.py        # writes textures/floor_*.png
"""
from pathlib import Path

import numpy as np
from PIL import Image

OUT = Path(__file__).resolve().parents[1]/'textures'
N = 512


def noise(rng, scale, n=N):
    """Periodic noise in [-1, 1] with features of about `scale` pixels (filtered white noise)."""
    f = np.fft.fftfreq(n)
    r = np.sqrt(f[:, None]**2 + f[None, :]**2)
    spectrum = np.fft.fft2(rng.normal(size=(n, n))) * np.exp(-(r*scale)**2)
    out = np.real(np.fft.ifft2(spectrum))
    return out/np.abs(out).max()


def rgb(base, *layers):
    img = np.ones((N, N, 3))*np.array(base, float)
    for layer, amount in layers:
        img += layer[..., None]*np.array(amount, float)
    return Image.fromarray((np.clip(img, 0, 1)*255).astype(np.uint8))


def main():
    OUT.mkdir(exist_ok=True)
    rng = np.random.default_rng(3)
    textures = {
        'carpet_gray': rgb((.42, .42, .43), (noise(rng, 1.2), .16), (noise(rng, 18), .05)),
        'carpet_dark': rgb((.24, .25, .27), (noise(rng, 1.2), .12), (noise(rng, 25), .04)),
        'carpet_blue': rgb((.27, .31, .38), (noise(rng, 1.2), (.10, .11, .13)), (noise(rng, 20), .04)),
        'concrete': rgb((.62, .61, .58), (noise(rng, 3), .05), (noise(rng, 40), .08), (noise(rng, 120), .05)),
        'vinyl_speckle': rgb((.80, .79, .76), (np.where(noise(rng, 1.5) > .55, -1., 0.), .35), (noise(rng, 60), .03)),
    }
    # Wood planks: stripes along x with grain noise and a seam every 128 px.
    y = np.arange(N)[:, None]*np.ones((1, N))
    grain = np.sin(2*np.pi*(y/9 + 3*noise(rng, 30)))*.5 + noise(rng, 2)*.3
    seams = np.where((y % 128) < 2, -1., 0.)
    textures['wood'] = rgb((.62, .46, .30), (grain, (.06, .05, .04)), (seams, .25), (noise(rng, 80), .05))
    # Square tiles of 128 px with grout lines and per-tile shade.
    x = np.arange(N)[None, :]*np.ones((N, 1))
    grout = np.where(((x % 128) < 3) | ((y % 128) < 3), -1., 0.)
    shade = rng.uniform(-1, 1, (N//128, N//128)).repeat(128, 0).repeat(128, 1)
    textures['tile'] = rgb((.74, .74, .72), (grout, .30), (shade, .04), (noise(rng, 2), .02))
    for name, image in textures.items():
        image.save(OUT/f'floor_{name}.png')
        print(OUT/f'floor_{name}.png')


if __name__ == '__main__':
    main()
