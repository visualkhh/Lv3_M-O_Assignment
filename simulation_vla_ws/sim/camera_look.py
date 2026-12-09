"""Real-camera look for rendered frames: the sim renders clean images, the real D435 colour stream and the Pi camera
do not (2026-12-09, user: "실물은 더러운데 시뮬은 깨끗하네").

Targets are medians over real frames (v9-real-*, mission-*/v9-*: 60 wrist frames; camcheck-*: Pi frames) against
the v11 teacher with --real-look --dark-gripper (tools/image_stats.py):

                    real wrist   sim wrist   real Pi   sim Pi
  saturation (HSV)      30          17          68        19
  noise (median-3 res.) 2.5         1.4         1.0       0.1
  Laplacian variance    242         119          61        54
  contrast (grey std)   45          35          53        63
  mean R, G, B      115 107 104  116 115 110  101 95 106  168 166 158

D435 colour: more saturated, sharpened (fine carpet grain), sensor noise, JPEG (compressed topic). Pi camera: dim
(auto exposure set by the ceiling lights), blue-violet cast, vignetting, bloom around the lights, soft, JPEG.
Each episode draws its own parameters (Look.draw) and keeps them for all its frames, so a demo looks like one camera.
Motion: blur along the image motion of the frame (shake_blur), as a moving real camera with ~10 ms exposure.

  look = Look.draw(rng); img = look.wrist(rgb, rng); pi = look.pi(pi_rgb, rng)
"""
import io
import math

import cv2
import numpy as np
from PIL import Image

# (low, high) uniform ranges per episode
WRIST = dict(saturation=(1.15, 1.5), contrast=(1.12, 1.4), sharpen=(.1, .45), noise=(1.8, 3.), chroma=(.3, .9),
             jpeg=(55, 85), gain=(.92, 1.08), lift=(8., 18.), green=(.91, .96), tint=(.03,))
PI = dict(exposure=(.52, .72), cast_r=(.92, 1.02), cast_g=(.92, 1.0), cast_b=(1.0, 1.1), saturation=(1.1, 1.6),
          contrast=(1.15, 1.45), haze=(2., 8.), vignette=(.25, .45), bloom=(.25, .6), blur=(.05, .35), noise=(4., 7.),
          jpeg=(60, 85))


def _u(rng, r):
    return float(rng.uniform(*r)) if len(r) == 2 else float(rng.normal(0, r[0]))


def _saturate(x, s):
    grey = x.mean(2, keepdims=True)
    return grey + (x - grey)*s


def _jpeg(x, q):
    buf = io.BytesIO()
    Image.fromarray(np.clip(x, 0, 255).astype(np.uint8)).save(buf, format='JPEG', quality=int(q))
    return np.asarray(Image.open(io.BytesIO(buf.getvalue())).convert('RGB')).astype(np.float32)


def motion_blur(x, dx, dy):
    """Blur along the image motion (dx, dy) px during the exposure."""
    n = math.hypot(dx, dy)
    if n < .7:
        return x
    k = int(math.ceil(n)) | 1
    ker = np.zeros((k, k), np.float32)
    c = k//2
    for t in np.linspace(-.5, .5, 4*k):
        ker[int(round(c + t*dy)), int(round(c + t*dx))] += 1
    return cv2.filter2D(x, -1, ker/ker.sum(), borderType=cv2.BORDER_REFLECT)


class Look:
    def __init__(self, wrist, pi):
        self.w, self.p = wrist, pi

    @classmethod
    def draw(cls, rng):
        w = {k: _u(rng, v) for k, v in WRIST.items() if k != 'tint'}
        w['tint'] = [float(rng.normal(0, WRIST['tint'][0])) for _ in range(3)]
        return cls(w, {k: _u(rng, v) for k, v in PI.items()})

    def params(self):
        return dict(wrist=self.w, pi=self.p)

    def wrist(self, rgb, rng, blur=(0., 0.)):
        """uint8 (H, W, 3) D435 colour frame -> uint8 frame with the real camera look."""
        w = self.w
        x = rgb[:, :, :3].astype(np.float32)
        x = motion_blur(x, *blur)
        x = _saturate(x, w['saturation'])
        m = x.mean()
        x = m + (x - m)*w['contrast']
        x = x*w['gain']*(1 + np.array(w['tint'], np.float32))*np.array([1, w['green'], 1], np.float32)  # real: magenta-grey carpet
        x = x + w['sharpen']*(x - cv2.GaussianBlur(x, (0, 0), 1.))
        x = w['lift'] + x*(1 - w['lift']/255)          # black level: the black gripper never reads 0 on the D435
        h, wd = x.shape[:2]
        lum = rng.normal(0, 1, (h, wd, 1)).astype(np.float32)*w['noise']*np.sqrt(np.clip(x.mean(2, keepdims=True), 8, 255)/110)
        chroma = rng.normal(0, 1, (h, wd, 3)).astype(np.float32)*w['chroma']
        x = x + lum + chroma
        return _jpeg(x, w['jpeg']).astype(np.uint8)

    def pi(self, rgb, rng, blur=(0., 0.)):
        """uint8 (H, W, 3) Pi frame -> uint8 frame with the real Pi camera look."""
        p = self.p
        x = rgb[:, :, :3].astype(np.float32)
        x = motion_blur(x, *blur)
        bright = np.clip(x.mean(2, keepdims=True) - 225, 0, None)*8          # lights / white surfaces
        x = x + p['bloom']*cv2.GaussianBlur(bright, (0, 0), 12)[..., None]
        x = x*p['exposure']*np.array([p['cast_r'], p['cast_g'], p['cast_b']], np.float32)
        x = _saturate(x, p['saturation'])
        m = x.mean()
        x = m + (x - m)*p['contrast']
        h, w = x.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        r2 = ((xx - w/2)/(w/2))**2 + ((yy - h/2)/(h/2))**2
        x = x*(1 - p['vignette']*r2/2)[..., None] + p['haze']
        x = cv2.GaussianBlur(x, (0, 0), p['blur'])
        x = x + rng.normal(0, p['noise'], x.shape).astype(np.float32)
        return _jpeg(x, p['jpeg']).astype(np.uint8)
