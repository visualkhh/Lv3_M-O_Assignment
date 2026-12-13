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

D435 colour: more saturated, sharpened (fine carpet grain), sensor noise, JPEG (compressed topic). Pi camera (v12,
2026-12-10, replaces the 12-09 fit above): the robot's own pipeline (tools/pi_camera_node.py) emulated step by step -
lens falloff and colour shading (no lens shading correction), veiling glare, AE, 8-bit raw with noise, grey-pixel white
balance, tone curve, soft lens, JPEG - fitted on twin pairs of the same scenes (see PI).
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
# Pi camera (v12, 2026-12-10): emulation of the robot's own image pipeline, tools/pi_camera_node.py. That node has no
# lens shading correction: the image falls off to the corners and red falls faster than green, which the grey-pixel
# white balance turns into a pink centre and grey-green corners. Values from twin pairs (tools/twin_render.py
# NNNNN_pi_raw / _pi_seg against the real Pi frames, 8 runs, 136 frames, region means and radial colour profile, see
# docs/versions/v12-plan.md); ranges cover the per-run fits (AE target .09-.13, veiling glare .03-.5).
#   lum_a, lum_b   lens falloff exp(a r2 + b r2^2), r2 = 1 at the corners (fit -1.96, .97: corners at .36)
#   rg_a, bg_a     red / blue falloff relative to green, exp(a r2) (fit -.69, -.06)
#   haze           veiling glare: this share of the mean image light added everywhere (fit .07-.2, trades off
#                  against the AE target)
#   ae_target      node AE: raw green mean, 0-1 of the 8-bit raw range (fit .107-.121; node --ae-target .16, the real
#                  frames sit below it)
#   shot, read     raw noise in 8-bit raw DN: sqrt(shot*DN + read^2), then the node keeps the top 8 bits
#   chroma         gain on the colour part of that noise (the node's colour matrix amplifies it)
#   black          black offset after the white balance (dark grey gripper, real ~20 of 255)
#   tone_c         node tone curve RPI_GAMMA ** tone_c (fit 1.47)
#   saturation     about the pixel grey after the tone curve (fit 1.17)
#   blur           Gaussian sigma (px) of the lens softness, on the light before the sensor noise (fit 1.2:
#                  item detail, Laplacian variance after a 1.2 px blur, real 7.3)
#   bloom          glow around lights and white surfaces (12-09, not refitted)
#   jpeg           node --jpeg-quality 80
PI = dict(ae_target=(.085, .135), haze=(.03, .25), lum_a=(-2.2, -1.75), lum_b=(.8, 1.1), rg_a=(-.82, -.58),
          bg_a=(-.15, .05), black=(.02, .045), tone_c=(1.35, 1.6), saturation=(1.05, 1.3), shot=(.06, .11),
          read=(.3, .7), chroma=(2.4, 3.), bloom=(.25, .6), blur=(1., 1.4), jpeg=(75, 85))
# Raspberry Pi gamma curve (rpi.contrast gamma_curve of the libcamera vc4 tuning files, linear 16-bit in -> 16-bit out).
# Not checked against the robot's own imx219.json (the Pi was off); tone_c absorbs the difference.
RPI_GAMMA = np.array([0, 0, 1024, 5040, 2048, 9338, 3072, 12356, 4096, 15312, 5120, 18051, 6144, 20790, 7168, 23193,
                      8192, 25744, 9216, 27942, 10240, 30035, 11264, 32005, 12288, 33975, 13312, 35815, 14336, 37600,
                      15360, 39168, 16384, 40642, 18432, 43379, 20480, 45749, 22528, 47753, 24576, 49621, 26624, 51253,
                      28672, 52698, 30720, 53796, 32768, 54876, 36864, 57012, 40960, 58656, 45056, 59954, 49152, 61183,
                      53248, 62355, 57344, 63419, 61440, 64476, 65535, 65535], np.float32).reshape(-1, 2)/65535.


def _u(rng, r):
    return float(rng.uniform(*r)) if len(r) == 2 else float(rng.normal(0, r[0]))


def _saturate(x, s):
    grey = x.mean(2, keepdims=True)
    return grey + (x - grey)*s


def _linear(x):
    """sRGB 0-255 -> linear 0-1."""
    a = x/255.
    return np.where(a <= .04045, a/12.92, ((a + .055)/1.055)**2.4).astype(np.float32)


def _grey_pixel_wb(x, iters=4):
    """White balance gains as tools/pi_camera_node.py (steady state): mean of the mid-bright, unclipped pixels that are
    within 25% of grey under the current gains, every 4th pixel."""
    s = x[::4, ::4]
    wb = np.ones(3, np.float32)
    for _ in range(iters):
        g = s[..., 1]
        ok = (s.max(2) < .9) & (g > .02) & (np.abs(s[..., 0]*wb[0] - g) < .25*g) & (np.abs(s[..., 2]*wb[2] - g) < .25*g)
        if ok.sum() > 100:
            m = s[ok].mean(0)
            wb = np.clip(np.array([m[1]/max(m[0], 1e-4), 1., m[1]/max(m[2], 1e-4)], np.float32), .5, 4.)
    return wb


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
        """uint8 (H, W, 3) Pi frame -> uint8 frame with the real Pi camera look (the robot's pipeline, see PI)."""
        p = self.p
        x = rgb[:, :, :3].astype(np.float32)
        x = motion_blur(x, *blur)
        bright = np.clip(x.mean(2, keepdims=True) - 225, 0, None)*8          # lights / white surfaces
        x = x + p['bloom']*cv2.GaussianBlur(bright, (0, 0), 12)[..., None]
        lin = cv2.GaussianBlur(_linear(x), (0, 0), p['blur'])                    # lens softness (before the noise)
        h, w = lin.shape[:2]
        yy, xx = np.mgrid[0:h, 0:w].astype(np.float32)
        r2 = (((xx + .5 - w/2)/(w/2))**2 + ((yy + .5 - h/2)/(h/2))**2)/2
        lum = np.exp(p['lum_a']*r2 + p['lum_b']*r2*r2)
        raw = lin*np.stack([lum*np.exp(p['rg_a']*r2), lum, lum*np.exp(p['bg_a']*r2)], 2)
        raw = raw + p['haze']*raw.mean((0, 1))
        dn = raw*(p['ae_target']*239./max(float(raw[..., 1].mean()), 1e-6))         # AE on the raw green mean
        n = rng.normal(0, 1, dn.shape).astype(np.float32)*np.array([1.41, 1., 1.41], np.float32)   # G: 2 pixels
        n = n + (n - n.mean(2, keepdims=True))*(p['chroma'] - 1)                  # colour matrix: chroma noise up
        dn = dn + n*np.sqrt(p['shot']*np.clip(dn, 0, None) + p['read']**2)
        x = np.floor(np.clip(dn, 0, 239))/239.                                      # top 8 of the 10 bits
        o = np.clip(x*_grey_pixel_wb(x) + p['black'], 0, 1)
        o[x.max(2) > .95] = 1.                                                      # node: blown highlights white
        y = np.interp(o, RPI_GAMMA[:, 0], RPI_GAMMA[:, 1]).astype(np.float32)**p['tone_c']
        y = _saturate(y, p['saturation'])*255
        return _jpeg(y, p['jpeg']).astype(np.uint8)
