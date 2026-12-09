"""Real D435 look for the sim's aligned depth (team I/O 2026-12-09: depth 424x240 @ 30, aligned to colour 640x360).

The renderer gives a clean depth on the colour grid. The real aligned depth carries only what the depth module
measured at 424x240, re-projected onto the colour grid, so it differs in three ways that this reproduces:
  - resolution: one depth pixel covers ~2 x 2 colour pixels (fx 456 / 214), so edges come out blocky;
  - stereo shadow: background next to a near object (to its LEFT in the image) is not seen by the right imager and
    has no depth -- the wide no-depth band left of the fingers in the real frames (learning/precise_dock.py);
  - near limit: no depth closer than 10 cm (the 126 px disparity search ends at fx_depth * B / 126 = 8.5 cm at
    424 wide; the nearest real depth in camcheck-20261209-155609 is 10.1 cm and the fingers have none);
plus disparity noise (0.08 px RMS subpixel, depth error ~ z^2).

Depth intrinsics: the real /camera/depth/camera_info at 424x240 (2026-12-09: fx 214.14, 89.4 deg wide); the 50 mm
baseline is the D435 nominal.
The colour/depth imager offset (~15 mm) is ignored: shadows are computed as if the depth origin were the colour lens.

  d = realsense_aligned(clean_m, fx_colour, rng)   # H x W metres, 0 = no depth

The right imager also sees things right of the colour frame (the gripper's right finger and bracket), which shade
the frame's lower right. So render the depth RIGHT_MARGIN px wider to the right (extended_film) and pass
width = the colour width: the shadows are computed on the wide image and the colour frame is cut out of it.
"""
import math

import numpy as np

FX_DEPTH = 214.14                                  # px at 424 x 240 (real camera_info k[0])
BASELINE = .050                                    # m between the IR imagers
DISPARITY_SEARCH = 126                             # px (librealsense default, disparity shift 0)
MIN_Z = .10                                        # m (measured; fx_depth*B/126 = 0.085 is the stereo limit)
NEAREST_OCCLUDER = .045                            # m: the fingers' nearest parts (sim clean depth 4.7 cm)
SUBPIXEL = .08                                     # px RMS disparity noise
SHADOW_TOLERANCE = .5                              # px: slanted surfaces (floor) are not their own shadow


def stereo_shadow(depth, fx, baseline=BASELINE, tolerance=SHADOW_TOLERANCE):
    """Pixels the right imager cannot see. depth: H x W metres (0 = none), fx: px of this grid.

    A point at column u appears in the right image at u - fx * B / z. It is hidden when some pixel to its right lands
    at or left of it there: min over u' > u of (u' - d(u')) < u - d(u)."""
    h, w = depth.shape
    valid = depth > 0
    key = np.where(valid, np.arange(w, dtype=np.float32)[None] - fx*baseline/np.where(valid, depth, 1.), np.inf)
    right_min = np.minimum.accumulate(key[:, ::-1], axis=1)[:, ::-1]
    beyond = np.full_like(key, np.inf)
    beyond[:, :-1] = right_min[:, 1:]
    return valid & (beyond < key - tolerance)


def right_margin(fx):
    """Extra colour px to render right of the frame: the widest shadow the nearest occluder can cast."""
    return int(math.ceil(fx*BASELINE/NEAREST_OCCLUDER/8.))*8


def extended_film(width, fx, cx, aperture=20.):
    """USD film for the colour camera widened to the right by right_margin(fx) px, same pixels on the left:
    (render width, horizontal aperture, horizontal aperture offset) with the focal length unchanged."""
    wide = width + right_margin(fx)
    # USD: cx = W/2 - offset * W / A, with A = aperture * W / width (same mm per px as the colour film)
    return wide, aperture*wide/width, (wide/2 - cx)*aperture/width


def dark_near_holes(depth, rgb, near=.14, dark=50):
    """No depth on dark surfaces close to the camera: the real aligned depth has none on the black gripper fingers
    (camcheck-20261209-155609: 0 valid px on them, the sim kept 10-12 cm on 15 % of their pixels). depth (H, W) m
    on the colour grid, rgb (H, W, 3) uint8 colour frame of the same view."""
    lum = rgb[:, :, :3].astype(np.float32) @ np.array([.299, .587, .114], np.float32)
    return np.where((depth > 0) & (depth < near) & (lum < dark), 0., depth).astype(np.float32)


def realsense_aligned(depth, fx, rng=None, *, width=None, fx_depth=FX_DEPTH, min_z=MIN_Z, subpixel=SUBPIXEL):
    """Clean depth on the colour grid (metres; 0, nan, inf = none) -> what the real aligned depth would show.

    fx: colour focal length in px (camera_info k[0]). rng: numpy Generator for the noise (None = no noise).
    width: the colour width when depth was rendered wider to the right (extended_film); the result is cut to it."""
    d = np.asarray(depth, np.float32)
    d = np.where(np.isfinite(d) & (d > 0), d, 0.).astype(np.float32)
    h, w = d.shape
    step = fx/fx_depth                                         # colour px per depth px (~2.04 at 640 x 360)
    if step <= 1.:
        lo, rows, cols = d, np.arange(h), np.arange(w)
    else:
        hl, wl = max(1, round(h/step)), max(1, round(w/step))
        rows = np.minimum(((np.arange(hl) + .5)*h/hl).astype(int), h - 1)
        cols = np.minimum(((np.arange(wl) + .5)*w/wl).astype(int), w - 1)
        lo = d[rows][:, cols]                                  # one sample per depth pixel
    f_lo = fx*lo.shape[1]/w
    shadow = stereo_shadow(lo, f_lo)                           # near objects too close to measure still cast shadows
    out = np.where(shadow | (lo < min_z), 0., lo).astype(np.float32)
    if rng is not None and subpixel > 0:
        valid = out > 0
        out[valid] += (rng.standard_normal(int(valid.sum()))*subpixel*out[valid]**2/(f_lo*BASELINE)).astype(np.float32)
    if lo is d:
        return out[:, :width]
    up_r = np.minimum((np.arange(h)*lo.shape[0]/h).astype(int), lo.shape[0] - 1)
    up_c = np.minimum((np.arange(w)*lo.shape[1]/w).astype(int), lo.shape[1] - 1)
    return out[up_r][:, up_c][:, :width]
