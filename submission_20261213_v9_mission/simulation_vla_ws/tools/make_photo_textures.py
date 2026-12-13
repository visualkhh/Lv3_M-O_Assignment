#!/usr/bin/env python3
"""Item textures cut from the real item photos (2026-12-10, v12 scene realism), for tools/build_usd.py.

Photos: ~/waffle_mpx/item_photos/20261210/{can_slim,paper_choco,paper_matcha,pet_bottle}/ (4000x3000 phone photos,
EXIF rotation applied). They replace the drawn look-alikes of tools/make_item_textures.py (can_body.png,
pet_label.png, kept for older scenes). Each face is taken from one photo: the carton faces by a perspective warp of the four corners
picked by hand (numbers below, original pixel coordinates), the can and the PET label by a cylinder unwarp of the
front and back photos (column x -> angle asin((x - cx) / R), blended where the two photos meet).

  textures/can_photo.jpg     u = angle around the axis from +X (0..1), v = can height 0..133 mm (row 0 = top).
                             Print from 5.5 to 123 mm; the drawn bottom and the neck are modelled metal sleeves.
  textures/pet_label_photo.jpg  u = angle around the axis, v = 5..108 mm of the bottle (row 0 = top).
  textures/pet_bottom_photo.png  the clear petal bottom seen from below, x and y -26.4..26.4 mm (the octagon's corner
                             radius); alpha = how much of it hides what is behind (the ridges and the red centre).
  textures/pet_cap_photo.jpg   the top of the clear dust cover (red spout tip, OPEN arrows), x and y -11.5..11.5 mm.
  textures/paper_choco.jpg   carton atlas (8 px/mm): rows 0..959 the side wrap (164 mm round, 120 mm high, row 0 =
  textures/paper_matcha.jpg  top), starting at the middle of the +X face and going counter-clockwise seen from above
                             (+X narrow, +Y big, -X narrow, -Y big); rows 960..1231 the top (cols 0..383, 48 x 34 mm,
                             image up = +Y) and the bottom (cols 384..767).

  python3 tools/make_photo_textures.py [--photos DIR] [--preview OUT.jpg]
"""
import argparse
import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageOps

ROOT = Path(__file__).resolve().parents[1]
TEX = ROOT / 'textures'
CAN_H, CAN_R = .133, .02625
CAN_PRINT = (.0055, .123)            # printed band of the can body (z, m)
PET_R, PET_LABEL = .0264, (.005, .108)
PACK = (.048, .034, .120)            # carton X, Y, Z (m), as PACK in tools/build_usd.py
PPM = 8                              # carton atlas pixels per mm

# Carton faces seen from outside, image up = carton top. Order going right (counter-clockwise from above):
# nutrition big face -> barcode side -> chocolate/glass big face -> ingredients side. Each narrow side has the brown
# (choco) or green (matcha) slogan band along its left edge. Quads: TL, TR, BR, BL.
CARTON = {
    'choco': {
        '-Y': ('paper_choco/face_nutrition.jpg', [(1096, 916), (1820, 956), (1790, 2790), (1084, 2764)]),
        '+X': ('paper_choco/side_barcode.jpg', [(1288, 616), (1956, 692), (1848, 3064), (1104, 3016)]),
        '+Y': ('paper_choco/face_chocolate.jpg', [(1140, 760), (1890, 816), (1860, 2688), (1100, 2696)]),
        '-X': ('paper_choco/side_ingredients.jpg', [(1220, 664), (1860, 604), (2056, 2856), (1384, 2904)]),
        'top': ('paper_choco/top_long.jpg', [(1215, 2075), (2255, 2075), (2260, 2800), (1215, 2800)]),
        'bottom': ('paper_choco/bottom.jpg', [(1040, 1892), (2088, 1980), (2072, 2768), (976, 2692)]),
    },
    'matcha': {
        '-Y': ('paper_matcha/face_nutrition_blurry.jpg', [(1352, 1000), (1968, 1000), (1968, 2740), (1352, 2740)]),
        '+X': ('paper_matcha/side_barcode.jpg', [(1276, 740), (1904, 780), (1904, 2820), (1288, 2820)]),
        '+Y': ('paper_matcha/face_glass.jpg', [(1265, 760), (1990, 790), (1965, 2800), (1240, 2800)]),
        '-X': ('paper_matcha/side_ingredients.jpg', [(1272, 420), (1912, 340), (2000, 2820), (1272, 2820)]),
        'top': ('paper_matcha/top_long.jpg', [(1380, 2090), (2300, 2090), (2300, 2790), (1400, 2790)]),
        'bottom': ('paper_matcha/bottom.jpg', [(1160, 1912), (2392, 1920), (2392, 2820), (1170, 2820)]),
    },
}
# PET label photos: (file, centre angle of the photo (deg), cx, R, label top row and bottom row at the centre column,
# the same rows at the bottle outline (the label edges are ellipses: the camera is a little above the bottle middle)).
PET = [('pet_bottle/front_b.jpg', 90., 1254, 390, (1795, 1780), (3320, 3280)),
       ('pet_bottle/back_side.jpg', 270., 1395, 395, (2110, 2085), (3710, 3660))]
# Can photos as PET; rows of the printed band (5.5 and 123 mm). The camera was near the can middle: the top edge
# arches up in the middle, the bottom edge bows down.
CAN = [('can_slim/front_dented.jpg', 90., 1490, 480, (420, 700), (2790, 2770)),
       ('can_slim/back_text.jpg', 270., 1595, 455, (510, 760), (2995, 2970))]
USE = 65.                            # degrees each side of a photo's centre used (the outline itself is the wall)
# PET ends (photos taken along the axis, the bottle lying on a flat face). Bottom: centre of the petal pattern (fit to
# the six red dots, the cap seen through the valleys), pixels per mm (48.8 mm between the flat faces = 1096 px) and the
# angle (deg, image x to y) of the valley that starts the two clean petals above the carpet line. The six-fold pattern is
# rebuilt from those 120 deg; inside CENTRE_PX the photo is used as it is (the red ring there is off the petal centre).
PET_BOTTOM = ('pet_bottle/end_bottom.jpg', (1597, 2113), 22.46, 209.)
PET_BOTTOM_CENTRE_PX = (70, 100)
# Cap end: centre of the red spout tip seen through the cover and the cover top radius in pixels (11.5 mm).
PET_CAP_TOP = ('pet_bottle/end_cap.jpg', (1783, 1619), 230)


def load(path):
    return np.asarray(ImageOps.exif_transpose(Image.open(path)).convert('RGB'))


def warp(img, quad, w, h):
    m = cv2.getPerspectiveTransform(np.float32(quad), np.float32([(0, 0), (w, 0), (w, h), (0, h)]))
    return cv2.warpPerspective(img, m, (w, h), flags=cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE)


def carton(photos, faces):
    """Side wrap (face order +X, +Y, -X, -Y counter-clockwise, rolled so u = 0 is the middle of +X) + top + bottom."""
    w, d, h = (round(v*1000*PPM) for v in PACK)
    get = lambda k, fw, fh: warp(load(photos / faces[k][0]), faces[k][1], fw, fh)   # noqa: E731
    wrap = np.concatenate([get('+X', d, h), get('+Y', w, h), get('-X', d, h), get('-Y', w, h)], 1)
    wrap = np.roll(wrap, -d // 2, 1)
    out = np.zeros((h + d, wrap.shape[1], 3), np.uint8)
    out[:h] = wrap
    out[h:, :w] = get('top', w, d)
    out[h:, w:2*w] = get('bottom', w, d)
    out[h:, 2*w:] = np.median(wrap.reshape(-1, 3), 0)
    return out


def ellipse_row(edge_centre, edge_side, s):
    """Row of a horizontal circle's front edge at the column with sin(angle offset) = s."""
    return edge_side + (edge_centre - edge_side)*np.sqrt(np.clip(1 - s**2, 0, 1))


def cylinder_wrap(views, width, height, edge_deg=8.):
    """views: [(img, centre_deg, cx, R, (top_c, top_s), (bot_c, bot_s))] -> width x height wrap (u = angle / 360,
    row 0 = top edge), photos blended with cos^4 weights of the angle to their centre. Each photo is used up to USE
    degrees off its centre (further out the outline, its lamp reflections and the background come in); columns no
    photo sees get, row by row, a linear blend of the mean colours of the last edge_deg seen on each side."""
    acc = np.zeros((height, width, 3)); wsum = np.zeros((1, width, 1))
    ang = (np.arange(width) + .5)/width*2*math.pi
    v = (np.arange(height) + .5)/height
    lim = math.radians(USE)
    for img, centre, cx, R, top, bot in views:
        delta = (ang - math.radians(centre) + math.pi) % (2*math.pi) - math.pi
        # seen from outside, the angle (counter-clockwise from above) grows to the right in the image
        s = np.sin(np.clip(delta, -lim, lim))
        wt = np.where(np.abs(delta) < lim, np.cos(delta)**4, 0.)
        y0, y1 = ellipse_row(*top, s), ellipse_row(*bot, s)
        mx = np.broadcast_to(cx + R*s, (height, width)).astype(np.float32)
        my = (y0[None, :] + v[:, None]*(y1 - y0)[None, :]).astype(np.float32)
        sample = cv2.remap(img, mx, my, cv2.INTER_AREA, borderMode=cv2.BORDER_REPLICATE).astype(float)
        acc += sample*wt[None, :, None]; wsum += wt[None, :, None]
    out = acc/np.maximum(wsum, 1e-9)
    seen = wsum[0, :, 0] > 0
    k = max(1, round(edge_deg/360*width))
    for g0 in np.where(seen & ~np.roll(seen, -1))[0] + 1:          # first unseen column of each gap
        n = 0
        while not seen[(g0 + n) % width]:
            n += 1
        left = out[:, [(g0 - 1 - j) % width for j in range(k)]].mean(1)
        right = out[:, [(g0 + n + j) % width for j in range(k)]].mean(1)
        for j in range(n):
            t = (j + 1)/(n + 1)
            out[:, (g0 + j) % width] = (1 - t)*left + t*right
    return np.clip(out, 0, 255).astype(np.uint8)


def dehighlight(band):
    """Lamp reflections out of the glossy can print (the renderer adds its own): reddish pixels get the saturation of
    the deep red and no more than its bright value; tall white streaks (reflections along the axis, unlike the print)
    become the median red."""
    hsv = cv2.cvtColor(band, cv2.COLOR_RGB2HSV)
    h, s, v = (hsv[..., k].astype(float) for k in range(3))
    red = ((h < 12) | (h > 165)) & (s > 60)
    deep = red & (s > 190)
    s_ref, v_hi = np.median(s[deep]), np.percentile(v[deep], 80)
    hsv[..., 1] = np.where(red, np.maximum(s, s_ref), s)
    hsv[..., 2] = np.where(red, np.minimum(v, v_hi), v)
    out = cv2.cvtColor(hsv.astype(np.uint8), cv2.COLOR_HSV2RGB)
    white = ((s < 60) & (v > 150)).astype(np.uint8)
    n, lab, st, _ = cv2.connectedComponentsWithStats(white)
    tall = [k for k in range(1, n) if st[k, cv2.CC_STAT_HEIGHT] > .2*band.shape[0]
            and st[k, cv2.CC_STAT_HEIGHT] > 3*st[k, cv2.CC_STAT_WIDTH]]
    streak = cv2.dilate(np.isin(lab, tall).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    out[streak] = np.median(out[deep], 0)
    print(f'  can: {len(tall)} reflection streaks, {streak.mean()*100:.1f} % of the print, red pixels {red.mean()*100:.0f} %')
    return out


def can_body(photos):
    w = 1024
    h = round(w*CAN_H/(2*math.pi*CAN_R))
    views = [(load(photos/name), c, cx, R, top, bot) for name, c, cx, R, top, bot in CAN]
    r0, r1 = round((1 - CAN_PRINT[1]/CAN_H)*h), round((1 - CAN_PRINT[0]/CAN_H)*h)
    band = dehighlight(cylinder_wrap(views, w, r1 - r0))
    out = np.concatenate([np.repeat(band[:1], r0, 0), band, np.repeat(band[-1:], h - r1, 0)], 0)
    return out


def pet_label(photos):
    w = 1024
    h = round(w*(PET_LABEL[1] - PET_LABEL[0])/(2*math.pi*PET_R))
    return cylinder_wrap([(load(photos/name), c, cx, R, top, bot) for name, c, cx, R, top, bot in PET], w, h)


def pet_bottom(photos, size=512):
    """RGBA of the petal bottom: two clean petals (120 deg from the valley PET_BOTTOM[3]) repeated three times, cross-faded
    over 12 deg at the seam; alpha .3 on the clear plastic, up to .9 on the ridges and the red ring."""
    name, (cx, cy), ppmm, a0 = PET_BOTTOM
    img = load(photos/name).astype(np.float32)
    half = PET_R*1000*ppmm                                   # photo px from the centre to the texture edge
    c = (np.arange(size) + .5)/size*2 - 1
    x, y = np.meshgrid(c*half, -c*half)                      # texture row 0 = +y (USD v = 1 is row 0)
    r, th = np.hypot(x, y), np.degrees(np.arctan2(-y, x)) % 360   # angle in the image (y down)
    t = (th - a0) % 120.
    fade = 12.

    def sample(deg):
        mx = (cx + r*np.cos(np.radians(deg))).astype(np.float32)
        my = (cy + r*np.sin(np.radians(deg))).astype(np.float32)
        return cv2.remap(img, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
    w = np.clip((t - (120 - fade))/fade, 0, 1)[..., None]
    out = (1 - w)*sample(a0 + t) + w*sample(a0 + t - 120)
    r0, r1 = PET_BOTTOM_CENTRE_PX
    k = np.clip((r - r0)/(r1 - r0), 0, 1)[..., None]
    out = k*out + (1 - k)*cv2.remap(img, (cx + x).astype(np.float32), (cy - y).astype(np.float32), cv2.INTER_LINEAR)
    grey = cv2.cvtColor(np.clip(out, 0, 255).astype(np.uint8), cv2.COLOR_RGB2GRAY).astype(np.float32)
    ridge = np.abs(grey - cv2.GaussianBlur(grey, (0, 0), size/60))
    redness = np.clip((out[..., 0] - out[..., 1:].max(-1))/60, 0, 1)
    alpha = np.clip(.3 + ridge/40 + .6*redness, .3, .9)
    return np.dstack([np.clip(out, 0, 255), alpha*255]).astype(np.uint8)


def pet_cap_top(photos, size=256):
    name, (cx, cy), rad = PET_CAP_TOP
    c = (np.arange(size) + .5)/size*2 - 1
    x, y = np.meshgrid(c*rad, -c*rad)
    img = load(photos/name)
    return cv2.remap(img, (cx + x).astype(np.float32), (cy - y).astype(np.float32), cv2.INTER_AREA,
                     borderMode=cv2.BORDER_REPLICATE)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--photos', type=Path, default=Path.home()/'waffle_mpx/item_photos/20261210')
    ap.add_argument('--out', type=Path, default=TEX)
    ap.add_argument('--preview', type=Path)
    args = ap.parse_args()
    made = {'can_photo.jpg': can_body(args.photos), 'pet_label_photo.jpg': pet_label(args.photos),
            'pet_bottom_photo.png': pet_bottom(args.photos), 'pet_cap_photo.jpg': pet_cap_top(args.photos)}
    for flavour, faces in CARTON.items():
        made[f'paper_{flavour}.jpg'] = carton(args.photos, faces)
    for name, img in made.items():
        Image.fromarray(img).save(args.out/name, **({} if name.endswith('.png') else {'quality': 90}))
        print(f'{args.out/name}: {img.shape[1]} x {img.shape[0]}')
    if args.preview:
        tiles = [cv2.resize(img[..., :3], (int(img.shape[1]*500/img.shape[0]), 500)) for img in made.values()]
        Image.fromarray(np.concatenate([np.pad(t, ((0, 0), (0, 8), (0, 0))) for t in tiles], 1)).save(args.preview, quality=88)


if __name__ == '__main__':
    main()
