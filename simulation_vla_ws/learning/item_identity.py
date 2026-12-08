"""Which item is it (can / PET bottle / carton) and does it stand or lie: depth size + colour (+ optional VLM).

Used by learning/precise_dock.py at the observation pose, before the grasp. The answer becomes the grasp plan
(item) and the student's instruction, so the instruction always uses the training wording.

  size    The located cluster (sim/item_locator.locate): standing height, or lying length and height, against the
          real items (tools/build_usd.py: can 52.5 x 133 mm, crushed to 50-54 mm; PET octagon 52.8 (corners) x 173 mm; carton
          50 x 37 x 118 mm, crushed to 96-106 mm). Pose comes from the cluster shape.
  colour  RGB pixels of the cluster (aligned depth = colour image grid). The real items (user, 2026-12-04): can
          always Coca-Cola red; PET red cap with a blue label, or no label (clear); carton yellow with brown
          bands, or green and white.
  VLM     learning/identify_item.py (SmolVLM2 log-likelihood), optional: on the real carton it named the item
          right but sat at p ~ 0.2 and got the pose wrong, so it only breaks ties.

Pure numpy; scores are relative likelihoods normalised over the three items.
"""
import math

import numpy as np

ITEMS = ('can_slim', 'pet_bottle', 'paper_pack')
KOREAN = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩', 'upright': '세워진', 'lying': '누워 있는'}

# Size prototypes (m): standing heights, and (length, height) lying. Tolerances cover the depth error seen on the
# real carton (+5 mm on the height, the far faces missing from the footprint).
STANDING = {'can_slim': [.133, .052], 'pet_bottle': [.173], 'paper_pack': [.118, .106, .096]}
LYING = {'can_slim': [(.133, .0525), (.06, .055)], 'pet_bottle': [(.173, .049)],
         'paper_pack': [(.118, .037), (.118, .050), (.103, .040)]}
TOL_H, TOL_L, TOL_LH = .010, .018, .008


# A cluster that fits no item this badly is a piece of one: on the real robot the gripper fingers leave a wide
# no-depth band to their left (stereo shadow of the near fingers), and an item lying in it shows only a fragment
# (dock-20261204-215453: green carton lying 32 cm ahead -> 32 x 18 mm piece, read as a can).
MIN_FIT, MIN_LYING_WIDTH = .05, .025


def size_fit(est):
    """Best raw size likelihood over all items (1 = exact prototype)."""
    return max(size_raw(est).values())


def partial(est):
    """True when the cluster looks like a fragment of an item rather than a whole one."""
    return size_fit(est) < MIN_FIT or (est['pose'] == 'lying' and est['width'] < MIN_LYING_WIDTH)


MAX_UPRIGHT_FOOTPRINT = .065   # m: carton diagonal 62 mm; real upright clusters measured 44-50 mm


def whole_item(est):
    """Stricter test for a cluster found away from where the item was expected: an item-sized whole thing.
    Rejects a wall edge (dock-20261204-203053: 134 mm tall, 74 x 31 mm) and a round stranger (-203143: 60 mm tall,
    86 mm across) that the height alone would take for a can."""
    return not partial(est) and (est['pose'] == 'lying' or est['length'] <= MAX_UPRIGHT_FOOTPRINT)


def size_scores(est):
    """Relative likelihood of each item from the cluster size."""
    return normalise(size_raw(est))


def size_raw(est):
    out = {}
    for item in ITEMS:
        if est['pose'] == 'upright':
            d = [((est['height'] - h)/TOL_H)**2 for h in STANDING[item]]
        else:
            d = [((est['length'] - L)/TOL_L)**2 + ((est['height'] - h)/TOL_LH)**2 for L, h in LYING[item]]
        out[item] = math.exp(-.5*min(d))
    return out


def hsv(rgb):
    """(N, 3) uint8 -> hue (deg), saturation, value in [0, 1]."""
    c = np.asarray(rgb, float)/255.
    mx, mn = c.max(1), c.min(1)
    d = mx - mn
    h = np.zeros(len(c))
    m = d > 1e-6
    r, g, b = c[:, 0], c[:, 1], c[:, 2]
    i = m & (mx == r); h[i] = (60*((g[i] - b[i])/d[i])) % 360
    i = m & (mx == g) & ~(mx == r); h[i] = 60*((b[i] - r[i])/d[i]) + 120
    i = m & (mx == b) & ~(mx == r) & ~(mx == g); h[i] = 60*((r[i] - g[i])/d[i]) + 240
    return h, np.where(mx > 0, d/np.maximum(mx, 1e-6), 0.), mx


def red_pixels(h, s, v):
    return (s > .35) & (v > .2) & ((h < 15) | (h > 340))


def colour_fractions(rgb):
    h, s, v = hsv(rgb)
    vivid = (s > .35) & (v > .2)
    return dict(red=float(np.mean(red_pixels(h, s, v))),
                yellow=float(np.mean(vivid & (h >= 35) & (h < 70))),
                brown=float(np.mean((s > .3) & (v <= .55) & (h >= 10) & (h < 40))),
                green=float(np.mean(vivid & (h >= 80) & (h < 170))),
                blue=float(np.mean(vivid & (h >= 190) & (h < 255))),
                white=float(np.mean((s < .15) & (v > .65))),
                grey=float(np.mean(s < .15)),
                # Pale print: the real green-white carton reads hue 71-114 at saturation .14-.31 (dock-20261204-214749,
                # -215453); a bare PET bottle on the carpet tints hue ~158 at saturation ~.09, the carpet 180-206.
                pale_green=float(np.mean((s >= .12) & (s <= .35) & (v > .25) & (h >= 65) & (h < 130))))


def colour_scores(rgb):
    """Relative likelihood of each item from the cluster's pixel colours (None: too few pixels)."""
    if rgb is None or len(rgb) < 50:
        return None, None
    f = colour_fractions(rgb)
    # Real carton print also has red letters and a blue cartoon; yellow / green dominate its faces.
    green = f['green'] + .8*f['pale_green']
    carton = 3*max(f['yellow'] + .5*f['brown'], green + .3*f['white'])
    can = 3*f['red']*(1 - min(1., 2*(f['yellow'] + green)))
    pet = 3*f['blue'] + 1.5*f['grey']*(f['red'] < .3)*(f['yellow'] + green < .1)
    return normalise({'can_slim': .05 + can, 'pet_bottle': .05 + pet, 'paper_pack': .05 + carton}), f


def normalise(d):
    total = sum(d.values()) or 1.
    return {k: v/total for k, v in d.items()}


def clipped_pet_cap(est, rgb, sample_z, image_rows, fractions):
    """Detect a red cap cut by the upper image edge above a mostly neutral upright body."""
    height = est['height']
    if (est['pose'] != 'upright' or not .120 <= height <= .162 or fractions['grey'] < .55 or fractions['red'] > .25
            or fractions['yellow'] + fractions['green'] + .8*fractions['pale_green'] + .5*fractions['brown'] > .10):
        return False
    red = red_pixels(*hsv(rgb))
    cap = red & (sample_z >= height - .022)
    return bool(red.sum() >= 18 and cap.sum() >= .9*red.sum() and (cap & (image_rows < 4)).sum() >= 6)


def decide(est, rgb=None, vlm=None, accept=.6, *, sample_z=None, image_rows=None):
    """Classify the cluster; aligned per-pixel heights and rows can reveal a cropped PET cap."""
    raw_size = size_raw(est)
    colour, fractions = colour_scores(rgb)
    clipped_cap = (sample_z is not None and image_rows is not None and fractions is not None
                   and clipped_pet_cap(est, rgb, sample_z, image_rows, fractions))
    if clipped_cap:
        # A visible cap at the image edge makes the measured height a lower bound. A clipped 144 mm PET
        # was previously scored as a 133 mm can, despite red appearing only at the top (dock-20261206-154920).
        raw_size['pet_bottle'] = 1.
    size = normalise(raw_size)
    total = {k: size[k]*(colour[k] if colour else 1.)*(vlm[k] if vlm else 1.) + 1e-12 for k in ITEMS}
    total = normalise(total)
    item = max(total, key=total.get)
    # Size and colour should agree when both are there; disagreement means a person should check.
    # A clear colour also settles a near tie in size (dock-20261204-220242: lying can, its end hidden by a finger,
    # 121 mm long -> size carton .55 / can .44, colour can .94).
    c = colour and max(colour, key=colour.get)
    agree = (colour is None or max(size, key=size.get) == c or (colour[c] >= .8 and size[c] >= .3)
             or (clipped_cap and item == 'pet_bottle'))
    broken = partial(est)
    return dict(item=item, pose=est['pose'], p=total[item], scores=total, size=size, colour=colour, vlm=vlm,
                fractions=fractions, fit=size_fit(est), partial=broken, clipped_pet_cap=clipped_cap,
                sure=bool(total[item] >= accept and agree and not broken),
                instruction=instruction(item, est['pose']))


def instruction(item, pose):
    """Training wording (sim/project3_teacher.py templates[0] style)."""
    return f'{KOREAN[pose]} {KOREAN[item]}을 집어 들어 올려'


def item_pixels(points, pixels, est, margin=.012, min_z=.010):
    """Pixels (N, 2: u, v) of the levelled points that belong to the located item."""
    xy, z = points[:, :2], points[:, 2]
    origin, axis = np.asarray(est['origin']), np.asarray(est['axis'])
    if est['pose'] == 'upright':
        r = max(est['length'], est['width'])/2 + margin
        keep = np.linalg.norm(xy - origin, axis=1) < r
    else:
        t = (xy - origin) @ axis
        n = (xy - origin) @ np.array([-axis[1], axis[0]])
        keep = (t > -margin) & (t < est['length'] + margin) & (np.abs(n) < est['width']/2 + margin)
    return pixels[keep & (z > min_z)]
