#!/usr/bin/env python3
"""Measure the real arena look from saved wrist D435 frames, for the v10 teacher's --real-look randomization.

Sources: precise_dock looks (learning_runs/dock-*/look*.npz: depth x3, rgb, K, cam_T) and patrol views
(learning_runs/patrol-*/*/view*.npz: depth, rgb, K, T_cam). Measures
  - carpet: colour (linear RGB of floor pixels), brightness spread between images (lighting + auto exposure),
    fine texture contrast, brightness gradient across the floor in one image;
  - floor relief: residual of floor points around a local plane (upper bound: includes D435 depth error),
    temporal depth noise from the 3 dock frames, spatial correlation length;
  - items: dominant colours of the item pixels (labels from real-item-crops/labels.json), relative to the carpet
    in the same image (linear ratio), so they carry over to sim lighting.
Writes learning_runs/real-look.json and real-look-patches/*.png (top-down carpet patches, 1 mm/px).

  ~/IsaacLab-course/.venv/bin/python tools/measure_real_look.py
"""
import glob
import json
import math
import sys
import warnings
from pathlib import Path

import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'sim'), str(ROOT/'learning')]
import item_locator as L  # noqa: E402

RUNS = Path.home()/'waffle_mpx/learning_runs'
# real-item-crops ids that item_identity called "sure" but are not one clean item (checked by eye, 2026-12-08):
# tape measure 23 44 46 (never in the arena), bare carpet 29, gripper 126 133, can and PET in one box 142 143.
# Unsure crops (the tape measure read as a lying paper pack: 1, 4, 6, ...) are skipped anyway.
NOT_ITEMS = {23, 29, 44, 46, 126, 133, 142, 143}
ITEM_TOP = .175                                     # tallest item (upright PET 173 mm); the fingers are higher
ITEM_REACH = {'can_slim': .075, 'pet_bottle': .095, 'paper_pack': .075}   # half length + margin
USED_SHEET = RUNS/'real-look-items.jpg'
OUT = RUNS/'real-look.json'
PATCHES = RUNS/'real-look-patches'


def srgb_to_linear(c):
    c = np.asarray(c, float)/255.
    return np.where(c <= .04045, c/12.92, ((c + .055)/1.055)**2.4)


def looks():
    """(name, depth stack, rgb, K, cam_T column convention) for every saved real view with colour."""
    for p in sorted(glob.glob(str(RUNS/'dock-*/look*.npz'))):
        d = np.load(p, allow_pickle=True)
        if 'rgb' in d.files:
            yield p, np.asarray(d['depth']).reshape(-1, 480, 640), d['rgb'], tuple(d['K']), d['cam_T']
    for p in sorted(glob.glob(str(RUNS/'patrol-*/*/view*.npz'))):
        d = np.load(p, allow_pickle=True)
        depth = np.asarray(d['depth'], float)
        if depth.max() > 50:                   # patrol depth is mm
            depth = depth/1000.
        yield p, depth.reshape(-1, 480, 640), d['rgb'], tuple(d['K']), d['T_cam']


def floor_points(depths, K, cam_T):
    """Levelled points (step 1 on the median frame) + pixel coordinates + per-pixel temporal std (m)."""
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        depth = np.nanmedian(depths, 0) if len(depths) > 1 else depths[0]
        tstd = np.nanstd(depths, 0) if len(depths) > 1 else None
    d0 = np.nan_to_num(depth, nan=0.)
    pts = L.depth_to_points(d0, *K, cam_T, step=1, usd=False)
    v, u = np.mgrid[0:480, 0:640]
    ok = np.isfinite(d0) & (d0 > .05) & (d0 < 3.)
    pix = np.stack([u[ok], v[ok]], 1)
    raw = pts
    pts, info = L.level_floor(pts, cam_T[:3, 3])
    ts = tstd[ok] if tstd is not None else None
    return pts, pix, ts, d0[ok], raw


def relief(pts, cam_xyz, rng):
    """Floor relief inside 10 x 10 cm cells at 0.25-0.6 m range: residual std around a fitted plane (m) and the
    1/e correlation length of the residual along a 2 mm grid (m)."""
    rng_xy = np.linalg.norm(pts[:, :2] - cam_xyz[:2], axis=1)
    f = pts[(np.abs(pts[:, 2]) < .006) & (rng_xy > .25) & (rng_xy < .6)]
    stds, corr = [], []
    if len(f) < 2000:
        return stds, corr
    lo = f[:, :2].min(0)
    cells = np.floor((f[:, :2] - lo)/.10).astype(int)
    for key in {tuple(c) for c in cells[rng.choice(len(cells), min(len(cells), 4000), replace=False)]}:
        c = f[(cells == key).all(1)]
        if len(c) < 800:
            continue
        A = np.c_[c[:, :2], np.ones(len(c))]
        coef, *_ = np.linalg.lstsq(A, c[:, 2], rcond=None)
        r = c[:, 2] - A @ coef
        r = r[np.abs(r) < 4*r.std()]
        stds.append(float(r.std()))
        # residual on a 2 mm grid -> autocorrelation along x
        g = np.floor((c[:, :2] - c[:, :2].min(0))/.002).astype(int)
        grid = np.full(g.max(0) + 1, np.nan)
        res = c[:, 2] - A @ coef
        grid[g[:, 0], g[:, 1]] = res
        grid = grid - np.nanmean(grid)
        var = np.nanmean(grid**2)
        for lag in range(1, 25):
            a, b = grid[lag:], grid[:-lag]
            m = np.isfinite(a) & np.isfinite(b)
            if m.sum() < 200:
                break
            if np.mean(a[m]*b[m])/var < 1/math.e:
                corr.append(lag*.002)
                break
    return stds, corr


def carpet_patch(rgb, depth, pts, K, cam_T, rng, size=.20, res=.001):
    """Top-down carpet image (size x size m at res m/px) sampled from the colour image by projecting floor points
    (plane z = median of the raw floor points) back into it; None if the square holds anything but carpet."""
    fx, fy, cx, cy = K
    inv = np.linalg.inv(cam_T)
    cam = cam_T[:3, 3]
    if len(pts) < 500:
        return None
    plane, *_ = np.linalg.lstsq(np.c_[pts[:, :2], np.ones(len(pts))], pts[:, 2], rcond=None)   # raw floor (arm sag tilts it)
    fwd = cam_T[:3, 2][:2]/np.linalg.norm(cam_T[:3, 2][:2])        # optical axis on the floor
    side = np.array([-fwd[1], fwd[0]])
    n = int(size/res)
    for _ in range(12):
        centre = cam[:2] + fwd*rng.uniform(.42, .62) + side*rng.uniform(-.10, .10)
        a = (np.arange(n) - n/2 + .5)*res
        gx, gy = np.meshgrid(a, a)
        xy = centre + gx[..., None]*side + gy[..., None]*fwd
        z = xy @ plane[:2] + plane[2]
        world = np.concatenate([xy, z[..., None], np.ones(xy.shape[:2] + (1,))], -1)
        c = world @ inv.T
        if (c[..., 2] < .05).any():
            continue
        u, v = fx*c[..., 0]/c[..., 2] + cx, fy*c[..., 1]/c[..., 2] + cy
        if u.min() < 0 or v.min() < 0 or u.max() > 638 or v.max() > 478:
            continue
        u0, v0 = np.floor(u).astype(int), np.floor(v).astype(int)
        fu, fv = (u - u0)[..., None], (v - v0)[..., None]
        im = rgb.astype(float)
        out = (im[v0, u0]*(1 - fu)*(1 - fv) + im[v0, u0 + 1]*fu*(1 - fv) + im[v0 + 1, u0]*(1 - fu)*fv
               + im[v0 + 1, u0 + 1]*fu*fv)
        bright, sat = out.mean(-1), out.max(-1) - out.min(-1)
        measured = depth[np.clip(np.round(v).astype(int), 0, 479), np.clip(np.round(u).astype(int), 0, 639)]
        off = (measured > 0) & (np.abs(measured - c[..., 2]) > .012)     # something above the floor (holes are fine)
        k = np.ones(9)/9                                         # 9 x 9 box blur: a dark finger, not a dark tuft
        blur = np.apply_along_axis(lambda r: np.convolve(r, k, 'same'), 0, np.apply_along_axis(lambda r: np.convolve(r, k, 'same'), 1, bright))
        dark = (blur[5:-5, 5:-5] < .72*np.median(bright)).mean()
        if dark < .003 and ((bright > 200) | (bright < 25) | (sat > 60)).mean() < .01 and off.mean() < .02 and (measured > 0).mean() > .9:   # fingers leave no depth
            return out[::-1].astype(np.uint8)       # far side at the top
    return None


def check_sheet(used, cell=150, cols=10):
    """Every crop that went into the item colours, item pixels tinted magenta, for checking by eye."""
    from PIL import ImageDraw
    rows = (len(used) + cols - 1)//cols
    sheet = Image.new('RGB', (cols*cell, rows*(cell + 14)), 'white')
    draw = ImageDraw.Draw(sheet)
    for i, (cid, item, pose, rgb, px, (u0, v0, u1, v1)) in enumerate(used):
        img = rgb.copy()
        img[px[:, 1], px[:, 0]] = (.5*img[px[:, 1], px[:, 0]] + .5*np.array([255, 0, 255])).astype(np.uint8)
        side = max(u1 - u0, v1 - v0)*1.3
        cu, cv = (u0 + u1)/2, (v0 + v1)/2
        box = (int(max(cu - side/2, 0)), int(max(cv - side/2, 0)), int(min(cu + side/2, 640)), int(min(cv + side/2, 480)))
        x, y = (i % cols)*cell, (i//cols)*(cell + 14)
        sheet.paste(Image.fromarray(img).crop(box).resize((cell, cell)), (x, y))
        draw.text((x + 2, y + cell), f'#{cid} {item[:5]} {(pose or "")[:2]} n{len(px)}', fill='black')
    sheet.save(USED_SHEET, quality=85)


def kmeans(x, k, rng, iters=30):
    c = x[rng.choice(len(x), k, replace=False)]
    for _ in range(iters):
        lab = np.argmin(((x[:, None] - c[None])**2).sum(-1), 1)
        c = np.array([x[lab == i].mean(0) if (lab == i).any() else c[i] for i in range(k)])
    return c, np.bincount(lab, minlength=k)/len(x)


def main():
    rng = np.random.default_rng(0)
    PATCHES.mkdir(exist_ok=True)
    per_image, relief_std, relief_corr, temporal = [], [], [], []
    carpet_by_source = {}
    for name, depths, rgb, K, cam_T in looks():
        if np.ndim(rgb) != 3:
            continue
        pts, pix, ts, dist, raw = floor_points(depths, K, cam_T)
        flat = np.abs(pts[:, 2]) < .006
        col = rgb[pix[:, 1], pix[:, 0]].astype(float)
        bright, sat = col.mean(1), col.max(1) - col.min(1)
        carpet = flat & (bright < 200) & (bright > 25) & (sat < 60)
        if carpet.sum() < 5000:
            continue
        lin = srgb_to_linear(col[carpet])
        # brightness gradient: linear luminance vs image column / row of the carpet pixels (fraction per 100 px)
        lum = lin @ np.array([.2126, .7152, .0722])
        A = np.c_[pix[carpet] - [320, 240], np.ones(carpet.sum())]
        coef, *_ = np.linalg.lstsq(A, lum, rcond=None)
        # fine texture contrast: luminance std of 8-bit grey in 9 x 9 px windows on the carpet
        grey = rgb.astype(float).mean(2)
        mask = np.zeros((480, 640), bool); mask[pix[carpet][:, 1], pix[carpet][:, 0]] = True
        win = []
        for _ in range(60):
            v0, u0 = rng.integers(0, 471), rng.integers(0, 631)
            if mask[v0:v0 + 9, u0:u0 + 9].all():
                win.append(grey[v0:v0 + 9, u0:u0 + 9].std()/max(grey[v0:v0 + 9, u0:u0 + 9].mean(), 1))
        rec = dict(source=str(Path(name).relative_to(RUNS)), srgb=np.median(col[carpet], 0).round(1).tolist(),
                   linear=np.median(lin, 0).round(4).tolist(),
                   grad_col=float(coef[0]*100/coef[2]), grad_row=float(coef[1]*100/coef[2]),
                   texture_contrast=float(np.median(win)) if win else None)
        per_image.append(rec)
        carpet_by_source[rec['source']] = rec['linear']
        if ts is not None:
            near = flat & (dist > .25) & (dist < .6) & np.isfinite(ts)
            temporal.append(float(np.median(ts[near]))) if near.any() else None
        s, c = relief(pts, cam_T[:3, 3], rng)
        relief_std += s; relief_corr += c
        if len(per_image) % 4 == 0:
            patch = carpet_patch(rgb, np.nan_to_num(np.nanmedian(depths, 0) if len(depths) > 1 else depths[0]), raw[np.abs(pts[:, 2]) < .006], K, cam_T, rng)
            if patch is not None:
                Image.fromarray(patch).save(PATCHES/f'patch_{len(per_image):03d}.png')
        print(f'{len(per_image):3d} {rec["source"]}: srgb {rec["srgb"]} relief cells {len(s)}', flush=True)

    # items: dominant colours of the labelled real crops, relative to the carpet of the same image
    items, used = {}, []
    labels = json.loads((RUNS/'real-item-crops/labels.json').read_text())
    cache = {}
    for lab in labels:
        auto = lab.get('auto') or {}
        item = lab.get('label') or (auto.get('item') if auto.get('sure') else None)
        if not item or lab['id'] in NOT_ITEMS:
            continue
        src = lab['source']
        if src not in carpet_by_source:
            continue
        if src not in cache:
            cache[src] = np.load(RUNS/src, allow_pickle=True)
        look = cache[src]
        pts, pix, _, _, _ = floor_points(np.asarray(look['depth']).reshape(-1, 480, 640), tuple(look['K']), look['cam_T'])
        u0, v0, u1, v1 = lab['bbox']
        inside = ((pix[:, 0] >= u0) & (pix[:, 0] < u1) & (pix[:, 1] >= v0) & (pix[:, 1] < v1)
                  & (pts[:, 2] > .008) & (pts[:, 2] < ITEM_TOP))
        if inside.sum() >= 300:     # the gripper fingers (z > ~0.17 m) and a neighbour item at the box edge stay out
            centre = np.median(pts[inside, :2], 0)
            inside &= np.linalg.norm(pts[:, :2] - centre, axis=1) < ITEM_REACH[item]
        if inside.sum() < 300:
            continue
        lin = srgb_to_linear(look['rgb'][pix[inside, 1], pix[inside, 0]])
        black = lin.max(1) < .2*np.max(carpet_by_source[src])     # gripper finger in front of the item (black plastic)
        keep_px = pix[inside][~black]
        lin = lin[~black]
        if len(lin) < 300:
            continue
        used.append((lab['id'], item, (lab['auto'] or {}).get('pose'), look['rgb'], keep_px, lab['bbox']))
        rel = lin/np.asarray(carpet_by_source[src])
        cent, frac = kmeans(rel, 4, rng)
        order = np.argsort(-frac)
        items.setdefault(item, []).append(dict(source=src, pose=(lab['auto'] or {}).get('pose'),
                                               clusters=[dict(rel=cent[i].round(3).tolist(), frac=round(float(frac[i]), 3))
                                                         for i in order]))
    check_sheet(used)
    lin = np.array([r['linear'] for r in per_image])
    lum = lin @ np.array([.2126, .7152, .0722])
    summary = dict(
        images=len(per_image),
        carpet_linear_median=np.median(lin, 0).round(4).tolist(),
        carpet_linear_p05_p95=np.percentile(lin, [5, 95], 0).round(4).tolist(),
        carpet_luminance_p05_p50_p95=np.percentile(lum, [5, 50, 95]).round(4).tolist(),
        carpet_chroma_rg_bg_p05_p95=np.percentile(np.c_[lin[:, 0]/lin[:, 1], lin[:, 2]/lin[:, 1]], [5, 50, 95], 0).round(3).tolist(),
        gradient_per_100px_col_row_p05_p95=np.percentile([[r['grad_col'], r['grad_row']] for r in per_image], [5, 50, 95], 0).round(3).tolist(),
        texture_contrast_p05_p50_p95=np.percentile([r['texture_contrast'] for r in per_image if r['texture_contrast']], [5, 50, 95]).round(3).tolist(),
        relief_std_mm_p05_p50_p95=(np.percentile(relief_std, [5, 50, 95])*1000).round(2).tolist() if relief_std else None,
        relief_corr_mm_p05_p50_p95=(np.percentile(relief_corr, [5, 50, 95])*1000).round(1).tolist() if relief_corr else None,
        temporal_depth_std_mm_median=round(float(np.median(temporal))*1000, 2) if temporal else None,
    )
    OUT.write_text(json.dumps(dict(summary=summary, items=items, per_image=per_image), indent=1, ensure_ascii=False))
    print(json.dumps(summary, indent=1))
    for item, recs in items.items():
        print(item, len(recs))
    export(summary, items, per_image)


def part_of(item, c):
    """Which printed part a colour cluster (linear, relative to the carpet) belongs to, or None."""
    r, g, b = c
    m = max(c)
    if item == 'can_slim':
        if r > 2.5*g and r > 2.5*b:
            return 'can_red'
        if abs(r - g) < .2*m and abs(g - b) < .2*m:
            return 'can_silver'
    if item == 'pet_bottle':
        if r > 3*g:
            return 'pet_cap'
        if b > 1.15*r and g > 1.1*r:
            return 'pet_label'
        if abs(r - g) < .25*m and abs(g - b) < .25*m:
            return 'pet_clear'
    if item == 'paper_pack':
        if r > 1.6*b and g > .75*r and r > 1.2:
            return 'paper_yellow'
        if r > 1.6*g and r < 1.2:
            return 'paper_brown'
        if g > 1.15*r and g > 1.2*b:
            return 'paper_green'
        if min(c) > 2.5 and abs(r - b) < .2*m:
            return 'paper_white'
    return None


def export(summary, items, per_image):
    """Compact copy for sim/real_look.py (kept in the repo): carpet colour per real image, relief, item parts."""
    parts = {}
    for item, recs in items.items():
        for rec in recs:
            acc = {}
            for c in rec['clusters']:
                p = part_of(item, c['rel'])
                if p:
                    s, w = acc.get(p, (np.zeros(3), 0.))
                    acc[p] = (s + np.array(c['rel'])*c['frac'], w + c['frac'])
            for p, (s, w) in acc.items():
                if w > .08:
                    parts.setdefault(p, []).append(s/w)
    parts = {p: dict(n=len(v), p25=np.percentile(v, 25, 0).round(3).tolist(), p50=np.percentile(v, 50, 0).round(3).tolist(),
                     p75=np.percentile(v, 75, 0).round(3).tolist()) for p, v in sorted(parts.items())}
    compact = dict(
        note='tools/measure_real_look.py: real wrist D435 frames (dock + patrol, 2026-12-04..07). carpet_linear: '
             'median linear RGB of the carpet per image (lighting + auto exposure + white balance together). '
             'item_parts: item colour / carpet colour in the same image (linear), per crop, quartiles.',
        carpet_linear=[r['linear'] for r in per_image],
        relief_std_mm=summary['relief_std_mm_p05_p50_p95'], relief_corr_mm=summary['relief_corr_mm_p05_p50_p95'],
        depth_noise_mm=summary['temporal_depth_std_mm_median'], texture_contrast=summary['texture_contrast_p05_p50_p95'],
        gradient_per_100px=summary['gradient_per_100px_col_row_p05_p95'], item_parts=parts)
    (ROOT/'textures/real_look.json').write_text(json.dumps(compact, indent=1))


if __name__ == '__main__':
    main()
