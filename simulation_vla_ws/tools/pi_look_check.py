"""Pi camera look against the real Pi frames, on twin pairs (v12 plan step 2, 2026-12-10).

Twin folders come from tools/twin_render.py (NNNNN_pi_raw.jpg, NNNNN_pi_seg.png, NNNNN_pi.jpg next to the real run's
v11/NNNNN_pi.jpg). Statistics, real against sim:
  region means (8-bit RGB) of carpet, wall, item and robot (twin regions, eroded 5 px)
  radial profile over carpet + wall: mean level, R/G, B/G in 5 rings from the centre to the corners
  noise (median-3 residual std on the wall), chroma noise, item detail (Laplacian variance after a 1.2 px blur)

  python3 tools/pi_look_check.py TWIN_DIR [TWIN_DIR ...]                  twin _pi.jpg as written (camera look)
  python3 tools/pi_look_check.py TWIN_DIR ... --redo [--wall-scale .27]    Look.pi drawn again on _pi_raw.jpg
                                                                          (wall pixels dimmed in linear light first)
  python3 tools/pi_look_check.py TWIN_DIR ... --fit                        fit the Look.pi pipeline on the region
                                                                          means and radial profile (noise-free)
"""
import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from PIL import Image

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'sim'))
import camera_look as CL  # noqa: E402

H, W = 300, 400
yy, xx = np.mgrid[0:H, 0:W]
RAD = np.sqrt((((xx + .5 - W/2)/(W/2))**2 + ((yy + .5 - H/2)/(H/2))**2)/2)
RINGS = [0, .3, .5, .65, .8, 1.01]
REGIONS = ((1, 'carpet'), (2, 'wall'), (3, 'item'), (4, 'robot'))
KER = np.ones((11, 11), np.uint8)


def pairs(dirs):
    """(twin dir, stem, seg, twin raw, twin with look, real) for every frame with a Pi region map."""
    for d in dirs:
        d = Path(d)
        real_dir = Path(json.loads((d/'twin.json').read_text())['run'])/'v11'
        for f in sorted(d.glob('*_pi_seg.png')):
            k = f.name[:5]
            real = real_dir/f'{k}_pi.jpg'
            if not real.exists():
                continue
            rgb = lambda p: np.asarray(Image.open(p).convert('RGB'))   # noqa: E731
            yield d, k, np.asarray(Image.open(f)), rgb(d/f'{k}_pi_raw.jpg'), rgb(d/f'{k}_pi.jpg'), rgb(real)


def q90(x):
    return CL._jpeg(x.astype(np.float32), 90).astype(np.uint8)     # ros_student and the teacher save Pi frames at q90


def wall_scaled(raw, seg, f):
    x = CL._linear(raw.astype(np.float32))
    x[seg == 2] *= f
    s = np.where(x <= .0031308, x*12.92, 1.055*np.power(np.clip(x, 0, None), 1/2.4) - .055)
    return np.clip(s*255 + .5, 0, 255).astype(np.uint8)


def measure(img, seg, acc):
    x = img.astype(np.float32)
    for cls, nm in REGIONS:
        m = cv2.erode((seg == cls).astype(np.uint8), KER) > 0
        if m.sum() > 300:
            acc.setdefault(nm, []).append(x[m].mean(0))
    flat = cv2.erode(((seg == 1) | (seg == 2)).astype(np.uint8), KER) > 0
    for b in range(len(RINGS) - 1):
        m = flat & (RAD >= RINGS[b]) & (RAD < RINGS[b + 1])
        if m.sum() > 300:
            v = x[m].mean(0)
            acc.setdefault(f'ring{b}', []).append(np.array([v.mean(), v[0]/v[1], v[2]/v[1]]))
    g = x.mean(2)
    wall = cv2.erode((seg == 2).astype(np.uint8), KER) > 0
    if wall.sum() > 500:
        r = g - cv2.medianBlur(np.clip(g, 0, 255).astype(np.uint8), 3).astype(np.float32)
        acc.setdefault('noise', []).append(float(r[wall].std()))
        ch = x - x.mean(2, keepdims=True)
        acc.setdefault('chroma', []).append(float((ch - cv2.GaussianBlur(ch, (0, 0), 2))[wall].std()))
    item = cv2.erode((seg == 3).astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
    if item.sum() > 500:
        lap = cv2.Laplacian(cv2.GaussianBlur(g, (0, 0), 1.2), cv2.CV_32F)
        acc.setdefault('detail', []).append(float(lap[item].var()))


def report(acc, label):
    def avg(k):
        v = np.array(acc.get(k, [[np.nan]*3]))
        return v.mean(0)
    med = lambda k: float(np.median(acc[k])) if acc.get(k) else float('nan')   # noqa: E731
    print(f'{label}:')
    print('  regions  ' + '  '.join(f'{n} {np.round(avg(n)).astype(int).tolist() if acc.get(n) else "-"}'
                                    for _, n in REGIONS))
    print('  rings    level ' + ' '.join(f'{avg(f"ring{b}")[0]:5.1f}' for b in range(len(RINGS) - 1))
          + ' | R/G ' + ' '.join(f'{avg(f"ring{b}")[1]:.2f}' for b in range(len(RINGS) - 1))
          + ' | B/G ' + ' '.join(f'{avg(f"ring{b}")[2]:.2f}' for b in range(len(RINGS) - 1)))
    print(f'  noise {med("noise"):.2f}  chroma {med("chroma"):.2f}  item detail {med("detail"):.1f}', flush=True)


# ---- fit (noise-free pipeline on 100x75, as Look.pi without noise, blur and JPEG) ----------------------------------
FIT = ['ae_target', 'tone_c', 'saturation', 'haze', 'lum_a', 'lum_b', 'rg_a', 'bg_a', 'black', 'wall']
FIT_LO = np.array([.01, .4, .3, 0., -3., -3., -2., -2., 0., .05])
FIT_HI = np.array([.8, 2.5, 3., .5, 1., 3., 2., 2., .1, 2.])
FIT_P0 = np.array([.12, 1.5, 1.15, .1, -2., 1., -.7, 0., .03, .3])
FW, FH = 100, 75
FR2 = cv2.resize(RAD**2, (FW, FH), interpolation=cv2.INTER_AREA)


def fit_emulate(p, Lo, Lw):
    target, c, sat, haze, la, lb, ra, ba, black, wallf = p
    lum = np.exp(la*FR2 + lb*FR2*FR2)
    raw = (Lo + Lw*wallf)*np.stack([lum*np.exp(ra*FR2), lum, lum*np.exp(ba*FR2)], 2)
    raw = raw + haze*raw.mean((0, 1))
    x = raw*(target/max(raw[..., 1].mean(), 1e-6))
    o = np.clip(x*CL._grey_pixel_wb(np.repeat(np.repeat(x, 4, 0), 4, 1).astype(np.float32)) + black, 0, 1)
    o[x.max(2) > .95] = 1.
    y = np.interp(o, CL.RPI_GAMMA[:, 0], CL.RPI_GAMMA[:, 1])**c
    return CL._saturate(y, sat)*255


def fit(dirs):
    from scipy.optimize import least_squares
    frames = []
    for d, k, seg, raw, _, real in pairs(dirs):
        lin = CL._linear(raw.astype(np.float32)).astype(np.float64)
        wall = (seg == 2)[..., None]
        fr = dict(Lo=cv2.resize(lin*~wall, (FW, FH), interpolation=cv2.INTER_AREA),
                  Lw=cv2.resize(lin*wall, (FW, FH), interpolation=cv2.INTER_AREA), masks=[], real=[])
        for cls, nm in REGIONS:
            m = cv2.erode((seg == cls).astype(np.uint8), KER)
            md = cv2.resize(m.astype(np.float64), (FW, FH), interpolation=cv2.INTER_AREA) > .99
            if m.sum() > 300 and md.sum() > 3:
                fr['masks'].append((nm, md)); fr['real'].append(real[m > 0].mean(0))
        flat = cv2.erode(((seg == 1) | (seg == 2)).astype(np.uint8), KER)
        fd = cv2.resize(flat.astype(np.float64), (FW, FH), interpolation=cv2.INTER_AREA) > .99
        rd = np.sqrt(FR2)
        for b in range(len(RINGS) - 1):
            m = fd & (rd >= RINGS[b]) & (rd < RINGS[b + 1])
            mf = (flat > 0) & (RAD >= RINGS[b]) & (RAD < RINGS[b + 1])
            if m.sum() > 20 and mf.sum() > 300:
                v = real[mf].mean(0)
                fr['masks'].append((f'ring{b}', m))
                fr['real'].append(np.array([v.mean(), 100*v[0]/v[1], 100*v[2]/v[1]]))
        frames.append(fr)

    def residuals(p):
        sim, real = {}, {}
        for fr in frames:
            em = fit_emulate(p, fr['Lo'], fr['Lw'])
            for (nm, m), r in zip(fr['masks'], fr['real']):
                v = em[m].mean(0)
                if nm.startswith('ring'):
                    v = np.array([v.mean(), 100*v[0]/max(v[1], 1e-3), 100*v[2]/max(v[1], 1e-3)])
                sim.setdefault(nm, []).append(v); real.setdefault(nm, []).append(r)
        return np.concatenate([(np.mean(sim[n], 0) - np.mean(real[n], 0))*(.5 if n == 'robot' else 1.)
                               for n in sorted(sim)])

    res = least_squares(residuals, FIT_P0, bounds=(FIT_LO, FIT_HI), diff_step=1e-3, max_nfev=200)
    print(f'fit on {len(frames)} frames, rms {np.sqrt(np.mean(res.fun**2)):.2f} (8-bit; ratios x100)')
    for n, v in zip(FIT, res.x):
        print(f'  {n:10s} {v:.4f}')
    print('  (wall: factor on the twin wall light that the real frames ask for - scene, not camera)')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('twins', nargs='+')
    ap.add_argument('--redo', action='store_true', help='draw Look.pi again on the raw twin frames')
    ap.add_argument('--wall-scale', type=float, default=1., help='with --redo: dim the twin wall by this (linear)')
    ap.add_argument('--fit', action='store_true')
    ap.add_argument('--seed', type=int, default=0)
    args = ap.parse_args()
    if args.fit:
        fit(args.twins)
        return
    real, sim = {}, {}
    rng = np.random.default_rng(args.seed)
    looks = {}
    for d, k, seg, raw, twin, rl in pairs(args.twins):
        measure(rl, seg, real)
        if args.redo:
            look = looks.setdefault(d, CL.Look.draw(rng))
            src = wall_scaled(raw, seg, args.wall_scale) if args.wall_scale != 1 else raw
            twin = q90(look.pi(src, rng))
        measure(twin, seg, sim)
    report(real, 'real Pi')
    report(sim, 'twin Pi' + (f' (Look.pi again, wall x{args.wall_scale:g})' if args.redo else ' (as rendered)'))


if __name__ == '__main__':
    main()
