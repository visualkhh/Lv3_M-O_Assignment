#!/usr/bin/env python3
"""Renderer gains for sim/real_look.py: render the real-look randomization from a wrist-like camera and compare
with the real measurements in textures/real_look.json, the same way they were measured (linear colour, item / carpet).

  ~/isaacsim6_venv/bin/python tools/calibrate_real_look.py [--samples 40] [--write]

--write updates textures/real_look_gains.json (lamp and dome gain, per-part colour gains: real median / sim median,
multiplied into the current gains). Run it again after writing to check (two rounds settle the tone curve).
Also saves a sheet of the renders next to a real sheet: learning_runs/real-look-calibration.jpg.
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

parser = argparse.ArgumentParser()
parser.add_argument('--scene', type=Path, default=Path.home()/'waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda')
parser.add_argument('--samples', type=int, default=40)
parser.add_argument('--write', action='store_true')
parser.add_argument('--seed', type=int, default=1)
parser.add_argument('--settle', type=int, default=1, metavar='N', help='renders per sample before measuring')
args = parser.parse_args()
ROOT = Path(__file__).resolve().parents[1]

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': True, 'width': 640, 'height': 480})
import carb  # noqa: E402
for key in ('/app/asyncRendering', '/app/asyncRenderingLowLatency', '/omni/replicator/asyncRendering'):
    carb.settings.get_settings().set(key, False)       # as the teacher's --fast-render: frame current after 2 updates
print('tonemap op before:', carb.settings.get_settings().get('/rtx/post/tonemap/op'), flush=True)
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'sim'))
import real_look as RL  # noqa: E402
for key, value in RL.RENDER_SETTINGS.items():
    carb.settings.get_settings().set(key, value)
print('tonemap op now:', carb.settings.get_settings().get('/rtx/post/tonemap/op'), flush=True)
import omni.replicator.core as rep  # noqa: E402
import omni.usd  # noqa: E402
from PIL import Image  # noqa: E402
from pxr import Gf, UsdGeom, UsdLux, UsdShade  # noqa: E402

sys.path.insert(0, str(ROOT/'sim'))
import real_look as RL  # noqa: E402

ctx = omni.usd.get_context()
ctx.open_stage(str(args.scene))
for _ in range(20):
    app.update()
stage = ctx.get_stage()
dome = UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'))
look = RL.RealLook(stage, dome, None, bumps=False)
# hide the robot (not part of this measurement)
UsdGeom.Imageable(stage.GetPrimAtPath('/World/Robot')).MakeInvisible()

C = np.array([1.6, 1.2])
cam = UsdGeom.Camera.Define(stage, '/World/CalibCam')
cam.CreateFocalLengthAttr(18.998125); cam.CreateHorizontalApertureAttr(20.); cam.CreateVerticalApertureAttr(15.004689)
cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
src = next((p for p in stage.Traverse() if p.GetName() == 'sensor_color'), None)
if src is not None:          # same exposure attributes as the wrist camera
    for a in src.GetAttributes():
        if a.GetName().startswith('exposure:') and a.Get() is not None:
            cam.GetPrim().CreateAttribute(a.GetName(), a.GetTypeName()).Set(a.Get())
cam_xf = UsdGeom.Xformable(cam).AddTransformOp()

product = rep.create.render_product('/World/CalibCam', (640, 480))
rgb_a = rep.AnnotatorRegistry.get_annotator('rgb'); rgb_a.attach(product)
seg_a = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation', init_params={'colorize': False})
seg_a.attach(product)

ITEMS = {'Item1': .0263, 'Item2': .0244, 'Item3': .0185}


def place(rng):
    for k, (name, rest) in enumerate(ITEMS.items()):
        lying = rng.random() < .5
        yaw = rng.uniform(0, 360)
        pos = C + np.array([rng.uniform(-.03, .05), (k - 1)*.15 + rng.uniform(-.02, .02)])
        m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), 90. if lying else 0.))
        m *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
        if lying:   # origin at the bottom face: shift half a length back along the axis
            axis = m.TransformDir(Gf.Vec3d(0, 0, 1))
            pos = pos - .05*np.array([axis[0], axis[1]])
        m.SetTranslateOnly(Gf.Vec3d(float(pos[0]), float(pos[1]), rest if lying else 0.))
        stage.GetPrimAtPath(f'/World/Project3/Items/{name}').GetAttribute('xformOp:transform').Set(m)


def set_camera(rng):
    """Wrist-like view: 0.22-0.30 m up, 50-62 deg down, item 0.30-0.45 m ahead, small yaw."""
    h, pitch = rng.uniform(.26, .34), math.radians(rng.uniform(48, 60))
    yaw = math.radians(rng.uniform(-12, 12))
    back = h/math.tan(pitch)
    eye = np.array([C[0] - back*math.cos(yaw), C[1] - back*math.sin(yaw), h])
    # USD camera looks down -Z with +Y up: build its rotation from forward / up
    fwd = np.array([math.cos(pitch)*math.cos(yaw), math.cos(pitch)*math.sin(yaw), -math.sin(pitch)])
    right = np.cross(fwd, [0, 0, 1.]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    m = Gf.Matrix4d(*right, 0, *up, 0, *(-fwd), 0, *eye, 1)
    cam_xf.Set(m)


def material_of(path):
    prim = stage.GetPrimAtPath(path)
    if not prim:
        return None
    mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
    return mat.GetPrim().GetName() if mat else None


sys.path.insert(0, str(ROOT/'tools'))
import measure_real_look as M  # noqa: E402
ITEM_NAME = {'Item1': 'can_slim', 'Item2': 'pet_bottle', 'Item3': 'paper_pack'}
rng_k = np.random.default_rng(0)
PART_OF = {('Item1', 'CokeRed'): 'can_red', ('Item1', 'Aluminium'): 'can_silver', ('Item1', 'DomeRing'): 'can_silver',
           ('Item2', 'Cap'): 'pet_cap', ('Item2', 'Label'): 'pet_label', ('Item2', 'PetClear'): 'pet_clear'}


def main():
    rng = np.random.default_rng(args.seed)
    data = json.loads(RL.DATA.read_text())
    real_parts = data['item_parts']
    sims, rows, shots, chroma = {}, [], [], []
    for i in range(args.samples):
        info = look.apply(rng, C)
        place(rng); set_camera(rng)
        for _ in range(20):           # the first frames come empty while the renderer starts
            rep.orchestrator.step(rt_subframes=4, pause_timeline=False)
            img = np.asarray(rgb_a.get_data())
            if img.ndim == 3 and img.size:
                break
        for _ in range(args.settle - 1):
            rep.orchestrator.step(rt_subframes=4, pause_timeline=False)
            img = np.asarray(rgb_a.get_data())
        img = img[..., :3]
        seg = seg_a.get_data()
        ids, mapping = np.asarray(seg['data']), seg['info']['idToLabels']
        lin = RL.linear(img)
        carpet = np.zeros(ids.shape, bool)
        item_px = {}
        for sid, path in mapping.items():
            m = ids == int(sid)
            if '/RealLook/Carpet' in path:
                carpet |= m
            elif '/Items/' in path:
                item = path.split('/Items/')[1].split('/')[0]
                item_px[item] = item_px.get(item, np.zeros(ids.shape, bool)) | m
        part_px = sorted(item_px)
        if carpet.sum() < 1000:
            if i < 2:
                Image.fromarray(img.astype(np.uint8)).save(f'/tmp/claude-1000/s/038671613768/scratchpad/real/calib_dbg{i}.png')
                print('no carpet in view', i, 'img mean', img.mean(), 'labels', list(mapping.items())[:12],
                      'counts', {k: int((ids == int(k)).sum()) for k in list(mapping)[:12]})
            continue
        c = np.median(lin[carpet], 0)
        target = np.array(info['carpet_target_linear'])
        chroma.append(((target/target[1]), (c/c[1])))
        rows.append((info['dome_share'], float(c @ [.2126, .7152, .0722]), float(target @ [.2126, .7152, .0722])))
        # exactly as the real crops were measured (tools/measure_real_look.py): all item pixels over the carpet colour,
        # 4 k-means clusters, clusters named by part_of, frac-weighted mean per part, kept if > 8 % of the item
        for item, m in item_px.items():
            if m.sum() < 300:
                continue
            rel = lin[m]/c
            cent, frac = M.kmeans(rel, 4, rng_k)
            acc = {}
            for cc, ff in zip(cent, frac):
                part = M.part_of(ITEM_NAME[item], cc.tolist())
                if part:
                    sw, w = acc.get(part, (np.zeros(3), 0.))
                    acc[part] = (sw + cc*ff, w + ff)
            for part, (sw, w) in acc.items():
                if w > .08:
                    sims.setdefault(part, []).append(sw/w)
        if len(shots) < 12:
            shots.append(Image.fromarray(img.astype(np.uint8)).resize((320, 240)))
        print(f'{i}: carpet {c.round(3)} target {target.round(3)} parts {sorted(part_px)}', flush=True)
    rows = np.array(rows)
    # rendered / target luminance = share*k_d + (1-share)*k_l  (k = assumed gain / true gain)
    A = np.c_[rows[:, 0], 1 - rows[:, 0]]
    k, *_ = np.linalg.lstsq(A, rows[:, 1]/rows[:, 2], rcond=None)
    ratio = rows[:, 1]/rows[:, 2]
    print(f'carpet rendered/target: median {np.median(ratio):.3f} p10 {np.percentile(ratio, 10):.3f} '
          f'p90 {np.percentile(ratio, 90):.3f}; fit k_dome {k[0]:.3f} k_lamp {k[1]:.3f}')
    ch = np.array(chroma)
    for j, name in ((0, 'r/g'), (2, 'b/g')):
        slope = np.polyfit(np.log(ch[:, 0, j]), np.log(ch[:, 1, j]), 1)[0]
        print(f'carpet {name}: rendered = target^{slope:.2f} (1.00 wanted; real_look.COLOUR_EXPONENT {RL.COLOUR_EXPONENT})')
    print('rendered carpet luminance p05/p50/p95', np.percentile(rows[:, 1], [5, 50, 95]).round(4),
          'real', np.percentile(np.array(data['carpet_linear']) @ [.2126, .7152, .0722], [5, 50, 95]).round(4))
    gains = json.loads(RL.GAINS.read_text()) if RL.GAINS.exists() else {}
    new = dict(gains)
    # one factor for both (the lamp share is small, a separate lamp fit was noisy)
    kk = float(np.clip(np.median(ratio), .2, 5))**.8
    new['dome'] = gains.get('dome', 1/800)*kk
    new['lamp'] = gains.get('lamp', 1/800)*kk
    for part, v in sorted(sims.items()):
        sim = np.median(v, 0)
        real = np.array(real_parts[part]['p50'])
        corr = np.clip(real/np.maximum(sim, 1e-4), .33, 3.)**.6     # damped: 40 renders are a noisy median
        gain = np.array(gains.get(part, [1, 1, 1]))*corr
        top = .95/np.maximum(np.array(real_parts[part]['p50'])*RL.CARPET_ALBEDO, 1e-3)   # albedo cannot pass .95
        if (gain > top).any():
            print(f'  {part}: limited by albedo .95')
        new[part] = np.minimum(gain, top).round(3).tolist()
        print(f'{part:13s} n{len(v):3d} sim {sim.round(2)} real {real.round(2)} -> gain {new[part]}')
    sheet = Image.new('RGB', (320*4, 240*3))
    for j, s in enumerate(shots):
        sheet.paste(s, ((j % 4)*320, (j//4)*240))
    out = Path.home()/'waffle_mpx/learning_runs/real-look-calibration.jpg'
    sheet.save(out, quality=85)
    print('renders:', out)
    if args.write:
        RL.GAINS.write_text(json.dumps(new, indent=1))
        print('wrote', RL.GAINS)


main()
app.close()
