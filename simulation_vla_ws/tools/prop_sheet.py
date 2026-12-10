"""Contact sheet of the item models for checking their shape and print (2026-12-10, after the v12 photo textures).

Rows: can, PET bottle, carton (choco print), carton (matcha print). Columns: upright from four sides 90 deg apart, from
above, and lying. The items sit on the real-look carpet under the real-look light and materials (sim/real_look.py),
as the teacher renders them; --no-real-look keeps the scene's own materials and dome.

  ~/isaacsim6_venv/bin/python tools/prop_sheet.py ~/waffle_mpx/simulation/project3_v11/scene.usda out.jpg
      [--look-seed N] [--no-real-look] [--distance M]
"""
import argparse
import math
import sys
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('scene', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--look-seed', type=int, default=0)
parser.add_argument('--no-real-look', action='store_true')
parser.add_argument('--distance', type=float, default=.40, help='camera distance to the item centre (m)')
parser.add_argument('--size', type=int, nargs=2, default=[640, 480])
args = parser.parse_args()

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'sim')]

from isaacsim import SimulationApp   # noqa: E402
app = SimulationApp({'headless': True, 'width': args.size[0], 'height': args.size[1]})

import carb                           # noqa: E402
import numpy as np                    # noqa: E402
import omni.replicator.core as rep    # noqa: E402
import omni.usd                       # noqa: E402
from PIL import Image, ImageDraw      # noqa: E402
from pxr import Gf, UsdGeom, UsdLux, UsdPhysics   # noqa: E402
import real_look as RL                # noqa: E402

ITEM_PRIM = {'can_slim': 'Item1', 'pet_bottle': 'Item2', 'paper_pack': 'Item3'}
HEIGHT = {'can_slim': .133, 'pet_bottle': .1705, 'paper_pack': .120}            # tools/build_usd.py
REST = {'can_slim': .02625, 'pet_bottle': .0264, 'paper_pack': .024}           # axis height when lying
ROWS = [('can_slim', None), ('pet_bottle', None), ('paper_pack', 'yellow-brown'), ('paper_pack', 'green-white')]
VIEWS = [('0', 0., 20.), ('90', 90., 20.), ('180', 180., 20.), ('270', 270., 20.), ('top', 30., 70.),
         ('lying', 30., 30.)]
CENTRE = (1.0, 1.0)


def main():
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f'Could not open {args.scene}')
    stage = ctx.get_stage()
    robot = stage.GetPrimAtPath('/World/Robot')
    if robot:
        UsdGeom.Imageable(robot).MakeInvisible()
    look = None
    if not args.no_real_look:
        for key, value in RL.RENDER_SETTINGS.items():
            carb.settings.get_settings().set(key, value)
        dome = UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'))
        sun = UsdLux.DistantLight.Define(stage, '/World/RandomSun')
        sun.CreateIntensityAttr(0.)
        look = RL.RealLook(stage, dome, sun, bumps=False)

    w, h = args.size
    cam = UsdGeom.Camera.Define(stage, '/World/SheetCam')
    cam.CreateFocalLengthAttr(30.); cam.CreateHorizontalApertureAttr(20.); cam.CreateVerticalApertureAttr(20.*h/w)
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
    cam_op = cam.AddTransformOp()
    product = rep.create.render_product('/World/SheetCam', (w, h))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb'); rgb.attach(product)

    ops = {}
    for n, p in ITEM_PRIM.items():
        prim = stage.GetPrimAtPath(f'/World/Project3/Items/{p}')
        # look-only: drop the physics so the items stay where their transform puts them
        for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI):
            prim.RemoveAPI(api)
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        ops[n] = x.AddTransformOp()

    def park():
        for k, n in enumerate(ITEM_PRIM):
            ops[n].Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(5 + k, 5, 0)))

    def place(item, view):
        name, yaw, elev = view
        if name == 'lying':
            # axis along +X of the item turned by yaw, bottom end towards -X
            m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), 90.))
            m *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            L = HEIGHT[item]
            m.SetTranslateOnly(Gf.Vec3d(CENTRE[0] - L/2*c, CENTRE[1] - L/2*s, REST[item]))
            target = np.array([*CENTRE, REST[item]])
            yaw = 0.
        else:
            m = Gf.Matrix4d().SetTranslate(Gf.Vec3d(*CENTRE, 0.))
            target = np.array([*CENTRE, HEIGHT[item]/2])
        ops[item].Set(m)
        # camera on the -X side of the item turned by -yaw (seeing the item's yaw-deg side), elev deg up
        a, e = math.radians(180. + yaw), math.radians(elev)
        pos = target + args.distance*np.array([math.cos(e)*math.cos(a), math.cos(e)*math.sin(a), math.sin(e)])
        f = target - pos
        f /= np.linalg.norm(f)
        right = np.cross(f, [0., 0., 1.]); right /= np.linalg.norm(right)
        up = np.cross(right, f)
        cam_op.Set(Gf.Matrix4d(*right, 0., *up, 0., *(-f), 0., *pos, 1.))

    seeds = []
    tiles = []
    for item, carton in ROWS:
        if look is not None:
            # a look draw whose carton print is the wanted one (the print is drawn with the rest of the look)
            for k in range(200):
                seed = args.look_seed*1000 + k
                info = look.apply(np.random.default_rng([seed, 2091]), CENTRE)
                if carton is None or info['carton_colors'] == carton:
                    break
            seeds.append(seed)
        elif carton is not None:
            RL.set_carton(stage, carton)
        row = []
        for view in VIEWS:
            park()
            place(item, view)
            for _ in range(3):
                rep.orchestrator.step(rt_subframes=8)
            row.append(Image.fromarray(np.asarray(rgb.get_data())[:, :, :3]))
            print(item, carton or '', view[0], flush=True)
        tiles.append((f"{item}{' ' + carton if carton else ''}", row))

    W, H, top = 320, 240, 18
    sheet = Image.new('RGB', (W*len(VIEWS), (H + top)*len(tiles)), 'white')
    d = ImageDraw.Draw(sheet)
    for i, (label, row) in enumerate(tiles):
        y = i*(H + top)
        for j, im in enumerate(row):
            d.text((j*W + 4, y + 3), f'{label}  {VIEWS[j][0]}', fill='black')
            sheet.paste(im.resize((W, H)), (j*W, y + top))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    sheet.save(args.output, quality=90)
    print('saved', args.output, 'look seeds', seeds, flush=True)


try:
    main()
finally:
    app.close()
