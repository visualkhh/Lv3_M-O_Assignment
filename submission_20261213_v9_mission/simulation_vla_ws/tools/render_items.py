"""Render the three items (upright and lying) from wrist-camera-like views, to compare their look with the real
D435 images (2026-12-07, user: the can's aluminium ends look white in sim; check the PET bottle and carton too).

The camera is the real D435 colour stream (fx 607.9 px at 640x480, as the v6 scene). Views: 'far' is about where
the v9 approach starts (camera 0.30 m high, 55 deg down, item 0.42 m ahead), 'near' just before the grasp. The
floor is the grey carpet texture most real runs used. Writes one contact sheet (rows: item/pose, columns: views).

  ~/isaacsim6_venv/bin/python tools/render_items.py ~/waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda out.jpg
      [--fractional-cutout] [--lighting dim|bright]
"""
import argparse
import math
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('scene', type=Path)
parser.add_argument('output', type=Path)
parser.add_argument('--fractional-cutout', action='store_true', help='RTX fractional cutout opacity (see-through PET)')
parser.add_argument('--glass', action='store_true', help='Try OmniGlass (MDL) on the PET body and nozzle')
parser.add_argument('--floor', default='floor_carpet_gray.png')
parser.add_argument('--dome', type=float, default=None, help='Dome light intensity (default: the scene value)')
parser.add_argument('--sun', type=float, default=0., help='Distant light intensity (0: off)')
parser.add_argument('--items', nargs='+', default=['can_slim', 'pet_bottle', 'paper_pack'])
parser.add_argument('--yaw', type=float, default=30., help='Item yaw for the upright views (deg)')
args = parser.parse_args()

from isaacsim import SimulationApp   # noqa: E402
app = SimulationApp({'headless': True, 'width': 640, 'height': 480})

import carb                           # noqa: E402
import numpy as np                    # noqa: E402
import omni.replicator.core as rep    # noqa: E402
import omni.usd                       # noqa: E402
from PIL import Image                 # noqa: E402
from pxr import Gf, Sdf, UsdGeom, UsdLux, UsdPhysics, UsdShade   # noqa: E402

ROOT = Path(__file__).resolve().parents[1]
ITEM_PRIM = {'can_slim': 'Item1', 'pet_bottle': 'Item2', 'paper_pack': 'Item3'}
REST = {'can_slim': .02625, 'pet_bottle': .0264*math.cos(math.pi/8), 'paper_pack': .025}
LENGTH = {'can_slim': .133, 'pet_bottle': .173, 'paper_pack': .118}
# (camera height, pitch down deg, item distance ahead of the camera along the floor)
VIEWS = {'far': (.30, 55., .42), 'mid': (.22, 52., .24), 'near': (.17, 48., .13)}   # pitch: for reference only


def main():
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f'Could not open {args.scene}')
    stage = ctx.get_stage()
    if args.fractional_cutout:
        carb.settings.get_settings().set('/rtx/raytracing/fractionalCutoutOpacity', True)
    if args.glass:
        glass = UsdShade.Material.Define(stage, '/World/RenderGlass')
        sh = UsdShade.Shader.Define(stage, '/World/RenderGlass/Shader')
        sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
        sh.SetSourceAsset('OmniGlass.mdl', 'mdl'); sh.SetSourceAssetSubIdentifier('OmniGlass', 'mdl')
        sh.CreateInput('glass_color', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.93, .97, 1.))
        sh.CreateInput('glass_ior', Sdf.ValueTypeNames.Float).Set(1.45)
        sh.CreateInput('thin_walled', Sdf.ValueTypeNames.Bool).Set(True)
        sh.CreateInput('frosting_roughness', Sdf.ValueTypeNames.Float).Set(.05)
        out = glass.CreateSurfaceOutput('mdl'); out.ConnectToSource(sh.ConnectableAPI(), 'out')
        glass.CreateDisplacementOutput('mdl').ConnectToSource(sh.ConnectableAPI(), 'out')
        glass.CreateVolumeOutput('mdl').ConnectToSource(sh.ConnectableAPI(), 'out')
        for part in ('Body', 'Nozzle'):
            prim = stage.GetPrimAtPath(f'/World/Project3/Items/Item2/{part}')
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(glass, UsdShade.Tokens.strongerThanDescendants)
        label = stage.GetPrimAtPath('/World/Project3/Items/Item2/Label')
        if label:
            UsdGeom.Imageable(label).MakeInvisible()
    # Robot out of the way (it would cast shadows / sit in view).
    robot = stage.GetPrimAtPath('/World/Robot')
    if robot:
        UsdGeom.Imageable(robot).MakeInvisible()
    # Carpet sheet over the arena floor.
    x0, y0, x1, y1, tile = -1., -1., 4., 4., .5
    sheet = UsdGeom.Mesh.Define(stage, '/World/RenderFloor')
    sheet.CreatePointsAttr([Gf.Vec3f(x0, y0, .0003), Gf.Vec3f(x1, y0, .0003), Gf.Vec3f(x1, y1, .0003), Gf.Vec3f(x0, y1, .0003)])
    sheet.CreateFaceVertexCountsAttr([4]); sheet.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    sheet.CreateNormalsAttr([Gf.Vec3f(0, 0, 1)]*4); sheet.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    UsdGeom.PrimvarsAPI(sheet).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(
        [Gf.Vec2f(x0/tile, y0/tile), Gf.Vec2f(x1/tile, y0/tile), Gf.Vec2f(x1/tile, y1/tile), Gf.Vec2f(x0/tile, y1/tile)])
    mat = UsdShade.Material.Define(stage, '/World/RenderFloorLook')
    surface = UsdShade.Shader.Define(stage, '/World/RenderFloorLook/Surface'); surface.CreateIdAttr('UsdPreviewSurface')
    surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.9)
    reader = UsdShade.Shader.Define(stage, '/World/RenderFloorLook/ST'); reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex = UsdShade.Shader.Define(stage, '/World/RenderFloorLook/Texture'); tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(ROOT/'textures'/args.floor))
    for k in ('wrapS', 'wrapT'):
        tex.CreateInput(k, Sdf.ValueTypeNames.Token).Set('repeat')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
    surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
    UsdShade.MaterialBindingAPI.Apply(sheet.GetPrim()).Bind(mat)
    dome = UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'))
    if args.dome is not None and dome:
        dome.GetIntensityAttr().Set(args.dome)
    if args.sun:
        sun = UsdLux.DistantLight.Define(stage, '/World/RenderSun')
        sun.CreateIntensityAttr(args.sun)
        UsdGeom.Xformable(sun).AddRotateXYZOp().Set(Gf.Vec3f(-40, 10, 30))

    cam = UsdGeom.Camera.Define(stage, '/World/RenderCam')
    focal = 607.9*20/640
    cam.CreateFocalLengthAttr(focal); cam.CreateHorizontalApertureAttr(20.); cam.CreateVerticalApertureAttr(focal*480/607.9)
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
    cam_op = cam.AddTransformOp()
    product = rep.create.render_product('/World/RenderCam', (640, 480))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb'); rgb.attach(product)

    ops = {}
    for n, p in ITEM_PRIM.items():
        prim = stage.GetPrimAtPath(f'/World/Project3/Items/{p}')
        # Rigid bodies keep the pose they had at the first render (physics owns their Fabric transform): this is a
        # look-only tool, so drop the physics from the items.
        for api in (UsdPhysics.RigidBodyAPI, UsdPhysics.MassAPI):
            prim.RemoveAPI(api)
        x = UsdGeom.Xformable(prim)
        x.ClearXformOpOrder()
        ops[n] = x.AddTransformOp()
        ops[n].Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(5 + len(ops), 5, 0)))

    def place_item(item, pose, centre):
        m = Gf.Matrix4d()
        if pose == 'upright':
            m.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), args.yaw))
            m.SetTranslateOnly(Gf.Vec3d(centre[0], centre[1], 0.))
        else:
            # Lying across the view at 60 deg yaw, bottom to the left; centre of the axis at `centre`.
            yaw = 60.
            r = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), 90.))
            r *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), yaw))
            L = LENGTH[item]
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            r.SetTranslateOnly(Gf.Vec3d(centre[0] - L/2*c, centre[1] - L/2*s, REST[item]))
            m = r
        ops[item].Set(m)

    def place_camera(height, ahead, target):
        """Camera `ahead` m behind the item along +X, `height` m up, looking at the item's middle."""
        pos = np.array([target[0] - ahead, target[1], height])
        f = np.array([target[0], target[1], .05]) - pos
        f /= np.linalg.norm(f)
        right = np.cross(f, [0., 0., 1.]); right /= np.linalg.norm(right)
        up = np.cross(right, f)
        cam_op.Set(Gf.Matrix4d(*right, 0., *up, 0., *(-f), 0., *pos, 1.))

    tiles = []
    for item in args.items:
        for pose in ('upright', 'lying'):
            row = []
            for name, (h, pitch, ahead) in VIEWS.items():
                for n in ITEM_PRIM:
                    ops[n].Set(Gf.Matrix4d().SetTranslate(Gf.Vec3d(5 + list(ITEM_PRIM).index(n), 5, 0)))
                target = (1.0, 1.0)
                place_item(item, pose, target)
                place_camera(h, ahead, target)
                for _ in range(3):
                    rep.orchestrator.step(rt_subframes=8)
                img = np.asarray(rgb.get_data())[:, :, :3]
                row.append(Image.fromarray(img))
                print(item, pose, name, img.shape, float(img.mean()), flush=True)
            tiles.append(row)
    W, H = 320, 240
    sheet_img = Image.new('RGB', (W*len(VIEWS), H*len(tiles)))
    for i, row in enumerate(tiles):
        for j, im in enumerate(row):
            sheet_img.paste(im.resize((W, H)), (j*W, i*H))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    sheet_img.save(args.output, quality=90)
    print('saved', args.output, flush=True)


try:
    main()
finally:
    app.close()
