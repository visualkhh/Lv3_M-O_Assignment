"""Render the sim twin of a real run: same item pose, base track and arm joints, sim wrist / Pi / depth frames.

    ~/isaacsim6_venv/bin/python tools/twin_render.py ~/waffle_mpx/simulation/project3_v11/scene.usda \
        ~/waffle_mpx/real_runs/combo-161702 OUT [--every 5] [--frames 0 40 80] [--flip] [--roll 90] [--look-seed 3]

The placement comes from tools/twin_plan.py (real records -> sim arena). The scene is set up like the v11 teacher
(tools/run_v11_pipeline.sh START: --dark-gripper --real-look --v11-sensors --camera-look), without camera mount
error or shake, so that only the look differs between the real and the twin frames.

OUT gets, for every chosen trace row k:
  NNNNN.jpg, NNNNN_pi.jpg, NNNNN_depth.png    twin frames as the teacher writes them (camera look applied)
  NNNNN_raw.jpg, NNNNN_pi_raw.jpg             the renderer output before the camera look
  NNNNN_pi_seg.png                            Pi frame regions (PI_SEG: 1 carpet/floor incl. relief patches, 2 wall,
                                              3 item, 4 robot, 5 other, 0 nothing), for tools/pi_look_check.py
  pairs/NNNNN.jpg                             real wrist | twin wrist / real Pi | twin Pi
and twin.json (placement, look parameters, per-frame base pose and joints), sheet.jpg (up to 8 pairs).
Items are kinematic and the robot has no gravity, so nothing settles away from the recorded poses.
"""
import argparse
import json
import math
import sys
from pathlib import Path

parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
parser.add_argument('scene', type=Path)
parser.add_argument('run', type=Path, help='real run folder with dock/dock.jsonl and v11/trace.jsonl')
parser.add_argument('output', type=Path)
parser.add_argument('--every', type=int, default=5, help='every Nth trace row')
parser.add_argument('--frames', type=int, nargs='*', help='trace rows to render (instead of --every)')
parser.add_argument('--item-at', type=float, nargs=2, default=[1.2, 1.0], help='sim arena x y of the item centre')
parser.add_argument('--heading', type=float, default=0., help='sim base heading at the handoff (deg)')
parser.add_argument('--wall-ahead', type=float, metavar='M',
                    help='put the item M metres in front of the north arena wall (inner face), robot facing it: '
                         'the real runs had a wall close behind the item. Overrides --item-at / --heading')
parser.add_argument('--wall-x', type=float, default=1.45, help='x along the north wall for --wall-ahead')
parser.add_argument('--flip', action='store_true', help='lying item: top at the other end of the measured axis')
parser.add_argument('--roll', type=float, default=0.,
                    help='lying can/PET: extra turn about its own axis (deg; the real one is not measured, it sets which '
                         'side of the print faces the cameras; PET: multiples of 45 keep it on a face)')
parser.add_argument('--pet-label', choices=['on', 'off'], default='on')
parser.add_argument('--wall-gray', type=float, default=.82)
parser.add_argument('--look-seed', type=int, default=0, help='draw of the real look (carpet, light) and camera look')
parser.add_argument('--no-real-look', action='store_true')
parser.add_argument('--no-camera-look', action='store_true')
parser.add_argument('--show', action='store_true')
args = parser.parse_args()

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT/'tools'), str(ROOT/'sim')]
import twin_plan as T  # noqa: E402

NORTH_WALL_FACE = 1.955 - .015          # tools/arena_p3.yaml N wall centre line, 30 mm panels
if args.wall_ahead is not None:
    args.item_at, args.heading = [args.wall_x, NORTH_WALL_FACE - args.wall_ahead], 90.
PLAN = T.plan(args.run, tuple(args.item_at), math.radians(args.heading), args.flip, args.every, args.frames)
if not PLAN['frames']:
    sys.exit('no frames chosen')
if args.roll and PLAN['item'] != 'paper_pack':
    PLAN['item_record']['roll_deg'] += args.roll

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': not args.show, 'width': 640, 'height': 480})
import carb  # noqa: E402
import real_look as RL  # noqa: E402
if not args.no_real_look:
    for key, value in RL.RENDER_SETTINGS.items():
        carb.settings.get_settings().set(key, value)
for key in ('/app/asyncRendering', '/app/asyncRenderingLowLatency', '/omni/replicator/asyncRendering'):
    carb.settings.get_settings().set(key, False)   # synchronous: an image is current after the second update
import numpy as np  # noqa: E402
import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.experimental.prims import Articulation  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402

import camera_look  # noqa: E402
import depth_look  # noqa: E402
import floor_grasp as F  # noqa: E402

IMG, PI_SIZE = (640, 360), (400, 300)
PI_SEG = (('/World/RealLook/', 1), ('/CommonMap/Floor', 1), ('/CommonMap/Walls/', 2), ('/CommonMap/Posts/', 2),
          ('/World/Project3/Items/', 3), ('/World/Robot', 4))
ITEM_PRIM = {'can_slim': 'Item1', 'pet_bottle': 'Item2', 'paper_pack': 'Item3'}


def item_pose(record):
    """Same composition as sim/project3_teacher.py item_pose."""
    m = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), record['roll_deg']))
    m *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 1, 0), record['pitch_deg']))
    m *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), record['yaw_deg']))
    q = m.ExtractRotation().GetQuat()
    return [record['x_m'], record['y_m'], record['z_m']], [q.GetReal(), *q.GetImaginary()]


def dark_gripper(stage, prims):
    """As project3_teacher --dark-gripper: the real wrist bracket, gripper and fingers are black plastic."""
    look = UsdShade.Material.Define(stage, '/World/DarkGripperLook')
    surface = UsdShade.Shader.Define(stage, '/World/DarkGripperLook/Surface')
    surface.CreateIdAttr('UsdPreviewSurface')
    surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.03, .03, .03))
    surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.55)
    look.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
    link5 = next(p for p in prims if p.GetName() == 'link5' and p.IsA(UsdGeom.Xform))
    for prim in Usd.PrimRange(link5):
        if (prim.IsA(UsdGeom.Gprim) and prim.GetName() not in ('D435_body', 'box') and not prim.HasAPI(UsdPhysics.CollisionAPI)
                and UsdGeom.Imageable(prim).ComputeVisibility() != UsdGeom.Tokens.invisible):
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(look, UsdShade.Tokens.strongerThanDescendants)


def main():
    ctx = omni.usd.get_context()
    if not ctx.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f'Could not open {args.scene}')
    stage = ctx.get_stage()
    prims = list(stage.Traverse())
    robot_root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    for joint in prims:
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('joint1', 'joint2', 'joint3', 'joint4'):
            drive = UsdPhysics.DriveAPI.Apply(joint, 'angular')
            drive.CreateStiffnessAttr(1.75); drive.CreateDampingAttr(.085); drive.CreateMaxForceAttr(3.)
        if joint.IsA(UsdPhysics.PrismaticJoint) and joint.GetName() in ('gripper_left_joint', 'gripper_right_joint'):
            drive = UsdPhysics.DriveAPI.Apply(joint, 'linear')
            drive.CreateStiffnessAttr(600.); drive.CreateDampingAttr(10.); drive.CreateMaxForceAttr(6.)
    # Hold the robot where it is put: no gravity on its links and no contacts (floor contact tilted the base).
    for prim in Usd.PrimRange(robot_root):
        if prim.HasAPI(UsdPhysics.RigidBodyAPI):
            PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateDisableGravityAttr(True)
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdPhysics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
    for prim in prims:
        if prim.GetName() == 'box' and prim.GetParent().GetName() == 'link5' and not prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdGeom.Imageable(prim).MakeInvisible()       # URDF fingertip marker, not on the real robot
    dark_gripper(stage, prims)
    target = PLAN['item']
    for n, name in ITEM_PRIM.items():
        prim = stage.GetPrimAtPath(f'/World/Project3/Items/{name}')
        UsdPhysics.RigidBodyAPI(prim).CreateKinematicEnabledAttr(True)
        if n == target:
            # Kinematic bodies follow their USD transform (RigidPrim.set_world_poses did not move them).
            pos, wxyz = item_pose(PLAN['item_record'])
            xf = UsdGeom.Xformable(prim)
            xf.ClearXformOpOrder()
            xf.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*pos))
            xf.AddOrientOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Quatd(wxyz[0], Gf.Vec3d(*wxyz[1:])))
        if n != target:
            UsdGeom.Imageable(prim).MakeInvisible()
    labels = [p for p in stage.Traverse() if p.GetName() == 'Label' and f"/Items/{ITEM_PRIM['pet_bottle']}/" in str(p.GetPath())
              and p.IsA(UsdGeom.Imageable)]
    for label in labels:
        (UsdGeom.Imageable(label).MakeVisible if args.pet_label == 'on' else UsdGeom.Imageable(label).MakeInvisible)()

    sensors = {}
    for name, annotator, size in (('sensor_color', 'rgb', IMG), ('sensor_color_depth_wide', 'distance_to_image_plane', None),
                                  ('sensor_pi', 'rgb', PI_SIZE)):
        prim = next(p for p in prims if p.GetName() == name)
        cam = UsdGeom.Camera(prim)
        cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
        if size is None:
            size = (round(IMG[0]*cam.GetHorizontalApertureAttr().Get()/20.), IMG[1])
        reader = rep.AnnotatorRegistry.get_annotator(annotator)
        product = rep.create.render_product(str(prim.GetPath()), size)
        reader.attach(product)
        sensors[name] = reader
        if name == 'sensor_pi':
            sensors['pi_seg'] = rep.AnnotatorRegistry.get_annotator('instance_id_segmentation',
                                                                    init_params={'colorize': False})
            sensors['pi_seg'].attach(product)
    colour_cam = UsdGeom.Camera(next(p for p in prims if p.GetName() == 'sensor_color'))
    fx = colour_cam.GetFocalLengthAttr().Get()*IMG[0]/colour_cam.GetHorizontalApertureAttr().Get()

    r = np.random.default_rng([args.look_seed, 2091])
    look_info = {}
    wall = stage.GetPrimAtPath('/World/Project3/CommonMap/Looks/Wall/Surface')
    if wall:
        UsdShade.Shader(wall).GetInput('diffuseColor').Set(Gf.Vec3f(*(args.wall_gray,)*3))
    if not args.no_real_look:
        dome = UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light'))
        sun = UsdLux.DistantLight.Define(stage, '/World/RandomSun')
        sun.CreateIntensityAttr(0.)
        look_info['real_look'] = RL.RealLook(stage, dome, sun, bumps=True).apply(r, tuple(args.item_at))
    cam_look = None if args.no_camera_look else camera_look.Look.draw(r)
    if cam_look is not None:
        look_info['camera_look'] = cam_look.params()
    look_rng = np.random.default_rng([args.look_seed, 7])

    # project3_v11 is built with --fix-base: root_joint pins the base to the world, so the base moves with its anchor
    # (as project3_teacher set_base).
    anchor = next((UsdPhysics.FixedJoint(p) for p in prims if p.IsA(UsdPhysics.FixedJoint) and p.GetName() == 'root_joint'), None)
    if anchor is not None:
        anchor.GetBody0Rel().ClearTargets(True)
    clock = omni.timeline.get_timeline_interface()
    clock.set_target_framerate(60)
    clock.play()
    for _ in range(30):
        app.update()
    body = Articulation(str(robot_root.GetPath()))
    arm = body.get_dof_indices(['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint'])
    base_z = float(body.get_world_poses()[0].numpy()[0][2])
    print('base z', round(base_z, 4), 'item', PLAN['item_record'], flush=True)

    out = args.output
    (out/'pairs').mkdir(parents=True, exist_ok=True)
    real_dir = Path(PLAN['run'])/'v11'
    pairs = []
    for f in PLAN['frames']:
        x, y, th = f['base']
        quat = [math.cos(th/2), 0., 0., math.sin(th/2)]
        finger = F.sim_finger(f['grip'])
        q_all = body.get_dof_positions().numpy()[0].copy()
        q_all[arm] = [*f['joints'], finger, finger]
        for _ in range(3 if f is not PLAN['frames'][0] else 12):     # set, step, set again: the exact recorded pose
            if anchor is not None:
                anchor.GetLocalPos0Attr().Set(Gf.Vec3f(float(x), float(y), float(base_z)))
                anchor.GetLocalRot0Attr().Set(Gf.Quatf(*quat))
            body.set_world_poses([[x, y, base_z]], [quat])
            body.set_velocities([[0.]*3], [[0.]*3])
            body.set_dof_positions([q_all]); body.set_dof_velocities([np.zeros_like(q_all)])
            body.set_dof_position_targets([[*f['joints'], finger, finger]], dof_indices=arm)
            app.update()
        app.update()
        rgb = np.asarray(sensors['sensor_color'].get_data())[:, :, :3]
        pi = np.asarray(sensors['sensor_pi'].get_data())[:, :, :3]
        wide = np.asarray(sensors['sensor_color_depth_wide'].get_data(), np.float32)
        depth = depth_look.dark_near_holes(depth_look.realsense_aligned(wide, fx, look_rng, width=IMG[0]), rgb)
        stem = Path(f['image']).stem
        Image.fromarray(rgb).save(out/f'{stem}_raw.jpg', quality=95)
        Image.fromarray(pi).save(out/f'{stem}_pi_raw.jpg', quality=95)
        Image.fromarray(pi_regions(sensors['pi_seg'].get_data())).save(out/f'{stem}_pi_seg.png')
        frame_rng = np.random.default_rng([args.look_seed, f['row']])
        wrist_l = cam_look.wrist(rgb, frame_rng) if cam_look else rgb
        pi_l = cam_look.pi(pi, frame_rng) if cam_look else pi
        Image.fromarray(wrist_l).save(out/f'{stem}.jpg', quality=90)
        Image.fromarray(pi_l).save(out/f'{stem}_pi.jpg', quality=90)
        Image.fromarray(np.clip(np.round(depth*1000), 0, 65535).astype('<u2')).save(out/f'{stem}_depth.png')
        b, bq = body.get_world_poses()
        f['base_rendered'] = [*map(float, b.numpy()[0][:2])]
        f['twin'] = dict(image=f'{stem}.jpg', pi=f'{stem}_pi.jpg', depth=f'{stem}_depth.png')
        pair = side_by_side(real_dir, stem, wrist_l, pi_l, f)
        pair.save(out/'pairs'/f'{stem}.jpg', quality=85)
        pairs.append(pair)
        print(f"twin {stem}: base {x:.3f} {y:.3f} {math.degrees(th):.1f} deg, joints {np.round(f['joints'], 3).tolist()}", flush=True)
    PLAN.update(look=look_info, look_seed=args.look_seed, scene=str(args.scene))
    (out/'twin.json').write_text(json.dumps(PLAN, indent=1, ensure_ascii=False))
    pick = pairs[::max(1, math.ceil(len(pairs)/8))][:8]
    sheet = Image.new('RGB', (pick[0].width, pick[0].height*len(pick)), 'white')
    for k, im in enumerate(pick):
        sheet.paste(im, (0, k*im.height))
    sheet.save(out/'sheet.jpg', quality=85)
    print('wrote', out, flush=True)


def pi_regions(seg):
    """instance_id_segmentation output -> uint8 region map (PI_SEG classes, 5 for any other prim, 0 for none)."""
    ids = np.asarray(seg['data'])
    out = np.zeros(ids.shape, np.uint8)
    for key, path in seg['info'].get('idToLabels', {}).items():
        path = str(path)
        cls = 0 if path in ('BACKGROUND', 'UNLABELLED') else next((c for part, c in PI_SEG if part in path), 5)
        out[ids == int(key)] = cls
    return out


def side_by_side(real_dir, stem, wrist, pi, f):
    """real wrist | twin wrist | real Pi | twin Pi, 320 x 200 each, with a caption."""
    W, H = 320, 200
    tiles = []
    for path, im in ((real_dir/f'{stem}.jpg', None), (None, wrist), (real_dir/f'{stem}_pi.jpg', None), (None, pi)):
        src = Image.open(path).convert('RGB') if path is not None and path.exists() else (Image.fromarray(im) if im is not None else None)
        tiles.append(src.resize((W, H)) if src is not None else Image.new('RGB', (W, H), 'gray'))
    out = Image.new('RGB', (4*W, H + 18), 'white')
    for k, t in enumerate(tiles):
        out.paste(t, (k*W, 18))
    ImageDraw.Draw(out).text((4, 3), f"{stem}  t={f['time'] - PLAN['frames'][0]['time']:.1f}s  "
                             f"real wrist | twin wrist | real Pi | twin Pi   j={np.round(f['joints'], 2).tolist()}", fill='black')
    return out


try:
    main()
finally:
    app.close()
