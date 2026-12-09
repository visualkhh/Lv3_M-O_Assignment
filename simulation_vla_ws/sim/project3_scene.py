"""Project 3: put the Waffle robot into the common map (floor items and bins) and run the ROS camera, lidar and joint graphs.
Based on sim/scene.py of waffle-mpx-lyrical; only the world and the robot start pose differ.
Copy this file into src/sim/ (next to ros_io.py) and run it the same way as scene.py."""
import argparse
import math
from pathlib import Path
import xml.etree.ElementTree as ET

parser = argparse.ArgumentParser()
parser.add_argument('urdf', type=Path)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--stereo', action='store_true', help='Render the two D435 IR viewpoints for stereo cuVSLAM')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--teacher-drives', action='store_true',
                    help='Arm, gripper and wheel drives of sim/project3_teacher.py (stiff servos, both fingers driven)')
parser.add_argument('--fix-base', action='store_true',
                    help='Pin base_footprint to the world (parked-base grasp demonstrations; the teacher teleports it)')
parser.add_argument('--no-pi-camera', action='store_true',
                    help='Do not render or publish the optional front Pi camera (the URDF keeps its link)')
# Defaults: the real wrist D435 colour camera_info at 640x360 @ 30 (team I/O, measured on the robot 2026-12-09).
# At 640x480 the real values were fx 607.94 fy 607.75 cx 327.51 cy 241.67. --color-fx 0: the course scene's 14.3 mm lens.
parser.add_argument('--color-fx', type=float, default=455.956, metavar='PX',
                    help='Wrist D435 colour focal length in pixels at --color-size (real camera_info k[0])')
parser.add_argument('--color-fy', type=float, default=455.812, metavar='PX', help='k[4] of the real camera_info')
parser.add_argument('--color-size', type=int, nargs=2, default=(640, 360), metavar=('W', 'H'),
                    help='Wrist colour (and aligned depth) stream size')
parser.add_argument('--color-cx', type=float, default=325.629, metavar='PX', help='k[2] of the real camera_info')
parser.add_argument('--color-cy', type=float, default=181.250, metavar='PX', help='k[5] of the real camera_info')
parser.add_argument('--clean-depth', action='store_true',
                    help='Publish the clean rendered aligned depth (default: the real D435 424x240 look, sim/depth_look.py)')
parser.add_argument('--finger-collision', choices=['hull', 'decomposition'], default='hull',
                    help='hull: the importer default, one convex hull per finger that touches items deep in the jaws '
                         '4-9 mm before the pad; decomposition: follows the pad (tools/finger_contact_test.py)')
parser.add_argument('--item-collision', choices=['default', 'fine'], default='default',
                    help='Convex decomposition of the damaged items: PhysX defaults fill folds and dents; fine follows them')
parser.add_argument('--steps', type=int, default=0, help='Stop after this many frames (0 runs continuously)')
parser.add_argument('--world', type=Path, required=True, help='project3_layout.usda from the Project 3 asset pack')
parser.add_argument('--start', type=float, nargs=3, default=[0.55, 0.55, 0.0], metavar=('X','Y','YAW_DEG'),
                    help='Robot start pose in the map frame (default: start zone, facing +X)')
parser.add_argument('--obstacle', choices=['none', 'bypass', 'blocking'], default='none',
                    help='Obstacle box for the Nav test: bypass (1.63, 1.08) or blocking (1.92, 1.00); none for full-process rounds')
args = parser.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({'headless': args.headless})
import omni.replicator.core as rep
import omni.kit.app
import omni.timeline
import omni.usd
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
from isaacsim.asset.importer.urdf import URDFImporter, URDFImporterConfig
from isaacsim.core.experimental.prims import Articulation
from ros_io import RosIO
import depth_look
from project3_scene_tools import set_finger_collision, set_item_collision


def fixed_transform(frame, stop=None):
    joints = {j.find('child').get('link'): j for j in ET.parse(args.urdf).findall('joint')}
    matrix = Gf.Matrix4d(1)
    while frame in joints and frame != stop:
        joint = joints[frame]
        assert joint.get('type') == 'fixed'
        origin = joint.find('origin')
        if origin is None:
            origin = ET.Element('origin')
        xyz = [float(v) for v in origin.get('xyz','0 0 0').split()]
        r,p,y = [math.degrees(float(v)) for v in origin.get('rpy','0 0 0').split()]
        transform = Gf.Matrix4d(1)
        rotation = (Gf.Rotation(Gf.Vec3d.XAxis(), r) * Gf.Rotation(Gf.Vec3d.YAxis(), p)
                    * Gf.Rotation(Gf.Vec3d.ZAxis(), y))
        transform.SetRotate(rotation)
        transform.SetTranslateOnly(Gf.Vec3d(*xyz))
        matrix *= transform
        frame = joint.find('parent').get('link')
    return matrix


def contact_material(stage, name, friction, combine):
    material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/'+name)
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(friction)
    physics.CreateDynamicFrictionAttr(friction)
    physics.CreateRestitutionAttr(0.)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return material


def bind_contacts(stage, prims, base):
    # The real casters are ball casters, but the URDF models them as boxes that drag on the floor
    # and make the wheels slip while turning. Give tires grip and make the low base contacts frictionless.
    tire = contact_material(stage, 'tire', 1., 'max')
    caster = contact_material(stage, 'caster', 0., 'min')
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    for prim in prims:
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        parent = prim.GetParent()
        if parent.GetName().startswith('wheel_'):
            material = tire
        elif str(parent.GetPath()) == base and bounds.ComputeWorldBound(prim).ComputeAlignedRange().GetMin()[2] < .01:
            material = caster
        else:
            continue
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, 'physics')


PI_SIZE = (400, 300)     # real Pi camera stream (2026-12-09)


def camera_reader(stage, base, stream, stop=None):
    frame = 'pi_camera_optical_frame' if stream == 'pi' else f'camera_{stream}_optical_frame'
    cam = UsdGeom.Camera.Define(stage, base+'/sensor_'+stream)
    # USD camera looks down -Z with +Y up. ROS optical convention is +Z forward and +Y down.
    flip = Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(),180))
    cam.AddTransformOp().Set(flip*fixed_transform(frame, stop))
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.0))
    cam.CreateHorizontalApertureAttr(20.0)
    cam.CreateVerticalApertureAttr(15.0)
    cam.CreateFocalLengthAttr(14.3 if stream == 'color' else 16.55 if stream == 'pi' else 10.5)
    # Pi: Raspberry Pi Camera v2 (IMX219: 3.04 mm lens, 1.12 um pixels, 3280 px wide) read at 400x300 over the full
    # sensor (1640x1232 binned mode): fx = 3.04/0.00112 * 400/3280 = 331.0 px = 16.55 mm on the 20 mm aperture,
    # 62.2 x 48.8 deg. Rendered at the real stream size (PI_SIZE).
    size = PI_SIZE if stream == 'pi' else tuple(args.color_size)
    w, h = size
    if stream != 'pi':
        cam.GetVerticalApertureAttr().Set(20.0*h/w)          # square pixels for any stream size
    if stream == 'color' and args.color_fx:
        # Match the real colour stream (camera_info k): fx = focal * w / 20, fy = focal * h / vertical aperture, and
        # the principal point through the film offsets (USD: cx = w/2 - offset_x * w / 20, cy = h/2 + offset_y * h / Va).
        focal = args.color_fx * 20.0 / w
        cam.GetFocalLengthAttr().Set(focal)
        vertical = focal * h / (args.color_fy or args.color_fx)
        cam.GetVerticalApertureAttr().Set(vertical)
        if args.color_cx is not None:
            cam.CreateHorizontalApertureOffsetAttr((w/2 - args.color_cx) * 20.0 / w)
        if args.color_cy is not None:
            cam.CreateVerticalApertureOffsetAttr((args.color_cy - h/2) * vertical / h)
    product = rep.create.render_product(str(cam.GetPath()), size)
    annotator = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane' if stream=='depth' else 'rgb')
    annotator.attach(product)
    focal = float(cam.GetFocalLengthAttr().Get())
    va = float(cam.GetVerticalApertureAttr().Get())
    ox = float(cam.GetHorizontalApertureOffsetAttr().Get() or 0.)
    oy = float(cam.GetVerticalApertureOffsetAttr().Get() or 0.)
    # intrinsics as camera_info k: (fx, fy, cx, cy)
    return product, annotator, (focal*w/20, focal*h/va, w/2 - ox*w/20, h/2 + oy*h/va)


def build():
    args.output.mkdir(parents=True, exist_ok=True)
    robot_usd = URDFImporter(URDFImporterConfig(
        urdf_path=str(args.urdf.resolve()), usd_path=str(args.output.resolve()/'converted'),
        merge_fixed_joints=True, fix_base=args.fix_base, run_asset_transformer=False,
        joint_target_type={'wheel_.*':'velocity','joint[1-4]':'position','gripper_left_joint':'position'},
        override_joint_stiffness={'wheel_.*':0.,'joint[1-4]':20.,'gripper_left_joint':150.},
        override_joint_damping={'wheel_.*':1.,'joint[1-4]':1.,'gripper_left_joint':5.})).import_urdf()
    asset = args.output.resolve()/'waffle.usda'
    Sdf.Layer.FindOrOpen(robot_usd).Export(str(asset))
    print('Isaac Lab robot asset:',asset,flush=True)
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage,1)
    UsdGeom.SetStageUpAxis(stage,UsdGeom.Tokens.z)
    world = UsdGeom.Xform.Define(stage,'/World')
    stage.SetDefaultPrim(world.GetPrim())
    robot = stage.DefinePrim('/World/Robot','Xform')
    robot.GetReferences().AddReference(str(asset))
    pose = UsdGeom.Xformable(robot)
    pose.AddTranslateOp().Set(Gf.Vec3d(args.start[0], args.start[1], 0.0))
    pose.AddRotateZOp().Set(args.start[2])
    prims = list(Usd.PrimRange(robot))
    root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    base = next(p for p in prims if p.HasAPI(UsdPhysics.RigidBodyAPI) and p.GetName()=='base_footprint')
    base = str(base.GetPath())
    UsdPhysics.Scene.Define(stage,'/World/Physics')
    bind_contacts(stage, prims, base)
    UsdLux.DomeLight.Define(stage,'/World/Light').CreateIntensityAttr(800)
    arena = stage.DefinePrim('/World/Project3','Xform')
    source_path = str(args.world.resolve())
    source = Usd.Stage.Open(source_path)
    # A drawn round is a complete scene. Import only its arena into the robot scene.
    layout = source.GetPrimAtPath('/World/Project3')
    if not layout:
        layout = source.GetDefaultPrim()
    if not layout or not layout.GetChild('Items') or not layout.GetChild('Obstacles'):
        raise ValueError(f'Expected a Project 3 layout or round: {source_path}')
    arena.GetReferences().AddReference(source_path, layout.GetPath())
    stage.GetPrimAtPath('/World/Project3/Obstacles').GetVariantSets().GetVariantSet('obstacle').SetVariantSelection(args.obstacle)
    # The URDF end_effector_link carries a 1 cm red visual box at the fingertips. It sits in the wrist
    # D435 view and does not exist on the real robot, so hide it from every camera.
    for prim in prims:
        if (prim.GetName() == 'box' and prim.GetParent().GetName() == 'link5'
                and not prim.HasAPI(UsdPhysics.CollisionAPI)):
            UsdGeom.Imageable(prim).MakeInvisible()
    print('Finger collision:', args.finger_collision, f'({set_finger_collision(stage, args.finger_collision)} colliders)',
          flush=True)
    print('Item collision:', args.item_collision, f'({set_item_collision(stage, args.item_collision)} colliders)', flush=True)
    if args.teacher_drives:
        # Same drive settings as the demonstrations (see sim/project3_teacher.py).
        # 240 Hz physics like the teacher: at the default 60 Hz the 11 g can slips out of the jaws.
        PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath('/World/Physics')).CreateTimeStepsPerSecondAttr(240)
        for joint in prims:
            name = joint.GetName()
            if joint.IsA(UsdPhysics.RevoluteJoint) and name in ('joint1', 'joint2', 'joint3', 'joint4'):
                drive = UsdPhysics.DriveAPI.Apply(joint, 'angular')
                # 3 N m: the URDF effort of 1 N m saturates when the arm lifts an item with the wrist camera;
                # the XM430 servos stall near 4 N m.
                drive.CreateStiffnessAttr(1.75); drive.CreateDampingAttr(.085); drive.CreateMaxForceAttr(3.)
            elif joint.IsA(UsdPhysics.RevoluteJoint) and name in ('wheel_left_joint', 'wheel_right_joint') and args.fix_base:
                UsdPhysics.DriveAPI.Apply(joint, 'angular').CreateDampingAttr(50.)
            elif joint.IsA(UsdPhysics.PrismaticJoint) and name in ('gripper_left_joint', 'gripper_right_joint'):
                drive = UsdPhysics.DriveAPI.Apply(joint, 'linear')
                drive.CreateStiffnessAttr(600.); drive.CreateDampingAttr(10.); drive.CreateMaxForceAttr(6.)
        print('Teacher drives on:', sorted(j.GetName() for j in prims if j.HasAPI(UsdPhysics.DriveAPI)), flush=True)
    streams = ['color','depth','infra1','infra2'] if args.stereo else ['color','depth']
    model = ET.parse(args.urdf)
    # Project 3 URDF: D435 on the wrist bracket. The URDF always has the Pi camera link; --no-pi-camera skips rendering it.
    on_wrist = model.find("link[@name='wrist_bracket']") is not None
    pi_camera = model.find("link[@name='pi_camera_optical_frame']") is not None and not args.no_pi_camera
    wrist = next((p for p in prims if p.GetName() == 'link5' and p.HasAPI(UsdPhysics.RigidBodyAPI)), None)
    if on_wrist and wrist is None:
        raise RuntimeError('Cannot attach the D435: link5 rigid body is missing')
    cameras = {s: camera_reader(stage, str(wrist.GetPath()) if on_wrist else base, s,
                                'link5' if on_wrist else None) for s in streams}
    if pi_camera:
        cameras['pi'] = camera_reader(stage, base, 'pi')
    print('Cameras:', ', '.join(cameras), '(D435 on the wrist)' if on_wrist else '(D435 on the base)', flush=True)
    color_product,_,f = cameras['color']
    aligned = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    if args.clean_depth:
        aligned.attach(color_product)
        cameras['aligned_depth_to_color'] = (color_product,aligned,f)
    else:
        # Real D435 look (sim/depth_look.py): the depth is rendered from the colour camera with the film widened to the
        # right, because the right imager sees (and is shaded by) the gripper right of the colour frame. RosIO cuts the
        # colour frame back out after the shadows are computed.
        color_cam = UsdGeom.Camera(stage.GetPrimAtPath((str(wrist.GetPath()) if on_wrist else base)+'/sensor_color'))
        wide, wide_aperture, wide_offset = depth_look.extended_film(args.color_size[0], f[0], f[2])
        deep = UsdGeom.Camera.Define(stage, str(color_cam.GetPath())+'_depth_wide')
        deep.AddTransformOp().Set(color_cam.GetLocalTransformation())     # sibling under the same link
        deep.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.0))
        for name in ('FocalLength', 'VerticalAperture', 'VerticalApertureOffset'):
            getattr(deep, f'Create{name}Attr')(getattr(color_cam, f'Get{name}Attr')().Get())
        deep.CreateHorizontalApertureAttr(wide_aperture); deep.CreateHorizontalApertureOffsetAttr(wide_offset)
        deep_product = rep.create.render_product(str(deep.GetPath()), (wide, args.color_size[1]))
        aligned.attach(deep_product)
        cameras['aligned_depth_to_color'] = (deep_product,aligned,f)
    stage.GetRootLayer().Export(str(args.output.resolve()/'scene.usda'))
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    body = Articulation(str(root.GetPath()))
    bridge = RosIO(body, cameras, fixed_transform('base_scan'), real_depth=not args.clean_depth,
                   depth_width=args.color_size[0])
    count = 0
    try:
        while app.is_running() and (args.steps == 0 or count < args.steps):
            app.update()
            bridge.step(timeline.get_current_time(),count)
            count += 1
    finally:
        bridge.close()


try:
    build()
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
