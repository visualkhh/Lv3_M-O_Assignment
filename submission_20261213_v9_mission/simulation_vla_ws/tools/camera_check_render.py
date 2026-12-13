#!/usr/bin/env python3
"""Sim side of the camera check: rebuild a tools/camera_check_grab.py setup in the teacher scene (same arm joints,
can at the same spot), render the wrist D435 colour and the front Pi camera, and compare with the real frames.

  ~/isaacsim6_venv/bin/python tools/camera_check_render.py learning_runs/camcheck-YYYYmmdd-HHMMSS [--pi-topic ...]

Writes sim_wrist.png, sim_pi.png, compare.jpg (real | sim | 50 % blend, can box drawn) and report.json there.

The red part of the can is found by colour in both images (its silver lid and base are left out, the same in both)
and compared as viewing angles with each image's own intrinsics (real camera_info, sim camera prim): a common
vertical offset is a camera pitch difference, a horizontal one a yaw difference, the size ratio a focal / distance
difference. The Pi camera height comes from the URDF (measured 67 mm); with the can centre ~27 cm from the lens a
1 deg pitch error moves the can ~9 px, a 5 mm height error ~10 px at the can bottom only.
"""
import argparse
import json
import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('grab', type=Path)
parser.add_argument('--scene', type=Path, default=Path.home()/'waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda')
parser.add_argument('--pi-topic', default='', help='substring of the real Pi image file name (default: the image '
                                                    'that is not the wrist colour stream)')
parser.add_argument('--wrist-topic', default='color', help='substring of the real wrist colour image file name')
parser.add_argument('--no-arm-calibration', action='store_true', help='use the real joints as sim joints')
parser.add_argument('--seed', type=int, default=1)
args = parser.parse_args()
G = args.grab.resolve()
setup = json.loads((G/'setup.json').read_text())
real_joints = json.loads((G/'joints.json').read_text())

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': True, 'width': 640, 'height': 480})
import carb  # noqa: E402
sys.path[:0] = [str(ROOT/'sim'), str(ROOT/'tools'), str(ROOT/'learning')]
import real_look as RL  # noqa: E402
for key, value in RL.RENDER_SETTINGS.items():
    carb.settings.get_settings().set(key, value)
carb.settings.get_settings().set('/app/asyncRendering', False)
import omni.replicator.core as rep  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.experimental.prims import Articulation, RigidPrim  # noqa: E402
from PIL import Image, ImageDraw  # noqa: E402
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics  # noqa: E402
import floor_grasp as F  # noqa: E402
import real_arm  # noqa: E402
from build_usd import CAN_H, CAN_R  # noqa: E402
from camera_check_lib import red_box  # noqa: E402

FRONT = .0688            # chassis plate teeth front edge, base_link = base_footprint x (tools: base.stl)
PI_FOCAL = 16.55         # mm on a 20 mm aperture: Pi Camera v2 at 640x480 (sim/project3_scene.py)
URDF = ROOT/'robot/project3.urdf'


def urdf_transform(child, stop):
    """USD row-vector matrix of `child` in the `stop` link frame from the URDF fixed joints."""
    joints = {j.find('child').get('link'): j for j in ET.parse(URDF).findall('joint')}
    m, f = Gf.Matrix4d(1), child
    while f != stop:
        o = joints[f].find('origin')
        xyz = [float(v) for v in o.get('xyz', '0 0 0').split()]
        r, p, y = [math.degrees(float(v)) for v in o.get('rpy', '0 0 0').split()]
        t = Gf.Matrix4d(1)
        t.SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), r)*Gf.Rotation(Gf.Vec3d.YAxis(), p)*Gf.Rotation(Gf.Vec3d.ZAxis(), y))
        t.SetTranslateOnly(Gf.Vec3d(*xyz))
        m *= t
        f = joints[f].find('parent').get('link')
    return m


def compare(real_box, rk, sim_box, sk):
    """Angles (deg) by which the real can sits right / down of the sim can, per edge, and the size ratio.
    Same can, same spot: a common 'down' offset is a camera pitch difference (real camera tilted further up),
    'right' a yaw difference (real camera turned left); size_ratio != 1 means a focal or distance difference."""
    def ang(px, c, f):
        return math.degrees(math.atan((px - c)/f))
    rt, rb, rl, rr = real_box; st, sb, sl, sr = sim_box
    out = dict(right=ang((rl + rr + 1)/2, rk[2], rk[0]) - ang((sl + sr + 1)/2, sk[2], sk[0]),
               down_top=ang(rt, rk[3], rk[1]) - ang(st, sk[3], sk[1]),
               down_bottom=ang(rb + 1, rk[3], rk[1]) - ang(sb + 1, sk[3], sk[1]),
               size_ratio=((rr + 1 - rl)/rk[0])/((sr + 1 - sl)/sk[0]),
               height_ratio=((rb + 1 - rt)/rk[1])/((sb + 1 - st)/sk[1]))
    out['down'] = (out['down_top'] + out['down_bottom'])/2
    return out


def main():
    ctx = omni.usd.get_context()
    ctx.open_stage(str(args.scene))
    for _ in range(20):
        app.update()
    stage = ctx.get_stage()
    prims = list(stage.Traverse())
    for joint in prims:                                     # stiff arm servos as sim/project3_teacher.py
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('joint1', 'joint2', 'joint3', 'joint4'):
            d = UsdPhysics.DriveAPI.Apply(joint, 'angular')
            d.CreateStiffnessAttr(1.75); d.CreateDampingAttr(.085); d.CreateMaxForceAttr(3.)
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('wheel_left_joint', 'wheel_right_joint'):
            UsdPhysics.DriveAPI.Apply(joint, 'angular').CreateDampingAttr(50.)
    caster = stage.GetPrimAtPath('/World/PhysicsMaterials/caster')
    if caster:
        UsdPhysics.MaterialAPI(caster).CreateStaticFrictionAttr(.8); UsdPhysics.MaterialAPI(caster).CreateDynamicFrictionAttr(.8)
    for prim in prims:
        if prim.GetName() == 'box' and prim.GetParent().GetName() == 'link5' and not prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdGeom.Imageable(prim).MakeInvisible()
    look = RL.RealLook(stage, UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light')), None, bumps=False)

    # Pi camera under base_footprint (the importer merged base_link into it; follows the parked base tilt),
    # wrist = the scene's sensor_color
    fp = next(p for p in prims if p.GetName() == 'base_footprint' and p.IsA(UsdGeom.Xform))
    pi = UsdGeom.Camera.Define(stage, str(fp.GetPath()) + '/sensor_pi_check')
    pi.AddTransformOp().Set(Gf.Matrix4d(1).SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), 180))
                            * urdf_transform('pi_camera_optical_frame', 'base_footprint'))
    pi.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.)); pi.CreateHorizontalApertureAttr(20.)
    pi.CreateVerticalApertureAttr(15.); pi.CreateFocalLengthAttr(PI_FOCAL)
    wrist = UsdGeom.Camera(next(p for p in prims if p.GetName() == 'sensor_color'))
    wrist.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))

    clock = omni.timeline.get_timeline_interface()
    clock.play()
    for _ in range(10):
        app.update()
    robot_root = next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI))
    body = Articulation(str(robot_root.GetPath()))
    names = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint']
    arm = body.get_dof_indices(names)
    q_real = [real_joints.get(n, 0.) for n in names[:4]]
    d2, why = (0., 'off') if args.no_arm_calibration else real_arm.joint2_offset()
    q_sim = list(real_arm.to_sim(q_real, d2))
    grip = F.sim_finger(real_joints.get('gripper_left_joint', F.GRIP_OPEN))   # real command -> Isaac finger joint
    target = [*q_sim, grip, grip]
    q0 = body.get_dof_positions().numpy()[0].copy()
    q0[arm.numpy() if hasattr(arm, 'numpy') else arm] = target
    body.set_dof_positions([q0]); body.set_dof_position_targets([target], dof_indices=arm)
    for _ in range(60):
        app.update()
    # can on the centre line, D ahead of the chassis front, in the settled base frame (heading only, floor z)
    W = UsdGeom.Xformable(fp).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    fwd = W.TransformDir(Gf.Vec3d(1, 0, 0)); fwd = np.array([fwd[0], fwd[1]]); fwd /= np.linalg.norm(fwd)
    left = np.array([-fwd[1], fwd[0]])
    o = W.ExtractTranslation()
    xy = np.array([o[0], o[1]]) + (FRONT + setup['distance_from_front_m'])*fwd + setup.get('lateral_m', 0.)*left
    look.apply(np.random.default_rng(args.seed), xy)
    can = RigidPrim('/World/Project3/Items/Item1')
    can.set_world_poses([[xy[0], xy[1], CAN_H/2 + .002]], [[1., 0., 0., 0.]])
    can.set_velocities([[0.]*3], [[0.]*3])
    for name, path in (('pet', '/World/Project3/Items/Item2'), ('carton', '/World/Project3/Items/Item3')):
        RigidPrim(path).set_world_poses([[o[0] - 1.5*fwd[0], o[1] - 1.5*fwd[1], .2]])   # out of view, behind
    for _ in range(90):
        app.update()
    W = UsdGeom.Xformable(fp).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    fwd3 = W.TransformDir(Gf.Vec3d(1, 0, 0))
    base_pitch = math.degrees(math.asin(-fwd3[2]))          # + = nose down
    q_now = body.get_dof_positions().numpy()[0][arm.numpy() if hasattr(arm, 'numpy') else arm]

    shots = {}
    for key, cam in (('wrist', wrist), ('pi', pi)):
        rp = rep.create.render_product(str(cam.GetPath()), (640, 480))
        ann = rep.AnnotatorRegistry.get_annotator('rgb'); ann.attach(rp)
        shots[key] = ann
    for _ in range(4):
        rep.orchestrator.step(rt_subframes=8)
    sim = {k: np.asarray(a.get_data())[..., :3].copy() for k, a in shots.items()}
    for k, img in sim.items():
        Image.fromarray(img).save(G/f'sim_{k}.png')

    # real frames and intrinsics
    jpgs = sorted(G.glob('*.jpg'))
    wrist_jpg = next((f for f in jpgs if args.wrist_topic in f.name and 'depth' not in f.name), None)
    others = [f for f in jpgs if f != wrist_jpg and not f.name.startswith('sim_')]
    pi_jpg = next((f for f in others if (args.pi_topic or 'pi') in f.name), others[0] if others and not args.pi_topic else None)
    infos = {f.name: json.loads(f.read_text()) for f in G.glob('*.json') if 'camera_info' in f.name}

    def info_for(jpg):
        if jpg is None:
            return None
        stem = jpg.stem.rsplit('__', 1)[0]                   # .../image_raw/compressed -> .../image_raw
        stem = stem.rsplit('__', 1)[0]
        return next((v for k, v in infos.items() if k.startswith(stem)), None)

    f_w = wrist.GetFocalLengthAttr().Get()
    sim_k = {'wrist': (f_w*640/wrist.GetHorizontalApertureAttr().Get(), f_w*480/wrist.GetVerticalApertureAttr().Get(), 320., 240.),
             'pi': (PI_FOCAL*32, PI_FOCAL*32, 320., 240.)}
    report = dict(joint2_offset=dict(rad=d2, source=why), real_joints=q_real, sim_joints_cmd=q_sim,
                  sim_joints_settled=[float(v) for v in q_now], sim_base_pitch_deg=base_pitch, setup=setup, cameras={})
    tiles = []
    for key, jpg in (('pi', pi_jpg), ('wrist', wrist_jpg)):
        s_img = sim[key]
        entry = dict(sim_k=sim_k[key], real_image=jpg.name if jpg else None)
        s_box = red_box(s_img)
        entry['sim_box'] = s_box
        r_img = None
        if jpg is not None:
            r_full = np.asarray(Image.open(jpg).convert('RGB'))
            info = info_for(jpg)
            h0, w0 = r_full.shape[:2]
            if info and info['k'][0] > 0:            # camera_ros without a calibration file sends K = 0
                k = info['k']; scale = 640/info['width']
                entry['real_k'] = [k[0]*scale, k[4]*scale, k[2]*scale, k[5]*scale]
                entry['real_info'] = dict(width=info['width'], height=info['height'], fx=k[0], fy=k[4], cx=k[2], cy=k[5],
                                          d=info['d'], model=info['distortion_model'])
            r_img = np.asarray(Image.fromarray(r_full).resize((640, round(640*h0/w0))))
            entry['real_size'] = [w0, h0]
            entry['real_box'] = red_box(r_img)
        if key == 'pi':
            entry['urdf_lens_mm'] = [v*1000 for v in urdf_transform('pi_camera_optical_frame', 'base_footprint').ExtractTranslation()]
        if s_box and entry.get('real_box'):
            entry['real_minus_sim_deg'] = compare(entry['real_box'], entry.get('real_k') or sim_k[key], s_box, sim_k[key])
        report['cameras'][key] = entry
        # tile: real | sim | blend
        blank = np.zeros((480, 640, 3), np.uint8)
        r_show = blank.copy()
        if r_img is not None:
            r_show[:min(480, r_img.shape[0])] = r_img[:480]
        tile = []
        for img, box, label in ((r_show, entry.get('real_box'), f'real {key}'), (s_img, s_box, f'sim {key}'),
                                ((r_show.astype(int) + s_img)//2, None, 'blend')):
            im = Image.fromarray(img.astype(np.uint8)); d = ImageDraw.Draw(im)
            if box:
                d.rectangle([box[2], box[0], box[3], box[1]], outline=(0, 255, 0), width=2)
            d.line([(0, 240), (640, 240)], fill=(255, 255, 0)); d.line([(320, 0), (320, 480)], fill=(255, 255, 0))
            d.text((8, 8), label, fill=(255, 255, 0))
            tile.append(np.asarray(im))
        tiles.append(np.concatenate(tile, 1))
    Image.fromarray(np.concatenate(tiles, 0)).save(G/'compare.jpg', quality=90)
    (G/'report.json').write_text(json.dumps(report, indent=1, default=float))
    print(json.dumps(report, indent=1, default=float))
    print('->', G/'compare.jpg')
    clock.stop()
    app.close()


main()
