#!/usr/bin/env python3
"""Fit the wrist D435 colour camera pose on link5 to a real frame from tools/camera_check_grab.py.

Two cues: the gripper silhouette (fingers and bracket, 10-20 cm from the lens: sensitive to the camera position
relative to the gripper) and the can at a known spot (30 cm: sensitive to the camera direction). The sim camera's
local transform is perturbed in its own frame (x right, y up, z back; rotations about those axes), rendered with
the gripper painted flat green, and scored by 1 - IoU of the silhouettes + can centre error / 20 px. Coordinate
search with halving steps. The real principal point (camera_info cx, cy) is applied by shifting the sim masks.

  ~/isaacsim6_venv/bin/python tools/fit_wrist_camera.py learning_runs/camcheck-... [--mask real_gripper_mask.npy]
"""
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('grab', type=Path)
parser.add_argument('--mask', default='real_gripper_mask.npy', help='real gripper mask (bool 480x640) in the grab dir')
parser.add_argument('--scene', type=Path, default=Path.home()/'waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda')
parser.add_argument('--rows', type=int, nargs=2, default=(240, 440), help='image rows used for the silhouette IoU')
parser.add_argument('--can-weight', type=float, default=.5, help='score per 20 px of can centre error')
parser.add_argument('--start', type=float, nargs=6, default=[0.]*6, metavar=('TX', 'TY', 'TZ', 'RX', 'RY', 'RZ'),
                    help='start (mm, deg in the camera frame)')
args = parser.parse_args()
G = args.grab.resolve()
setup = json.loads((G/'setup.json').read_text())
real_joints = json.loads((G/'joints.json').read_text())
info = json.loads(next(G.glob('camera__color__camera_info.json')).read_text())
real_mask = np.load(G/args.mask)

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
from PIL import Image  # noqa: E402
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade  # noqa: E402
import floor_grasp as F  # noqa: E402
import real_arm  # noqa: E402
from build_usd import CAN_H  # noqa: E402
from camera_check_lib import red_box  # noqa: E402

FRONT = .0688


def main():
    ctx = omni.usd.get_context()
    ctx.open_stage(str(args.scene))
    for _ in range(20):
        app.update()
    stage = ctx.get_stage()
    prims = list(stage.Traverse())
    for joint in prims:
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('joint1', 'joint2', 'joint3', 'joint4'):
            d = UsdPhysics.DriveAPI.Apply(joint, 'angular')
            d.CreateStiffnessAttr(1.75); d.CreateDampingAttr(.085); d.CreateMaxForceAttr(3.)
    for prim in prims:
        if prim.GetName() == 'box' and prim.GetParent().GetName() == 'link5' and not prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdGeom.Imageable(prim).MakeInvisible()
    # gripper painted flat green (emissive): link5 and finger visuals except the D435 body
    look = UsdShade.Material.Define(stage, '/World/FitGreen')
    sh = UsdShade.Shader.Define(stage, '/World/FitGreen/S')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0, 0, 0))
    sh.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0, 1, 0))
    look.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    painted = []
    for root in [p for p in prims if p.GetName() in ('link5', 'gripper_left_link', 'gripper_right_link') and p.IsA(UsdGeom.Xform)]:
        for p in Usd.PrimRange(root):
            if (p.IsA(UsdGeom.Gprim) and p.GetName() not in ('D435_body', 'box') and not p.HasAPI(UsdPhysics.CollisionAPI)
                    and UsdGeom.Imageable(p).ComputeVisibility() != UsdGeom.Tokens.invisible):
                UsdShade.MaterialBindingAPI.Apply(p).Bind(look, UsdShade.Tokens.strongerThanDescendants)
                painted.append(str(p.GetPath()))
    look_rl = RL.RealLook(stage, UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light')), None, bumps=False)
    print('painted', len(painted), sorted({Path(p).parts[-2] for p in painted}), flush=True)
    cam_prim = next(p for p in prims if p.GetName() == 'sensor_color')
    cam = UsdGeom.Camera(cam_prim)
    op = UsdGeom.Xformable(cam_prim).GetOrderedXformOps()[0]
    M0 = Gf.Matrix4d(op.Get())

    clock = omni.timeline.get_timeline_interface()
    clock.play()
    for _ in range(10):
        app.update()
    body = Articulation(str(next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)).GetPath()))
    names = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint']
    arm = body.get_dof_indices(names)
    d2, why = real_arm.joint2_offset()
    q_sim = list(real_arm.to_sim([real_joints[n] for n in names[:4]], d2))
    grip = F.sim_finger(real_joints.get('gripper_left_joint', F.GRIP_OPEN))   # real command -> Isaac finger joint
    q0 = body.get_dof_positions().numpy()[0].copy(); q0[arm] = [*q_sim, grip, grip]
    body.set_dof_positions([q0]); body.set_dof_position_targets([[*q_sim, grip, grip]], dof_indices=arm)
    for _ in range(60):
        app.update()
    fp = next(p for p in prims if p.GetName() == 'base_footprint' and p.IsA(UsdGeom.Xform))
    W = UsdGeom.Xformable(fp).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    fwd = W.TransformDir(Gf.Vec3d(1, 0, 0)); fwd = np.array([fwd[0], fwd[1]]); fwd /= np.linalg.norm(fwd)
    o = W.ExtractTranslation()
    xy = np.array([o[0], o[1]]) + (FRONT + setup['distance_from_front_m'])*fwd
    look_rl.apply(np.random.default_rng(1), xy)
    RigidPrim('/World/Project3/Items/Item1').set_world_poses([[xy[0], xy[1], CAN_H/2 + .002]], [[1., 0., 0., 0.]])
    for path in ('/World/Project3/Items/Item2', '/World/Project3/Items/Item3'):
        RigidPrim(path).set_world_poses([[o[0] - 1.5*fwd[0], o[1] - 1.5*fwd[1], .2]])
    for _ in range(90):
        app.update()
    clock.pause()                                     # freeze physics; only the camera moves from here

    rp = rep.create.render_product(str(cam_prim.GetPath()), (640, 480))
    ann = rep.AnnotatorRegistry.get_annotator('rgb'); ann.attach(rp)
    shift = (round(info['k'][5] - 240), round(info['k'][2] - 320))   # real principal point offset (rows, cols)
    real_box = red_box(np.asarray(Image.open(next(G.glob('camera__color__image_raw*.jpg'))).convert('RGB')))
    real_can = np.array([(real_box[2] + real_box[3] + 1)/2, (real_box[0] + real_box[1] + 1)/2])
    r0, r1 = args.rows
    rm = real_mask[r0:r1]

    def delta(p):
        tx, ty, tz, ax, ay, az = p
        D = Gf.Matrix4d(1)
        D.SetRotate(Gf.Rotation(Gf.Vec3d.XAxis(), ax)*Gf.Rotation(Gf.Vec3d.YAxis(), ay)*Gf.Rotation(Gf.Vec3d.ZAxis(), az))
        D.SetTranslateOnly(Gf.Vec3d(tx/1000, ty/1000, tz/1000))
        return D

    def render(p):
        op.Set(delta(p)*M0)
        for _ in range(2):
            rep.orchestrator.step(rt_subframes=2)
        img = np.asarray(ann.get_data())[..., :3].astype(int)
        return np.roll(np.roll(img, shift[0], 0), shift[1], 1)

    def score(p, keep=False):
        img = render(p)
        g = (img[..., 1] > 120) & (img[..., 1] > 2*img[..., 0]) & (img[..., 1] > 2*img[..., 2])
        sm = g[r0:r1]
        iou = (sm & rm).sum()/max((sm | rm).sum(), 1)
        box = red_box(img.astype(np.uint8))
        can_err = 99. if box is None else float(np.linalg.norm(np.array([(box[2] + box[3] + 1)/2, (box[0] + box[1] + 1)/2]) - real_can))
        s = 1 - iou + args.can_weight*can_err/20
        if keep:
            return s, iou, can_err, img, g
        return s, iou, can_err

    p = np.array(args.start, float)
    best = score(p)
    print(f'start: score {best[0]:.3f} IoU {best[1]:.3f} can error {best[2]:.1f} px', flush=True)
    steps = np.array([4., 4., 4., 2., 2., 2.])
    evals = 1
    while steps.max() > .3 and evals < 400:
        improved = False
        for i in range(6):
            for sgn in (1, -1):
                q = p.copy(); q[i] += sgn*steps[i]
                s = score(q); evals += 1
                if s[0] < best[0] - 1e-4:
                    p, best, improved = q, s, True
                    break
        if not improved:
            steps /= 2
        print(f'{evals:3d} p {np.round(p, 2).tolist()} score {best[0]:.3f} IoU {best[1]:.3f} can {best[2]:.1f} px', flush=True)
    s, iou, can_err, img, g = score(p, keep=True)
    s0, iou0, can0, img0, g0 = score(np.zeros(6), keep=True)
    real = np.asarray(Image.open(next(G.glob('camera__color__image_raw*.jpg'))).convert('RGB')).copy()
    from scipy.ndimage import binary_erosion
    tiles = []
    for gm, label in ((g0, 'before'), (g, 'after')):
        t = real.copy()
        for m, col in ((real_mask, (255, 40, 40)), (gm, (40, 255, 40))):
            e = m & ~binary_erosion(m, iterations=2); t[e] = col
        tiles.append(t)
    Image.fromarray(np.concatenate(tiles, 1)).save(G/'wrist-fit.png')
    Mn = delta(p)*M0
    out = dict(delta_camera_frame=dict(tx_mm=p[0], ty_mm=p[1], tz_mm=p[2], rx_deg=p[3], ry_deg=p[4], rz_deg=p[5]),
               before=dict(iou=iou0, can_px=can0), after=dict(iou=iou, can_px=can_err),
               local_before=[list(r) for r in M0], local_after=[list(r) for r in Mn], joint2_offset=d2,
               principal_shift_rows_cols=shift)
    (G/'wrist-fit.json').write_text(json.dumps(out, indent=1, default=float))
    print(json.dumps({k: out[k] for k in ('delta_camera_frame', 'before', 'after')}, indent=1, default=float))
    clock.stop()
    app.close()


main()
