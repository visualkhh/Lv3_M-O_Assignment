#!/usr/bin/env python3
"""Sim side of the wrist depth check: render the aligned depth at the real arm pose and compare it with the real one.

Real side: tools/camera_check_grab.py (saves aligned_depth_<i>.png, the colour camera_info and the joints; robot
parked, arm still, can on the centre line --distance ahead of the chassis front). This renders the scene's
sensor_color at the real colour camera_info (size, fx, fy, cx, cy) with distance_to_image_plane, applies
sim/depth_look.py (the real D435 424x240 look) and writes depth-compare.png (real colour | real depth | sim clean |
sim look; red = no depth) and depth-report.json (no-depth fractions overall, on the gripper, on the floor).

  ~/isaacsim6_venv/bin/python tools/depth_check_render.py learning_runs/camcheck-... [--wrist-fit .../wrist-fit.json]
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser()
parser.add_argument('grab', type=Path)
parser.add_argument('--scene', type=Path, default=Path.home()/'waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda')
parser.add_argument('--wrist-fit', type=Path, help='wrist-fit.json of tools/fit_wrist_camera.py: use its sensor_color '
                    'local transform (default: the newest one under learning_runs)')
parser.add_argument('--seed', type=int, default=1)
args = parser.parse_args()
G = args.grab.resolve()
setup = json.loads((G/'setup.json').read_text())
real_joints = json.loads((G/'joints.json').read_text())
info = json.loads((G/'camera__color__camera_info.json').read_text())
W_, H_ = info['width'], info['height']
FX, FY, CX, CY = info['k'][0], info['k'][4], info['k'][2], info['k'][5]
fit = args.wrist_fit or max(Path.home().glob('waffle_mpx/learning_runs/*/wrist-fit.json'), key=lambda p: p.stat().st_mtime,
                            default=None)

from isaacsim import SimulationApp  # noqa: E402
app = SimulationApp({'headless': True, 'width': W_, 'height': H_})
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
from pxr import Gf, Usd, UsdGeom, UsdLux, UsdPhysics  # noqa: E402
import depth_look  # noqa: E402
import floor_grasp as F  # noqa: E402
import real_arm  # noqa: E402
from build_usd import CAN_H  # noqa: E402

FRONT = .0688


def vis(d, near=.08, far=.6):
    v = np.clip((d - near)/(far - near), 0, 1)
    img = (np.stack([v]*3, -1)*255).astype(np.uint8)
    img[~(d > 0)] = (200, 30, 30)
    return img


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
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('wheel_left_joint', 'wheel_right_joint'):
            UsdPhysics.DriveAPI.Apply(joint, 'angular').CreateDampingAttr(50.)
    for prim in prims:
        if prim.GetName() == 'box' and prim.GetParent().GetName() == 'link5' and not prim.HasAPI(UsdPhysics.CollisionAPI):
            UsdGeom.Imageable(prim).MakeInvisible()
    look = RL.RealLook(stage, UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light')), None, bumps=False)
    cam_prim = next(p for p in prims if p.GetName() == 'sensor_color')
    if fit:
        op = UsdGeom.Xformable(cam_prim).GetOrderedXformOps()[0]
        op.Set(Gf.Matrix4d(json.loads(fit.read_text())['local_after']))
        print('wrist camera pose from', fit, flush=True)
    cam = UsdGeom.Camera(cam_prim)
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
    focal = FX*20./W_
    vertical = focal*H_/FY
    cam.CreateHorizontalApertureAttr(20.); cam.CreateFocalLengthAttr(focal); cam.CreateVerticalApertureAttr(vertical)
    cam.CreateHorizontalApertureOffsetAttr((W_/2 - CX)*20./W_); cam.CreateVerticalApertureOffsetAttr((CY - H_/2)*vertical/H_)
    # depth: the same camera with the film widened to the right (things right of the frame shade it, depth_look)
    wide, wide_aperture, wide_offset = depth_look.extended_film(W_, FX, CX)
    deep = UsdGeom.Camera.Define(stage, str(cam_prim.GetPath()) + '_depth_wide')
    deep.AddTransformOp().Set(UsdGeom.Xformable(cam_prim).GetLocalTransformation())   # sibling: same pose
    deep.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.)); deep.CreateFocalLengthAttr(focal)
    deep.CreateHorizontalApertureAttr(wide_aperture); deep.CreateVerticalApertureAttr(vertical)
    deep.CreateHorizontalApertureOffsetAttr(wide_offset); deep.CreateVerticalApertureOffsetAttr((CY - H_/2)*vertical/H_)
    gripper = [p for root in prims if root.GetName() in ('link5', 'gripper_left_link', 'gripper_right_link')
               and root.IsA(UsdGeom.Xform) for p in Usd.PrimRange(root)
               if p.IsA(UsdGeom.Gprim) and not p.HasAPI(UsdPhysics.CollisionAPI)]

    clock = omni.timeline.get_timeline_interface()
    clock.play()
    for _ in range(10):
        app.update()
    body = Articulation(str(next(p for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)).GetPath()))
    names = ['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint']
    arm = body.get_dof_indices(names)
    d2, _ = real_arm.joint2_offset()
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
    look.apply(np.random.default_rng(args.seed), xy)
    RigidPrim('/World/Project3/Items/Item1').set_world_poses([[xy[0], xy[1], CAN_H/2 + .002]], [[1., 0., 0., 0.]])
    for path in ('/World/Project3/Items/Item2', '/World/Project3/Items/Item3'):
        RigidPrim(path).set_world_poses([[o[0] - 1.5*fwd[0], o[1] - 1.5*fwd[1], .2]])
    for _ in range(90):
        app.update()
    clock.pause()

    rp = rep.create.render_product(str(cam_prim.GetPath()), (W_, H_))
    rgb = rep.AnnotatorRegistry.get_annotator('rgb'); rgb.attach(rp)
    dist = rep.AnnotatorRegistry.get_annotator('distance_to_image_plane')
    dist.attach(rep.create.render_product(str(deep.GetPath()), (wide, H_)))
    for _ in range(4):
        rep.orchestrator.step(rt_subframes=4)
    clean_wide = np.asarray(dist.get_data(), np.float32)
    clean_wide = np.where(np.isfinite(clean_wide) & (clean_wide > 0), clean_wide, 0.)
    clean = clean_wide[:, :W_]
    sim_rgb = np.asarray(rgb.get_data())[..., :3].copy()
    # gripper mask: re-render with the gripper hidden; pixels whose depth changes are the gripper
    for p in gripper:
        UsdGeom.Imageable(p).MakeInvisible()
    for _ in range(3):
        rep.orchestrator.step(rt_subframes=2)
    behind = np.asarray(dist.get_data(), np.float32)
    behind = np.where(np.isfinite(behind) & (behind > 0), behind, 0.)[:, :W_]
    grip_mask = np.abs(behind - clean) > .005
    looked = depth_look.realsense_aligned(clean_wide, FX, np.random.default_rng(args.seed), width=W_)
    if sim_rgb.shape[:2] == looked.shape:
        looked = depth_look.dark_near_holes(looked, sim_rgb)

    reals = [np.asarray(Image.open(f), np.float32)/1000. for f in sorted(G.glob('aligned_depth_*.png'))]
    real = np.median(np.stack(reals), 0) if reals else np.zeros_like(clean)
    real_rgb = np.asarray(Image.open(G/'camera__color__image_raw__compressed.jpg').convert('RGB'))
    floor = ~grip_mask

    def stats(d):
        return dict(no_depth=float((d <= 0).mean()), gripper_no_depth=float((d[grip_mask] <= 0).mean()),
                    rest_no_depth=float((d[floor] <= 0).mean()),
                    gripper_depth_m=[float(v) for v in np.percentile(d[grip_mask & (d > 0)], [5, 50, 95])]
                    if (grip_mask & (d > 0)).any() else None)
    report = dict(colour_info=dict(w=W_, h=H_, fx=FX, fy=FY, cx=CX, cy=CY), wrist_fit=str(fit) if fit else None,
                  gripper_pixels=float(grip_mask.mean()),
                  sim_clean_gripper_depth_m=[float(v) for v in np.percentile(clean[grip_mask], [0, 5, 50, 95])]
                  if grip_mask.any() else None,
                  real=stats(real), sim_clean=stats(clean), sim_look=stats(looked),
                  agreement=float(((looked > 0) == (real > 0)).mean()))
    edge = grip_mask & ~np.roll(grip_mask, 1, 1)
    top = np.concatenate([real_rgb, vis(real)], 1)
    s_rgb = sim_rgb.copy(); s_rgb[edge] = (0, 255, 0)
    bottom = np.concatenate([vis(clean), vis(looked)], 1)
    over = vis(real); over[edge] = (0, 255, 0)
    Image.fromarray(np.concatenate([top, bottom, np.concatenate([s_rgb, over], 1)], 0)).save(G/'depth-compare.png')
    np.savez_compressed(G/'depth-sim.npz', clean=clean_wide, look=looked, gripper=grip_mask, rgb=sim_rgb, width=W_)
    (G/'depth-report.json').write_text(json.dumps(report, indent=1))
    print(json.dumps(report, indent=1))
    print('->', G/'depth-compare.png')
    clock.stop()
    app.close()


main()
