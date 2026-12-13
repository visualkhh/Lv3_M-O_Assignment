"""Measure where the simulated fingers really touch: close the gripper on a fixed block of known width at
several depths between the jaws and report the gripper joint at contact.

With a correct finger collider the joint value depends on the block width only. The URDF importer wraps each
finger in a convex hull, which bridges the finger tip and the slider rail behind it, so blocks deeper in the
jaws are stopped earlier (larger joint value) than at the tips.

  ~/isaacsim6_venv/bin/python tools/finger_contact_test.py ~/waffle_mpx/simulation/project3_fixed_v6/scene.usda \
      --finger-collision hull decomposition
"""
import argparse
from pathlib import Path
import sys

import numpy as np

p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
p.add_argument('scene', type=Path)
p.add_argument('--finger-collision', nargs='+', default=['scene', 'hull', 'decomposition'],
               choices=['scene', 'hull', 'decomposition'], help='scene: the colliders as the scene has them')
p.add_argument('--widths', type=float, nargs='+', default=[37., 52.5], help='Block widths across the jaws (mm)')
p.add_argument('--depths', type=float, nargs='+', default=[58., 45., 32., 20.],
               help='Block centre along the finger from the finger joint origin (mm); the finger tip is at 65 mm')
args = p.parse_args()

from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
import omni.timeline
import omni.usd
from isaacsim.core.experimental.prims import Articulation, RigidPrim
from pxr import Gf, PhysxSchema, UsdGeom, UsdPhysics

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'sim'))
import floor_grasp as F
from project3_scene_tools import set_finger_collision

# Isaac finger joint targets (m): wide open, and the URDF lower limit so the block always stops the fingers.
OPEN, SHUT = .019, -.010


def measure(mode):
    ctx = omni.usd.get_context()
    ctx.open_stage(str(args.scene.resolve()))
    stage = ctx.get_stage()
    prims = list(stage.Traverse())
    PhysxSchema.PhysxSceneAPI.Apply(stage.GetPrimAtPath('/World/Physics')).CreateTimeStepsPerSecondAttr(240)
    for joint in prims:
        if joint.IsA(UsdPhysics.RevoluteJoint) and joint.GetName() in ('joint1', 'joint2', 'joint3', 'joint4'):
            d = UsdPhysics.DriveAPI.Apply(joint, 'angular'); d.CreateStiffnessAttr(1.75); d.CreateDampingAttr(.085); d.CreateMaxForceAttr(3.)
        if joint.IsA(UsdPhysics.PrismaticJoint) and joint.GetName() in ('gripper_left_joint', 'gripper_right_joint'):
            d = UsdPhysics.DriveAPI.Apply(joint, 'linear'); d.CreateStiffnessAttr(600.); d.CreateDampingAttr(10.); d.CreateMaxForceAttr(6.)
    changed = 0 if mode == 'scene' else set_finger_collision(stage, mode)
    block = UsdGeom.Cube.Define(stage, '/World/ContactBlock')
    block.CreateSizeAttr(1.)
    UsdPhysics.CollisionAPI.Apply(block.GetPrim())
    xform = block.AddTransformOp()
    xform.Set(Gf.Matrix4d(1).SetTranslateOnly(Gf.Vec3d(0, 0, -5)))
    clock = omni.timeline.get_timeline_interface()
    clock.play()
    for _ in range(30):
        app.update()
    root = next(q for q in prims if q.HasAPI(UsdPhysics.ArticulationRootAPI))
    body = Articulation(str(root.GetPath()))
    link5 = RigidPrim(str(next(q for q in prims if q.GetName() == 'link5' and q.HasAPI(UsdPhysics.RigidBodyAPI)).GetPath()))
    dofs = body.get_dof_indices(['joint1', 'joint2', 'joint3', 'joint4', 'gripper_left_joint', 'gripper_right_joint'])
    ready = F.ik(.295, .215 - F.SHOULDER_Z, .45)
    names = list(body.dof_names)

    def steps(n):
        for _ in range(n):
            app.update()

    results = {}
    for width in args.widths:
        for depth in args.depths:
            body.set_dof_position_targets([[*ready, OPEN, OPEN]], dof_indices=dofs)
            xform.Set(Gf.Matrix4d(1).SetTranslateOnly(Gf.Vec3d(0, 0, -5)))
            steps(240)
            pos, quat = link5.get_world_poses()
            w, x, y, z = map(float, quat.numpy()[0])
            rot = Gf.Rotation(Gf.Quatd(w, Gf.Vec3d(x, y, z)))
            centre = Gf.Vec3d(*map(float, pos.numpy()[0])) + rot.TransformDir(Gf.Vec3d(.0817 + depth/1000, 0, 0))
            m = Gf.Matrix4d(1)
            m.SetScale(Gf.Vec3d(.008, width/1000, .020))
            m = m * Gf.Matrix4d(1).SetRotate(rot) * Gf.Matrix4d(1).SetTranslate(centre)
            xform.Set(m)
            steps(30)
            body.set_dof_position_targets([[*ready, SHUT, SHUT]], dof_indices=dofs)
            steps(360)
            q = body.get_dof_positions().numpy()[0]
            results[(width, depth)] = 1000*q[names.index('gripper_left_joint')], 1000*q[names.index('gripper_right_joint')]
    clock.stop()
    return changed, results


out = {}
for mode in args.finger_collision:
    out[mode] = measure(mode)
print('\nIsaac finger joint at contact (mm, left/right); one row per block width, columns = depth along the finger;'
      '\njaw gap = width at contact, so SIM_GAP0 (floor_grasp) = width - 2 x finger')
for mode, (changed, results) in out.items():
    print(f'== {mode} ({changed} finger colliders changed)')
    print('width  ' + '  '.join(f'd={d:4.0f}mm  ' for d in args.depths))
    for width in args.widths:
        print(f'{width:5.1f}  ' + '  '.join(f'{results[(width, d)][0]:+5.1f}/{results[(width, d)][1]:+5.1f}' for d in args.depths))
app.close()
