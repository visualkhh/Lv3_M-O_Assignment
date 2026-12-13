#!/usr/bin/env python3
"""Isaac check of the carpet relief patch (sim/real_look.py): items dropped on the patch must rest on the bumps
(higher and tilted vs the flat floor), and the patch must still work after it is moved and rescaled for a new trial.

  ~/isaacsim6_venv/bin/python sim/test_real_look_relief.py
"""
import math
import sys
from pathlib import Path

import numpy as np

from isaacsim import SimulationApp
app = SimulationApp({'headless': True})
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.experimental.prims import RigidPrim  # noqa: E402
from pxr import Gf, UsdLux  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent))
import real_look as RL  # noqa: E402

SCENE = Path.home()/'waffle_mpx/simulation/project3_fixed_v6_fine/scene.usda'
ctx = omni.usd.get_context()
ctx.open_stage(str(SCENE))
for _ in range(20):
    app.update()
stage = ctx.get_stage()
look = RL.RealLook(stage, UsdLux.DomeLight(stage.GetPrimAtPath('/World/Light')), None, bumps=True)
clock = omni.timeline.get_timeline_interface()
clock.play()
for _ in range(10):
    app.update()
can = RigidPrim('/World/Project3/Items/Item1')
carton = RigidPrim('/World/Project3/Items/Item3')


def drop(prim, xy, lying, seconds=1.5):
    q = Gf.Rotation(Gf.Vec3d(0, 1, 0), 90. if lying else 0.).GetQuat()
    z = .03 if lying else .005
    prim.set_world_poses([[xy[0], xy[1], z]], [[q.GetReal(), *q.GetImaginary()]])
    prim.set_velocities([[0.]*3], [[0.]*3])
    for _ in range(int(seconds*60)):
        app.update()
    p, o = prim.get_world_poses()
    p, o = np.asarray(p)[0], np.asarray(o)[0]
    w, x, y, zq = o
    up = np.array([2*(x*zq + w*y), 2*(y*zq - w*x), 1 - 2*(x*x + y*y)])     # body z axis in world
    return p, up


def run(label, centre, std_mm):
    """Patch k=1 (9 mm) at centre with std_mm (0 = patch off), then a lying can and an upright carton on it."""
    rng = np.random.default_rng(3)
    look.apply(rng, centre)                       # draws its own patch; override to the requested one
    for j, p in enumerate(look.patches):
        look._enable(p, j == 1 and std_mm > 0)
    t, rz, sc = look.patches[1]['ops']
    t.Set(Gf.Vec3d(centre[0], centre[1], 0.)); sc.Set(Gf.Vec3f(1, 1, max(std_mm, .01)))
    for _ in range(5):
        app.update()
    res = []
    for k in range(6):
        xy = np.asarray(centre) + np.array([(k % 3 - 1)*.06, (k//3 - .5)*.12])
        pc, _ = drop(can, xy, True)
        pk, up = drop(carton, xy + [0, .25], False)
        res.append((pc[2], math.degrees(math.acos(min(1, abs(up[2]))))))
    zc = np.array([r[0] for r in res])*1000; tilt = np.array([r[1] for r in res])
    print(f'{label}: lying can centre z {zc.mean():.2f} mm (min {zc.min():.2f} max {zc.max():.2f}), '
          f'upright carton tilt {tilt.mean():.2f} deg (max {tilt.max():.2f})', flush=True)
    return zc, tilt


flat_z, flat_t = run('flat (patch off)  ', (1.6, 1.2), 0)
a_z, a_t = run('patch std 1.2 mm  ', (1.6, 1.2), 1.2)
b_z, b_t = run('moved, std 0.4 mm ', (0.9, 1.6), .4)
c_z, c_t = run('moved, std 1.2 mm ', (0.9, 1.6), 1.2)
ok = (a_z.mean() > flat_z.mean() + .5 and c_z.mean() > flat_z.mean() + .5 and b_z.mean() < a_z.mean()
      and a_t.mean() > flat_t.mean())
print('RELIEF_TEST', 'PASS' if ok else 'FAIL', flush=True)
clock.stop()
app.close()
