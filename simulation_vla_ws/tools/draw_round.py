"""Generate a seeded round with random floor positions, headings and resting poses."""
import argparse
import json
import math
from pathlib import Path
import random
import secrets

from pxr import Gf, Usd, UsdGeom
from build_usd import CAN_H, CAN_R, FLOOR_SPOTS, PACK, PET_H, PET_R, PET_R_IN

ROOT = Path(__file__).resolve().parents[1]
HALF_ZONE = .1025
EDGE_MARGIN = .003
# Lying options per item: (roll about the item axis in deg, resting height of the axis, half width across the axis).
# The PET bottle rests on a flat face of its octagon (half width = inscribed radius), the carton on either its
# 50 mm or 37 mm side.
LYING = {'can_slim': [(0., CAN_R, CAN_R)],
         'pet_bottle': [(0., PET_R_IN, PET_R_IN)],
         'paper_pack': [(0., PACK[0]/2, PACK[1]/2), (90., PACK[1]/2, PACK[0]/2)]}
HEIGHT = {'can_slim': CAN_H, 'pet_bottle': PET_H, 'paper_pack': PACK[2]}
# Original asset-pack shapes (half width, height, round). Only used to accept or redraw the heading, so a seed
# keeps the space, pose and heading of the distributed generator; the position is then fitted to the real item.
COURSE_SHAPES = {'can_slim': (.0265, .134, True), 'pet_bottle': (.0325, .210, True), 'paper_pack': (.0275, .095, False)}


def course_fits(item, lying, c, s):
    radius, height, round_body = COURSE_SHAPES[item]
    if lying:
        hx, hy = abs(c)*height/2 + abs(s)*radius, abs(s)*height/2 + abs(c)*radius
    else:
        hx = hy = radius if round_body else radius*(abs(c)+abs(s))
    return HALF_ZONE-EDGE_MARGIN-max(hx, hy) >= 0


def upright_half(item, c, s):
    """Half extents of the upright footprint along world X and Y for heading (c, s)."""
    if item == 'paper_pack':
        hx, hy = PACK[0]/2, PACK[1]/2
        return abs(c)*hx+abs(s)*hy, abs(s)*hx+abs(c)*hy
    radius = CAN_R if item == 'can_slim' else PET_R
    return radius, radius


def place(rng, item, space, seed):
    height = HEIGHT[item]
    lying = rng.choice([False, True])
    # The face it lies on comes from its own stream so that adding it keeps the older seeds' draws.
    roll, rest, half = random.Random(f'{seed}-{item}-roll').choice(LYING[item])
    # Sample around the footprint centre. The USD origin is the centre of the bottom face.
    while True:
        yaw = rng.uniform(-180., 180.)
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        if lying:
            hx = abs(c)*height/2 + abs(s)*half
            hy = abs(s)*height/2 + abs(c)*half
        else:
            hx, hy = upright_half(item, c, s)
        rx, ry = HALF_ZONE-EDGE_MARGIN-hx, HALF_ZONE-EDGE_MARGIN-hy
        if min(rx, ry) >= 0 and course_fits(item, lying, c, s):
            break
    sx, sy = FLOOR_SPOTS[space]
    cx = sx/1000 + rng.uniform(-rx, rx)
    cy = sy/1000 + rng.uniform(-ry, ry)
    return dict(item=item, space=space, pose='lying' if lying else 'upright',
                x_m=cx-(height*c/2 if lying else 0), y_m=cy-(height*s/2 if lying else 0),
                z_m=rest if lying else 0., yaw_deg=yaw, pitch_deg=90. if lying else 0.,
                roll_deg=roll if lying else 0.)


def draw(seed):
    rng = random.Random(seed)
    spaces = list(FLOOR_SPOTS)
    rng.shuffle(spaces)
    return [place(rng, item, space, seed) for item, space in zip(HEIGHT, spaces)]


def write(seed):
    items = draw(seed)
    directory = ROOT/'usd/rounds'
    directory.mkdir(exist_ok=True)
    stem = directory/f'round_{seed:03d}'
    stage = Usd.Stage.CreateNew(str(stem.with_suffix('.usda')))
    stage.GetRootLayer().subLayerPaths.append('../project3_world.usda')
    for i, item in enumerate(items, 1):
        prim = stage.OverridePrim(f'/World/Project3/Items/Item{i}')
        # Row-vector order: roll about the item axis, then pitch onto its side, then heading.
        pose = Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),item['roll_deg']))
        pose *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,1,0),item['pitch_deg']))
        pose *= Gf.Matrix4d().SetRotate(Gf.Rotation(Gf.Vec3d(0,0,1),item['yaw_deg']))
        pose.SetTranslateOnly(Gf.Vec3d(*(item[k] for k in ('x_m','y_m','z_m'))))
        UsdGeom.Xformable(prim).MakeMatrixXform().Set(pose)
    stage.GetRootLayer().Save()
    stem.with_suffix('.json').write_text(json.dumps({'seed':seed,'items':items},indent=2)+'\n')
    print(f'{stem.name}:', ', '.join(f"{i['item']}={i['pose']}" for i in items))


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--seed',type=int,help='omit for a new random round')
    args=parser.parse_args()
    write(args.seed if args.seed is not None else secrets.randbits(32))
