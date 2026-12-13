#!/usr/bin/env python3
"""Import the downloaded Coca-Cola can asset (2026-12-10) for tools/build_usd.py `build_can`.

Source: a folder with coke_0..5.usda + coke_N_geo.usd (0 intact, 1 a small dent, 2-4 pinched and bent, 5 crushed to
53 % height) and texture/coke_{basecolor,metallic,roughness}.png. Label texture derived from "Soda Cans - Classic 355ml"
by mark-peters (Sketchfab), CC BY-NC 4.0, non-commercial use only (textures/COKE_CAN_LICENSE.md).

The body meshes (172 k triangles each, 8.6 MB) are cut to --faces triangles with meshlab's texture-preserving quadric
edge collapse (at 14 k the mirror-like lid and neck looked crumpled in close-ups; 30 k keeps them smooth). The cut
meshes are also new topology: the source mesh rendered its label scrambled in the RTX view (white with red bits) unless
every face got its own vertices (12-10). x and y are scaled to the real can's 52.5 mm (the model is 53 mm). Written:

  usd/props/coke_can_geo.usdc  /Coke0 .. /Coke5, each with Body (indexed faceVarying st, smooth vertex normals), Tab and
                               Score (lid parts) and Collision (the model's own collision mesh); attribute
                               project3:height on /CokeN. Referenced by usd/props/can_slim.usda (tools/build_usd.py).
  textures/coke_basecolor.png, coke_metallic.png, coke_roughness.png  (resized to --texture px; the red ink of the
                               colour texture is scaled by INK_SCALE and gets G and B of INK_GB x R, linear)

  python3 tools/import_coke_can.py [SRC] [--faces 30000] [--texture 2048]      (needs pxr and meshlabserver)
"""
import argparse
import subprocess
import tempfile
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Sdf, Usd, UsdGeom, Vt

ROOT = Path(__file__).resolve().parents[1]
MODEL_R, CAN_R = .0265, .02625                  # the model's and the real can's radius (m)
# The model's red ink (linear median R .78, G 0, B .01) as glossy metal (metallic .8, roughness .05) rendered too bright
# and too saturated in the combo-161702 wrist twin (12-10, red pixels, HSV): texture x 1 value .85-.89, x .45 .69-.72,
# x .38 with G and B lifted .58-.61 (real .61-.67); saturation .98-.99 (the wrist look's contrast curve crushes small G
# and B), .84-.88 with G and B of the ink at .15 x R (real .83-.86). The ink alone is scaled here, so sim/real_look.py
# can keep the texture scale near 1 and the silver lid and bottom of the same texture stay bright aluminium. Red ink:
# PIL HSV hue < 12 or >= 240, saturation >= 150, value >= 60 (18 % of the atlas).
INK_SCALE, INK_GB = .43, .15
MLX = """<!DOCTYPE FilterScript>
<FilterScript>
 <filter name="Simplification: Quadric Edge Collapse Decimation (with texture)">
  <Param type="RichInt" value="{faces}" name="TargetFaceNum"/>
  <Param type="RichFloat" value="0" name="TargetPerc"/>
  <Param type="RichFloat" value="0.3" name="QualityThr"/>
  <Param type="RichFloat" value="1" name="Extratcoordw"/>
  <Param type="RichBool" value="true" name="PreserveBoundary"/>
  <Param type="RichFloat" value="1" name="BoundaryWeight"/>
  <Param type="RichBool" value="true" name="OptimalPlacement"/>
  <Param type="RichBool" value="true" name="PreserveNormal"/>
  <Param type="RichBool" value="true" name="PlanarQuadric"/>
  <Param type="RichBool" value="false" name="Selected"/>
 </filter>
</FilterScript>
"""


def mesh_arrays(stage, path):
    m = UsdGeom.Mesh(stage.GetPrimAtPath(path))
    return (np.array(m.GetPointsAttr().Get(), np.float32), np.array(m.GetFaceVertexCountsAttr().Get()),
            np.array(m.GetFaceVertexIndicesAttr().Get()))


def triangles(counts, idx):
    """Fan triangles of the faces as (vertex index, face-vertex index) arrays, degenerate ones dropped."""
    starts = np.concatenate([[0], np.cumsum(counts)[:-1]])
    corner = np.concatenate([np.stack([starts[counts > t + 1], starts[counts > t + 1] + t,
                                       starts[counts > t + 1] + t + 1], 1) for t in range(1, counts.max() - 1)])
    tv = idx[corner]
    keep = (tv[:, 0] != tv[:, 1]) & (tv[:, 1] != tv[:, 2]) & (tv[:, 0] != tv[:, 2])
    return tv[keep], corner[keep]


def write_ply(path, points, tris, st):
    face = np.zeros(len(tris), dtype=[('n', 'u1'), ('v', '<i4', 3), ('m', 'u1'), ('t', '<f4', 6)])
    face['n'], face['v'], face['m'], face['t'] = 3, tris, 6, st.reshape(-1, 6)
    with open(path, 'wb') as f:
        f.write((f'ply\nformat binary_little_endian 1.0\nelement vertex {len(points)}\nproperty float x\n'
                 f'property float y\nproperty float z\nelement face {len(tris)}\n'
                 f'property list uchar int vertex_indices\nproperty list uchar float texcoord\nend_header\n').encode())
        f.write(points.astype('<f4').tobytes())
        f.write(face.tobytes())


def read_ply(path):
    data = Path(path).read_bytes()
    end = data.index(b'end_header\n') + len(b'end_header\n')
    head = data[:end].decode().split('\n')
    iv = next(k for k, h in enumerate(head) if h.startswith('element vertex'))
    i_f = next(k for k, h in enumerate(head) if h.startswith('element face'))
    nv, nf = int(head[iv].split()[-1]), int(head[i_f].split()[-1])
    assert head[iv + 1:i_f] == ['property float x', 'property float y', 'property float z'], head
    points = np.frombuffer(data, '<f4', nv*3, end).reshape(nv, 3)
    face = np.frombuffer(data, [('n', 'u1'), ('v', '<i4', 3), ('m', 'u1'), ('t', '<f4', 6)], nf, end + nv*12)
    assert (face['n'] == 3).all() and (face['m'] == 6).all(), 'unexpected PLY face layout'
    assert end + nv*12 + face.nbytes == len(data), 'unexpected PLY size'
    return points.copy(), face['v'].copy(), face['t'].reshape(-1, 3, 2).copy()


def write_mesh(stage, path, points, faces, st=None, normals=False):
    mesh = UsdGeom.Mesh.Define(stage, path)
    pts = Vt.Vec3fArray.FromNumpy(np.ascontiguousarray(points, np.float32))
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr(Vt.IntArray([faces.shape[1]] * len(faces)))
    mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(np.ascontiguousarray(faces.ravel(), np.int32)))
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(pts))
    if normals:
        p = points[faces].astype(float)
        fn = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])            # area-weighted face normals
        vn = np.zeros((len(points), 3))
        for c in range(3):
            np.add.at(vn, faces[:, c], fn)
        vn /= np.maximum(np.linalg.norm(vn, axis=1, keepdims=True), 1e-20)
        mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(vn.astype(np.float32)))
        mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    if st is not None:
        values, index = np.unique(np.round(st.reshape(-1, 2), 6), axis=0, return_inverse=True)
        uv = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.faceVarying)
        uv.Set(Vt.Vec2fArray.FromNumpy(values.astype(np.float32)))
        uv.SetIndices(Vt.IntArray.FromNumpy(index.ravel().astype(np.int32)))
    return mesh


def lift_ink(img):
    """The colour texture with the red ink scaled by INK_SCALE and its G and B raised to INK_GB x R (linear)."""
    hsv = np.asarray(img.convert('HSV')).astype(int)
    ink = ((hsv[..., 0] < 12) | (hsv[..., 0] >= 240)) & (hsv[..., 1] >= 150) & (hsv[..., 2] >= 60)
    a = np.asarray(img, float)/255.
    lin = np.where(a <= .04045, a/12.92, ((a + .055)/1.055)**2.4)
    lin = np.where(ink[..., None], lin*INK_SCALE, lin)
    lin[..., 1:] = np.where(ink[..., None], np.maximum(lin[..., 1:], INK_GB*lin[..., :1]), lin[..., 1:])
    out = np.where(lin <= .0031308, 12.92*lin, 1.055*lin**(1/2.4) - .055)
    return Image.fromarray(np.round(np.clip(out, 0, 1)*255).astype(np.uint8))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('src', type=Path, nargs='?', default=Path.home()/'Downloads/isaac_assets/can')
    ap.add_argument('--faces', type=int, default=30000, help='body triangles after the cut')
    ap.add_argument('--texture', type=int, default=2048, help='texture size (px)')
    args = ap.parse_args()
    out = ROOT/'usd/props/coke_can_geo.usdc'
    out.unlink(missing_ok=True)
    geo = Usd.Stage.CreateNew(str(out))
    UsdGeom.SetStageUpAxis(geo, UsdGeom.Tokens.z); UsdGeom.SetStageMetersPerUnit(geo, 1.)
    geo.GetRootLayer().documentation = ('Coca-Cola can shapes for usd/props/can_slim.usda (tools/import_coke_can.py). Label '
                                        'texture derived from "Soda Cans - Classic 355ml" by mark-peters (Sketchfab), '
                                        'CC BY-NC 4.0, non-commercial use only.')
    scale = np.array([CAN_R/MODEL_R, CAN_R/MODEL_R, 1.], np.float32)
    with tempfile.TemporaryDirectory() as tmp:
        mlx = Path(tmp)/'cut.mlx'
        mlx.write_text(MLX.format(faces=args.faces))
        for k in range(6):
            stage = Usd.Stage.Open(str(args.src/f'coke_{k}_geo.usd'))
            points, counts, idx = mesh_arrays(stage, '/coke/can/geo')
            st = np.array(UsdGeom.PrimvarsAPI(stage.GetPrimAtPath('/coke/can/geo')).GetPrimvar('st').Get(), np.float32)
            tv, corner = triangles(counts, idx)
            write_ply(Path(tmp)/'in.ply', points, tv, st[corner])
            subprocess.run(['meshlabserver', '-i', f'{tmp}/in.ply', '-o', f'{tmp}/out.ply', '-m', 'wt', '-s', str(mlx)],
                           check=True, capture_output=True)
            cut_points, cut_tris, cut_st = read_ply(Path(tmp)/'out.ply')
            root = UsdGeom.Xform.Define(geo, f'/Coke{k}')
            root.GetPrim().CreateAttribute('project3:height', Sdf.ValueTypeNames.Float).Set(float(cut_points[:, 2].max()))
            write_mesh(geo, f'/Coke{k}/Body', cut_points*scale, cut_tris, cut_st, normals=True)
            for name, prim in (('tab', 'Tab'), ('score', 'Score')):
                p, c, i = mesh_arrays(stage, f'/coke/can/{name}')
                assert (c == 4).all()
                write_mesh(geo, f'/Coke{k}/{prim}', p*scale, i.reshape(-1, 4))
            p, c, i = mesh_arrays(stage, '/coke/can/collision')
            assert (c == 3).all()
            write_mesh(geo, f'/Coke{k}/Collision', p*scale, i.reshape(-1, 3))
            print(f'coke_{k}: {len(tv)} -> {len(cut_tris)} triangles, {len(cut_points)} points, '
                  f'height {cut_points[:, 2].max()*1000:.1f} mm')
    geo.GetRootLayer().Save()
    print(out, f'{out.stat().st_size/1e6:.1f} MB')
    for name in ('basecolor', 'metallic', 'roughness'):
        img = Image.open(args.src/f'texture/coke_{name}.png')
        img = img.convert('RGB' if name == 'basecolor' else 'L').resize((args.texture, args.texture), Image.LANCZOS)
        if name == 'basecolor':
            img = lift_ink(img)
        img.save(ROOT/f'textures/coke_{name}.png', optimize=True)
        print(f'textures/coke_{name}.png {img.size} {img.mode}')


if __name__ == '__main__':
    main()
