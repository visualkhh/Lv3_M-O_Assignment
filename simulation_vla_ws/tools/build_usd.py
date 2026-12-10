"""Build the Project 3 (recycling sort) USD assets for Isaac Sim.

Units: metres, Z up, kilograms. World origin = lower-left corner of the taped field,
+X right, +Y up on the common-map drawing (same as Project 2).
Run with any Python that has `usd-core` (pip install usd-core):  python tools/build_usd.py
"""
import math
from pathlib import Path
import random
from pxr import Gf, Kind, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt

ROOT = Path(__file__).resolve().parent.parent
USD = ROOT / 'usd'
MM = 0.001

# ---------------------------------------------------------------- common map (mm)
OUTER_C = (2400, 2000)  # taped floor, closed panel perimeter inside tape
WALL_SEGMENTS = [
    ('S1', 75, 45, 825, 45),
    ('S2', 825, 45, 1575, 45),
    ('S3', 1575, 45, 2325, 45),
    ('N1', 75, 1955, 825, 1955),
    ('N2', 825, 1955, 1575, 1955),
    ('N3', 1575, 1955, 2325, 1955),
    ('W1', 75, 45, 75, 795),
    ('W2', 75, 795, 75, 1205),
    ('W3', 75, 1205, 75, 1955),
    ('E1', 2325, 45, 2325, 795),
    ('E2', 2325, 795, 2325, 1205),
    ('E3', 2325, 1205, 2325, 1955),
    ('I1', 1575, 45, 1575, 455),
    ('I2', 825, 1545, 825, 1955),
]
WALL_T, INNER_H = 30, 380
FLOOR_SPOTS = {'Space1': (800,950), 'Space2': (1150,1430), 'Space3': (1350,790)}
BINS = [('BinCan','can',2200,500), ('BinPet','pet',2200,1000), ('BinPaper','paper',2200,1500)]
BIN_TAG = {'can':30, 'pet':31, 'paper':32}
DEFAULT_ITEMS = [('Item1','can_slim','Space1'), ('Item2','pet_bottle','Space2'), ('Item3','paper_pack','Space3')]
OBSTACLES = {'bypass': (1630,1080,0), 'blocking': (1920,1000,90)}
START = (100,100,750,900)
ROBOT_START = (550,550,0)

COLORS = {'wall': (0.85, 0.85, 0.82), 'floor': (0.55, 0.55, 0.55), 'stand': (0.78, 0.74, 0.66),
          'can': (0.80, 0.04, 0.05), 'can_lid': (0.72, 0.74, 0.76), 'pet': (0.85, 0.90, 0.93),
          'pet_label': (0.62, 0.84, 0.92), 'pet_cap': (0.85, 0.08, 0.10), 'pet_collar': (0.95, 0.95, 0.95),
          'paper': (0.96, 0.80, 0.08), 'paper_band': (0.42, 0.20, 0.10),
          'bin_can': (0.55, 0.57, 0.60), 'bin_pet': (0.25, 0.50, 0.85), 'bin_paper': (0.80, 0.65, 0.40),
          'start': (0.30, 0.60, 0.95), 'obstacle': (0.66, 0.53, 0.33)}


def new_stage(path, default):
    stage = Usd.Stage.CreateNew(str(path))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, '/' + default)
    stage.SetDefaultPrim(root.GetPrim())
    Usd.ModelAPI(root.GetPrim()).SetKind(Kind.Tokens.component)
    return stage, root


def material(stage, scope, name, rgb, opacity=1.0, roughness=0.6, metallic=0.0):
    mat = UsdShade.Material.Define(stage, f'{scope}/{name}')
    sh = UsdShade.Shader.Define(stage, f'{scope}/{name}/Surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    if opacity < 1:
        sh.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(opacity)
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return mat


def textured_material(stage, scope, name, tex_rel, rgb, roughness=0.6, metallic=0.0, alpha=False, glow=None):
    """UsdPreviewSurface whose colour comes from a texture (mesh primvar st). The diffuseColor input keeps rgb as an
    authored value too, so sim/project3_teacher.py still finds the shader (its tint is ignored while connected).
    alpha: the texture's alpha is the opacity (clear plastic; ior 1 as the PetClear look of sim/real_look.py, whose
    render settings turn on fractional cutout opacity). glow: (scale, bias) of a second read of the texture used as
    the emissive colour (light that comes through clear plastic, which a diffuse surface cannot show)."""
    mat = UsdShade.Material.Define(stage, f'{scope}/{name}')
    reader = UsdShade.Shader.Define(stage, f'{scope}/{name}/St')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex = UsdShade.Shader.Define(stage, f'{scope}/{name}/Texture')
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex_rel)
    tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
    for k in ('wrapS', 'wrapT'):
        tex.CreateInput(k, Sdf.ValueTypeNames.Token).Set('repeat')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
    tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
    sh = UsdShade.Shader.Define(stage, f'{scope}/{name}/Surface')
    sh.CreateIdAttr('UsdPreviewSurface')
    sh.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    sh.GetInput('diffuseColor').ConnectToSource(tex.ConnectableAPI(), 'rgb')
    sh.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(roughness)
    sh.CreateInput('metallic', Sdf.ValueTypeNames.Float).Set(metallic)
    if alpha:
        tex.CreateOutput('a', Sdf.ValueTypeNames.Float)
        sh.CreateInput('opacity', Sdf.ValueTypeNames.Float).ConnectToSource(tex.ConnectableAPI(), 'a')
        sh.CreateInput('ior', Sdf.ValueTypeNames.Float).Set(1.0)
    if glow is not None:
        g = UsdShade.Shader.Define(stage, f'{scope}/{name}/Glow')
        g.CreateIdAttr('UsdUVTexture')
        g.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex_rel)
        g.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
        for k in ('wrapS', 'wrapT'):
            g.CreateInput(k, Sdf.ValueTypeNames.Token).Set('repeat')
        g.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
        g.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(glow[0], glow[0], glow[0], 1.))
        g.CreateInput('bias', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(glow[1], glow[1], glow[1], 0.))
        g.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
        sh.CreateInput('emissiveColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(g.ConnectableAPI(), 'rgb')
    mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), 'surface')
    return mat


def glass_material(stage, scope, name, tint=(.93, .97, 1.), frosting=.05):
    """Clear plastic. UsdPreviewSurface opacity renders opaque white in the RTX real-time view used by the teacher
    (2026-12-07, tools/render_items.py, also with fractional cutout); OmniGlass (MDL, thin-walled) is see-through."""
    mat = UsdShade.Material.Define(stage, f'{scope}/{name}')
    sh = UsdShade.Shader.Define(stage, f'{scope}/{name}/Shader')
    sh.CreateImplementationSourceAttr(UsdShade.Tokens.sourceAsset)
    sh.SetSourceAsset('OmniGlass.mdl', 'mdl')
    sh.SetSourceAssetSubIdentifier('OmniGlass', 'mdl')
    sh.CreateInput('glass_color', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*tint))
    sh.CreateInput('glass_ior', Sdf.ValueTypeNames.Float).Set(1.45)
    sh.CreateInput('thin_walled', Sdf.ValueTypeNames.Bool).Set(True)
    sh.CreateInput('frosting_roughness', Sdf.ValueTypeNames.Float).Set(frosting)
    for output in (mat.CreateSurfaceOutput('mdl'), mat.CreateDisplacementOutput('mdl'), mat.CreateVolumeOutput('mdl')):
        output.ConnectToSource(sh.ConnectableAPI(), 'out')
    return mat


def physics_material(stage, path, static_f, dynamic_f, restitution=0.0):
    mat = UsdShade.Material.Define(stage, path)
    api = UsdPhysics.MaterialAPI.Apply(mat.GetPrim())
    api.CreateStaticFrictionAttr(static_f)
    api.CreateDynamicFrictionAttr(dynamic_f)
    api.CreateRestitutionAttr(restitution)
    return mat


def bind(prim, mat, purpose=None):
    api = UsdShade.MaterialBindingAPI.Apply(prim)
    if purpose:
        api.Bind(mat, UsdShade.Tokens.weakerThanDescendants, purpose)
    else:
        api.Bind(mat)


def box(stage, path, center, size, mat=None, collide=True):
    """Axis-aligned box from a unit cube (centre and size in metres)."""
    cube = UsdGeom.Cube.Define(stage, path)
    cube.CreateSizeAttr(1.0)
    cube.AddTranslateOp().Set(Gf.Vec3d(*center))
    cube.AddScaleOp().Set(Gf.Vec3f(*size))
    if mat:
        bind(cube.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(cube.GetPrim())
    return cube


def tag_quad(stage, path, center, normal_axis, tex_rel, side=0.060):
    """Textured AprilTag square (white quiet zone included). normal_axis: '+X' or '-Y' etc. (local).
    UVs are laid out so the image reads correctly when looking at the face against its normal."""
    h = side / 2
    # (right, up) unit vectors seen by a viewer looking at the face
    right = {'+X': (0, 1, 0), '-X': (0, -1, 0), '+Y': (-1, 0, 0), '-Y': (1, 0, 0)}[normal_axis]
    nvec = {'+X': (1, 0, 0), '-X': (-1, 0, 0), '+Y': (0, 1, 0), '-Y': (0, -1, 0)}[normal_axis]
    c, r, u = Gf.Vec3f(*center), Gf.Vec3f(*right), Gf.Vec3f(0, 0, 1)
    pts = [c - r * h - u * h, c + r * h - u * h, c + r * h + u * h, c - r * h + u * h]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts)
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateNormalsAttr([Gf.Vec3f(*nvec)] * 4)
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
    st.Set([(0, 0), (1, 0), (1, 1), (0, 1)])
    mat = UsdShade.Material.Define(stage, path + '_Mat')
    reader = UsdShade.Shader.Define(stage, path + '_Mat/St')
    reader.CreateIdAttr('UsdPrimvarReader_float2')
    reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
    tex = UsdShade.Shader.Define(stage, path + '_Mat/Tex')
    tex.CreateIdAttr('UsdUVTexture')
    tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(tex_rel)
    tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('sRGB')
    tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
    tex.CreateOutput('rgb', Sdf.ValueTypeNames.Float3)
    surf = UsdShade.Shader.Define(stage, path + '_Mat/Surface')
    surf.CreateIdAttr('UsdPreviewSurface')
    surf.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
    surf.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(1.0)
    mat.CreateSurfaceOutput().ConnectToSource(surf.ConnectableAPI(), 'surface')
    bind(mesh.GetPrim(), mat)
    return mesh


def tex_path(tid):
    return f'../../textures/tag36h11_{tid:05d}.png'


# ---------------------------------------------------------------- props
def build_stand():
    stage, root = new_stage(USD / 'props/item_stand.usda', 'ItemStand')
    root.GetPrim().SetDocumentation('Item stand 205 x 205 x 70 mm (static). Origin: bottom centre. Front face (tag) = +X.')
    mat = material(stage, '/ItemStand/Looks', 'Stand', COLORS['stand'])
    pm = physics_material(stage, '/ItemStand/Looks/StandPhysics', 0.6, 0.5)
    body = box(stage, '/ItemStand/Body', (0, 0, 0.035), (0.205, 0.205, 0.070), mat)
    bind(body.GetPrim(), pm, 'physics')
    vs = root.GetPrim().GetVariantSets().AddVariantSet('tagId')
    for tid in (21, 22, 23):
        vs.AddVariant(f'id{tid}')
        vs.SetVariantSelection(f'id{tid}')
        with vs.GetVariantEditContext():
            tag_quad(stage, '/ItemStand/Tag', (0.1025 + 0.0005, 0, 0.035), '+X', tex_path(tid))
    vs.AddVariant('none')
    vs.SetVariantSelection('id21')
    stage.GetRootLayer().Save()


def build_bin():
    stage, root = new_stage(USD / 'props/recycle_bin.usda', 'RecycleBin')
    root.GetPrim().SetDocumentation(
        'Sorting bin: outside 196 (X, depth) x 246 (Y, width) mm, walls/floor 3 mm, back and side walls 160 mm, '
        'front lip 25 mm on the +X side. Origin: bottom centre. Tag on the inner back wall, centre 100 mm high.')
    pm = physics_material(stage, '/RecycleBin/Looks/BinPhysics', 0.5, 0.4)
    D, Wd, T, H, HF = 0.196, 0.246, 0.003, 0.160, 0.025
    parts = {
        'Floor': ((0, 0, T / 2), (D, Wd, T)),
        'Back': ((-D / 2 + T / 2, 0, H / 2), (T, Wd, H)),
        'Left': ((0, Wd / 2 - T / 2, H / 2), (D, T, H)),
        'Right': ((0, -Wd / 2 + T / 2, H / 2), (D, T, H)),
        'FrontLip': ((D / 2 - T / 2, 0, HF / 2), (T, Wd - 2 * T, HF)),
    }
    vs = root.GetPrim().GetVariantSets().AddVariantSet('binType')
    for kind in ('can', 'pet', 'paper'):
        vs.AddVariant(kind)
        vs.SetVariantSelection(kind)
        with vs.GetVariantEditContext():
            mat = material(stage, '/RecycleBin/Looks', 'Shell_' + kind, COLORS['bin_' + kind])
            for name, (c, s) in parts.items():
                prim = stage.OverridePrim(f'/RecycleBin/{name}')
                bind(prim, mat)
            tag_quad(stage, '/RecycleBin/Tag', (-D / 2 + T + 0.0005, 0, 0.100), '+X', tex_path(BIN_TAG[kind]))
    vs.SetVariantSelection('can')
    for name, (c, s) in parts.items():
        b = box(stage, f'/RecycleBin/{name}', c, s)
        bind(b.GetPrim(), pm, 'physics')
    stage.GetRootLayer().Save()


def rigid_root(stage, root, mass):
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(mass)


# ---------------------------------------------------------------- floor items (measured, 2026-12-02)
# Pokemon soda 220 mL (user, 2026-12-07; was taken as a 170 mm pentagon on 12-02): octagonal body, 52.8 mm between
#   opposite corners (48.8 mm between faces), 173 mm tall: body with shoulder and neck 128 mm, red cap 25 mm, clear
#   plastic sport nozzle 20 mm. Shoulder 105-118 mm, white collar 124-128 mm, label 5-108 mm (photo with a ruler,
#   2026-12-10; was 95 / 115 mm from the wrist photos); red cap diameter estimated from the photo (about 35 mm).
#   The clear dust cover holds a white spout with a red tip.
# Coca-Cola slim can 250 mL: diameter 52.5 mm, height 133 mm.
# Chocoemong / matcha-emong carton 190 mL: 48 (X) x 34 (Y) x 120 (Z) mm (PACK).
# Masses are estimates for empty items until weighed.
PET_SIDES = 8
PET_WIDTH = 0.0528                               # between opposite corners of the octagon (2 R)
PET_R = PET_WIDTH / 2                            # circumscribed radius 26.4 mm
PET_R_IN = PET_R * math.cos(math.pi / PET_SIDES)  # inscribed radius 24.4 mm = resting height when lying on a face
PET_BODY_TOP, PET_SHOULDER_TOP, PET_COLLAR = 0.105, 0.118, (0.124, 0.128, 0.0180)
PET_LABEL = (0.005, 0.108)
PET_CAP, PET_NOZZLE = (0.128, 0.153, 0.0175), (0.153, 0.173, 0.0115)   # nozzle = the clear dust cover
PET_SPOUT, PET_SPOUT_TIP = (0.153, 0.169, 0.0075), (0.169, 0.1705, 0.0030)
PET_H = PET_NOZZLE[1]
PET_SEGMENTS = 64                                # ring vertices: 64 hits every octagon corner (22.5 + 45 k deg)
CAN_R, CAN_H = 0.02625, 0.133
PACK = (0.048, 0.034, 0.120)                     # user, 2026-12-09 (was 50 x 37 x 118)
ITEM_MASS = {'can_slim': 0.007, 'pet_bottle': 0.034, 'paper_pack': 0.010}   # weighed by the user 2026-12-09 (was 11 / 15 / 10 g)


def body_radius(phi):
    """Radius of the regular PET polygon (flat faces normal to 0, 45, ... deg, vertices between them) at angle phi.
    A flat face points along +X, so the bottle rests on it when lying (pitch 90 deg about Y)."""
    half = math.pi / PET_SIDES
    sector = ((phi + half) % (2 * half)) - half
    return PET_R_IN / math.cos(sector)


def ring_mesh(rings, n=60, caps=True):
    """rings: list of (z, radius_fn(phi)) from bottom to top; returns points, counts, indices (closed ends if caps)."""
    pts, counts, idx = [], [], []
    for z, radius in rings:
        for k in range(n):
            a = 2 * math.pi * k / n
            r = radius(a)
            pts.append(Gf.Vec3f(r * math.cos(a), r * math.sin(a), z))
    for i in range(len(rings) - 1):
        for k in range(n):
            a, b = i * n + k, i * n + (k + 1) % n
            counts.append(4); idx += [a, b, b + n, a + n]
    if not caps:
        return pts, counts, idx
    bottom = len(pts); pts.append(Gf.Vec3f(0, 0, rings[0][0]))
    top = len(pts); pts.append(Gf.Vec3f(0, 0, rings[-1][0]))
    base = (len(rings) - 1) * n
    for k in range(n):
        counts.append(3); idx += [bottom, (k + 1) % n, k]
        counts.append(3); idx += [top, base + k, base + (k + 1) % n]
    return pts, counts, idx


def mesh_prim(stage, path, rings, mat, collide=None, pm=None, n=60, uv=None, caps=True):
    """uv: (z0, z1) mapped to texture v 0..1 (u = angle around the axis from +X): faceVarying st for a wrap-around
    print; the end caps take v of their ring. Or a function (angle, z, part, xy) -> (u, v) with part 'side' (angle
    0..2 pi, xy None) or 'top' / 'bottom' (angle None, xy the cap vertex)."""
    pts, counts, idx = ring_mesh(rings, n, caps)
    segments = n    # n is reused below for the face normals
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts); mesh.CreateFaceVertexCountsAttr(counts); mesh.CreateFaceVertexIndicesAttr(idx)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(pts))
    if not caps:
        mesh.CreateDoubleSidedAttr(True)    # open tube (label): its inside shows through the clear bottle
    # Smooth vertex normals: without them the renderer shades every facet flat and the dented shapes look
    # blocky in the wrist camera.
    normals = [Gf.Vec3f(0, 0, 0) for _ in pts]
    start = 0
    for count in counts:
        face = idx[start:start + count]
        a, b, c = (Gf.Vec3f(pts[i]) for i in face[:3])
        n = Gf.Cross(b - a, c - a)
        for i in face:
            normals[i] += n
        start += count
    mesh.CreateNormalsAttr([v.GetNormalized() if v.GetLength() > 0 else Gf.Vec3f(0, 0, 1) for v in normals])
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    if uv is not None:
        if callable(uv):
            fn = uv
        else:
            z0, z1 = uv
            fn = lambda a, z, part, xy: (a / (2 * math.pi) if part == 'side' else .5, (z - z0) / (z1 - z0))
        st = []
        for i in range(len(rings) - 1):
            lo, hi = rings[i][0], rings[i + 1][0]
            for k in range(segments):
                a0, a1 = 2 * math.pi * k / segments, 2 * math.pi * (k + 1) / segments
                st += [Gf.Vec2f(*fn(a0, lo, 'side', None)), Gf.Vec2f(*fn(a1, lo, 'side', None)),
                       Gf.Vec2f(*fn(a1, hi, 'side', None)), Gf.Vec2f(*fn(a0, hi, 'side', None))]
        base, bottom, top = (len(rings) - 1) * segments, len(pts) - 2, len(pts) - 1
        for k in range(segments if caps else 0):
            k1 = (k + 1) % segments
            for part, face in (('bottom', (bottom, k1, k)), ('top', (top, base + k, base + k1))):
                st += [Gf.Vec2f(*fn(None, pts[i][2], part, (pts[i][0], pts[i][1]))) for i in face]
        UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray,
                                                UsdGeom.Tokens.faceVarying).Set(st)
    if mat is not None:
        bind(mesh.GetPrim(), mat)
    if collide:
        UsdPhysics.CollisionAPI.Apply(mesh.GetPrim())
        UsdPhysics.MeshCollisionAPI.Apply(mesh.GetPrim()).CreateApproximationAttr(collide)
        bind(mesh.GetPrim(), pm, 'physics')
    return mesh


def disc_prim(stage, path, z, radius, mat, half, n=60, up=True):
    """Flat round (radius(phi)) textured disc at height z, visual only, facing +Z (up) or -Z. st maps x and y in
    -half..half to 0..1 (texture row 0 = +Y, image right = +X seen from above)."""
    ring = [(radius(a) * math.cos(a), radius(a) * math.sin(a)) for a in (2 * math.pi * k / n for k in range(n))]
    pts = [Gf.Vec3f(0, 0, z)] + [Gf.Vec3f(x, y, z) for x, y in ring]
    idx = []
    for k in range(n):
        a, b = 1 + k, 1 + (k + 1) % n
        idx += [0, a, b] if up else [0, b, a]
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr(pts); mesh.CreateFaceVertexCountsAttr([3] * n); mesh.CreateFaceVertexIndicesAttr(idx)
    mesh.CreateSubdivisionSchemeAttr(UsdGeom.Tokens.none)
    mesh.CreateExtentAttr(UsdGeom.PointBased.ComputeExtent(pts))
    mesh.CreateDoubleSidedAttr(True)
    mesh.CreateNormalsAttr([Gf.Vec3f(0, 0, 1 if up else -1)] * len(pts))
    mesh.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
    st = [Gf.Vec2f((p[0] / half + 1) / 2, (p[1] / half + 1) / 2) for p in pts]
    UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex).Set(st)
    bind(mesh.GetPrim(), mat)
    return mesh


def cylinder(stage, path, z0, z1, radius, mat, pm=None):
    cyl = UsdGeom.Cylinder.Define(stage, path)
    cyl.CreateRadiusAttr(radius); cyl.CreateHeightAttr(z1 - z0); cyl.CreateAxisAttr('Z')
    cyl.AddTranslateOp().Set(Gf.Vec3d(0, 0, (z0 + z1) / 2))
    bind(cyl.GetPrim(), mat)
    if pm is not None:
        UsdPhysics.CollisionAPI.Apply(cyl.GetPrim())
        bind(cyl.GetPrim(), pm, 'physics')
    return cyl


# Damaged items (notice 6: damage and deformation are random). Each prop keeps its intact parts and four
# damaged shapes, all tagged with project3:condition. Only the intact parts are visible and collide by
# default; sim/project3_teacher.py --damage enables one condition per trial. Dents only move the surface
# inwards, so every shape stays inside the intact bounds used by tools/draw_round.py.
DAMAGE = ('dented_1', 'dented_2', 'crushed_1', 'crushed_2')
# Height fraction of the crushed shapes (only the crushed_* names use it): the can down to 35-58 % (more than
# half flattened), the carton squeezed by 2-30 %: one light (85-98 %) and one stronger (70-85 %) shape.
CRUSH = {'can': {n: (.35, .58) for n in DAMAGE},
         'paper': {'dented_1': (1., 1.), 'dented_2': (1., 1.), 'crushed_1': (.85, .98), 'crushed_2': (.70, .85)}}


def np_interp(x, xs, ys):
    for (x0, y0), (x1, y1) in zip(zip(xs, ys), zip(xs[1:], ys[1:])):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / max(x1 - x0, 1e-12)
    return ys[-1]


def ring_levels(height, step=.003):
    return [0., .002] + [k * step for k in range(1, int(height / step))] + [height - .002, height]


def damage_field(kind, seed, height, radius, crush=(.45, .58)):
    """Damaged shape: returns (crushed height, inward displacement d(phi, z) >= 0 in metres).

    dented: 2-3 local dents, full height. crushed: squashed top to bottom to a height fraction drawn from crush,
    with accordion folds, a slight sideways squeeze and dents. Deterministic per seed. The real items
    (user, 2026-12-04): the can may be crushed by more than half, the carton only by 2-30 %."""
    rng = random.Random(seed)
    scale = rng.uniform(*crush) if kind.startswith('crushed') else 1.
    top = height * scale
    dents = [(rng.uniform(-math.pi, math.pi), rng.uniform(.25, .8) * top, rng.uniform(.003, .007),
              rng.uniform(.010, .018), rng.uniform(.008, .016)) for _ in range(rng.randint(2, 3))]
    folds = squeeze = []
    if kind.startswith('crushed'):
        # Folds and sideways squeeze grow with the crush: full for a can flattened by half, about a fifth for a
        # carton squeezed by 10 %.
        k = min(1., (1 - scale) / .45)
        folds = [(rng.randint(3, 5), k*rng.uniform(.004, .007), rng.randint(2, 4), rng.uniform(0, math.tau), rng.uniform(0, 1))]
        squeeze = [(rng.uniform(0, math.pi), k*rng.uniform(.08, .15))]

    def field(a, z):
        ramp = min(1., max(0., (z - .005) / .008), max(0., (top - .005 - z) / .008))
        out = 0.
        for a0, z0, depth, st, sz in dents:
            da = (a - a0 + math.pi) % math.tau - math.pi
            out += depth * math.exp(-(da * radius / st) ** 2 - ((z - z0) / sz) ** 2)
        for count, depth, lobes, phase, shift in folds:
            # Accordion: rings of inward creases, deeper on a few lobes around the body.
            out += depth * math.sin(math.pi * (count * z / top + shift)) ** 2 * (.6 + .4 * math.cos(lobes * a + phase))
        for a0, amount in squeeze:
            out += radius * amount * math.cos(a - a0) ** 2
        return out * ramp
    return top, field


def end_profile(z, top, height, profile):
    """Keep the rolled bottom and the necked top of the intact body when the middle is squashed."""
    if z < .006:
        return profile(z)
    if z > top - .012:
        return profile(height - (top - z))
    return profile(.5 * height)


def ring_volume(rings, n):
    pts, counts, idx = ring_mesh(rings, n)
    volume, start = 0., 0
    for count in counts:
        face = idx[start:start + count]
        for k in range(1, count - 1):
            a, b, c = (Gf.Vec3d(pts[face[0]]), Gf.Vec3d(pts[face[k]]), Gf.Vec3d(pts[face[k + 1]]))
            volume += a * Gf.Cross(b, c) / 6
        start += count
    return abs(volume)


def tag_condition(prim, condition):
    prim.CreateAttribute('project3:condition', Sdf.ValueTypeNames.Token).Set(condition)


def damaged_group(stage, root, name):
    group = UsdGeom.Xform.Define(stage, f'{root}/Damaged/{name}')
    tag_condition(group.GetPrim(), name)
    group.MakeInvisible()
    return str(group.GetPath())


def damaged_collider(stage, group, rings, pm, n):
    """Concave collision for the damaged shape, disabled until the condition is selected."""
    mesh = mesh_prim(stage, group + '/Collision', rings, None, 'convexDecomposition', pm, n=n)
    UsdGeom.Imageable(mesh).CreatePurposeAttr(UsdGeom.Tokens.guide)
    UsdPhysics.CollisionAPI(mesh.GetPrim()).CreateCollisionEnabledAttr(False)


def can_lid(stage, path, top, alu, dark):
    """Visual lid at height top (2026-12-07, real can photos): a 3 mm rolled rim (chime) round a panel recessed 3 mm,
    the pull tab and the open drink hole. Satin aluminium, not mirror-like: metallic 0.9 rendered white in sim."""
    r_out, r_in = CAN_R - .0015, CAN_R - .0045
    mesh_prim(stage, path + '/Rim', [(top - .004, lambda a: r_out), (top, lambda a: r_out), (top, lambda a: r_in),
                                     (top - .003, lambda a: r_in)], alu, n=64)
    tab = box(stage, path + '/Tab', (.004, 0., top - .003 + .0006), (.019, .009, .0012), alu, collide=False)
    hole = cylinder(stage, path + '/Hole', top - .003, top - .0028, .006, dark)
    hole.AddScaleOp().Set(Gf.Vec3f(1., .75, 1.))
    hole.GetPrim().GetAttribute('xformOp:translate').Set(Gf.Vec3d(-.0095, 0., top - .0029))
    return tab


def build_can():
    stage, root = new_stage(USD / 'props/can_slim.usda', 'CanSlim')
    root.GetPrim().SetDocumentation(
        'Coca-Cola slim can 250 mL (empty): diameter 52.5 mm, height 133 mm, about 11 g (estimate). '
        'Printed body from the real photos (textures/can_photo.jpg, tools/make_photo_textures.py); bare aluminium '
        'drawn bottom with its dome ring and necked top; lid with rim, recessed panel, tab and drink hole. '
        'Origin: bottom centre.')
    rigid_root(stage, root, ITEM_MASS['can_slim'])
    pm = physics_material(stage, '/CanSlim/Looks/CanPhysics', 0.4, 0.3)
    # Material names kept (CokeRed, Aluminium): sim/project3_teacher.py randomises by name.
    red = textured_material(stage, '/CanSlim/Looks', 'CokeRed', '../../textures/can_photo.jpg', COLORS['can'],
                            roughness=0.3, metallic=0.5)
    lid = material(stage, '/CanSlim/Looks', 'Aluminium', (.55, .56, .58), roughness=0.38, metallic=0.6)
    dome = material(stage, '/CanSlim/Looks', 'DomeRing', (.30, .30, .32), roughness=0.45, metallic=0.5)
    dark = material(stage, '/CanSlim/Looks', 'Hole', (.02, .02, .02), roughness=0.9)
    r = lambda v: (lambda _: v)
    # Body with the drawn bottom and the necked top; the whole outline is convex.
    mesh_prim(stage, '/CanSlim/Body', [(0.0, r(CAN_R - 0.004)), (0.005, r(CAN_R)), (CAN_H - 0.010, r(CAN_R)),
                                       (CAN_H - 0.004, r(CAN_R - 0.0015))], red, 'convexHull', pm, uv=(0., CAN_H))
    # Bare aluminium neck and drawn bottom as their own visual sleeves (0.3 mm out) in the lid's metal: the body
    # texture's grey bands took the red print's tint (cyan) and its paint-like finish.
    mesh_prim(stage, '/CanSlim/NeckMetal', [(CAN_H - .0098, r(CAN_R + .0003)), (CAN_H - .0040, r(CAN_R - .0012))], lid,
              caps=False)
    mesh_prim(stage, '/CanSlim/BaseMetal', [(.0003, r(CAN_R - .0037)), (.0050, r(CAN_R + .0003)),
                                            (.0056, r(CAN_R + .0003))], lid, caps=False)
    lid_group = UsdGeom.Xform.Define(stage, '/CanSlim/Lid')
    can_lid(stage, '/CanSlim/Lid', CAN_H, lid, dark)
    # Bottom dome seen on a lying can: darker standing ring and the lighter dome inside it (visual, 0.3 mm out).
    bottom = UsdGeom.Xform.Define(stage, '/CanSlim/BottomDome')
    cylinder(stage, '/CanSlim/BottomDome/Ring', -.0004, -.0002, CAN_R - .008, dome)
    cylinder(stage, '/CanSlim/BottomDome/Dome', -.0006, -.0004, CAN_R - .0115, lid)
    for prim in (stage.GetPrimAtPath('/CanSlim/Body'), lid_group.GetPrim(), bottom.GetPrim(),
                 stage.GetPrimAtPath('/CanSlim/NeckMetal'), stage.GetPrimAtPath('/CanSlim/BaseMetal')):
        tag_condition(prim, 'intact')
    can_profile = lambda z: CAN_R + float(np_interp(z, [0, .005, CAN_H - .010, CAN_H - .004, CAN_H],
                                                    [-.004, 0, 0, -.0015, -.0015]))
    intact_volume = ring_volume([(z, (lambda a, z=z: can_profile(z))) for z in ring_levels(CAN_H)], 64)
    for name in DAMAGE:
        group = damaged_group(stage, '/CanSlim', name)
        top, field = damage_field(name, 11 + DAMAGE.index(name), CAN_H, CAN_R, CRUSH['can'][name])
        stage.GetPrimAtPath(group).CreateAttribute('project3:height', Sdf.ValueTypeNames.Float).Set(top)
        rings = [(z, (lambda a, z=z: max(end_profile(z, top, CAN_H, can_profile) - field(a, z),
                                         .55*end_profile(z, top, CAN_H, can_profile))))
                 for z in ring_levels(top - .004)]   # the lid covers the top 4 mm (no z-fighting)
        mesh_prim(stage, group + '/Body', rings, red, n=64, uv=(0., top))   # the print squashed with the can
        damaged_collider(stage, group, rings, pm, 64)
        UsdGeom.Xform.Define(stage, group + '/Lid')
        can_lid(stage, group + '/Lid', top, lid, dark)
        UsdGeom.Xform.Define(stage, group + '/BottomDome')
        cylinder(stage, group + '/BottomDome/Ring', -.0004, -.0002, CAN_R - .008, dome)
        cylinder(stage, group + '/BottomDome/Dome', -.0006, -.0004, CAN_R - .0115, lid)
        print(f'  can {name}: height {top*1000:.0f} mm, volume {ring_volume(rings, 64)/intact_volume*100:.0f} % of intact')
    stage.GetRootLayer().Save()


def build_pet():
    stage, root = new_stage(USD / 'props/pet_bottle.usda', 'PetBottle')
    root.GetPrim().SetDocumentation(
        'Pokemon soda 220 mL PET (empty): octagonal body 52.8 mm between corners, 48.8 mm between faces, '
        'total height 173 mm (body 128, red cap 25, clear sport nozzle 20), about 15 g (estimate). Clear body '
        '(OmniGlass), printed label from the real photos (textures/pet_label_photo.jpg, 5-108 mm), white spout with '
        'a red tip under the clear dust cover. The petal bottom and the cover top are photo discs '
        '(textures/pet_bottom_photo.png, pet_cap_photo.jpg). A flat face points along +X so the bottle '
        'rests on it when lying (pitch 90 deg about Y). Origin: bottom centre.')
    rigid_root(stage, root, ITEM_MASS['pet_bottle'])
    pm = physics_material(stage, '/PetBottle/Looks/PetPhysics', 0.5, 0.4)
    clear = glass_material(stage, '/PetBottle/Looks', 'Plastic')
    label = textured_material(stage, '/PetBottle/Looks', 'Label', '../../textures/pet_label_photo.jpg', COLORS['pet_label'],
                              roughness=0.45)
    shrink = lambda s: (lambda a: s * body_radius(a))
    neck = PET_COLLAR[2] - 0.003
    blend = lambda t: (lambda a: (1 - t) * body_radius(a) + t * neck)
    body = [(0.0, shrink(0.92)), (0.004, shrink(1.0)), (PET_BODY_TOP, shrink(1.0)),
            (PET_BODY_TOP + 0.010, blend(0.55)), (PET_SHOULDER_TOP, blend(1.0)), (PET_COLLAR[0], blend(1.0))]
    # Open at the bottom: the petal bottom below closes it (the neck end is inside the collar). The collision hull of
    # the rings is the same as with the end faces.
    mesh_prim(stage, '/PetBottle/Body', body, clear, 'convexHull', pm, n=PET_SEGMENTS, caps=False) \
        .GetDoubleSidedAttr().Set(False)
    # Petal bottom (photo, 2026-12-10): clear where the alpha is low, the ridges and the red centre (the cap seen
    # through the bottle) show. Texture half width = the octagon's corner radius. The real end is bright from the room
    # light coming through the bottle; lit only as a surface it rendered as dark as the carpet. The glow (mean emission
    # about 1, the texture contrast doubled) gives the Pi twin's end the real brightness: end / wall 1.07, real 1.15,
    # .35 without the disc (combo-155843 frame 0, tools/twin_render.py), the petals and the red dots still showing.
    bottom = textured_material(stage, '/PetBottle/Looks', 'Bottom', '../../textures/pet_bottom_photo.png',
                               (.85, .85, .85), roughness=0.15, alpha=True, glow=(6., -.98))
    disc_prim(stage, '/PetBottle/Bottom', 0.0, shrink(0.92), bottom, PET_R, n=PET_SEGMENTS, up=False)
    # Wrap-around label (visual only), 0.3 mm proud of the body; open ends (the caps would show through the bottle).
    # The label top follows the start of the shoulder (blend .165 = 3 mm up the first shoulder segment).
    mesh_prim(stage, '/PetBottle/Label', [(PET_LABEL[0], shrink(1.012)), (PET_BODY_TOP, shrink(1.012)),
                                          (PET_LABEL[1], lambda a: 1.012 * blend(.165)(a))], label, uv=PET_LABEL,
              caps=False, n=PET_SEGMENTS)
    cylinder(stage, '/PetBottle/Collar', PET_COLLAR[0], PET_COLLAR[1], PET_COLLAR[2],
             material(stage, '/PetBottle/Looks', 'Collar', COLORS['pet_collar']), pm)
    cylinder(stage, '/PetBottle/Cap', PET_CAP[0], PET_CAP[1], PET_CAP[2],
             material(stage, '/PetBottle/Looks', 'Cap', COLORS['pet_cap'], roughness=0.4), pm)
    # Clear dust cover (material name Nozzle: sim/real_look.py makes it see-through like the body) over the white
    # sport spout with its red tip (photos 2026-12-10).
    cylinder(stage, '/PetBottle/Nozzle', PET_NOZZLE[0], PET_NOZZLE[1], PET_NOZZLE[2],
             glass_material(stage, '/PetBottle/Looks', 'Nozzle', tint=(.97, .97, .97), frosting=.15), pm)
    cylinder(stage, '/PetBottle/Spout', PET_SPOUT[0], PET_SPOUT[1], PET_SPOUT[2],
             material(stage, '/PetBottle/Looks', 'Spout', (.92, .92, .90), roughness=.5))
    cylinder(stage, '/PetBottle/SpoutTip', PET_SPOUT_TIP[0], PET_SPOUT_TIP[1], PET_SPOUT_TIP[2],
             material(stage, '/PetBottle/Looks', 'SpoutTip', COLORS['pet_cap'], roughness=.5))
    # The cover top seen along the axis (photo: red tip through the frosted cover, OPEN arrows), 0.1 mm above it.
    top = textured_material(stage, '/PetBottle/Looks', 'CoverTop', '../../textures/pet_cap_photo.jpg', (.85, .85, .85),
                            roughness=0.4)
    disc_prim(stage, '/PetBottle/CoverTop', PET_NOZZLE[1] + 0.0001, lambda a: PET_NOZZLE[2], top, PET_NOZZLE[2],
              n=PET_SEGMENTS)
    stage.GetRootLayer().Save()


def carton_st(top):
    """Texture coordinates on the carton atlas of tools/make_photo_textures.py for a carton of height top (the print
    squashes with a crushed carton): side wrap from the middle of the +X face counter-clockwise seen from above
    (+X narrow, +Y big, -X narrow, -Y big; u by the perimeter position of the angle on the intact outline), then the
    top (image up = +Y) and the bottom under the wrap."""
    w, d, h = PACK
    hw, hd = w / 2, d / 2
    W, H = 2 * (w + d), h + d
    ad = math.atan2(hd, hw)

    def fn(a, z, part, xy):
        if part == 'side':
            r = min(hw / max(abs(math.cos(a)), 1e-9), hd / max(abs(math.sin(a)), 1e-9))
            x, y = r * math.cos(a), r * math.sin(a)
            if a <= ad:
                s = y
            elif a <= math.pi - ad:
                s = hd + (hw - x)
            elif a <= math.pi + ad:
                s = hd + 2 * hw + (hd - y)
            elif a <= 2 * math.pi - ad:
                s = 3 * hd + 2 * hw + (x + hw)
            else:
                s = 3 * hd + 4 * hw + (y + hd)
            return s / W, 1 - (1 - z / top) * h / H
        x, y = xy
        return ((x + hw) + (w if part == 'bottom' else 0.)) / W, 1 - (h + hd - y) / H
    return fn


CARTON_TEXTURES = {'yellow-brown': 'paper_choco.jpg', 'green-white': 'paper_matcha.jpg'}   # sim/real_look.py picks one


def build_paper():
    stage, root = new_stage(USD / 'props/paper_pack.usda', 'PaperPack')
    w, d, h = PACK
    root.GetPrim().SetDocumentation(
        'Chocoemong / matcha-emong carton 190 mL (empty): 48 (X) x 34 (Y) x 120 (Z) mm, 10 g. Printed from the real '
        'photos (textures/paper_choco.jpg; sim/real_look.py swaps in paper_matcha.jpg): big faces normal to +-Y, the '
        'narrow sides with the slogan band normal to +-X. Slightly rounded corners (96-segment outline). '
        'Origin: bottom centre.')
    rigid_root(stage, root, ITEM_MASS['paper_pack'])
    pm = physics_material(stage, '/PaperPack/Looks/PaperPhysics', 0.6, 0.5)
    paper = textured_material(stage, '/PaperPack/Looks', 'Paper', '../../textures/' + CARTON_TEXTURES['yellow-brown'],
                              COLORS['paper'], roughness=0.8)
    rect = lambda a: min(w/2/max(abs(math.cos(a)), 1e-9), d/2/max(abs(math.sin(a)), 1e-9))
    # Intact box: 2 mm rings at the ends keep the smooth normals (rounded edges) off the faces.
    body = mesh_prim(stage, '/PaperPack/Body', [(z, rect) for z in (0., .002, h - .002, h)], paper, 'convexHull', pm,
                     n=96, uv=carton_st(h))
    tag_condition(body.GetPrim(), 'intact')
    intact_volume = w * d * h
    for name in DAMAGE:
        group = damaged_group(stage, '/PaperPack', name)
        top, field = damage_field(name, 23 + DAMAGE.index(name), h, d/2, CRUSH['paper'][name])
        stage.GetPrimAtPath(group).CreateAttribute('project3:height', Sdf.ValueTypeNames.Float).Set(top)
        rings = [(z, (lambda a, z=z: max(rect(a) - field(a, z), .55*rect(a)))) for z in ring_levels(top)]
        mesh_prim(stage, f'{group}/Paper', rings, paper, n=96, uv=carton_st(top))   # the print squashed with it
        damaged_collider(stage, group, rings, pm, 96)
        print(f'  carton {name}: height {top*1000:.0f} mm, volume {ring_volume(rings, 96)/intact_volume*100:.0f} % of intact')
    stage.GetRootLayer().Save()


# Dynamic wall: a 3D-printer filament carton standing on edge, 205 (X) x 70 (Y) x 205 (Z) mm (measured 2026-12-02).
# Its wide face is along local X, so the 'blocking' variant (yaw 90 deg) closes 205 mm of the corridor.
WALL_BOX = (0.205, 0.070, 0.205)
WALL_BOX_MASS = 0.3   # estimate; weigh the carton as used (empty or with a spool) and update


def build_obstacle():
    stage, root = new_stage(USD / 'props/obstacle_box.usda', 'ObstacleBox')
    x, y, z = WALL_BOX
    root.GetPrim().SetDocumentation(
        'Dynamic wall for the Nav test: filament carton %.0f (X) x %.0f (Y) x %.0f (Z) mm standing on edge, '
        'about %.1f kg (estimate), not fixed to the floor. Origin: bottom centre.' % (x*1000, y*1000, z*1000, WALL_BOX_MASS))
    rigid_root(stage, root, WALL_BOX_MASS)
    pm = physics_material(stage, '/ObstacleBox/Looks/BoxPhysics', 0.6, 0.5)
    body = box(stage, '/ObstacleBox/Body', (0, 0, z / 2), (x, y, z),
               material(stage, '/ObstacleBox/Looks', 'Cardboard', COLORS['obstacle'], roughness=0.9))
    bind(body.GetPrim(), pm, 'physics')
    stage.GetRootLayer().Save()


def build_tag():
    stage, root = new_stage(USD / 'props/apriltag_60mm.usda', 'AprilTag60mm')
    root.GetPrim().SetDocumentation('tag36h11, 48 mm black square, 60 mm with white border. Visual only. Face = +X, origin = tag centre.')
    vs = root.GetPrim().GetVariantSets().AddVariantSet('tagId')
    for tid in (21, 22, 23, 30, 31, 32):
        vs.AddVariant(f'id{tid}')
        vs.SetVariantSelection(f'id{tid}')
        with vs.GetVariantEditContext():
            tag_quad(stage, '/AprilTag60mm/Tag', (0, 0, 0), '+X', tex_path(tid))
    vs.SetVariantSelection('id21')
    stage.GetRootLayer().Save()


# ---------------------------------------------------------------- arena and layout
def build_arena():
    stage, root = new_stage(USD / 'arena/common_map.usda', 'CommonMap')
    root.GetPrim().SetDocumentation('Project 3 common map: closed perimeter and two internal walls (static colliders).')
    wall_mat = material(stage, '/CommonMap/Looks', 'Wall', COLORS['wall'])
    floor_mat = material(stage, '/CommonMap/Looks', 'Floor', COLORS['floor'], roughness=0.9)
    wall_pm = physics_material(stage, '/CommonMap/Looks/WallPhysics', 0.5, 0.4)
    floor_pm = physics_material(stage, '/CommonMap/Looks/FloorPhysics', 0.8, 0.7)
    fx, fy = OUTER_C[0] * MM, OUTER_C[1] * MM
    floor = box(stage, '/CommonMap/Floor', (fx / 2, fy / 2, -0.01), (fx + 1.0, fy + 1.0, 0.02), floor_mat)
    bind(floor.GetPrim(), floor_pm, 'physics')
    tape = material(stage, '/CommonMap/Looks', 'Tape', (0.98, 0.88, 0.15))
    for name, x, y, w, h in [('South',fx/2,0.01,fx,0.02), ('North',fx/2,fy-0.01,fx,0.02),
                             ('West',0.01,fy/2,0.02,fy), ('East',fx-0.01,fy/2,0.02,fy)]:
        box(stage, '/CommonMap/Tape'+name, (x,y,0.0005), (w,h,0.001), tape, collide=False)
    UsdGeom.Scope.Define(stage, '/CommonMap/Walls')
    t = WALL_T * MM
    hi = INNER_H * MM
    ends = {(x, y) for _, x1,y1,x2,y2 in WALL_SEGMENTS for x,y in [(x1,y1),(x2,y2)]}
    for index,(x,y) in enumerate(sorted(ends),1):
        post = box(stage, f'/CommonMap/Posts/P{index}', (x*MM,y*MM,hi/2), (t,t,hi), wall_mat)
        bind(post.GetPrim(), wall_pm, 'physics')
    for name, x1, y1, x2, y2 in WALL_SEGMENTS:
        cx, cy = (x1 + x2) / 2 * MM, (y1 + y2) / 2 * MM
        lx = abs(x2 - x1) * MM - t if x1 != x2 else 0.003
        ly = abs(y2 - y1) * MM - t if y1 != y2 else 0.003
        b = box(stage, f'/CommonMap/Walls/{name}', (cx, cy, hi / 2), (lx, ly, hi), wall_mat)
        b.GetPrim().SetDocumentation(f'{name}: ({x1}, {y1}) -> ({x2}, {y2}) mm centre line')
        bind(b.GetPrim(), wall_pm, 'physics')
    x0, y0, x1, y1 = (v * MM for v in START)
    box(stage, '/CommonMap/StartZone', ((x0 + x1) / 2, (y0 + y1) / 2, 0.0005), (x1 - x0, y1 - y0, 0.001),
        material(stage, '/CommonMap/Looks', 'StartZone', COLORS['start'], opacity=0.35), collide=False)
    stage.GetRootLayer().Save()


def place(stage, path, ref, xyz_mm, yaw_deg=0.0, variants=None):
    prim = stage.DefinePrim(path, 'Xform')
    prim.GetReferences().AddReference(ref)
    x = UsdGeom.Xformable(prim)
    x.AddTranslateOp().Set(Gf.Vec3d(*(v * MM for v in xyz_mm)))
    x.AddRotateZOp().Set(yaw_deg)
    for vset, sel in (variants or {}).items():
        prim.GetVariantSets().GetVariantSet(vset).SetVariantSelection(sel)
    return prim


def build_layout():
    stage = Usd.Stage.CreateNew(str(USD / 'project3_layout.usda'))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0); UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    root = UsdGeom.Xform.Define(stage, '/Project3'); stage.SetDefaultPrim(root.GetPrim())
    root.GetPrim().SetDocumentation('Floor pickup field + bins + items. No physics scene or lights: reference this '
                                    'into a stage that already has them (see project3_world.usda and sim/project3_scene.py).')
    place(stage, '/Project3/CommonMap', './arena/common_map.usda', (0, 0, 0))
    UsdGeom.Scope.Define(stage, '/Project3/Bins')
    UsdGeom.Scope.Define(stage, '/Project3/Items')
    for name, kind, x, y in BINS:
        place(stage, f'/Project3/Bins/{name}', './props/recycle_bin.usda', (x, y, 0), 180, {'binType': kind})
    for name, asset, space in DEFAULT_ITEMS:
        x, y = FLOOR_SPOTS[space]
        place(stage, f'/Project3/Items/{name}', f'./props/{asset}.usda', (x, y, 0.5))
    obs = UsdGeom.Xform.Define(stage, '/Project3/Obstacles')
    vs = obs.GetPrim().GetVariantSets().AddVariantSet('obstacle')
    vs.AddVariant('none')
    for name, (x, y, yaw) in OBSTACLES.items():
        vs.AddVariant(name)
        vs.SetVariantSelection(name)
        with vs.GetVariantEditContext():
            place(stage, '/Project3/Obstacles/Box', './props/obstacle_box.usda', (x, y, 0.5), yaw)
    vs.SetVariantSelection('none')
    marker = UsdGeom.Xform.Define(stage, '/Project3/RobotStart')
    marker.GetPrim().SetDocumentation('Robot start pose: base_footprint at (0.55, 0.55, 0), facing +X.')
    marker.AddTranslateOp().Set(Gf.Vec3d(*(v * MM for v in ROBOT_START)))
    stage.GetRootLayer().Save()


def build_world():
    stage = Usd.Stage.CreateNew(str(USD / 'project3_world.usda'))
    UsdGeom.SetStageMetersPerUnit(stage, 1.0); UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdPhysics.SetStageKilogramsPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, '/World'); stage.SetDefaultPrim(world.GetPrim())
    scene = UsdPhysics.Scene.Define(stage, '/World/Physics')
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1)); scene.CreateGravityMagnitudeAttr(9.81)
    from pxr import UsdLux
    UsdLux.DomeLight.Define(stage, '/World/DomeLight').CreateIntensityAttr(800)
    sun = UsdLux.DistantLight.Define(stage, '/World/SunLight'); sun.CreateIntensityAttr(1500)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(-35, 20, 0))
    place(stage, '/World/Project3', './project3_layout.usda', (0, 0, 0))
    stage.GetRootLayer().Save()


if __name__ == '__main__':
    for sub in ('props', 'arena'):
        (USD / sub).mkdir(parents=True, exist_ok=True)
    for step in (build_bin, build_can, build_pet, build_paper, build_obstacle, build_tag, build_arena, build_layout, build_world):
        step()
        print('built', step.__name__)
