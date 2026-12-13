"""The real arena look and floor contact for the teacher (sim/project3_teacher.py --real-look, v10).

Everything here comes from the real wrist D435 frames (tools/measure_real_look.py -> textures/real_look.json):
  - floor: always the real grey carpet (textures/realcarpet_*.png, top-down patches of the real carpet, seamless),
    random tile, offset and rotation;
  - light: soft overhead lamps + dome (the real frames show no hard shadows), brightness and colour cast of the carpet
    drawn from the real per-image carpet colours (lighting, auto exposure and white balance together);
  - items: albedo of each printed part from the real item / carpet colour ratio (quartiles), times a renderer gain
    measured by tools/calibrate_real_look.py (textures/real_look_gains.json);
  - contact: carpet relief as a triangle-mesh patch around the target (std and correlation length from the real
    depth residuals, an upper bound since they include D435 error), floor friction and item rolling damping.
    Friction and rolling ranges are PROVISIONAL until measured on the real carpet (FRICTION, ROLLING below).
"""
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade, Vt

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT/'textures/real_look.json'
GAINS = ROOT/'textures/real_look_gains.json'

CARPET_ALBEDO = .10             # sim carpet albedo (any value works: the lights are set for the measured image colour)
TILE = .20                      # m per texture tile (the patches are 200 mm at 1 mm/px)
FRICTION = (.6, 1.0)            # PROVISIONAL static friction of the floor material (combined with the item's by average)
DYNAMIC_RATIO = (.80, .95)      # dynamic / static
ROLLING = (.05, 1.5)            # PROVISIONAL item angular damping (1/s): carpet pile stops a lying can rolling
RELIEF_STD_MM = (.3, 1.2)       # measured residual p05-p95 0.46-1.59 mm incl. ~0.4 mm D435 noise
RELIEF_CORR_MM = (6., 9., 12., 16.)   # one patch per correlation length (measured p05-p95 4-16 mm, 3 mm grid)
PATCH_SIZE, PATCH_GRID = .70, .003
LAMPS = 3
ROBOT = '/World/Robot'
COLOUR_EXPONENT = .77
# Renderer settings for real-look runs (teacher and calibration set them right after SimulationApp starts):
# the default tone curve squeezed white/yellow items to half their real contrast against the carpet (calibration
# 2026-12-08); the real D435 output is close to plain sRGB. Fractional opacity lets the clear PET show the carpet.
RENDER_SETTINGS = {'/rtx/post/tonemap/op': 1, '/rtx/raytracing/fractionalCutoutOpacity': True}

# part -> (item prim, material, kind): 'diffuse' sets diffuseColor, 'texture' scales the colour texture
PARTS = {'can_red': ('Item1', 'CokeRed', 'texture'), 'can_silver': ('Item1', 'Aluminium', 'diffuse'),
         'can_rim': ('Item1', 'DomeRing', 'diffuse'), 'pet_cap': ('Item2', 'Cap', 'diffuse'),
         'pet_label': ('Item2', 'Label', 'texture'), 'pet_clear': ('Item2', 'PetClear', 'diffuse')}
SAME_AS = {'can_rim': 'can_silver'}     # measured together (the real rim and lid are one silver)
# Carton print from the real photos (tools/make_photo_textures.py, v12): colour words -> texture and the measured part
# its main colour is scaled to (pixels of that hue in the texture against the real item/carpet ratio).
CARTON = {'yellow-brown': ('paper_choco.jpg', 'paper_yellow'), 'green-white': ('paper_matcha.jpg', 'paper_green')}
CARTON_HUE = {'paper_yellow': (25, 50, 110), 'paper_green': (50, 80, 70)}    # PIL HSV: hue range (0..255), min sat
TEXTURE_MEDIAN = {'can_red': 'coke_basecolor.png', 'pet_label': 'pet_label_photo.jpg'}
# The can texture (downloaded model, 12-10) is an atlas (red label, white print, silver lid and bottom, 18 % red): its
# gain is set on the red ink only. PIL HSV: hue ranges, min saturation, min value (the ink, darkened and lifted to G/R
# .15 by tools/import_coke_can.py, has saturation ~.55 and value ~.6).
TEXTURE_HUE = {'can_red': (((0, 12), (240, 256)), 100, 60)}
# Extra texture gain where the albedo target does not fit the material. The downloaded can's ink is glossy metal
# (metallic .8, roughness .05 from its maps): set to the diffuse albedo target it rendered at wrist brightness .35
# against the real .61-.67 (red pixels, HSV value, combo-161702 twin, 12-10). x 2.6 puts the ink as
# tools/import_coke_can.py scaled it (texture scale ~1, the silver lid and bottom unchanged).
TEXTURE_GAIN = {'can_red': 2.6}


def linear(img):
    a = np.asarray(img, float)/255.
    return np.where(a <= .04045, a/12.92, ((a + .055)/1.055)**2.4)


def unit_relief(rng, n, corr_px):
    """n x n heights, zero mean, std 1, Gaussian correlation of about corr_px samples (1/e)."""
    f = np.fft.fftfreq(n)
    r2 = f[:, None]**2 + f[None, :]**2
    h = np.real(np.fft.ifft2(np.fft.fft2(rng.normal(size=(n, n)))*np.exp(-r2*(math.pi*corr_px)**2/2)))
    return (h - h.mean())/h.std()


OFFICE_DOMES = 4


def office_dome(rng, w=1024, h=512):
    """Latlong radiance map of the lit office around the arena (2026-12-09, user: the can should look like shiny
    aluminium; a uniform dome leaves a metal can flat white). Ceiling 2.2-3.0 m above with rows of fluorescent
    fittings (the real Pi frames show them), office walls, and a band of desks / screens / people / boxes at the
    horizon. Normalised so the irradiance on an upward surface equals that of the uniform dome it replaces."""
    v = (np.arange(h) + .5)/h
    elev = (.5 - v)*math.pi
    az = (np.arange(w) + .5)/w*2*math.pi
    E, A = np.meshgrid(elev, az, indexing='ij')
    img = np.empty((h, w, 3), np.float32)
    img[:] = np.float32(.06)                                     # below the horizon: floor (hidden by the arena)
    up = E > 0
    wall = np.array([.42, .42, .40])*rng.uniform(.8, 1.2)
    img[up] = wall
    # ceiling plane: where a ray meets it within the room (radius 4-7 m), else the walls
    hc, room = rng.uniform(2.2, 3.0), rng.uniform(4., 7.)
    t = hc/np.maximum(np.sin(E), 1e-3)
    x, y = t*np.cos(E)*np.cos(A), t*np.cos(E)*np.sin(A)
    ceil = up & (np.hypot(x, y) < room)
    img[ceil] = np.array([.55, .55, .53])*rng.uniform(.8, 1.1)
    # fluorescent fittings: long bright strips on a grid
    rot = rng.uniform(0, math.pi)
    xr, yr = x*math.cos(rot) + y*math.sin(rot), -x*math.sin(rot) + y*math.cos(rot)
    px, py = rng.uniform(1.4, 2.2), rng.uniform(1.0, 1.6)
    lx, ly = rng.uniform(1.0, 1.25), rng.uniform(.12, .3)
    ox, oy = rng.uniform(0, px), rng.uniform(0, py)
    lamp = ceil & (np.abs((xr - ox) % px - px/2) < lx/2) & (np.abs((yr - oy) % py - py/2) < ly/2)
    img[lamp] = np.array([1., .98, .95])*rng.uniform(25., 45.)
    # office band at the horizon: blocks of furniture, screens, people, boxes (tops 3-25 deg up)
    a0 = 0.
    while a0 < 2*math.pi:
        wdt = rng.uniform(.05, .35)
        top = math.radians(rng.uniform(3., 25.))
        col = [(.05, .05, .06), (.5, .45, .38), (.15, .17, .28), (.6, .6, .62), (.3, .22, .16), (.08, .1, .2)][
            int(rng.integers(6))]
        m = (A >= a0) & (A < a0 + wdt) & (E >= -.02) & (E < top)
        img[m] = np.array(col)*rng.uniform(.6, 1.3)
        a0 += wdt
    # upward irradiance: integral of L sin(e) cos(e) de da = pi for the uniform dome of radiance 1
    dA = (math.pi/h)*(2*math.pi/w)
    irr = float((img.mean(2)*np.where(up, np.sin(E)*np.cos(E), 0.)).sum()*dA)
    return img*np.float32(math.pi/irr)


def texture_gain(want, med):
    """One UsdUVTexture scale factor (all channels) that takes the texture's median colour `med` to the target `want`
    (linear RGB) in the median's dominant channel. The photo textures (v12) already carry the real hue: hue-masked
    real wrist frames give can red G/R .04-.05 and choco yellow G/R .65-.70 (linear), the textures .05 and .64.
    The k-means part colours in real_look.json (G/R .23 and .92) mix in white print and edge pixels, so matching
    them per channel (first v12 cut, clipped .7-1.4) made the sim yellow lemon and the white can logo cyan."""
    want, med = np.asarray(want, float), np.maximum(np.asarray(med, float), 1e-4)
    c = int(np.argmax(med))
    return float(want[c]/med[c])


def set_carton(stage, carton, item='Item3'):
    """Carton print for the colour words carton (CARTON key): sets the texture of the item's Paper material."""
    prim = stage.GetPrimAtPath(f'/World/Project3/Items/{item}/Looks/Paper/Texture')
    if prim:
        UsdShade.Shader(prim).GetInput('file').Set(Sdf.AssetPath(str(ROOT/'textures'/CARTON[carton][0])))


class RealLook:
    def __init__(self, stage, dome, sun, bumps=True):
        self.stage, self.dome, self.sun = stage, dome, sun
        self.data = json.loads(DATA.read_text())
        self.gains = json.loads(GAINS.read_text()) if GAINS.exists() else {}
        self.carpet_targets = np.array(self.data['carpet_linear'])
        self.textures = sorted((ROOT/'textures').glob('realcarpet_*.png'))
        if not self.textures:
            raise RuntimeError('No textures/realcarpet_*.png: run tools/measure_real_look.py and tools/make_real_carpet.py')
        self.tex_median = {}
        for p, f in TEXTURE_MEDIAN.items():
            img = Image.open(ROOT/'textures'/f).convert('RGB')
            keep = np.ones(img.size[0]*img.size[1], bool)
            if p in TEXTURE_HUE:
                hsv = np.asarray(img.convert('HSV')).reshape(-1, 3).astype(int)
                hues, s0, v0 = TEXTURE_HUE[p]
                hue = np.any([(hsv[:, 0] >= h0) & (hsv[:, 0] < h1) for h0, h1 in hues], 0)
                keep = hue & (hsv[:, 1] >= s0) & (hsv[:, 2] >= v0)
            self.tex_median[p] = np.median(linear(img).reshape(-1, 3)[keep], 0)
        for tex, part in CARTON.values():
            img = Image.open(ROOT/'textures'/tex).convert('RGB')
            hsv = np.asarray(img.convert('HSV')).reshape(-1, 3)
            h0, h1, s0 = CARTON_HUE[part]
            keep = (hsv[:, 0] >= h0) & (hsv[:, 0] < h1) & (hsv[:, 1] >= s0)
            self.tex_median[part] = np.median(linear(img).reshape(-1, 3)[keep], 0)
        self.material = self._carpet_material()
        self.sheet = self._sheet()
        self.lamps = []
        for k in range(LAMPS):
            lamp = UsdLux.SphereLight.Define(stage, f'/World/RealLook/Lamp{k}')
            lamp.CreateIntensityAttr(0.); lamp.CreateRadiusAttr(.3); lamp.CreateColorAttr(Gf.Vec3f(1, 1, 1))
            lamp.CreateEnableColorTemperatureAttr(False)
            self.lamps.append((lamp, UsdGeom.Xformable(lamp).AddTranslateOp()))
        floor = stage.GetPrimAtPath('/World/Project3/CommonMap/Looks/FloorPhysics')
        self.floor_physics = UsdPhysics.MaterialAPI(floor) if floor else None
        self.item_bodies = {n: stage.GetPrimAtPath(f'/World/Project3/Items/{n}') for n in ('Item1', 'Item2', 'Item3')}
        self.shader = {}
        for prim in stage.Traverse():
            path = str(prim.GetPath())
            if '/Items/' in path and '/Looks/' in path and prim.IsA(UsdShade.Shader):
                item = path.split('/Items/')[1].split('/')[0]
                tail = path.split('/Looks/')[1].split('/')
                if len(tail) < 2:
                    continue
                mat, name = tail[:2]
                self.shader[(item, mat, name)] = UsdShade.Shader(prim)
        self._real_materials()
        gen = ROOT/'textures/generated'
        gen.mkdir(parents=True, exist_ok=True)
        self.domes = []
        for k in range(OFFICE_DOMES):
            path = gen/f'office_dome_{k}.hdr'
            if not path.exists():
                import cv2
                cv2.imwrite(str(path), office_dome(np.random.default_rng(1000 + k))[:, :, ::-1].copy())
            self.domes.append(str(path))
        self.dome.CreateTextureFormatAttr('latlong')
        self.dome_turn = UsdGeom.Xformable(self.dome).AddRotateZOp(opSuffix='realLook')
        # The arena's translucent blue start-zone plates are a viewer aid (not on the real floor); under the carpet
        # sheet they z-fight into blue patches with holes.
        for prim in stage.Traverse():
            if prim.IsA(UsdGeom.Gprim) and '/CommonMap/' in str(prim.GetPath()):
                mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
                if mat and mat.GetPrim().GetName() == 'StartZone':
                    UsdGeom.Imageable(prim).MakeInvisible()
        self.patches = self._patches() if bumps else []

    # ---- construction -------------------------------------------------------------------------------------------
    def _real_materials(self):
        """Material changes the real frames ask for: the can lid and rim are bright satin silver (sim: dark mirror-like
        metal, purple rim), and the clear PET bottle is light with the carpet showing through (sim OmniGlass rendered
        it nearly black in the real-time renderer)."""
        # 2026-12-09 (user: the can should be shiny aluminium): metal lid and rim, and the print as glossy paint
        # over aluminium (clear coat: sharp white streaks of the ceiling lights in the office dome).
        # 2026-12-10: clear coat weight 1 -> .15. At full weight the Pi (low, looking along the floor) saw the lying
        # can at grazing angles, where the coat mirrors the bright sim walls and dome: the print went pale pink
        # (red-pixel saturation .4 against the real .57-.73). At .15 the Pi gives .68-.73 and the wrist .78-.82
        # (real .83-.86), with the lamp streaks kept (combo-161702 twin, tools/twin_render.py).
        lm, lr, bm, br, cc = 1., .12, .35, .3, .15
        for mat in ('Aluminium', 'DomeRing'):
            s = self.shader.get(('Item1', mat, 'Surface'))
            if s is not None:
                s.GetInput('metallic').Set(lm); s.GetInput('roughness').Set(lr)
        s = self.shader.get(('Item1', 'CokeRed', 'Surface'))
        if s is not None:
            for name, value in (('metallic', bm), ('roughness', br)):
                if not s.GetInput(name).HasConnectedSource():    # the downloaded can (12-10) has maps for these
                    s.GetInput(name).Set(value)
            s.CreateInput('clearcoat', Sdf.ValueTypeNames.Float).Set(cc)
            s.CreateInput('clearcoatRoughness', Sdf.ValueTypeNames.Float).Set(.03)
        look = UsdShade.Material.Define(self.stage, '/World/RealLook/PetClear')
        surface = UsdShade.Shader.Define(self.stage, '/World/RealLook/PetClear/Surface')
        surface.CreateIdAttr('UsdPreviewSurface')
        surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(.4, .42, .43))
        surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.15)
        surface.CreateInput('opacity', Sdf.ValueTypeNames.Float).Set(.4)
        surface.CreateInput('ior', Sdf.ValueTypeNames.Float).Set(1.0)
        look.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
        self.shader[('Item2', 'PetClear', 'Surface')] = surface
        self.pet_clear = surface
        item2 = self.stage.GetPrimAtPath('/World/Project3/Items/Item2')
        for prim in (Usd.PrimRange(item2) if item2 else []):
            if prim.IsA(UsdGeom.Gprim):
                mat, _ = UsdShade.MaterialBindingAPI(prim).ComputeBoundMaterial()
                if mat and mat.GetPrim().GetName() in ('Plastic', 'Nozzle'):
                    UsdShade.MaterialBindingAPI.Apply(prim).Bind(look, UsdShade.Tokens.strongerThanDescendants)

    def _carpet_material(self):
        st = self.stage
        mat = UsdShade.Material.Define(st, '/World/RealLook/CarpetLook')
        surface = UsdShade.Shader.Define(st, '/World/RealLook/CarpetLook/Surface')
        surface.CreateIdAttr('UsdPreviewSurface')
        surface.CreateInput('roughness', Sdf.ValueTypeNames.Float).Set(.95)
        reader = UsdShade.Shader.Define(st, '/World/RealLook/CarpetLook/ST')
        reader.CreateIdAttr('UsdPrimvarReader_float2')
        reader.CreateInput('varname', Sdf.ValueTypeNames.Token).Set('st')
        tex = UsdShade.Shader.Define(st, '/World/RealLook/CarpetLook/Texture')
        tex.CreateIdAttr('UsdUVTexture')
        tex.CreateInput('file', Sdf.ValueTypeNames.Asset).Set(str(self.textures[0]))
        tex.CreateInput('sourceColorSpace', Sdf.ValueTypeNames.Token).Set('raw')     # detail map: 128 = 1.0
        for k in ('wrapS', 'wrapT'):
            tex.CreateInput(k, Sdf.ValueTypeNames.Token).Set('repeat')
        tex.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(1, 1, 1, 1))
        tex.CreateInput('st', Sdf.ValueTypeNames.Float2).ConnectToSource(reader.ConnectableAPI(), 'result')
        surface.CreateInput('diffuseColor', Sdf.ValueTypeNames.Color3f).ConnectToSource(tex.ConnectableAPI(), 'rgb')
        mat.CreateSurfaceOutput().ConnectToSource(surface.ConnectableAPI(), 'surface')
        self.carpet_tex = tex
        return mat

    def _sheet(self):
        """Visual carpet over the whole arena floor, 0.3 mm up (below the boundary tape)."""
        x0, y0, x1, y1 = -.5, -.5, 2.9, 2.5
        sheet = UsdGeom.Mesh.Define(self.stage, '/World/RealLook/Carpet')
        self.sheet_xy = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
        sheet.CreatePointsAttr([Gf.Vec3f(float(x), float(y), .0003) for x, y in self.sheet_xy])
        sheet.CreateFaceVertexCountsAttr([4]); sheet.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
        sheet.CreateNormalsAttr([Gf.Vec3f(0, 0, 1)]*4); sheet.SetNormalsInterpolation(UsdGeom.Tokens.vertex)
        sheet.CreateExtentAttr([Gf.Vec3f(x0, y0, 0), Gf.Vec3f(x1, y1, .001)])
        self.sheet_st = UsdGeom.PrimvarsAPI(sheet).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
        UsdShade.MaterialBindingAPI.Apply(sheet.GetPrim()).Bind(self.material)
        return sheet

    def _patches(self):
        """One relief patch per correlation length: unit std heights (1 mm), z scale = std in mm per trial."""
        rng = np.random.default_rng(8)
        n = int(round(PATCH_SIZE/PATCH_GRID)) + 1
        a = (np.arange(n) - (n - 1)/2)*PATCH_GRID
        gx, gy = np.meshgrid(a, a)
        quads = np.arange((n - 1)*(n - 1))
        r, c = quads//(n - 1), quads % (n - 1)
        i0 = r*n + c
        tris = np.stack([i0, i0 + 1, i0 + n + 1, i0, i0 + n + 1, i0 + n], 1).reshape(-1)
        out = []
        floor_mat = self.stage.GetPrimAtPath('/World/Project3/CommonMap/Looks/FloorPhysics')
        for k, corr in enumerate(RELIEF_CORR_MM):
            h = unit_relief(rng, n, corr/1000/PATCH_GRID)*.001
            # fade to 0 over the outer 3 cm so the patch meets the flat floor without a step
            edge = np.minimum.reduce([gx - a[0], a[-1] - gx, gy - a[0], a[-1] - gy])
            h *= np.clip(edge/.03, 0, 1)
            mesh = UsdGeom.Mesh.Define(self.stage, f'/World/RealLook/Relief{k}')
            pts = np.stack([gx.ravel(), gy.ravel(), h.ravel()], 1)
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pts.astype(np.float32)))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(len(tris)//3, 3, np.int32)))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(tris.astype(np.int32)))
            mesh.CreateExtentAttr([Gf.Vec3f(a[0], a[0], float(h.min())), Gf.Vec3f(a[-1], a[-1], float(h.max()))])
            mesh.CreateSubdivisionSchemeAttr('none')
            st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar('st', Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
            prim = mesh.GetPrim()
            UsdPhysics.CollisionAPI.Apply(prim)
            UsdPhysics.MeshCollisionAPI.Apply(prim).CreateApproximationAttr('none')
            # Items rest on the relief, the robot does not: real fingertips press into the pile instead of stopping
            # on 1-3 mm hard ridges (with robot contact, 2 of 3 lying grasps slipped in the 2026-12-08 smoke run).
            if self.stage.GetPrimAtPath(ROBOT):
                UsdPhysics.FilteredPairsAPI.Apply(prim).CreateFilteredPairsRel().AddTarget(ROBOT)
            if floor_mat:
                UsdShade.MaterialBindingAPI.Apply(prim).Bind(UsdShade.Material(floor_mat), UsdShade.Tokens.weakerThanDescendants,
                                                             'physics')
            UsdShade.MaterialBindingAPI.Apply(prim).Bind(self.material)
            xf = UsdGeom.Xformable(prim)
            ops = (xf.AddTranslateOp(), xf.AddRotateZOp(), xf.AddScaleOp())
            out.append(dict(mesh=mesh, st=st, local=pts[:, :2], ops=ops, corr=corr))
            self._enable(out[-1], False)
        return out

    def _enable(self, patch, on):
        UsdPhysics.CollisionAPI(patch['mesh'].GetPrim()).CreateCollisionEnabledAttr(bool(on))
        image = UsdGeom.Imageable(patch['mesh'])
        image.MakeVisible() if on else image.MakeInvisible()

    # ---- per trial ------------------------------------------------------------------------------------------------
    def apply(self, r, centre):
        """Draw one real-like look around `centre` (x, y of the target item). Returns values for episode.json."""
        out = {}
        # carpet texture: tile, offset, rotation (st = rotated world xy / TILE, same mapping on the relief patch)
        tex = self.textures[int(r.integers(len(self.textures)))]
        self.carpet_tex.GetInput('file').Set(str(tex))
        rot, off = float(r.uniform(0, 2*math.pi)), r.uniform(0, 1, 2)
        R = np.array([[math.cos(rot), -math.sin(rot)], [math.sin(rot), math.cos(rot)]])
        to_st = lambda xy: (xy @ R.T)/TILE + off      # noqa: E731
        self.sheet_st.Set(Vt.Vec2fArray.FromNumpy(to_st(self.sheet_xy).astype(np.float32)))

        # target colour of the carpet in the image: one real frame's carpet (lighting + exposure + white balance)
        target = self.carpet_targets[int(r.integers(len(self.carpet_targets)))]*np.exp(r.normal(0, .03, 3))
        # Fine contrast: real raw frames 0.042-0.117 (p50 0.075, std/mean in 9 px windows); the renderer's texture
        # filtering left 0.028 at texture contrast x1 (smoke 2026-12-08), so the texture contrast is raised 2.2-3.2x.
        detail = float(r.uniform(2.2, 3.2))
        # albedo = scale * texel + bias: mean CARPET_ALBEDO, fine contrast times `detail`
        self.carpet_tex.GetInput('scale').Set(Gf.Vec4f(*(detail*CARPET_ALBEDO/.502,)*3, 1.))
        self.carpet_tex.CreateInput('bias', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*((1 - detail)*CARPET_ALBEDO,)*3, 0.))
        # Overhead lamps around the item (soft: 0.25-0.5 m spheres 2.2-3 m up) + dome. Irradiance at the item from the
        # lamps (sphere: I * pi R^2 cos / d^2) and the dome are scaled to the target with the calibrated gains.
        lamp_irr, positions = [], []
        for lamp, op in self.lamps:
            d = r.uniform(.3, 2.5); ang = r.uniform(0, 2*math.pi)
            pos = np.array([centre[0] + d*math.cos(ang), centre[1] + d*math.sin(ang), r.uniform(2.2, 3.0)])
            rad = float(r.uniform(.25, .5))
            vec = pos - np.array([centre[0], centre[1], 0.])
            dist = np.linalg.norm(vec)
            weight = float(r.uniform(.3, 1.))
            lamp_irr.append(weight*math.pi*rad**2*(vec[2]/dist)/dist**2)
            positions.append((lamp, op, pos, rad, weight))
        dome_share = float(r.uniform(.55, .85))   # real office light is diffuse: item sides lit almost like the floor
        g_dome, g_lamp = self.gains.get('dome', 1/800), self.gains.get('lamp', 1/800)
        lum = float(target @ np.array([.2126, .7152, .0722]))
        rel = lum/CARPET_ALBEDO                      # irradiance the carpet needs (renderer units via gains)
        # light colour: the carpet's colour cast, with the exponent undoing the renderer's amplification of it
        # (bounces between the tinted carpet, walls and items: rendered r/g, b/g = target^1.25-1.34, calibration 12-08)
        colour = (target/lum)**COLOUR_EXPONENT
        colour = colour/colour.max()
        dome_k = int(r.integers(len(self.domes)))
        self.dome.CreateTextureFileAttr().Set(Sdf.AssetPath(self.domes[dome_k]))
        self.dome_turn.Set(float(r.uniform(0, 360)))
        out.update(office_dome=dome_k)
        self.dome.GetIntensityAttr().Set(float(dome_share*rel/g_dome))
        self.dome.GetColorAttr().Set(Gf.Vec3f(*colour.tolist()))
        k_lamp = (1 - dome_share)*rel/g_lamp/max(sum(lamp_irr), 1e-9)
        for lamp, op, pos, rad, weight in positions:
            op.Set(Gf.Vec3d(*pos.tolist()))
            lamp.GetRadiusAttr().Set(rad)
            lamp.GetIntensityAttr().Set(float(k_lamp*weight))
            lamp.GetColorAttr().Set(Gf.Vec3f(*colour.tolist()))
        if self.sun is not None:
            self.sun.GetIntensityAttr().Set(0.)
        out.update(carpet_texture=tex.stem, carpet_target_linear=target.round(4).tolist(), dome_share=dome_share,
                   lamps=[dict(xyz=p.round(3).tolist(), radius=rd, weight=w) for _, _, p, rd, w in positions])

        # item parts: real item/carpet ratio between the quartiles (same draw for all channels: hue kept)
        parts = self.data['item_parts']
        carton = ['yellow-brown', 'green-white'][int(r.choice(2))]      # chocoemong or matcha-emong print
        set_carton(self.stage, carton)
        chosen = dict(PARTS); chosen['paper'] = ('Item3', 'Paper', 'texture')
        names = dict(zip(PARTS, PARTS)); names['paper'] = CARTON[carton][1]
        albedo = {}
        for key, (item, mat, kind) in chosen.items():
            part = names[key]
            q = parts[SAME_AS.get(part, part)]
            u = r.uniform()
            ratio = np.exp((1 - u)*np.log(q['p25']) + u*np.log(q['p75']))
            want = np.clip(ratio*CARPET_ALBEDO*np.array(self.gains.get(part, [1, 1, 1])), .005, .95)
            if SAME_AS.get(part, part) == 'can_silver':
                # mirror-like aluminium: grey reflectance (a tinted metal colours every reflection gold or blue)
                want = np.full(3, float(np.clip(want @ np.array([.2126, .7152, .0722]), .6, .92)))
            albedo[part] = want.round(4).tolist()
            if kind == 'texture':
                s = self.shader.get((item, mat, 'Texture'))
                if s is not None:
                    k = texture_gain(want, self.tex_median[part])*TEXTURE_GAIN.get(part, 1.)
                    s.CreateInput('scale', Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(k, k, k, 1.))
            else:
                s = self.shader.get((item, mat, 'Surface'))
                if s is not None:
                    s.GetInput('diffuseColor').Set(Gf.Vec3f(*want.tolist()))
        opacity = float(r.uniform(.3, .5))
        self.pet_clear.GetInput('opacity').Set(opacity)
        out.update(carton_colors=carton, item_albedo=albedo, pet_opacity=opacity)

        # contact: floor friction, rolling damping, relief patch
        if self.floor_physics is not None:
            fs = float(r.uniform(*FRICTION)); fd = fs*float(r.uniform(*DYNAMIC_RATIO))
            self.floor_physics.GetStaticFrictionAttr().Set(fs); self.floor_physics.GetDynamicFrictionAttr().Set(fd)
            out.update(floor_friction=[fs, fd])
        rolling = float(np.exp(r.uniform(np.log(ROLLING[0]), np.log(ROLLING[1]))))
        for prim in self.item_bodies.values():
            if prim:
                PhysxSchema.PhysxRigidBodyAPI.Apply(prim).CreateAngularDampingAttr(rolling)
        out['item_angular_damping'] = rolling
        if self.patches:
            k = int(r.integers(len(self.patches)))
            std_mm = float(r.uniform(*RELIEF_STD_MM))
            yaw = float(r.uniform(0, 360))
            for j, p in enumerate(self.patches):
                self._enable(p, j == k)
            p = self.patches[k]
            t, rz, sc = p['ops']
            t.Set(Gf.Vec3d(float(centre[0]), float(centre[1]), 0.)); rz.Set(yaw); sc.Set(Gf.Vec3f(1, 1, std_mm))
            c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
            world = p['local'] @ np.array([[c, s], [-s, c]]) + np.asarray(centre[:2])
            p['st'].Set(Vt.Vec2fArray.FromNumpy(to_st(world).astype(np.float32)))
            out.update(relief_std_mm=std_mm, relief_corr_mm=p['corr'], relief_yaw_deg=yaw)
        out['carpet_detail'] = detail
        return out
