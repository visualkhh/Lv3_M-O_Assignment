"""Geometry for the Project 3 mission runner (learning/mission.py). No ROS here, so it can be tested offline.

Frames
  drawing : tools/arena_p3.yaml, millimetres in the file, metres in this module (origin: taped field lower left)
  map     : the SLAM map / AMCL frame Nav2 drives in
  base    : base_footprint of the robot (x forward, y left)
A planar transform SE2 maps drawing -> map. It is found once per map (mission.py calibrate: robot at the start
pose, AMCL pose + wall fit) and saved, so the zone and bin goals follow from the drawing.
"""
import math
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
ARENA_FILE = ROOT/'tools/arena_p3.yaml'

FOOTPRINT = np.array([[-.205, -.16], [.125, -.16], [.125, .16], [-.205, .16]])  # nav2.yaml (stowed arm included)
FRONT_X = -.064 + .266/2       # base front face ahead of base_footprint (precise_dock.FRONT_X)
JOINT1_X = -.080               # arm joint1 axis ahead of base_footprint (floor_grasp.JOINT1_X)
# Zone look pose: zone centre this far ahead of base_footprint, i.e. ~33 cm ahead of the bumper. precise_dock wants
# the item 30-40 cm ahead of the bumper (OBSERVE sees the floor 20-77 cm ahead); the item lies anywhere in the
# 205 mm square, so it is 23-43 cm ahead and within 10 cm sideways (search radius 0.15 m, wide 0.30 m).
LOOK_DISTANCE = .40
# Release over the bin: finger ends 0.30 m from joint1, 0.15 m above the floor, wrist 0.6 rad down (inside the R6
# limits with a 0.03 rad margin). An item gripped 75-85 mm up its side still clears the 25 mm lip by ~3 cm.
RELEASE = (.30, .15, .60)
BIN_STANDOFF = RELEASE[0] + JOINT1_X     # base_footprint -> bin centre at the release (0.22 m: bumper ~5 cm off the lip)
BIN_PRE = .45                            # longest base front face -> bin lip gap at the Nav2 pre-pose
BIN_VIEW = .20                           # gap at the tag look: OBSERVE pose puts the tag ~70 px wide in the upper
                                         # image (v ~120), clear of the held item. STOW only sees it at the bottom
                                         # edge (v 420-480, behind the item) and LOOK above the image.
BIN_WALL = .003
BIN_LIP = .025
TAG_HEIGHT = .100                        # tag centre above the bin floor, on the inner back wall
TAG_SIZE = .048                          # black square edge (60 mm with the white quiet zone)


def wrap(a):
    return (a + math.pi) % math.tau - math.pi


def unit(h):
    return np.array([math.cos(h), math.sin(h)])


class SE2:
    """p_map = R(theta) p_drawing + t."""

    def __init__(self, theta=0., tx=0., ty=0.):
        self.theta, self.t = float(theta), np.array([tx, ty], float)

    @property
    def R(self):
        c, s = math.cos(self.theta), math.sin(self.theta)
        return np.array([[c, -s], [s, c]])

    def point(self, p):
        return np.asarray(p, float) @ self.R.T + self.t

    def pose(self, p):
        x, y = self.point(p[:2])
        return float(x), float(y), wrap(p[2] + self.theta)

    def inverse(self):
        Ri = self.R.T
        t = -Ri @ self.t
        return SE2(-self.theta, *t)

    def as_dict(self):
        return dict(theta=self.theta, tx=float(self.t[0]), ty=float(self.t[1]))

    @classmethod
    def from_dict(cls, d):
        return cls(d['theta'], d['tx'], d['ty'])

    @classmethod
    def from_poses(cls, drawing_pose, map_pose):
        """The transform that puts drawing_pose (x, y, heading) onto map_pose."""
        theta = wrap(map_pose[2] - drawing_pose[2])
        T = cls(theta)
        T.t = np.asarray(map_pose[:2], float) - T.R @ np.asarray(drawing_pose[:2], float)
        return T

    def __repr__(self):
        return f'SE2(theta {math.degrees(self.theta):+.2f} deg, t ({self.t[0]:+.3f}, {self.t[1]:+.3f}) m)'


# ---------------------------------------------------------------- arena
def load_arena(path=ARENA_FILE):
    raw = yaml.safe_load(Path(path).read_text())
    mm = .001
    a = dict(
        thickness=raw['walls']['thickness']*mm,
        walls=[(np.array(s[:2])*mm, np.array(s[2:])*mm) for s in raw['walls']['segments']],
        start=(raw['start'][0]*mm, raw['start'][1]*mm, math.radians(raw['start'][2])),
        zone_size=raw['zone_size']*mm,
        bin_size=(raw['bin_size'][0]*mm, raw['bin_size'][1]*mm),
        zones=[dict(name=z['name'], centre=np.array(z['centre'])*mm, heading=math.radians(z.get('heading', 0.)))
               for z in raw['zones']],
        bins=[dict(item=b['item'], centre=np.array(b['centre'])*mm, opening=math.radians(b['opening']), tag=int(b['tag']))
              for b in raw['bins']],
    )
    return a


def bin_for(arena, item):
    for b in arena['bins']:
        if b['item'] == item:
            return b
    raise KeyError(f'no bin for {item}')


def rect(centre, size, yaw=0.):
    """Corners of a size (along yaw, across) rectangle."""
    hx, hy = size[0]/2, size[1]/2
    local = np.array([[-hx, -hy], [hx, -hy], [hx, hy], [-hx, hy]])
    c, s = math.cos(yaw), math.sin(yaw)
    return local @ np.array([[c, s], [-s, c]]) + np.asarray(centre, float)


def footprint_at(pose):
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return FOOTPRINT @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2], float)


def _point_segment(p, a, b):
    d = b - a
    t = 0. if not d @ d else float(np.clip((p - a) @ d / (d @ d), 0., 1.))
    return float(np.linalg.norm(p - (a + t*d)))


def _cross(o, a, b):
    return (a[0] - o[0])*(b[1] - o[1]) - (a[1] - o[1])*(b[0] - o[0])


def _segments_cross(a, b, c, d):
    return (_cross(a, b, c)*_cross(a, b, d) < 0) and (_cross(c, d, a)*_cross(c, d, b) < 0)


def _inside(p, poly):
    """Point inside a convex polygon (counter-clockwise or clockwise)."""
    signs = [_cross(poly[i], poly[(i + 1) % len(poly)], p) for i in range(len(poly))]
    return all(v >= 0 for v in signs) or all(v <= 0 for v in signs)


def segment_polygon_distance(a, b, poly):
    if _inside(a, poly) or _inside(b, poly):
        return 0.
    best = math.inf
    for i in range(len(poly)):
        c, d = poly[i], poly[(i + 1) % len(poly)]
        if _segments_cross(a, b, c, d):
            return 0.
        best = min(best, _point_segment(a, c, d), _point_segment(b, c, d), _point_segment(c, a, b),
                   _point_segment(d, a, b))
    return best


def polygon_distance(p, q):
    if any(_inside(v, q) for v in p) or any(_inside(v, p) for v in q):
        return 0.
    return min(segment_polygon_distance(p[i], p[(i + 1) % len(p)], q) for i in range(len(p)))


def clearances(pose, arena, zones=(), bins=True):
    """Smallest gaps (m) from the robot footprint at pose to the walls, the listed zone squares and the bins."""
    fp = footprint_at(pose)
    out = dict(wall=min(segment_polygon_distance(a, b, fp) - arena['thickness']/2 for a, b in arena['walls']))
    if zones:
        size = (arena['zone_size'],)*2
        out['zone'] = min(polygon_distance(fp, rect(z['centre'], size)) for z in zones)
    if bins:
        out['bin'] = min(polygon_distance(fp, rect(b['centre'], arena['bin_size'], b['opening'])) for b in arena['bins'])
    return out


def look_pose(zone, heading, distance=LOOK_DISTANCE):
    x, y = np.asarray(zone['centre']) - distance*unit(heading)
    return float(x), float(y), wrap(heading)


def choose_look(arena, zone, avoid, margin=.05, step_deg=15.):
    """Look pose for zone: of the headings whose footprint clears walls, bins and the zones in `avoid` (items not
    collected yet, and the target zone itself) by margin, the one with the most room around the base. The preferred
    heading only breaks near-ties (1 cm per 30 deg): the first real runs (2026-12-07) stalled at zone1's west look
    pose, 11 cm from the wall, where Nav2 could not turn the 0.33 x 0.32 m base."""
    preferred = zone['heading']
    best, tried = None, []
    for k in range(int(round(360/step_deg))):
        h = wrap(preferred + math.radians(k*step_deg))
        pose = look_pose(zone, h)
        gaps = clearances(pose, arena, list(avoid) + [zone])
        tried.append(min(gaps.values()))
        if min(gaps.values()) < margin:
            continue
        room = min(v for key, v in gaps.items())
        score = room - .01*abs(math.degrees(wrap(h - preferred)))/30.
        if best is None or score > best[0]:
            best = (score, pose, gaps)
    if best is None:
        raise RuntimeError(f"{zone['name']}: no look pose clears the walls/bins/zones by {margin*100:.0f} cm "
                           f"(best {max(tried)*100:.1f} cm)")
    return best[1], best[2]


def bin_poses(arena, b, gap=BIN_PRE, side=0.):
    """(pre, final) base poses in the drawing frame for bin b. The robot faces into the open side; at pre its front
    face is `gap` from the lip. side: both poses moved this far to the robot's left of the bin's centre line (the arm
    turns to the drop point, bin_drop)."""
    out = unit(b['opening'])
    heading = wrap(b['opening'] + math.pi)
    left = side*unit(heading + math.pi/2)
    lip = np.asarray(b['centre']) + arena['bin_size'][0]/2*out
    pre = lip + (gap + FRONT_X)*out + left
    final = np.asarray(b['centre']) + BIN_STANDOFF*out + left
    return (float(pre[0]), float(pre[1]), heading), (float(final[0]), float(final[1]), heading)


# Release beside the centre line (2026-12-10, user: "차체가 다 가지 말고 팔로 대각선으로"): the base stands to one side of
# the straight approach and joint1 turns the arm to a drop point inside the bin, so the base keeps out of a tight
# spot (the can bin sits behind the I1 stub: straight, the pre-pose gap is 18 cm and the base ends 11 cm into the
# pocket). Held item half extents (m) along the arm and across it. A lying item lies along the arm (the VLA drives
# in along its axis); can 133 x 52.5, PET 173 x 52.8, carton 118 x 50 x 37 mm. Pose unknown: lying (the larger).
HELD_HALF = {'can_slim': (.067, .027), 'pet_bottle': (.087, .027), 'paper_pack': (.059, .025)}
UPRIGHT_HALF = {'can_slim': (.027, .027), 'pet_bottle': (.027, .027), 'paper_pack': (.025, .025)}
DROP_MARGIN = .01        # m: held item to the inner bin walls at the release
GOOD_GAP = .30           # m: a straight approach with at least this pre-pose gap is kept
SIDE_STEP, SIDE_MAX = .01, .25
RELEASE_R_MIN = .29     # m: closer, joint3 passes its R6 limit minus 0.03 rad at the RELEASE height and pitch
SIDE_GAIN = .05         # m: a side offset must widen the pre-pose gap this much over straight (it costs drop room)


def bin_drop(arena, side, item, pose=None, reach=RELEASE[0], step=.005):
    """Arm release for the base at bin_poses(..., side)[1]: (r, yaw) = finger-end distance from joint1 (m) and the
    joint1 angle (rad, + left), for the drop point nearest joint1 that keeps the held item (HELD_HALF or
    UPRIGHT_HALF by pose, turned with the arm) DROP_MARGIN inside the inner walls, RELEASE_R_MIN to reach from
    joint1. None when there is no such point."""
    D, W = arena['bin_size']
    hx, hy = D/2 - BIN_WALL - DROP_MARGIN, W/2 - BIN_WALL - DROP_MARGIN
    along, across = (UPRIGHT_HALF if pose == 'upright' else HELD_HALF)[item]
    centre = BIN_STANDOFF - JOINT1_X              # bin centre ahead of joint1 (0.30 m)
    best = None
    for dx in np.arange(centre - hx, centre + hx + 1e-9, step):
        for dy in np.arange(-side - hy, -side + hy + 1e-9, step):
            r, yaw = math.hypot(dx, dy), math.atan2(dy, dx)
            c, s_ = abs(math.cos(yaw)), abs(math.sin(yaw))
            ex, ey = along*c + across*s_, along*s_ + across*c
            if abs(dx - centre) + ex > hx or abs(dy + side) + ey > hy or not RELEASE_R_MIN - 1e-9 <= r <= reach + 1e-9:
                continue
            if best is None or r < best[0]:
                best = (r, yaw)
    return best


REACH_MAX = .36          # m joint1 -> finger ends for a release from wherever the base stopped (reach_drop). The R6
                         # limits allow 0.385 at 0.15 m up with the wrist 0.2-0.3 rad down; 2.5 cm kept for the sag


def reach_drop(arena, bin_rel, item, pose=None, reach=REACH_MAX, step=.005):
    """Release for the base where it stands, the bin at bin_rel = (x, y, opening) in base_footprint: (r, yaw) of the
    drop point nearest joint1 that keeps the held item (HELD_HALF / UPRIGHT_HALF by pose, lying along the arm)
    DROP_MARGIN inside the inner walls with r in [RELEASE_R_MIN, reach], or None (user 2026-12-13: stop near the
    bin and stretch the arm instead of driving all the way in)."""
    D, W = arena['bin_size']
    hx, hy = D/2 - BIN_WALL - DROP_MARGIN, W/2 - BIN_WALL - DROP_MARGIN
    along, across = (UPRIGHT_HALF if pose == 'upright' else HELD_HALF)[item]
    bx, by, op = bin_rel
    c, s_ = math.cos(op), math.sin(op)
    best = None
    for u in np.arange(-hx, hx + 1e-9, step):
        for v in np.arange(-hy, hy + 1e-9, step):
            dx, dy = bx + u*c - v*s_ - JOINT1_X, by + u*s_ + v*c
            r, yaw = math.hypot(dx, dy), math.atan2(dy, dx)
            if not RELEASE_R_MIN - 1e-9 <= r <= reach + 1e-9 or (best is not None and r >= best[0]):
                continue
            a = yaw - op
            ca, sa = abs(math.cos(a)), abs(math.sin(a))
            if abs(u) + along*ca + across*sa <= hx and abs(v) + along*sa + across*ca <= hy:
                best = (r, yaw)
    return best


def choose_bin_approach(arena, b, item=None, pose=None, margin=.05, step=.01, zones=(), longest=BIN_PRE):
    """choose_bin_pre, also trying the base beside the centre line (bin_drop; pose: the held item's 'upright' /
    'lying', None = lying) when the straight approach leaves less than GOOD_GAP: the smallest side offset reaching
    GOOD_GAP, else the one with the largest gap if that beats straight by SIDE_GAIN. Returns dict(pre, final, gap, side, r, yaw). Straight (side 0)
    releases at the bin centre as before; item None: straight only."""
    sides = [0.] + ([v*k*SIDE_STEP for k in range(1, int(round(SIDE_MAX/SIDE_STEP)) + 1) for v in (1, -1)] if item else [])
    others = [o for o in arena['bins'] if o is not b and not np.allclose(o['centre'], b['centre'])]
    best = None
    for side in sides:
        drop = bin_drop(arena, side, item, pose) if side else (RELEASE[0], 0.)
        if drop is None:
            continue
        final = bin_poses(arena, b, side=side)[1]
        if side:
            fp = footprint_at(final)
            gaps = [segment_polygon_distance(a_, b_, fp) - arena['thickness']/2 for a_, b_ in arena['walls']]
            gaps += [polygon_distance(fp, rect(o['centre'], arena['bin_size'], o['opening'])) for o in others]
            if min(gaps) < margin/2:
                continue
        gap = longest
        while gap >= BIN_STANDOFF - arena['bin_size'][0]/2 - FRONT_X - 1e-9:
            pre, final = bin_poses(arena, b, gap, side)
            if min(clearances(pre, arena, zones, bins=False).values()) >= margin:
                break
            gap -= step
        else:
            continue
        cand = dict(pre=pre, final=final, gap=float(gap), side=float(side), r=float(drop[0]), yaw=float(drop[1]))
        if gap >= min(GOOD_GAP, longest) - 1e-9 and (not side or best is None or gap >= best['gap'] + SIDE_GAIN):
            return cand
        if best is None or (gap > best['gap'] + 1e-9 and (best['side'] or gap >= best['gap'] + SIDE_GAIN)):
            best = cand
    if best is None:
        raise RuntimeError(f"{b['item']} bin: no approach clears the walls/zones by {margin*100:.0f} cm")
    return best


def choose_bin_pre(arena, b, margin=.05, step=.01, zones=(), longest=BIN_PRE):
    """Largest lip gap (<= longest) whose pre pose clears the walls and the listed zones by margin (the can bin
    sits behind the I1 stub)."""
    gap = longest
    while gap >= BIN_STANDOFF - arena['bin_size'][0]/2 - FRONT_X:
        pre, final = bin_poses(arena, b, gap)
        if min(clearances(pre, arena, zones, bins=False).values()) >= margin:
            return pre, final, gap
        gap -= step
    raise RuntimeError(f"{b['item']} bin: no straight approach clears the walls/zones by {margin*100:.0f} cm")


def pick_refusal(arena, zone, xy, bin_margin=.05, zone_margin=.10, bins=None):
    """Why an item seen at xy (drawing frame) must not be grasped for zone, or None. Items already sorted into a bin
    stay there, and anything well outside the target zone's taped square is not this zone's item."""
    xy = np.asarray(xy, float)
    for b in (bins or arena['bins']):
        local = rect(b['centre'], (arena['bin_size'][0] + 2*bin_margin, arena['bin_size'][1] + 2*bin_margin), b['opening'])
        if _inside(xy, local):
            return f"{b['item']} 수거함 안(또는 {bin_margin*100:.0f} cm 안쪽)의 물품"
    half = arena['zone_size']/2 + zone_margin
    off = np.abs(xy - zone['centre'])
    if off.max() > half:
        return (f"{zone['name']} 구역 밖의 물체 (구역 중심에서 {off[0]*1000:.0f}, {off[1]*1000:.0f} mm; "
                f"허용 {half*1000:.0f} mm)")
    return None


def tag_point(arena, b):
    """Tag centre (x, y, z) in the drawing frame: on the inner back wall, facing the open side."""
    xy = np.asarray(b['centre']) - (arena['bin_size'][0]/2 - BIN_WALL)*unit(b['opening'])
    return np.array([xy[0], xy[1], TAG_HEIGHT])


# ---------------------------------------------------------------- map
def load_map(yaml_path):
    """Occupancy grid of a map_server YAML: occ[row, col] (row 0 = top of the image), resolution, origin."""
    from PIL import Image
    yaml_path = Path(yaml_path)
    meta = yaml.safe_load(yaml_path.read_text())
    img = np.asarray(Image.open(yaml_path.parent/meta['image']).convert('L'), float)/255.
    p = img if meta.get('negate', 0) else 1. - img
    return dict(occ=p > meta['occupied_thresh'], free=p < meta['free_thresh'], res=float(meta['resolution']),
                origin=np.array(meta['origin'][:2], float), shape=img.shape)


def map_to_pixel(m, xy):
    """(col, row) of map points; row counted from the top of the image."""
    xy = np.atleast_2d(xy)
    col = np.floor((xy[:, 0] - m['origin'][0])/m['res']).astype(int)
    row = m['shape'][0] - 1 - np.floor((xy[:, 1] - m['origin'][1])/m['res']).astype(int)
    return col, row


def pixel_to_map(m, col, row):
    return np.stack([m['origin'][0] + (np.asarray(col) + .5)*m['res'],
                     m['origin'][1] + (m['shape'][0] - 1 - np.asarray(row) + .5)*m['res']], axis=-1)


def wall_samples(arena, step=.02):
    pts = []
    for a, b in arena['walls']:
        n = max(2, int(np.linalg.norm(b - a)/step) + 1)
        pts.append(a + np.linspace(0, 1, n)[:, None]*(b - a))
    return np.concatenate(pts)


def bin_wall_samples(arena, step=.01):
    """Points along the parts of each bin the lidar (~13 cm up) sees: the two side walls and the back wall
    (16 cm high). The 25 mm lip on the open side is below the scan plane and is left out."""
    D, W = arena['bin_size']
    pts = []
    for b in arena['bins']:
        corners = rect(b['centre'], (D, W), b['opening'])     # along the opening: corners 1, 2 are on the lip side
        for a, c in ((corners[0], corners[3]), (corners[0], corners[1]), (corners[3], corners[2])):
            n = max(2, int(np.linalg.norm(c - a)/step) + 1)
            pts.append(a + np.linspace(0, 1, n)[:, None]*(c - a))
    return np.concatenate(pts)


def write_map(m, occ, yaml_in, yaml_out):
    """Copy of the map at yaml_in with the cells in occ marked occupied, as yaml_out (+ .pgm next to it)."""
    from PIL import Image
    yaml_in, yaml_out = Path(yaml_in), Path(yaml_out)
    yaml_out.parent.mkdir(parents=True, exist_ok=True)
    meta = yaml.safe_load(yaml_in.read_text())
    img = np.array(Image.open(yaml_in.parent/meta['image']).convert('L'))
    img[occ] = 255 if meta.get('negate', 0) else 0
    pgm = yaml_out.with_suffix('.pgm')
    Image.fromarray(img).save(pgm)
    meta['image'] = pgm.name
    lines = [f'image: {pgm.name}', f"mode: {meta.get('mode', 'trinary')}", f"resolution: {meta['resolution']:.3f}",
             f"origin: [{', '.join(f'{v:.3f}' for v in meta['origin'][:2])}, {meta['origin'][2]}]",
             f"negate: {meta.get('negate', 0)}", f"occupied_thresh: {meta['occupied_thresh']}",
             f"free_thresh: {meta['free_thresh']}"]
    yaml_out.write_text('\n'.join(lines) + '\n')
    return yaml_out


KEEPOUT_GROW = 0.      # zone squares grown by this much in the Nav2 zone mask. Nav2 inflates the mask like a wall
                       # (zone_layer before inflation_layer), so the base centre keeps another 0.125 m (inscribed) off


def keepout_cells(m, arena, T, zones, grow=KEEPOUT_GROW):
    """Map cells whose centre lies in a zone square grown by grow (zones are axis-aligned in the drawing)."""
    rows, cols = np.indices(m['shape'])
    xy = T.inverse().point(pixel_to_map(m, cols.ravel(), rows.ravel()))
    out = np.zeros(len(xy), bool)
    half = arena['zone_size']/2 + grow
    for z in zones:
        d = np.abs(xy - z['centre'])
        out |= (d[:, 0] <= half) & (d[:, 1] <= half)
    return out.reshape(m['shape'])


def write_keepout(m, arena, T, zones, yaml_out, grow=KEEPOUT_GROW):
    """Nav2 keepout mask (same grid as the map): black = keep out, white = free. Returns the YAML path."""
    from PIL import Image
    yaml_out = Path(yaml_out)
    yaml_out.parent.mkdir(parents=True, exist_ok=True)
    img = np.full(m['shape'], 254, np.uint8)
    img[keepout_cells(m, arena, T, zones, grow)] = 0
    pgm = yaml_out.with_suffix('.pgm')
    Image.fromarray(img).save(pgm)
    yaml_out.write_text(f"image: {pgm.name}\nmode: trinary\nresolution: {m['res']:.3f}\n"
                        f"origin: [{m['origin'][0]:.3f}, {m['origin'][1]:.3f}, 0]\nnegate: 0\n"
                        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return yaml_out


def add_bins(m, arena, T):
    """Occupancy of map m with the drawn bins placed by the drawing -> map transform T. Returns (occ, new cells)."""
    col, row = map_to_pixel(m, T.point(bin_wall_samples(arena)))
    ok = (col >= 0) & (col < m['shape'][1]) & (row >= 0) & (row < m['shape'][0])
    occ = m['occ'].copy()
    occ[row[ok], col[ok]] = True
    return occ, int(occ.sum() - m['occ'].sum())


def distance_field(m):
    from scipy.ndimage import distance_transform_edt
    return distance_transform_edt(~m['occ'])*m['res']


# ---------------------------------------------------------------- reversing out the way the robot came in
TRAIL_STEP, TRAIL_TURN = .02, .05            # m, rad: odometry sample spacing while driving in
RETRACE_STEP, RETRACE_TURN = .08, math.radians(8.)   # m, rad: waypoint spacing when reversing along the trail
RETRACE_MAX = 1.0                            # m: longest reverse looking for room to turn
TURN_ROOM = .03                              # m: map clearance of the turning circle where the reverse may stop
TURN_RADIUS = float(np.hypot(*FOOTPRINT.T).max())   # m: farthest footprint corner from base_footprint (0.26)


def trail_add(trail, pose, step=TRAIL_STEP, turn=TRAIL_TURN):
    """Append an odometry pose to trail when it moved or turned enough since the last one."""
    pose = np.asarray(pose, float)
    if not trail or np.hypot(*(pose[:2] - trail[-1][:2])) >= step or abs(wrap(pose[2] - trail[-1][2])) >= turn:
        trail.append(pose.copy())


def turn_room(m, field, xy):
    """Gap (m) between the circle the footprint sweeps turning on the spot at xy and the nearest occupied map cell
    (field: distance_field(m)). Negative: a turn there would sweep into a wall or a bin."""
    c, r = map_to_pixel(m, xy)
    c, r = int(np.clip(c[0], 0, m['shape'][1] - 1)), int(np.clip(r[0], 0, m['shape'][0] - 1))
    return float(field[r, c]) - m['res']/2 - TURN_RADIUS


def retrace_plan(trail, pose, back=None, keep=0, room=None, longest=RETRACE_MAX, margin=TURN_ROOM,
                 step=RETRACE_STEP, turn=RETRACE_TURN):
    """Where to reverse to along trail (poses oldest first, the robot now at pose near trail[-1]).

    back: go exactly this far back along the trail (m). Otherwise reverse at least to trail[keep] (the Nav2
    arrival), then on until room(pose) >= margin, no farther than longest (or trail[keep]) -- if no pose there has
    the room, stop at the roomiest. Returns (waypoints, stop, why): waypoints are trail poses, thinned to about
    `step` apart or `turn` of heading, ending at trail[stop]."""
    trail = [np.asarray(p, float) for p in trail]
    if not trail:
        return [], None, '기록 없음'
    pts = [np.asarray(pose, float)] + trail[::-1]
    dist = np.r_[0., np.cumsum(np.hypot(*np.diff(np.array([p[:2] for p in pts]), axis=0).T))]
    idx = list(range(len(trail) - 1, -1, -1))           # pts[i + 1] is trail[idx[i]]
    if back is not None:
        j = next((i for i in range(len(idx)) if dist[i + 1] >= back - 1e-9), len(idx) - 1)
        why = f'{dist[j + 1]*100:.0f} cm 뒤로'
    else:
        first = idx.index(min(max(keep, 0), len(trail) - 1))
        reach = max(longest, dist[first + 1])
        cand = [i for i in range(first, len(idx)) if dist[i + 1] <= reach + 1e-9] or [first]
        rooms = [room(trail[idx[i]]) if room is not None else math.inf for i in cand]
        ok = [i for i, r in zip(cand, rooms) if r >= margin]
        if ok:
            j = ok[0]
            why = f'{dist[j + 1]*100:.0f} cm 뒤로, 회전 여유 {rooms[cand.index(j)]*100:+.0f} cm'
        else:
            k = int(np.argmax(rooms))
            j = cand[k]
            why = (f'{dist[j + 1]*100:.0f} cm 뒤로, {reach*100:.0f} cm 안에 회전 여유 {margin*100:.0f} cm인 곳이 없어 '
                   f'가장 넓은 곳 ({rooms[k]*100:+.0f} cm)')
    way, last = [], pts[0]
    for i in range(j + 1):
        p = pts[i + 1]
        if i == j or np.hypot(*(p[:2] - last[:2])) >= step - 1e-9 or abs(wrap(p[2] - last[2])) >= turn:
            way.append(p)
            last = p
    return way, idx[j], why


def fit_score(m, field, samples, T, clip=.15):
    """Mean distance (m, clipped) from the drawn wall lines placed with T to the nearest occupied map cell."""
    col, row = map_to_pixel(m, T.point(samples))
    ok = (col >= 0) & (col < m['shape'][1]) & (row >= 0) & (row < m['shape'][0])
    d = np.full(len(samples), clip)
    d[ok] = np.minimum(field[row[ok], col[ok]], clip)
    return float(d.mean())


def refine_fit(m, arena, T0, span=(.15, math.radians(8.)), steps=((.02, math.radians(1.)), (.005, math.radians(.25)))):
    """Local search around T0 for the drawing -> map transform that lays the drawn walls on the map walls."""
    field = distance_field(m)
    samples = wall_samples(arena)
    best = (fit_score(m, field, samples, T0), T0)
    reach_xy, reach_th = span
    for dxy, dth in steps:
        T = best[1]
        nxy, nth = int(round(reach_xy/dxy)), int(round(reach_th/dth))
        for i in range(-nth, nth + 1):
            th = T.theta + i*dth
            for dx in np.arange(-nxy, nxy + 1)*dxy:
                for dy in np.arange(-nxy, nxy + 1)*dxy:
                    cand = SE2(th, T.t[0] + dx, T.t[1] + dy)
                    score = fit_score(m, field, samples, cand)
                    if score < best[0]:
                        best = (score, cand)
        reach_xy, reach_th = 2*dxy, 2*dth
    return best[1], best[0]


def wall_coverage(m, arena, T, tol=.075):
    """Fraction of the drawn wall length that lies within tol of an occupied map cell."""
    field = distance_field(m)
    samples = wall_samples(arena)
    col, row = map_to_pixel(m, T.point(samples))
    ok = (col >= 0) & (col < m['shape'][1]) & (row >= 0) & (row < m['shape'][0])
    hit = np.zeros(len(samples), bool)
    hit[ok] = field[row[ok], col[ok]] <= tol
    return float(hit.mean())


def coarse_fits(m, arena):
    """Drawing -> map candidates from the map alone: wall direction (mod 90 deg) from the occupied cells, the four
    rotations, translation from the wall bounding boxes, then refined. The drawn arena is 180-degree symmetric
    (I1 and I2 swap), so the two best candidates can tie: calibrate with the robot at the start pose instead."""
    rows, cols = np.nonzero(m['occ'])
    pts = pixel_to_map(m, cols, rows)
    best_sharp, theta0 = -1., 0.
    for deg in np.arange(0., 90., .5):
        th = math.radians(deg)
        c, s = math.cos(th), math.sin(th)
        rot = pts @ np.array([[c, -s], [s, c]])        # rotate by -th
        sharp = sum(float((np.histogram(rot[:, k], bins=np.arange(rot[:, k].min(), rot[:, k].max() + .04, .02))[0]**2).sum())
                    for k in (0, 1))
        if sharp > best_sharp:
            best_sharp, theta0 = sharp, th
    walls = wall_samples(arena)
    out = []
    for k in range(4):
        th = theta0 + k*math.pi/2
        R = SE2(th).R
        drawn = walls @ R.T
        lo, hi = np.percentile(pts, 1, axis=0), np.percentile(pts, 99, axis=0)
        t = (lo + hi)/2 - (drawn.min(0) + drawn.max(0))/2
        T, score = refine_fit(m, arena, SE2(th, *t), span=(.20, math.radians(4.)))
        out.append((score, T))
    return sorted(out, key=lambda x: x[0])


# ---------------------------------------------------------------- bin view (tag + depth)
def tag_object_points(size=TAG_SIZE):
    """Black-square corners in the tag frame, in the order OpenCV's ArUco detector returns them
    (top-left, top-right, bottom-right, bottom-left; x right, y up, z out of the tag towards the viewer)."""
    h = size/2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)


def detect_tags(gray, K, ids=None, size=TAG_SIZE):
    """{id: 4x4 camera_optical <- tag} for the tag36h11 markers found in a grey image."""
    import cv2
    aruco = cv2.aruco
    dictionary = aruco.getPredefinedDictionary(aruco.DICT_APRILTAG_36h11)
    params = aruco.DetectorParameters() if hasattr(aruco, 'ArucoDetector') else aruco.DetectorParameters_create()
    params.cornerRefinementMethod = aruco.CORNER_REFINE_SUBPIX     # without it the tag read ~2 % too far
    if hasattr(aruco, 'ArucoDetector'):
        corners, found, _ = aruco.ArucoDetector(dictionary, params).detectMarkers(gray)
    else:
        corners, found, _ = aruco.detectMarkers(gray, dictionary, parameters=params)
    out = {}
    if found is None:
        return out
    Km = np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1]], float)
    for c, i in zip(corners, found.ravel()):
        i = int(i)
        if ids is not None and i not in ids:
            continue
        ok, rvec, tvec = cv2.solvePnP(tag_object_points(size), c.reshape(4, 2).astype(float), Km, None,
                                      flags=cv2.SOLVEPNP_IPPE_SQUARE)
        if not ok:
            continue
        T = np.eye(4)
        T[:3, :3] = cv2.Rodrigues(rvec)[0]
        T[:3, 3] = tvec.ravel()
        out[i] = dict(T=T, corners=c.reshape(4, 2), side_px=float(np.linalg.norm(c.reshape(4, 2)[0] - c.reshape(4, 2)[1])))
    return out


def bin_from_tag(T_base_tag, bin_depth):
    """Bin pose (x, y, opening) in the base frame from the tag pose in the base frame. The tag sits on the inner
    back wall and its z axis points out through the open side."""
    z = T_base_tag[:3, 2]
    opening = math.atan2(z[1], z[0])
    centre = T_base_tag[:2, 3] + (bin_depth/2 - BIN_WALL)*unit(opening)
    return float(centre[0]), float(centre[1]), opening, float(T_base_tag[2, 3])


def depth_points(depth, K, T_base_cam, stride=2):
    """Base-frame points (N x 3) of a depth image (metres, 0 = no data)."""
    d = depth[::stride, ::stride]
    v, u = np.nonzero(d > 0)
    z = d[v, u]
    u, v = u*stride, v*stride
    x = (u - K[2])/K[0]*z
    y = (v - K[3])/K[1]*z
    cam = np.stack([x, y, z, np.ones_like(z)], axis=1)
    return (cam @ T_base_cam.T)[:, :3]


def bin_contents(points, bin_pose, bin_size, margin=.02, min_height=.015, max_height=.25):
    """Points inside the bin (walls, lip and floor excluded by margin / min_height), in the bin frame
    (x towards the open side, y left, z up from the floor)."""
    x0, y0, opening = bin_pose[:3]
    c, s = math.cos(opening), math.sin(opening)
    rel = points[:, :2] - (x0, y0)
    local = np.stack([rel[:, 0]*c + rel[:, 1]*s, -rel[:, 0]*s + rel[:, 1]*c, points[:, 2]], axis=1)
    hx = bin_size[0]/2 - BIN_WALL - margin
    hy = bin_size[1]/2 - BIN_WALL - margin
    inside = (np.abs(local[:, 0]) < hx) & (np.abs(local[:, 1]) < hy) & (local[:, 2] > min_height) & (local[:, 2] < max_height)
    return local[inside]


ITEM_MIN_HEIGHT = .035   # m above the floor for the done check. 15 mm passed an empty bin: its floor plate read
                         # 16-31 mm (patrol-1213-230308, PET on the floor outside); every real item gave 670+ points
                         # above 35 mm (12 checks 12-07..12-13)


def item_in_bin(points, bin_pose, bin_size, min_points=120):
    """(verdict, details): something at least ITEM_MIN_HEIGHT tall covering min_points depth samples inside the bin."""
    inside = bin_contents(points, bin_pose, bin_size, min_height=ITEM_MIN_HEIGHT)
    details = dict(points=int(len(inside)))
    if len(inside):
        details.update(top_mm=round(float(np.percentile(inside[:, 2], 95))*1000, 1),
                       centre_mm=[round(float(v)*1000, 1) for v in np.median(inside[:, :2], axis=0)])
    return len(inside) >= min_points, details
