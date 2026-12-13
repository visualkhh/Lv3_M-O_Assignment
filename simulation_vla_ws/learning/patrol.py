"""Patrol search for floor items (project 3 real robot; the user's idea, 2026-12-07).

The zone mission looked 40 cm in front of three fixed zones and missed a can 17-20 cm off a zone centre (it sat at the
image edge, was read as a standing can and the dock went to the X tape beside it). Patrol instead:

  stops     a few points spread over the map (greedy cover of the reachable floor by the scan ring, line of sight on
            the occupancy grid), visited in a short tour.
  scan      at each stop the arm takes the scan pose (gripper up, wrist D435 0.39 m up looking 36 deg down = the
            survey pose; the camera rides on the gripper, so no arm pose gets it higher) and the base turns on the
            spot in SCAN_HEADINGS steps, one colour + depth frame each.
  detect    floor clusters in each frame (item_locator, as precise_dock). Ignored: flat things (X tape, paper,
            < 22 mm tall), too big (boxes, walls, bins), cut by the image edge or the gripper, not item-sized, too
            far for a reliable size, against a wall, outside the arena floor, inside / at a bin.
  approach  Nav2 to a pose with the item ~35 cm ahead of the bumper (where precise_dock expects it): lying items
            along their axis (head or foot first, as trained), upright ones straight on. Then precise_dock + the VLA
            + the bin, as in the zone mission (learning/mission.py patrol).

Pure functions here (no ROS); test_patrol.py checks them offline, also on recorded real frames."""
import math
from pathlib import Path
import sys

import numpy as np
from scipy import ndimage

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(HERE.parent/'tools')]
import item_detector as DT       # noqa: E402
import item_identity as I        # noqa: E402
import item_locator as L         # noqa: E402
import mission_geometry as G     # noqa: E402

SCAN_ARM = (0., -0.256, 0.088, 0.265)  # = mission.SURVEY: best floor cover of all arm poses (0.4-1.3 m ring, 2026-12-07)
SCAN_HEADINGS = 9            # 40 deg turns; the colour image spans 55.5 deg (fx 608 px of 640), 15 deg overlap
VIEW_NEAR, VIEW_FAR = .45, .85    # m from base_footprint: floor ring the scan counts as seen. Real sizes were
                                  # checked up to 0.82 m (104 frames); depth noise grows with distance squared.
                                  # 1.10 until 2026-12-10: 3 stops 0.64-0.70 m apart, items driven over between them
                                  # and met too close at a stop (user); 0.85: 5 stops 0.41-0.50 m apart, 96 % cover
STOP_CLEARANCE = .33         # m stop centre -> nearest occupied cell (footprint circumscribed 0.26 m + arm overhang)
STOP_STEP = .10              # m lattice of candidate stops
STOP_TOL = .30               # m: a Nav2 success this close to a stop counts as there (the scan starts where it stands)
STOP_ITEM_GAP = .33          # m stop -> item (or taped zone centre): footprint circumscribed 0.26 m + half an item
COVER_GOAL = .95             # fraction of the reachable floor the stops must see
FINGER_DEPTH = .28           # m: closer depth is the gripper fingers (10-20 cm from the camera)
# The gripper fingers in the 640 x 480 wrist image (camera and fingers ride on the same link, so the silhouette never
# moves): outline of the dark region in the 80th-percentile brightness of 103 real look frames (2026-12-07), padded.
GRIPPER_OUTLINE = ((238, 245), (310, 245), (312, 405), (395, 420), (400, 480), (0, 480), (0, 435), (150, 395),
                   (235, 300))
GRIPPER_PAD = 10             # px: a cluster this close to the fingers may be partly behind them
GRIPPER_FIT = .6             # ... and is kept only when its size fits an item this well. In 104 real look frames the
                             # whole items next to the fingers fit .60-1.00; a hidden part shows as a poor fit.
BORDER_PX = 6                # clusters touching the image edge are partial views
BASE_CENTER, BASE_RADIUS = -.064, .19   # precise_dock: robot body circle to mask
MIN_POINTS, MIN_WIDTH, MIN_HEIGHT = 100, .012, .022   # precise_dock: smaller = noise, panel edges, tape / paper
LYING_FILL = .7             # lying items stand at least 60 % of their height along this much of their length: real
                             # cans / PET / cartons .88-1.00, a tape measure with its tape out .31 (104 real frames)
MAX_SPAN, JAW_OPEN = .24, .0715   # bigger than any item / wider than the open jaw: box, wall, bin
WALL_GAP = .08               # m: items closer to an occupied cell cannot be approached (or are wall fragments)
WALL_GAP_DET = .02           # m: the same for a detector-named item (YOLO or a Pi track): only a centre on a wall / bin
                             # cell is dropped. 0.08 dropped a carton lying against the wall at 'contact (2 cm)' every
                             # look (patrol-1213-232436; user: 벽에 붙어 있어도 시도); approach_poses decides if there is room
MERGE_RADIUS = .12           # m: sightings this close are one item
APPROACH_GAP = .35           # m bumper -> item centre at the Nav2 approach pose (precise_dock wants 30-40 cm)
APPROACH = G.FRONT_X + APPROACH_GAP     # m base_footprint -> item centre
FOOT_MARGIN = .05            # m footprint -> occupied cells at the approach pose
ITEM_KEEP = .10              # m footprint -> other items still on the floor
MAX_ATTEMPTS = 2
# Steady frames (2026-12-07 18:29): 0.4 s after a turn the arm still swayed; the colour frame and the two depth frames
# were ~45 px apart and the 2-frame median averaged can top and floor into a 4 cm mid-air tail behind a lying can.
SETTLE_S = 1.0               # s still before a view
STEADY_M = .02               # m: a pixel whose depth moves more than this across the 3 frames of a view is dropped
STEADY_FRAC = .03            # ... and more than this share of such pixels means the camera still moves: wait, retake
FAR_TAIL = .03               # m at the far end of a lying cluster left out of the fill (mixed pixels behind it)
# Turning on the spot (2026-12-07 18:29: the base swung into a box 0.3 m away and was pushed 0.4 m). The camera sees
# what stands above the floor next to the robot; every turn is checked against that first.
GRIPPER_BOX = np.array([[.10, -.06], [.27, .06]])   # m base frame: the scan-pose gripper (x 0.25 m ahead, 0.27 m up)
SWEEP_MARGIN = .04           # m between the turning robot and anything seen
OBST_Z = (.025, .45)         # m above the floor: obstacle points (the floor below, nothing the robot can hit above)
OBST_RANGE = .70             # m from base_footprint
OBST_CELL = .02              # m grid of the obstacle points
OBST_MIN_CELL_POINTS = 4     # depth points per cell (single noisy pixels are not obstacles)
OBST_MIN_BLOB = (3, 40)      # cells, points of a connected blob (15 stray points 12 cm up in an empty view, 18:26)
OBST_NEAR_CAM = .24          # m: closer depth is the gripper itself
RELOOK_MAX = 4               # partly seen candidates per stop looked at again
RELOOK_PX = 470              # image column to put such a candidate at (right of the fingers, clear of the edge)
# Detector (learning/item_detector.py, mission.py patrol --detector): a mask covering a depth cluster names it. A sure
# detection also takes clusters the size / colour rules leave out (crushed items are not the intact sizes; a
# clipped or two-tone label puzzles the colour), but never the ones that are too big, cut, hidden or too far.
DET_TRUST = .55              # lowest detector score that decides the item on its own
DET_RESCUE = ('물건 크기·모양 아님 (일부만 보임)',)   # + size / colour unsure, below
# A sure detection whose depth cluster is refused (merged with a wall post: patrol 2026-12-10 17:35, crushed can 0.94
# at 0.87 m in one 23-34 cm cluster) is measured again from the depth points inside its mask alone.
MASK_ERODE = 3               # px the mask is shrunk by first (its edge picks up the background behind the item)
DET_MIN_POINTS = 30          # mask depth points (2 px grid) for a size
# A sure detection farther than VIEW_FAR (same patrol: PET lying 0.88 at 1.25 m) is a place to go and look again.
DET_FAR_MAX = 2.5            # m: farther detections are not followed up
FAR_LOOK = .55               # m base_footprint -> item for the second look, 10 cm inside VIEW_NEAR. 0.70 (middle of
                             # the ring) left the follow-up drives at 10-12 cm and the item still 'far' at 0.73-0.84
                             # (patrol-1213-232436; user: 거리에 비례해서 많이 접근): now the drive is dist - 0.55
# Nav2 counts a goal up to STOP_TOL short as reached: the far look of 2026-12-10 18:25 stood 0.91 m from the can (0.84
# at 18:28), still beyond VIEW_FAR, so it stayed a far detection and was never collected. Still far after the look:
# turn to it and drive straight on to FAR_LOOK, then look again.
CLOSER_MAX = 2              # such drives per far detection
FAR_NEAR = .47               # m: a far detection already about FAR_LOOK away is driven up to this instead (real
                            # 12-13 22:27: a can 0.73 m off stayed 'far', its mask took in the box behind)
FAR_SAME = .30              # m: a far detection this close to the one looked at is the same thing
FAR_MAX = 3                  # far detections followed up per stop
# Scan turn blocked both ways (same patrol: start corner, 7 of 9 views): drive straight this much (m, negative =
# back) to free the turn to the headings left.
UNBLOCK_SHIFTS = (-.08, .08, -.15, .15)
UNBLOCK_WALL = .03           # m footprint -> map walls / bins after that move
# Floor items are below the lidar: a wheel ran onto a crushed can (2026-12-10 17:36) and odometry jumped 20 cm.
# Every item seen and not yet in a bin goes into the Nav2 keepout mask (Nav2 launched with zones:=true).
KEEPOUT_RADIUS = .12         # m disc round each item (a lying can / PET reaches 7-9 cm from its centre)
KEEPOUT_STATES = ('pending', 'failed', 'seen', 'skipped', 'unreachable')
TRACK_KEEP_GAP = .20         # m: a Pi track this close to a known item (or one collected) is that item


# ---------------------------------------------------------------- stops
def reachable_floor(m, start_xy):
    """Free cells connected to the start (8-neighbourhood): the arena floor, not free space seen through gaps."""
    labels, _ = ndimage.label(m['free'], structure=np.ones((3, 3), bool))
    col, row = G.map_to_pixel(m, start_xy)
    k = labels[row[0], col[0]]
    if k == 0:
        rows, cols = np.nonzero(labels)
        j = np.argmin((rows - row[0])**2 + (cols - col[0])**2)
        k = labels[rows[j], cols[j]]
    return labels == k


def line_of_sight(m, a, targets, samples=32):
    """Bool per target: no occupied cell on the segment a -> target (map metres)."""
    t = np.linspace(0., 1., samples)[1:-1]
    pts = a[None, None, :] + t[None, :, None]*(targets[:, None, :] - a[None, None, :])
    col, row = G.map_to_pixel(m, pts.reshape(-1, 2))
    inside = (row >= 0) & (row < m['shape'][0]) & (col >= 0) & (col < m['shape'][1])
    occ = np.ones(len(row), bool)
    occ[inside] = m['occ'][row[inside], col[inside]]
    return ~occ.reshape(len(targets), -1).any(1)


def tour(start_xy, points):
    """Visiting order: nearest neighbour from the start, then 2-opt on the open path."""
    left = list(range(len(points)))
    order, here = [], np.asarray(start_xy, float)
    while left:
        j = min(left, key=lambda k: np.linalg.norm(points[k] - here))
        order.append(j)
        left.remove(j)
        here = points[j]
    path = [np.asarray(start_xy, float)] + [points[k] for k in order]

    def length(p):
        return sum(np.linalg.norm(p[i + 1] - p[i]) for i in range(len(p) - 1))
    improved = True
    while improved:
        improved = False
        for i in range(1, len(path) - 1):
            for k in range(i + 1, len(path)):
                cand = path[:i] + path[i:k + 1][::-1] + path[k + 1:]
                if length(cand) < length(path) - 1e-6:
                    path, improved = cand, True
    return path[1:]


def ring_view(m, c, targets, near=VIEW_NEAR, far=VIEW_FAR):
    """Bool per target: in the scan ring of a stop at c and not hidden by an occupied cell."""
    d = np.linalg.norm(targets - c, axis=1)
    seen = np.zeros(len(targets), bool)
    idx = np.flatnonzero((d >= near) & (d <= far))
    if len(idx):
        seen[idx] = line_of_sight(m, c, targets[idx])
    return seen


def plan_stops(m, start_xy, near=VIEW_NEAR, far=VIEW_FAR, clearance=STOP_CLEARANCE, step=STOP_STEP, goal=COVER_GOAL,
               avoid=(), avoid_radius=STOP_ITEM_GAP):
    """Stops (map frame) whose scan rings see `goal` of the reachable floor, in visiting order. The first stop is the
    start itself (the robot looks round before it moves, so it never drives over an item it has not seen); the rest
    keep avoid_radius from the `avoid` points (taped zone centres: where items are usually put).
    Returns dict(stops, coverage, field, floor, targets, seen, cands)."""
    field = G.distance_field(m)
    floor = reachable_floor(m, start_xy)
    rows, cols = np.nonzero(floor & (field >= WALL_GAP))
    targets = G.pixel_to_map(m, cols, rows)
    k = max(1, int(round(step/m['res'])))
    lattice = np.zeros(m['shape'], bool)
    lattice[::k, ::k] = True
    cr, cc = np.nonzero(floor & lattice & (field >= clearance))
    cands = G.pixel_to_map(m, cc, cr)
    for a in avoid:
        cands = cands[np.linalg.norm(cands - np.asarray(a, float), axis=1) >= avoid_radius]
    if not len(cands):
        raise RuntimeError(f'no stop with {clearance*100:.0f} cm clearance on the reachable floor')
    start = np.asarray(start_xy, float)
    covered = ring_view(m, start, targets, near, far)
    vis = np.array([ring_view(m, c, targets, near, far) for c in cands])
    chosen = []
    while covered.mean() < goal:
        gain = (vis & ~covered).sum(1)
        j = int(np.argmax(gain))
        if gain[j] < .01*len(targets):
            break
        chosen.append(cands[j])
        covered |= vis[j]
    stops = [start] + tour(start, chosen)
    return dict(stops=stops, coverage=float(covered.mean()), field=field, floor=floor, targets=targets, seen=covered,
                cands=cands)


def shift_stop(stop, items, plan, radius=STOP_ITEM_GAP, search=.40):
    """The stop itself, or the nearest candidate within `search` that keeps `radius` from every item still on the
    floor (an item the lidar cannot see must not end up under the robot), or None."""
    items = [np.asarray(i, float) for i in items]
    def clear(p):
        return all(np.linalg.norm(p - i) >= radius for i in items)
    if clear(np.asarray(stop)):
        return np.asarray(stop, float)
    cands = plan['cands']
    d = np.linalg.norm(cands - stop, axis=1)
    for j in np.argsort(d):
        if d[j] > search:
            break
        if clear(cands[j]):
            return cands[j]
    return None


def stop_heading(stop, floor_xy):
    """Face the middle of the floor first (the scan turns all the way round anyway)."""
    d = np.asarray(floor_xy).mean(0) - stop
    return math.atan2(d[1], d[0])


# ---------------------------------------------------------------- one view
_GRIPPER = {}


def gripper_mask(shape=(480, 640)):
    """Bool image: pixels hidden by (or within GRIPPER_PAD of) the gripper fingers."""
    if shape not in _GRIPPER:
        from PIL import Image, ImageDraw
        sx, sy = shape[1]/640, shape[0]/480
        img = Image.new('L', (shape[1], shape[0]), 0)
        ImageDraw.Draw(img).polygon([(u*sx, v*sy) for u, v in GRIPPER_OUTLINE], fill=1)
        _GRIPPER[shape] = ndimage.binary_dilation(np.asarray(img, bool), iterations=GRIPPER_PAD)
    return _GRIPPER[shape]


def behind_gripper(uv, shape):
    mask = gripper_mask(shape)
    return bool(mask[np.clip(uv[:, 1], 0, shape[0] - 1), np.clip(uv[:, 0], 0, shape[1] - 1)].any())


def scan_view(depth, rgb, K, T_cam, base_pose, far=VIEW_FAR, detections=None):
    """Item candidates in one wrist frame.

    depth: H x W metres (0 / nan = no depth), rgb: H x W x 3 on the same grid (or None), K: (fx, fy, cx, cy),
    T_cam: 4 x 4 frame <- camera_color_optical_frame, base_pose: (x, y, heading) of base_footprint in that frame.
    detections: item_detector output for the colour frame (None: no detector, the size / colour rules decide).
    Returns dict(items=[...], ignored=[dict(centre, reason, est)], level=floor fit info)."""
    d = np.nan_to_num(np.asarray(depth, np.float32), nan=0.)
    d[d < FINGER_DEPTH] = 0.
    h, w = d.shape
    fx, fy, cx, cy = K
    pts = L.depth_to_points(d, fx, fy, cx, cy, T_cam, usd=False)
    v, u = np.mgrid[0:h:2, 0:w:2]
    sub = d[::2, ::2]
    ok = np.isfinite(sub) & (sub > .05) & (sub < 3.)
    pixels = np.stack([u[ok], v[ok]], 1)
    pts, level = L.level_floor(pts, np.asarray(T_cam)[:3, 3])
    base = np.asarray(base_pose, float)
    reach = np.linalg.norm(pts[:, :2] - base[:2], axis=1)
    det_pts, det_pixels = pts[reach < DET_FAR_MAX + .25], pixels[reach < DET_FAR_MAX + .25]   # far detections
    pts, pixels = pts[reach < far + .25], pixels[reach < far + .25]
    body = base[:2] + BASE_CENTER*G.unit(base[2])
    keep_out = lambda xy: np.linalg.norm(xy - body, axis=1) < BASE_RADIUS + .02   # noqa: E731
    if rgb is not None and np.asarray(rgb).shape[:2] != (h, w):
        rgb = None
    items, ignored, far_dets, used = [], [], [], []
    cam_xy = np.asarray(T_cam)[:2, 3]

    def accept(cloud, uv, est, start, end, centre, dist, det, sure_det):
        """Identity of a whole item (size / colour, the detector's name when sure); appended to items, or to ignored
        when size and colour disagree and no sure detection names it."""
        sample = cloud[:, 2] > .010
        if rgb is not None and sample.any():
            uu, vv = uv[sample].T
            identity = I.decide(est, np.asarray(rgb)[vv, uu], sample_z=cloud[sample, 2], image_rows=vv)
        else:
            identity = I.decide(est)
        if sure_det:
            identity = dict(identity, item=det['item'], sure=True, source='detector',
                            rules=identity['item'] if identity['sure'] else None)
        if not identity['sure']:
            # Size and colour disagree: on the real floor that was a tape measure (size: can / carton, colour: PET)
            # in all 7 such far sightings of 104 frames (2026-12-04); real items were sure in 84 of 88 near views.
            best = lambda d: max(d, key=d.get) if d else '-'   # noqa: E731
            ignored.append(dict(centre=centre, est=est, dist=dist, identity=identity,
                                reason=f"쓰레기인지 불확실 (크기 {I.KOREAN[best(identity['size'])]}, "
                                       f"색 {I.KOREAN.get(best(identity['colour']), '-')})"))
            return
        if det is not None:
            used.append(det)
        items.append(dict(centre=centre, start=start, end=end, est=est, identity=identity, item=identity['item'],
                          pose=est['pose'], dist=dist, points=int(len(cloud)),
                          detector=None if det is None else dict(name=det['name'], conf=round(det['conf'], 3),
                                                                 crushed=det['crushed'], pose=det['pose'])))

    for idx in L.floor_clusters(pts, base[:2], np.inf, keep_out, max_span=None, bridge_gaps=False):
        if len(idx) < MIN_POINTS:
            continue
        cloud = pts[idx]
        est = L.estimate_item(cloud)
        if est['height'] < MIN_HEIGHT:
            continue                       # X tape, paper, carpet bumps: not worth a line
        start = np.asarray(est['origin'], float)
        end = start + est['length']*np.asarray(est['axis']) if est['pose'] == 'lying' else start
        centre = (start + end)/2
        dist = float(np.linalg.norm(centre - base[:2]))
        span = float(max(np.ptp(cloud[:, :2], axis=0)))
        uv = pixels[idx]
        reason = None
        if span > MAX_SPAN or est['width'] > JAW_OPEN:
            reason = f'너무 큼 {span*100:.0f} cm (박스, 벽, 수거함)'
        elif est['width'] < MIN_WIDTH:
            reason = f'얇음 {est["width"]*1000:.0f} mm (모서리, 잡음)'
        elif dist > far:
            reason = f'멀어서 크기를 못 믿음 ({dist:.2f} m)'
        elif (uv[:, 0].min() < BORDER_PX or uv[:, 0].max() >= w - BORDER_PX or uv[:, 1].min() < BORDER_PX
              or uv[:, 1].max() >= h - BORDER_PX):
            reason = '화면 가장자리에 잘림'
        elif behind_gripper(uv, (h, w)) and not (I.whole_item(est) and I.size_fit(est) >= GRIPPER_FIT):
            reason = '그리퍼에 가려짐'
        elif not I.whole_item(est):
            reason = '물건 크기·모양 아님 (일부만 보임)'
        elif est['pose'] == 'lying' and lying_fill(cloud, est, cam_xy=cam_xy) < LYING_FILL:
            reason = f"높이가 고르지 않음 (채움 {lying_fill(cloud, est, cam_xy=cam_xy):.2f}; 줄자 같은 물건)"
        det = DT.match(detections, uv, (h, w)) if detections is not None else None
        sure_det = det is not None and det['conf'] >= DET_TRUST
        if reason in DET_RESCUE and sure_det:
            reason = None                  # the detector knows it (e.g. a crushed can is no intact size)
        if reason:
            ignored.append(dict(centre=centre, reason=reason, est=est, dist=dist,
                                partial=reason in ('화면 가장자리에 잘림', '그리퍼에 가려짐')))
            continue
        accept(cloud, uv, est, start, end, centre, dist, det, sure_det)

    # Sure detections no accepted cluster took: their own mask points decide (or the floor under the mask, far away).
    for det in detections or ():
        if det['conf'] < DET_TRUST or any(det is u for u in used):
            continue
        name = f"탐지 {det['name']} {det['conf']:.2f}"
        sel = mask_cloud(det, det_pts, det_pixels, (h, w), keep_out)
        if len(sel) < DET_MIN_POINTS:
            fp = DT.floor_position(det, K, T_cam)       # too far / dark for depth: where the mask meets the floor
            if fp is None:
                continue
            centre = np.asarray(fp['xy'], float)
            dist = float(np.linalg.norm(centre - base[:2]))
            if far < dist <= DET_FAR_MAX:
                far_dets.append(dict(centre=centre, dist=dist, item=det['item'], name=det['name'],
                                     conf=round(det['conf'], 3), source='floor'))
            else:
                ignored.append(dict(centre=centre, dist=dist, reason=f'{name}: 깊이 점 부족'))
            continue
        cloud = det_pts[sel]
        est = L.estimate_item(cloud)
        start = np.asarray(est['origin'], float)
        end = start + est['length']*np.asarray(est['axis']) if est['pose'] == 'lying' else start
        centre = (start + end)/2
        dist = float(np.linalg.norm(centre - base[:2]))
        if any(np.linalg.norm(centre - it['centre']) < MERGE_RADIUS for it in items):
            continue                       # the cluster of the same item was taken (mask cover under half)
        span = float(max(np.ptp(cloud[:, :2], axis=0)))
        uv = det_pixels[sel]
        reason = None
        if span > MAX_SPAN or est['width'] > JAW_OPEN:
            # the wall behind came in through the mask: a closer look decides (where the mask meets the floor)
            fp = DT.floor_position(det, K, T_cam)
            fd = None if fp is None else float(np.linalg.norm(np.asarray(fp['xy']) - base[:2]))
            if fd is not None and fd <= DET_FAR_MAX:
                far_dets.append(dict(centre=np.asarray(fp['xy'], float), dist=fd, item=det['item'], name=det['name'],
                                     conf=round(det['conf'], 3), source='floor'))
                continue
            reason = f'{name}: 마스크 안도 너무 큼 {span*100:.0f} cm'
        elif est['height'] < MIN_HEIGHT:
            reason = f"{name}: 마스크 안이 낮음 {est['height']*1000:.0f} mm"
        elif dist > far:
            if dist <= DET_FAR_MAX:
                # Far away the mask also takes in the wall behind (carton 1.4 m: depth 13-20 cm long, the floor
                # contact 8 cm): background only adds distance, so the nearer of the two estimates.
                fp = DT.floor_position(det, K, T_cam)
                source = 'depth'
                if fp is not None and np.linalg.norm(np.asarray(fp['xy']) - base[:2]) < dist:
                    centre, source = np.asarray(fp['xy'], float), 'floor'
                    dist = float(np.linalg.norm(centre - base[:2]))
                far_dets.append(dict(centre=centre, dist=dist, item=det['item'], name=det['name'],
                                     conf=round(det['conf'], 3), source=source))
                continue
            reason = f'{name}: 너무 멂 ({dist:.2f} m)'
        elif (uv[:, 0].min() < BORDER_PX or uv[:, 0].max() >= w - BORDER_PX or uv[:, 1].min() < BORDER_PX
              or uv[:, 1].max() >= h - BORDER_PX):
            reason = '화면 가장자리에 잘림'
        elif behind_gripper(uv, (h, w)) and I.size_fit(est) < GRIPPER_FIT:
            reason = '그리퍼에 가려짐'
        if reason:
            ignored.append(dict(centre=centre, reason=reason, est=est, dist=dist,
                                partial=reason in ('화면 가장자리에 잘림', '그리퍼에 가려짐')))
            continue
        accept(cloud, uv, est, start, end, centre, dist, det, True)
    return dict(items=items, ignored=ignored, far=far_dets, level=level,
                obstacles=obstacle_points(depth, K, T_cam, base_pose, level))


def mask_cloud(det, pts, pixels, shape, keep_out=None):
    """Indices of the item points (above the floor) inside the detection's mask, shrunk by MASK_ERODE px; of those,
    the biggest 1 cm floor cluster (the item is one piece; background seen through the mask edge lies apart)."""
    m = ndimage.binary_erosion(np.asarray(det['mask'], bool), iterations=MASK_ERODE)
    sy, sx = m.shape[0]/shape[0], m.shape[1]/shape[1]
    cols = np.clip((pixels[:, 0]*sx).astype(int), 0, m.shape[1] - 1)
    rows = np.clip((pixels[:, 1]*sy).astype(int), 0, m.shape[0] - 1)
    inside = m[rows, cols] & (pts[:, 2] > L.MIN_Z) & (pts[:, 2] < L.MAX_Z)
    if keep_out is not None and inside.any():
        inside[inside] = ~keep_out(pts[inside, :2])
    idx = np.flatnonzero(inside)
    if len(idx) < DET_MIN_POINTS:
        return idx
    groups = L.floor_clusters(pts[idx], pts[idx, :2].mean(0), np.inf, max_span=None, bridge_gaps=False)
    return idx[max(groups, key=len)] if groups else idx[:0]


def lying_fill(cloud, est, step=.01, cam_xy=None, tail=FAR_TAIL):
    """Fraction of 1 cm slices along a lying cluster's axis whose top reaches 60 % of the cluster height.
    cam_xy: the camera; up to `tail` at the end away from it is left out (depth mixes the item's far edge with the
    floor behind it into a low tail: a can lying end-on to the camera, 2026-12-07)."""
    xy = cloud[:, :2]
    axis = np.asarray(est['axis'], float)
    t = (xy - xy.mean(0)) @ axis
    lo, hi = np.percentile(t, 2), np.percentile(t, 98)
    if cam_xy is not None and hi - lo > 2*tail:
        if axis @ (xy.mean(0) - np.asarray(cam_xy, float)) >= 0:
            hi -= tail             # +axis points away from the camera: the far end is hi
        else:
            lo += tail
    edges = np.arange(lo, hi + step, step)
    tall = []
    for a, b in zip(edges[:-1], edges[1:]):
        z = cloud[(t >= a) & (t < b), 2]
        tall.append(len(z) > 3 and np.percentile(z, 90) >= .6*est['height'])
    return float(np.mean(tall)) if tall else 0.


def obstacle_points(depth, K, T_cam, base_pose, level=None):
    """xy (frame of T_cam) of 2 cm cells with something standing OBST_Z above the floor within OBST_RANGE of the
    robot: boxes, walls, bins, items. Unlike the item search this keeps the near field (boxes beside the robot)
    and leaves out only the gripper's own pixels."""
    d = np.nan_to_num(np.asarray(depth, np.float32), nan=0.).copy()
    d[gripper_mask(d.shape)] = 0.
    d[d < OBST_NEAR_CAM] = 0.
    fx, fy, cx, cy = K
    pts = L.depth_to_points(d, fx, fy, cx, cy, T_cam, usd=False)
    if not len(pts):
        return np.zeros((0, 2))
    pts, _ = L.level_floor(pts, np.asarray(T_cam)[:3, 3])
    base = np.asarray(base_pose, float)
    rel = pts[:, :2] - base[:2]
    keep = (pts[:, 2] > OBST_Z[0]) & (pts[:, 2] < OBST_Z[1]) & (np.hypot(*rel.T) < OBST_RANGE)
    # not the robot itself (its front plate can show at the bottom of the image)
    c, s = math.cos(base[2]), math.sin(base[2])
    bx, by = rel[:, 0]*c + rel[:, 1]*s, -rel[:, 0]*s + rel[:, 1]*c
    lo, hi = G.FOOTPRINT.min(0), G.FOOTPRINT.max(0)
    keep &= ~((bx > lo[0] - .02) & (bx < hi[0] + .02) & (by > lo[1] - .02) & (by < hi[1] + .02))
    cells, counts = np.unique(np.floor(pts[keep, :2]/OBST_CELL).astype(int), axis=0, return_counts=True)
    cells, counts = cells[counts >= OBST_MIN_CELL_POINTS], counts[counts >= OBST_MIN_CELL_POINTS]
    if not len(cells):
        return np.zeros((0, 2))
    # lone specks (a few flying pixels) are not obstacles: keep blobs of OBST_MIN_BLOB cells / points
    grid = np.zeros(tuple(np.ptp(cells, 0) + 3), int)
    idx = cells - cells.min(0) + 1
    grid[idx[:, 0], idx[:, 1]] = counts
    lab, n = ndimage.label(grid > 0, structure=np.ones((3, 3)))
    cell_n = ndimage.sum(grid > 0, lab, range(1, n + 1))
    point_n = ndimage.sum(grid, lab, range(1, n + 1))
    good = np.zeros(n + 1, bool)
    good[1:] = (cell_n >= OBST_MIN_BLOB[0]) & (point_n >= OBST_MIN_BLOB[1])
    return (cells[good[lab[idx[:, 0], idx[:, 1]]]] + .5)*OBST_CELL


def _box_gap(bx, by, box):
    dx = np.maximum(np.maximum(box[0, 0] - bx, bx - box[1, 0]), 0.)
    dy = np.maximum(np.maximum(box[0, 1] - by, by - box[1, 1]), 0.)
    return np.hypot(dx, dy)


def robot_gap(pose, pts):
    """Per point: distance (m) to the robot at pose (base footprint + scan-pose gripper); 0 inside."""
    pts = np.asarray(pts, float).reshape(-1, 2)
    rel = pts - np.asarray(pose[:2], float)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    bx, by = rel[:, 0]*c + rel[:, 1]*s, -rel[:, 0]*s + rel[:, 1]*c
    foot = np.array([G.FOOTPRINT.min(0), G.FOOTPRINT.max(0)])
    return np.minimum(_box_gap(bx, by, foot), _box_gap(bx, by, GRIPPER_BOX))


def turn_clear(pose, angle, obstacles, margin=SWEEP_MARGIN, step=math.radians(5.)):
    """Can the robot turn on the spot from pose by angle (rad) without coming within margin of an obstacle point?
    Points the turn does not bring closer (already beside the robot, or left behind) do not count.
    Returns (ok, smallest gap reached, m)."""
    pts = np.asarray(obstacles, float).reshape(-1, 2)
    if not len(pts):
        return True, math.inf
    pts = pts[np.hypot(*(pts - np.asarray(pose[:2])).T) < .45]
    if not len(pts):
        return True, math.inf
    start = robot_gap(pose, pts)
    worst = np.full(len(pts), np.inf)
    for a in np.linspace(0., angle, max(2, int(abs(angle)/step) + 2)):
        worst = np.minimum(worst, robot_gap((pose[0], pose[1], pose[2] + a), pts))
    hit = (worst < margin) & (worst < start - .005)
    return (not hit.any()), float(worst[hit].min() if hit.any() else worst.min())


def unblock_shift(pose, angle, obstacles, map_ok=None, shifts=UNBLOCK_SHIFTS, margin=SWEEP_MARGIN):
    """Straight move (m along the heading, negative = back) after which the robot at pose can turn by angle without
    sweeping into the obstacle points, the move itself bringing nothing within margin; map_ok(shift) -> False refuses
    a move against the map (walls, bins: the depth views may not have seen what is behind). None if no shift works."""
    pts = np.asarray(obstacles, float).reshape(-1, 2)
    c, s = math.cos(pose[2]), math.sin(pose[2])
    at = lambda d: (pose[0] + d*c, pose[1] + d*s, pose[2])   # noqa: E731
    before = robot_gap(pose, pts) if len(pts) else None
    for d in shifts:
        if map_ok is not None and not map_ok(d):
            continue
        if before is not None:
            path = np.min([robot_gap(at(t), pts) for t in np.linspace(0., d, 6)[1:]], axis=0)
            if ((path < margin) & (path < before - .005)).any():
                continue
        if turn_clear(at(d), angle, pts, margin)[0]:
            return d
    return None


def far_targets(far, known, looked, radius=MERGE_RADIUS, limit=FAR_MAX):
    """Far detections worth a second look: one per place (the surest), none near a known item or a place already
    looked at again, nearest first."""
    out = []
    for f in sorted(far, key=lambda e: -e['conf']):
        c = np.asarray(f['centre'], float)
        if any(np.linalg.norm(c - np.asarray(k['centre'])) < radius for k in known):
            continue
        if any(np.linalg.norm(c - np.asarray(x)) < radius for x in looked):
            continue
        if any(np.linalg.norm(c - o['centre']) < radius for o in out):
            continue
        out.append(dict(f, centre=c))
    return sorted(out, key=lambda e: e['dist'])[:limit]


def closer_drive(pose, target, m, field, floor, others=(), distance=FAR_LOOK, wall=UNBLOCK_WALL, step=.05):
    """Turn on the spot to face target, then straight on to `distance` from it: (turn rad, d m). Shortened to half
    where a wall, a bin or another item (others) is in the way; None when that does not fit either or under 5 cm is
    left. Gaps are footprint_gap (walls >= wall, items >= ITEM_KEEP + wall), or no smaller than where it stands."""
    x, y, h = map(float, pose)
    rel = np.asarray(target, float) - (x, y)
    heading = math.atan2(rel[1], rel[0])
    full = float(np.linalg.norm(rel)) - distance
    if full < .05:
        return None
    least = min(wall, footprint_gap((x, y, h), m, field, floor, others) - .005)
    turn = G.wrap(heading - h)
    sweep = [(x, y, h + a) for a in np.linspace(0., turn, max(2, int(abs(turn)/math.radians(10.)) + 2))[1:]]
    if any(footprint_gap(q, m, field, floor, others) < least for q in sweep):
        return None
    for d in (full, full/2):
        if d < .05:
            break
        path = [(x + r*math.cos(heading), y + r*math.sin(heading), heading)
                for r in np.linspace(0., d, int(d/step) + 2)[1:]]
        if all(footprint_gap(q, m, field, floor, others) >= least for q in path):
            return turn, d
    return None


def relook_targets(partial, known, limit=RELOOK_MAX, radius=MERGE_RADIUS):
    """Partly seen candidates (cut by the image edge / behind the fingers) worth turning to: one per place, none
    where a whole item is already known, nearest first."""
    out = []
    for p in sorted(partial, key=lambda e: e['dist']):
        c = np.asarray(p['centre'], float)
        if any(np.linalg.norm(c - k['centre']) < radius for k in known):
            continue
        if any(np.linalg.norm(c - o['centre']) < radius for o in out):
            continue
        out.append(p)
    return out[:limit]


def relook_heading(pose, centre, K=None, column=RELOOK_PX):
    """Base heading that puts centre at image column `column` (right of the fingers)."""
    fx, cx = (K[0], K[2]) if K is not None else (607.9, 320.)
    bearing = math.atan2(centre[1] - pose[1], centre[0] - pose[0])
    return G.wrap(bearing + math.atan((column - cx)/fx))


def bin_refusal(arena, bins, xy, margin=.05):
    """Reason not to take an item at xy (drawing frame) because it is in or at a bin, else None."""
    for b in bins:
        box = G.rect(b['centre'], (arena['bin_size'][0] + 2*margin, arena['bin_size'][1] + 2*margin), b['opening'])
        if G._inside(np.asarray(xy, float), box):
            return f"{b['item']} 수거함 안(또는 {margin*100:.0f} cm 안쪽)"
    return None


def screen(items, m, field, floor, refuse=None):
    """Split view candidates (map frame) into (kept, ignored) by where they lie. A detector-named item (key
    'detector' or 'name') may lie closer to a wall (WALL_GAP_DET) than an unnamed depth cluster (WALL_GAP)."""
    kept, ignored = [], []
    for it in items:
        col, row = G.map_to_pixel(m, it['centre'])
        col, row = int(col[0]), int(row[0])
        reason = None
        if not (0 <= row < m['shape'][0] and 0 <= col < m['shape'][1]) or not floor[row, col]:
            reason = '경기장 바닥 밖'
        elif field[row, col] < (WALL_GAP_DET if it.get('detector') or it.get('name') else WALL_GAP):
            reason = f'벽·수거함에 붙음 ({field[row, col]*100:.0f} cm)'
        elif refuse is not None:
            reason = refuse(it['centre'])
        if reason:
            ignored.append(dict(it, reason=reason))
        else:
            kept.append(it)
    return kept, ignored


def merge(known, found, radius=MERGE_RADIUS):
    """Fold sightings into `known` (same item when the centres are within radius; the nearest view's measurement
    wins: sizes and positions are best close up). Returns the entries that are new."""
    new = []
    for f in found:
        near = [k for k in known if k['state'] in ('pending', 'failed') and
                np.linalg.norm(k['centre'] - f['centre']) < radius]
        if near:
            k = near[0]
            k['seen'] += 1
            if f['dist'] < k['dist']:
                k.update({key: f.get(key) for key in ('centre', 'start', 'end', 'est', 'identity', 'item', 'pose',
                                                      'dist', 'points', 'detector')})
            continue
        entry = dict(f, id=len(known) + 1, seen=1, attempts=0, state='pending')
        known.append(entry)
        new.append(entry)
    return new


def label(entry):
    ident = entry.get('identity') or {}
    det = entry.get('detector')
    item = I.KOREAN.get(entry['item'], entry['item'])
    pose = '누움' if entry['pose'] == 'lying' else '세움'
    text = ('찌그러진 ' if det and det['crushed'] else '') + f"{item} {pose}"
    if det:
        rules = ident.get('rules') if ident.get('source') == 'detector' else entry['item']
        text += f" (탐지 {det['name']} {det['conf']:.2f}" + (
            ', 크기·색으론 불확실' if rules is None else '' if rules == entry['item']
            else f", 크기·색으론 {I.KOREAN.get(rules, rules)}") + ')'
    return text + ('' if ident.get('sure', True) else ' (불확실)')


# ---------------------------------------------------------------- approach
def footprint_gap(pose, m, field, floor, others=(), step=.025):
    """Smallest gap (m) between the base footprint at pose and the walls / bins / other items; -inf off the floor."""
    return poly_gap(G.footprint_at(pose), m, field, floor, others, step)


def drive_gap(pose, d, m, field, floor, others=(), step=.025):
    """footprint_gap of the strip a straight drive of d m (negative: reverse) from pose adds to the footprint: the
    floor the base moves onto. Only that strip counts: the sides do not change, and after a bin drop the footprint
    front already overlaps the bin it backs away from. inf for d = 0."""
    if abs(d) < 1e-6:
        return math.inf
    front, rear = float(G.FOOTPRINT[:, 0].max()), float(G.FOOTPRINT[:, 0].min())
    x0, x1 = (front, front + d) if d > 0 else (rear + d, rear)
    y0, y1 = float(G.FOOTPRINT[:, 1].min()), float(G.FOOTPRINT[:, 1].max())
    strip = np.array([[x0, y0], [x1, y0], [x1, y1], [x0, y1]])
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return poly_gap(strip @ np.array([[c, s], [-s, c]]) + np.asarray(pose[:2], float), m, field, floor, others, step)


def poly_gap(poly, m, field, floor, others=(), step=.025):
    """Smallest gap (m) between the convex 4-corner polygon poly (map frame) and the walls / bins / other items
    (item centres: ITEM_KEEP - FOOT_MARGIN + 5 cm round each counts as the item); -inf where it leaves the floor."""
    lo, hi = poly.min(0), poly.max(0)
    gx, gy = np.meshgrid(np.arange(lo[0], hi[0] + 1e-9, step), np.arange(lo[1], hi[1] + 1e-9, step))
    grid = np.stack([gx.ravel(), gy.ravel()], 1)
    inside = np.array([G._inside(p, poly) for p in grid], bool)
    edge = np.concatenate([np.linspace(poly[i], poly[(i + 1) % 4], 12) for i in range(4)])
    pts = np.concatenate([grid[inside], edge])
    col, row = G.map_to_pixel(m, pts)
    ok = (row >= 0) & (row < m['shape'][0]) & (col >= 0) & (col < m['shape'][1])
    if not ok.all() or not floor[row, col].all():
        return -math.inf
    gap = float(field[row, col].min()) - m['res']/2
    for o in others:
        gap = min(gap, float(np.linalg.norm(pts - np.asarray(o), axis=1).min()) - (ITEM_KEEP - FOOT_MARGIN) - .05)
    return gap


def approach_poses(target, robot_xy, m, field, floor, others=(), distance=APPROACH, margin=FOOT_MARGIN):
    """Nav2 goals (x, y, heading) in the map frame that put the item `distance` ahead of base_footprint, best first.
    Lying: along its axis, head or foot first (the VLA was trained so), then up to 20 deg off it, then any side.
    Upright: straight from where the robot is, then turning round the item in 30 deg steps."""
    c = np.asarray(target['centre'], float)
    toward = math.atan2(c[1] - robot_xy[1], c[0] - robot_xy[0])
    ring = [toward + math.radians(a) for a in (0, 30, -30, 60, -60, 90, -90, 120, -120, 150, -150, 180)]
    if target['pose'] == 'lying':
        axis = np.asarray(target['est']['axis'], float)
        a = math.atan2(axis[1], axis[0])
        ends = sorted((a, a + math.pi), key=lambda h: abs(G.wrap(h - toward)))
        headings = ends + [e + math.radians(s) for s in (20, -20) for e in ends] + ring
    else:
        headings = ring
    out = []
    for hd in headings:
        hd = G.wrap(hd)
        base = c - distance*G.unit(hd)
        pose = (float(base[0]), float(base[1]), float(hd))
        gap = footprint_gap(pose, m, field, floor, others)
        if gap >= margin and not any(abs(G.wrap(hd - p[2])) < math.radians(5) for p, _ in out):
            out.append((pose, gap))
    return out


# Dragging a lying item off a wall (user 2026-12-13: 벽에 붙은 건 긁어 오기). The base faces the wall, the closed
# fingers press on the item's top just past its centre (wall side) and the base backs off with the arm held, so the
# item comes with it; then the normal approach and dock run on the new spot.
SCRAPE_GAP = .08             # m item centre -> wall cell (WALL_GAP): lying items this close are dragged out first
SCRAPE_PARALLEL = math.radians(45.)    # axis within this of the wall: across it (head-first) the dock reaches it
SCRAPE_R = .30               # m joint1 -> press point (the R6 limits allow wrist pitch 0.6-0.9 rad at 2.5-9 cm up)
SCRAPE_PAST = .015           # m press point past the item centre, towards the wall
SCRAPE_PRESS = .015          # m finger ends below the item's top
SCRAPE_PULL = .15            # m base reverse while pressing
SCRAPE_PRE = .20             # m the Nav2 goal stands this much farther back; odometry drives the rest
SCRAPE_STAND_GAP = .03       # m footprint -> walls / items at the press pose


def wall_normal(m, xy, band=.04):
    """(distance m, unit vector) from the nearest occupied cells of m to map point xy: the mean direction away from
    the occupied cells within `band` of the nearest one."""
    rows, cols = np.nonzero(m['occ'])
    pts = G.pixel_to_map(m, cols, rows)
    v = np.asarray(xy, float) - pts
    d = np.linalg.norm(v, axis=1)
    near = d <= d.min() + band
    n = (v[near]/np.maximum(d[near], 1e-6)[:, None]).sum(axis=0)
    return float(d.min()), n/max(np.linalg.norm(n), 1e-9)


def scrape_plan(t, m, field, floor, others=(), at_bin=None):
    """For a lying item t whose centre is within SCRAPE_GAP of a wall and lies along it: dict(pre, stand, normal,
    top, wall) (map frame; normal points away from the wall), else None. at_bin(xy): reason the nearest occupied cell
    is a bin (no dragging there: the item may be in it)."""
    if t.get('pose') != 'lying' or t.get('scraped'):
        return None
    c = np.asarray(t['centre'], float)
    col, row = G.map_to_pixel(m, c)
    if not (0 <= row[0] < m['shape'][0] and 0 <= col[0] < m['shape'][1]) or field[row[0], col[0]] >= SCRAPE_GAP:
        return None
    dist, n = wall_normal(m, c)
    if at_bin is not None and at_bin(c - n*dist):
        return None
    axis = np.asarray((t.get('est') or {}).get('axis', (0., 0.)), float)
    if np.linalg.norm(axis) > 1e-6 and abs(axis @ n)/np.linalg.norm(axis) > math.sin(SCRAPE_PARALLEL):
        return None
    heading = math.atan2(-n[1], -n[0])
    press = c - n*SCRAPE_PAST
    stand = press + n*(SCRAPE_R + G.JOINT1_X)
    pre = stand + n*SCRAPE_PRE
    stand, pre = (float(stand[0]), float(stand[1]), heading), (float(pre[0]), float(pre[1]), heading)
    if footprint_gap(stand, m, field, floor, others) < SCRAPE_STAND_GAP or footprint_gap(pre, m, field, floor, others) < FOOT_MARGIN:
        return None
    top = float((t.get('est') or {}).get('height', .05))
    return dict(pre=pre, stand=stand, normal=n, top=top, wall=dist)


def keepout_points(known, tracks=()):
    """Floor items Nav2 must not drive over (map frame): every known item not in a bin, and every confirmed Pi track
    (detect_node, map frame) that is not a known item."""
    pts = [np.asarray(k['centre'], float) for k in known if k['state'] in KEEPOUT_STATES]
    for t in tracks:
        if not t.get('confirmed'):
            continue
        xy = np.asarray(t['xy'], float)
        if not any(np.linalg.norm(xy - np.asarray(k['centre'])) < TRACK_KEEP_GAP for k in known):
            pts.append(xy)
    return pts


def write_item_keepout(m, items_xy, yaml_out, radius=KEEPOUT_RADIUS, extra=None):
    """Nav2 keepout mask (map grid) with a disc at each item still on the floor: the lidar cannot see them, and Nav2
    (zones:=true) inflates the discs like walls. extra: more keep-out cells (bool, map shape: the taped zones).
    Returns the YAML path."""
    from PIL import Image
    yaml_out = Path(yaml_out)
    yaml_out.parent.mkdir(parents=True, exist_ok=True)
    rows, cols = np.indices(m['shape'])
    xy = G.pixel_to_map(m, cols.ravel(), rows.ravel())
    keep = np.zeros(len(xy), bool)
    for c in items_xy:
        keep |= np.linalg.norm(xy - np.asarray(c, float), axis=1) <= radius
    img = np.full(m['shape'], 254, np.uint8)
    img[keep.reshape(m['shape'])] = 0
    if extra is not None:
        img[np.asarray(extra, bool).reshape(m['shape'])] = 0
    pgm = yaml_out.with_suffix('.pgm')
    Image.fromarray(img).save(pgm)
    yaml_out.write_text(f"image: {pgm.name}\nmode: trinary\nresolution: {m['res']:.3f}\n"
                        f"origin: [{m['origin'][0]:.3f}, {m['origin'][1]:.3f}, 0]\nnegate: 0\n"
                        'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
    return yaml_out


def summary(entry):
    """JSON-friendly view of a known item."""
    return dict(id=entry['id'], item=entry['item'], pose=entry['pose'], state=entry['state'], seen=entry['seen'],
                attempts=entry['attempts'], centre=[round(float(v), 3) for v in entry['centre']],
                sure=bool((entry.get('identity') or {}).get('sure', False)), result=entry.get('result'),
                detector=entry.get('detector'))


# ---------------------------------------------------------------- picture
def draw_patrol(m, plan, out, start=None, known=(), scale=8):
    """Map with the reachable floor, the floor the stops see, the tour and the known items."""
    from PIL import Image, ImageDraw
    base = np.where(m['occ'], 0, np.where(m['free'], 255, 205)).astype(np.uint8)
    img = np.stack([base]*3, -1)
    img[plan['floor'] & ~m['occ']] = (225, 240, 255)
    col, row = G.map_to_pixel(m, plan['targets'][plan['seen']])
    img[row, col] = (200, 235, 200)
    pic = Image.fromarray(img).resize((m['shape'][1]*scale, m['shape'][0]*scale), Image.NEAREST)
    d = ImageDraw.Draw(pic)

    def px(xy):
        xy = np.atleast_2d(xy)
        return [((p[0] - m['origin'][0])/m['res']*scale, (m['shape'][0] - (p[1] - m['origin'][1])/m['res'])*scale)
                for p in xy]
    path = ([start[:2]] if start is not None else []) + list(plan['stops'])
    if len(path) > 1:
        d.line(px(np.array(path)), fill=(120, 120, 120), width=2)
    for k, s in enumerate(plan['stops']):
        (x, y), = px(s)
        r = VIEW_FAR/m['res']*scale
        d.ellipse((x - r, y - r, x + r, y + r), outline=(0, 160, 0))
        d.ellipse((x - 7, y - 7, x + 7, y + 7), fill=(0, 120, 0))
        d.text((x + 9, y - 6), str(k + 1), fill=(0, 0, 0))
    if start is not None:
        (x, y), = px(start[:2])
        d.rectangle((x - 6, y - 6, x + 6, y + 6), outline=(0, 0, 0), width=2)
    colours = {'pending': (220, 0, 0), 'collected': (0, 90, 255), 'failed': (150, 0, 150), 'unreachable': (120, 120, 0)}
    for k in known:
        (x, y), = px(k['centre'])
        d.ellipse((x - 6, y - 6, x + 6, y + 6), fill=colours.get(k['state'], (0, 0, 0)))
        d.text((x + 8, y + 2), f"{k['id']} {k['item']}", fill=(0, 0, 0))
    pic.save(out)
    return out
