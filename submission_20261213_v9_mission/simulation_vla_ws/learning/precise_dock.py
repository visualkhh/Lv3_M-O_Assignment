"""Precise docking on the real robot: wrist D435 depth -> item pose -> base parked where the grasp student expects.

The student (learning/ros_student.py) only grasps from the pose it was trained at: item straight ahead at the
grasp distance, lying items approached along their axis. This node does the rule-based part in between, the
same way the Isaac teacher does (sim/project3_teacher.py perceive_and_dock, sim/item_locator.py):

  1. arm to the observation pose (joint2 calibration and sag compensation as in ros_student),
  2. a few aligned depth frames (PNG over Wi-Fi), camera pose from the joints (robot/project3.urdf; the Pi's TF
     often has the D435 on the base front), floor levelled, item located, docking pose planned,
  3. drive (odometry) to 20 cm short of the docking pose, already on the final heading; the item is still above
     the gripper fingers in the image there,
  4. look again (and correct up to --rounds times), then drive the last 20 cm straight in.

Start with the robot facing the item, about --expect-distance from base_footprint to the item (default: the
teacher's observation stop, 0.15 m short of docking). Without --execute nothing moves: the arm is assumed to be
in the observation pose already (or pass --arm to move it) and the plan is only printed.

  source ~/waffle_mpx/src/tools/lyrical_env.bash
  python3 learning/precise_dock.py --item can_slim --arm             # look and plan (arm moves, base does not)
  python3 learning/precise_dock.py --item can_slim --arm --execute   # and drive there
  python3 learning/precise_dock.py --instruction '누운 캔을 집어' --arm --execute  # select among visible objects
Then run learning/ros_student.py from the docked pose.
"""
import argparse
from datetime import datetime
import io
import json
import math
from pathlib import Path
import sys
import time
import warnings

import numpy as np

from pc_chime import ask   # chime on the PC, then input()

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
import floor_grasp as F       # noqa: E402
import item_locator as L      # noqa: E402
import real_arm               # noqa: E402
import item_identity as I     # noqa: E402
from instructions_v9 import Target, parse_target   # noqa: E402

JOINTS = ('joint1', 'joint2', 'joint3', 'joint4')
BASE_CENTER, BASE_RADIUS = -.064, .19     # base footprint circle for masking the robot in depth
# XY bounds relative to base_footprint. Include the rounded base.stl's front and sides, which extend
# beyond the URDF collision box, and the separate wheel bounds from project3.urdf.
BASE_BOXES = (((-.197, -.140), (.078, .140)),
              ((-.033, .135), (.033, .154)),
              ((-.033, -.154), (.033, -.135)))
BASE_CLEARANCE = .020
PATH_STEP, DRIVE_TIMEOUT = .05, 30.        # s: control interval and maximum duration of a leg
PATH_SAMPLE_PAD = .004                     # m: bounds motion of the footprint between a point and its nearest sample
SHORT_MOVE = .03                           # m: below this the base only drives straight (no turn in place)
STEER_ONLY = .15                           # rad: heading errors below this are steered while driving
TURN_W = .25                               # rad/s: turn in place limit of the odometry drives (precise_dock,
                                           # mission go_odom / turn_by / look-around). 0.35 until 2026-12-13
                                           # (user: turn slower)
ROUGH_SIDE = .05                           # m: a sideways error up to this is left alone (--rough-side). User
                                           # 2026-12-13: a few cm off made the base spin ~90 deg, creep sideways and
                                           # spin back; face the docking heading and drive straight instead.
FRONT_X = -.064 + .266/2                   # m: front face of the Waffle base ahead of base_footprint
JAW_OPEN, JAW_MARGIN = .0715, .015            # m: open jaw gap (floor_grasp) and clearance needed
MIN_WIDTH, MIN_POINTS = .012, 100             # smaller clusters are panels or depth noise, not items
MIN_HEIGHT = .022                          # m: the lowest item (carton on its 25 mm face) stands taller than
                                           #    paper, cables and stickers on the floor
NEAR_VIEW = (0., .62, -.11, -.10)        # camera ~10 cm closer to an item 40 cm ahead (--camera-check)
VIEW_NEAR, VIEW_FAR = .267, .84               # m ahead of base_footprint: floor in view at OBSERVE
WIDE_RADIUS = .30                         # m: second, wider search when nothing is near the expected spot
SOUND_TOPIC = '/opencr/sound'             # OpenCR buzzer, std_msgs/UInt8 (tools/opencr_sound.patch on the Pi)
SOUND_OK = 6                              # short soft "OK" chirp when the item identity is sure (user 2026-12-13)
HANDOVER_SHORT_MAX = .10                  # m: a hand-over drive blocked this short of its goal hands over from there
CLOSER_FROM = .42                         # m item centre ahead of the front face: an unsure item farther than this
CLOSER_LOOK = .35                         # is driven up to this and looked at again (patrol-1213-212456: a lying
CLOSER_BEARING = math.radians(35.)        # carton 53 cm ahead read pack_lying 0.45, the same one 37 cm ahead 0.83)
STEP_BACK = .12                           # m: reverse this far and look again when the item is only partly seen.
                                          # The fingers leave a wide no-depth band to their left (stereo shadow),
                                          # so an item lying close in front shows only a fragment.
VERIFY_BACK = .20                         # m short of the docking pose for the second look. The gripper fingers
                                          # hide the image centre below row ~246 (floor 37 cm ahead of the bumper):
                                          # at 10 cm short (item 25 cm ahead) the carton vanished behind them
                                          # (dock-20261204-210759). 20 cm short leaves the item ~35 cm ahead, as at
                                          # the first look, and the last leg a straight 20 cm drive.
DEPTH_TOPIC = '/camera/aligned_depth_to_color/image_raw/compressed'
COLOR_TOPIC = '/camera/color/image_raw/compressed'   # same pixel grid as the aligned depth
FORMAT_PARAM = 'camera.aligned_depth_to_color.image_raw.compressed.format'
TRACK_RADIUS = .08                        # m: allowance for depth/odom shift between looks
TRACK_MARGIN = .015                       # m: refuse competing components this close in match distance

# Per-item correction of the item-centre estimate along the approach (m), see --ahead. All 0: a circle fitted to
# the side points of the upright can / PET (dock-20261206-141502, -141216) lies only 3-7 mm beyond the top-face
# mean, and docking 15 mm closer would put the gripper body between the finger roots into the item's near face
# (11-12 mm clearance with the item centred). ros_student --arrival-reach moves the jaws in after the descent instead.
AHEAD = {'can_slim': 0., 'pet_bottle': 0., 'paper_pack': 0.}

def wrap(a):
    return (a + math.pi) % math.tau - math.pi


def decode_depth(data):
    """compressed_image_transport PNG (16UC1, mm) -> float metres, 0 -> nan."""
    from PIL import Image
    raw = bytes(data)
    k = raw.find(b'\x89PNG')
    if k < 0:
        raise ValueError('depth frame is not PNG; is the compressed format still jpeg?')
    d = np.asarray(Image.open(io.BytesIO(raw[k:])), np.float32) / 1000.
    d[d <= 0] = np.nan
    return d


def camera_to_odom(q_sim, base_pose, link_to_optical, chain, yaw=0.):
    """4 x 4 odom <- camera_color_optical_frame from simulated joint angles and the planar base pose.
    yaw (rad): correction turning the camera about the vertical through its own centre (--camera-yaw)."""
    T = real_arm.planar(*base_pose) @ chain.fk(dict(zip(JOINTS, q_sim))) @ link_to_optical
    if yaw:
        c, s_ = math.cos(yaw), math.sin(yaw)
        R = np.eye(4); R[:2, :2] = [[c, -s_], [s_, c]]
        T = T.copy(); T[:3, :3] = R[:3, :3] @ T[:3, :3]     # rotate about the camera centre: position unchanged
    return T


def observe(depths, K, cam_T, item, base_pose, expect_xy, search_radius, rgb=None, *, target=None, previous=None,
            found=None):
    """Item and docking poses from depth frames (metres) taken at one camera pose.

    item 'auto': decide it from the cluster size and colour (rgb: H x W x 3 colour frame, item_identity.py).
    found: YOLO detections on rgb (item_detector.Client.detect): they replace the size + colour rule. Each mask picks
    its depth points (position, axis, height); the class gives item and pose. Without a target the detection nearest
    expect_xy (of `item` when one is named) becomes it, returned as result['target'].
    Returns dict(est, level, docks [(x, y, heading, plan)], grip_xy, identity) or dict(error=...)."""
    if len(depths) > 1:
        with warnings.catch_warnings():          # pixels with no depth in any frame stay NaN (expected)
            warnings.simplefilter('ignore', RuntimeWarning)
            depth = np.nanmedian(np.stack(depths), 0)
    else:
        depth = depths[0]
    fx, fy, cx, cy = K
    d0 = np.nan_to_num(depth, nan=0.)
    pts = L.depth_to_points(d0, fx, fy, cx, cy, cam_T, usd=False)
    v, u = np.mgrid[0:d0.shape[0]:2, 0:d0.shape[1]:2]          # same pixels as depth_to_points (step 2)
    sub = d0[::2, ::2]
    ok = np.isfinite(sub) & (sub > .05) & (sub < 3.)
    pixels = np.stack([u[ok], v[ok]], 1)
    pts, level = L.level_floor(pts, cam_T[:3, 3])
    x, y, yaw = base_pose
    centre = np.array([x, y]) + BASE_CENTER*np.array([math.cos(yaw), math.sin(yaw)])
    keep_out = lambda xy: np.linalg.norm(xy - centre, axis=1) < BASE_RADIUS + .02   # noqa: E731
    if rgb is not None and rgb.shape[:2] != depth.shape:
        rgb = None
    if target is not None or found is not None:
        # At OBSERVE the near gripper finger appears at x ≈ 22 cm, y ≈ 7 cm and z ≈ 20 cm in real depth.
        # It is outside the base keep-out circle. Mask its elevated returns while retaining floor objects below it.
        xy = pts[:, :2] - base_pose[:2]
        forward = xy @ np.array([math.cos(yaw), math.sin(yaw)])
        lateral = xy @ np.array([-math.sin(yaw), math.cos(yaw)])
        keep = ~((forward > .17) & (forward < VIEW_NEAR) & (np.abs(lateral) < .10) & (pts[:, 2] > .17))
        if found is not None:
            scene = yolo_scene(pts[keep], pixels[keep], found, keep_out)
            if target is None:
                named = [c for c in scene if c['identity'] and item in ('auto', c['identity']['item'])]
                if not named:
                    return dict(level=level, points=len(pts), scene=scene,
                                error='YOLO가 손목 카메라 화면에서 ' + ('물품을' if item == 'auto' else f'{I.KOREAN[item]}을')
                                      + ' 찾지 못했습니다')
                near = min(named, key=lambda c: np.linalg.norm(c['centre'] - expect_xy))
                target = Target(near['identity']['item'], near['identity']['pose'], None)
        else:
            scene = target_scene(pts[keep], pixels[keep], rgb, expect_xy, keep_out)
        selected, error = select_target(scene, target, previous)
        result = dict(level=level, points=len(pts), scene=scene, target=target)
        if error:
            return dict(result, error=error)
        est = selected['est']
        docks, grip_xy = dock_candidates(target.item, est, yaw, (x, y))
        return dict(result, est=est, docks=docks, grip_xy=grip_xy, identity=selected['identity'],
                    item=target.item, selected=selected)
    rejected = []
    wide = False
    for _ in range(10):
        est = L.locate(pts, np.asarray(expect_xy, float), WIDE_RADIUS if wide else search_radius, keep_out=keep_out)
        if est is None:
            if wide or search_radius >= WIDE_RADIUS:
                break
            # Nothing near the expected spot (dock-20261204-220214: a lying can 17 cm off it). Look wider, but there
            # only a cluster the size of a whole item counts: a wider search alone picked a 6 cm tall stranger.
            wide = True
            continue
        if est['width'] >= MIN_WIDTH and est['points'] >= MIN_POINTS and est['height'] >= MIN_HEIGHT and \
                (not wide or I.whole_item(est)):
            break
        # Not an item: a thin panel edge (dock-20261204-203143, 3 mm x 190 mm), a speck of depth noise at the
        # fingers' silhouette or a flat sheet on the floor (dock-20261204-205222: 155 points; 20 mm high).
        # Drop it and take the next nearest cluster.
        rejected.append(('not item-sized: ' if wide else '') + f"{est['width']*1000:.0f} mm wide / {est['height']*1000:.0f} mm tall / {est['points']} points")
        r = max(est['length'], est['width'])/2 + .03
        far = np.linalg.norm(pts[:, :2] - est['origin'], axis=1) > r
        pts, pixels = pts[far], pixels[far]          # keep the pixel list in step with the points
        est = None
    if est is None:
        return dict(error='item not found' + (f" (ignored: {'; '.join(rejected)})" if rejected else ''),
                    level=level, points=len(pts))
    identity = None
    if rgb is not None or item == 'auto':
        colours = None
        if rgb is not None:
            pix = I.item_pixels(pts, pixels, est)
            pix = pix[(pix[:, 0] < rgb.shape[1]) & (pix[:, 1] < rgb.shape[0])]
            colours = rgb[pix[:, 1], pix[:, 0]]
        identity = I.decide(est, colours)
        if wide and identity['sure']:
            # Found away from the expected spot: size alone cannot tell a crushed can from a 6 cm stranger
            # (dock-20261204-205222), so a person checks unless the colour is clear too.
            identity['sure'] = bool(identity['colour'] and max(identity['colour'].values()) >= .6)
        if item == 'auto':
            item = identity['item']
    docks, grip_xy = dock_candidates(item, est, yaw, (x, y))
    return dict(est=est, level=level, docks=docks, grip_xy=grip_xy, points=len(pts), identity=identity, item=item,
                wide=wide)


def yolo_scene(points, pixels, found, keep_out, sure_conf=.5):
    """target_scene with the YOLO masks as the objects: each mask's depth points above the floor (largest floor cluster,
    which drops background the mask edge bleeds onto) give the geometry, the class gives item and pose. A detection
    whose class pose disagrees with the depth shape, or below sure_conf, is not 'sure' (select_target refuses it)."""
    scene = []
    u, v = pixels[:, 0], pixels[:, 1]
    for d in found:
        mask = d['mask']
        inside = (v < mask.shape[0]) & (u < mask.shape[1])
        sel = np.zeros(len(points), bool)
        sel[inside] = mask[v[inside], u[inside]]
        sub = points[sel]
        if len(sub) < MIN_POINTS:
            continue
        clusters = [c for c in L.floor_clusters(sub, sub[:, :2].mean(0), np.inf, keep_out, max_span=None, bridge_gaps=False)
                    if len(c) >= MIN_POINTS]
        if not clusters:
            continue
        cloud = sub[max(clusters, key=len)]
        est = L.estimate_item(cloud)
        if est['height'] < MIN_HEIGHT:
            continue
        conf = float(d['conf'])
        identity = dict(item=d['item'], pose=d['pose'], p=conf, scores={d['item']: conf}, size={}, colour={}, fractions={},
                        sure=conf >= sure_conf and d['pose'] == est['pose'], partial=False,
                        instruction=I.instruction(d['item'], d['pose']), yolo=d['name'], depth_pose=est['pose'])
        start = est['origin']
        end = start + est['length']*est['axis'] if est['pose'] == 'lying' else start
        scene.append(dict(est=est, identity=identity, start=start, end=end, centre=(start + end)/2, xy=cloud[:, :2]))
    return scene


def target_scene(points, pixels, rgb, expect_xy, keep_out):
    """Measure each visible component separately; keep unknown obstacles for the path check."""
    scene = []
    for indices in L.floor_clusters(points, expect_xy, np.inf, keep_out, max_span=None, bridge_gaps=False):
        if len(indices) < MIN_POINTS:
            continue
        cloud = points[indices]
        est = L.estimate_item(cloud)
        # Short, thin strips at the gripper silhouette are stereo artefacts, not a separate floor object.
        if est['height'] < MIN_HEIGHT or (est['width'] < MIN_WIDTH and est['length'] < .06):
            continue
        start = est['origin']
        end = start + est['length']*est['axis'] if est['pose'] == 'lying' else start
        identity = None
        item_sized = MIN_WIDTH <= est['width'] <= JAW_OPEN and max(np.ptp(cloud[:, :2], axis=0)) <= .24
        if item_sized and I.whole_item(est):
            if rgb is None:
                identity = I.decide(est)
            else:
                sample = cloud[:, 2] > .010
                u, v = pixels[indices[sample]].T
                identity = I.decide(est, rgb[v, u], sample_z=cloud[sample, 2], image_rows=v)
        scene.append(dict(est=est, identity=identity, start=start, end=end, centre=(start + end)/2, xy=cloud[:, :2]))
    return scene


def select_target(scene, target, previous=None):
    def matches(candidate):
        ident = candidate['identity']
        if not ident or ident['item'] != target.item or (target.pose and ident['pose'] != target.pose):
            return False
        if target.colour is None:
            return True
        fractions = ident['fractions'] or {}
        fraction = fractions.get(target.colour, 0.)
        if target.colour == 'green':
            fraction += .8*fractions.get('pale_green', 0.)
        return fraction >= (.08 if target.colour == 'blue' else .15)

    if previous is None:
        matches_ = [candidate for candidate in scene if matches(candidate)]
        if len(matches_) > 1:
            return None, '지시문과 맞는 물품이 여러 개 보입니다. 자세나 색을 지정하거나 대상만 보이게 배치하세요.'
        if not matches_:
            return None, '지시문과 맞는 물품이 보이지 않습니다. 물품 종류, 자세, 가림 여부를 확인하세요.'
        selected = matches_[0]
        if not selected['identity']['sure']:
            return None, '지정한 물품의 종류를 확실히 판별하지 못했습니다. 물품을 잘 보이게 배치하세요.'
        return selected, None

    # Associate by physical position before checking the class. A different object with the requested class
    # cannot stand in for the closest component, and a shifted known neighbour cannot replace a hidden target.
    old = previous['selected']
    distances = sorted(((np.linalg.norm(c['centre'] - old['centre']), c) for c in scene), key=lambda entry: entry[0])
    if not distances or distances[0][0] > TRACK_RADIUS:
        return None, '재관찰에서 지정한 위치의 물품이 보이지 않습니다.'
    distance, selected = distances[0]
    other_distance = min((np.linalg.norm(selected['centre'] - c['centre']) for c in previous['scene'] if c is not old),
                         default=np.inf)
    if other_distance < distance + TRACK_MARGIN or (len(distances) > 1 and distances[1][0] < distance + TRACK_MARGIN):
        return None, '재관찰에서 옆 물품과 대상을 구분할 수 없습니다.'
    ident, old_ident = selected['identity'], old['identity'] or {}
    if ident and 'yolo' in ident and ident['pose'] != ident['depth_pose'] and ident['p'] >= .5 \
            and ident['item'] == old_ident.get('item') and ident['depth_pose'] == old['est']['pose'] == old_ident.get('pose'):
        # Combo 2026-12-10 16:33: from the verify pose a lying carton seen along its axis read 'pack_upright' 0.89
        # while its depth shape (37 mm high) and the first look both said lying. Same item at the tracked spot:
        # keep the pose that depth and the first look agree on.
        selected['identity'] = dict(ident, pose=old_ident['pose'], sure=True,
                                    instruction=I.instruction(ident['item'], old_ident['pose']),
                                    yolo=f"{ident['yolo']} (자세는 깊이·첫 관찰)")
    if not matches(selected) or not selected['identity']['sure'] or selected['est']['pose'] != old['est']['pose']:
        return None, '재관찰에서 지정했던 물품의 종류·자세를 확인하지 못했습니다.'
    return selected, None


def describe_scene(scene, selected, pose):
    rows = []
    for candidate in scene:
        identity = candidate['identity']
        label = f"{I.KOREAN[identity['pose']]} {I.KOREAN[identity['item']]}" if identity else '분류되지 않은 물체'
        if identity and 'yolo' in identity:
            label += f" (YOLO {identity['yolo']} {identity['p']:.2f}, 깊이 모양 {I.KOREAN[identity['depth_pose']]})"
        if identity and not identity['sure']:
            label += ' (판별 불확실)'
        forward, left, _ = relative((*candidate['centre'], 0.), pose)
        rows.append(f"  {'선택 ' if candidate is selected else ''}{label} · 앞 {(forward-FRONT_X)*100:.0f} cm, 왼쪽 {left*100:+.0f} cm")
    return '\n'.join(['관찰한 후보'] + (rows or ['  없음']))


def dock_candidates(item, est, yaw, xy=None):
    """item_locator.dock_poses with two real-robot changes; returns docks only when xy is None."""
    docks, grip_xy = L.dock_poses(item, est, yaw)
    if est['pose'] == 'upright' and item == 'paper_pack' and est['length'] + JAW_MARGIN < JAW_OPEN:
        # The sim teacher closes across the narrow face only. If the jaw also spans the long face, a quarter turn
        # of the approach is as good and avoids driving round the carton.
        plan = docks[0][3]
        for heading in (est['yaw'] + math.pi/2, est['yaw'] - math.pi/2):
            u = np.array([math.cos(heading), math.sin(heading)])
            base = grip_xy - (plan['grip'][0] + F.JOINT1_X)*u
            docks.append((float(base[0]), float(base[1]), float(wrap(heading)), plan))
        docks.sort(key=lambda d: abs(wrap(d[2] - yaw)))
    if xy is None:
        return docks
    x, y = xy
    if est['pose'] == 'upright' and item != 'paper_pack':
        # Round and upright: any heading grips it. The sim teacher used a 30 deg grid in world axes; here face the
        # item from where the base stands, so the approach is one straight line with no sideways correction.
        plan = docks[0][3]
        heading = math.atan2(grip_xy[1] - y, grip_xy[0] - x)
        u = np.array([math.cos(heading), math.sin(heading)])
        base = grip_xy - (plan['grip'][0] + F.JOINT1_X)*u
        docks = [(float(base[0]), float(base[1]), float(heading), plan)] + docks
    return docks, grip_xy


def relative(target, pose):
    """(forward, left, turn) of a target (x, y, heading) seen from pose (x, y, heading)."""
    dx, dy = target[0] - pose[0], target[1] - pose[1]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    return dx*c + dy*s, -dx*s + dy*c, wrap(target[2] - pose[2])


def handover_short(pose, stop_short, stop_short_lying=None):
    """Distance short of the docking pose where the VLA takes over, for the item pose the instruction names.
    v12 learned lying items from 3-8 cm short and upright ones from 10-25 cm (docs/versions/v12-plan.md item 4)."""
    return stop_short_lying if pose == 'lying' and stop_short_lying is not None else stop_short


def closer_look_pose(scene, target, pose, near=CLOSER_FROM, look=CLOSER_LOOK, bearing=CLOSER_BEARING):
    """Base pose (odom) that puts the one unsure candidate of the target's kind `look` ahead of the front face,
    facing it; None if there is not exactly one, it is already within `near`, or it is more than `bearing` off the
    heading (no long turns on a guess)."""
    unsure = [c for c in scene if c['identity'] and not c['identity']['sure']
              and (target is None or c['identity']['item'] == target.item)]
    if len(unsure) != 1:
        return None
    c = np.asarray(unsure[0]['centre'], float)
    forward, left, _ = relative((*c, 0.), pose)
    if forward - FRONT_X <= near or abs(math.atan2(left, forward)) > bearing:
        return None
    heading = math.atan2(c[1] - pose[1], c[0] - pose[0])
    back = FRONT_X + look
    return (float(c[0] - back*math.cos(heading)), float(c[1] - back*math.sin(heading)), heading)


def unsure_pick(scene, target):
    """The one candidate of the target's kind when the first look could not make it sure (YOLO and the depth shape
    disagree): the mission already found this item, so hand it to the VLA anyway (user 2026-12-13: VLA 전 접근이 너무
    엄격함). None when there is not exactly one."""
    same = [c for c in scene if c['identity'] and c['identity']['item'] == target.item]
    return same[0] if len(same) == 1 else None


def tracked_pick(scene, previous, target):
    """At the re-look: the candidate of the target's kind nearest the first look's item within TRACK_RADIUS, sure or
    not (the lenient run carries on with it), or None."""
    old = previous['selected']['centre']
    near = [c for c in scene if c['identity'] and c['identity']['item'] == target.item
            and np.linalg.norm(c['centre'] - old) <= TRACK_RADIUS]
    return min(near, key=lambda c: np.linalg.norm(c['centre'] - old)) if near else None


def back_off(target, distance):
    x, y, h = target
    return x - distance*math.cos(h), y - distance*math.sin(h), h


def segment_distance(points, start, end):
    direction = np.asarray(end) - start
    length_sq = direction @ direction
    if length_sq < 1e-12:
        return np.linalg.norm(points - start, axis=1)
    t = np.clip((points - start) @ direction / length_sq, 0., 1.)
    return np.linalg.norm(points - (start + t[:, None]*direction), axis=1)


def base_path(start, waypoints):
    """Sample the same controller's nominal translation and rotation before driving."""
    pose = np.array(start, dtype=float)
    path = [pose.copy()]
    for waypoint in waypoints:
        ctl = Drive(waypoint, pose, rough_side=ROUGH_SIDE)
        for _ in range(1 + int(DRIVE_TIMEOUT/PATH_STEP)):
            v, w, done = ctl.command(pose)
            if done:
                break
            step_yaw = w*PATH_STEP
            heading = pose[2] + step_yaw/2
            pose[:2] += v*PATH_STEP*np.array([math.cos(heading), math.sin(heading)])
            pose[2] = wrap(pose[2] + step_yaw)
            path.append(pose.copy())
        else:
            raise RuntimeError('차체 접근 계획을 제한 시간 안에 완료할 수 없습니다.')
    return np.asarray(path)


def base_path_clearance(xy, path):
    """Smallest gap from the observed points to the swept base shell or wheels, in metres."""
    best = np.inf
    for x, y, yaw in path:
        c, s = math.cos(yaw), math.sin(yaw)
        local = (xy - (x, y)) @ np.array([[c, -s], [s, c]])
        for low, high in BASE_BOXES:
            outside = np.maximum(np.maximum(low - local, local - high), 0.)
            best = min(best, np.min(np.sum(outside**2, axis=1)))
        if best == 0.:
            break
    return max(0., math.sqrt(best) - PATH_SAMPLE_PAD)


def check_target_route(result, pose, waypoints, history=()):
    """Stop a targeted drive when a visible non-target object overlaps the grasp or the base path."""
    path = base_path(pose, waypoints)
    selected = result['selected']
    dock = waypoints[-1]
    arm_start = np.asarray(dock[:2]) + FRONT_X*np.array([math.cos(dock[2]), math.sin(dock[2])])
    for look in (*history, result):
        for candidate in look['scene']:
            if candidate is look['selected']:
                continue
            xy = candidate['xy']
            ident = candidate['identity']
            label = I.KOREAN[ident['item']] if ident and ident['sure'] else '다른 물체'
            clearance = max(selected['est']['width'], JAW_OPEN)/2 + JAW_MARGIN
            if (np.min(segment_distance(xy, selected['start'], selected['end'])) < clearance
                    or np.min(segment_distance(xy, arm_start, result['grip_xy'])) < clearance):
                raise RuntimeError(f'대상이나 그리퍼의 접근 구간에 {label} 있음. 간격을 벌려 주세요.')
            base_gap = base_path_clearance(xy, path)
            if base_gap < BASE_CLEARANCE:
                raise RuntimeError(f'차체 이동 경로에 {label} 있음. 예상 간격 {base_gap*1000:.0f} mm '
                                   f'(필요 {BASE_CLEARANCE*1000:.0f} mm). 경로에서 옮겨 주세요.')


class Drive:
    """Turn toward the target, go straight (forward or reverse), turn to its heading. command(pose) -> (v, w, done).

    Low speeds: the base skids on carpet above ~0.1 m/s and odometry is all it has here."""

    def __init__(self, target, pose, v_max=.05, w_max=TURN_W, pos_tol=.004, yaw_tol=.015, rough_side=0.):
        """rough_side: a sideways error (across the target heading) up to this is not driven out when that would
        take a turn away from the target heading: face the target heading and drive along it only. self.side_left
        is the error left (m, + = target left of the path), None when not used."""
        self.target, self.v_max, self.w_max, self.pos_tol, self.yaw_tol = target, v_max, w_max, pos_tol, yaw_tol
        self.side_left = None
        d = np.array(target[:2]) - pose[:2]
        dist = float(np.linalg.norm(d))
        heading = np.array([math.cos(pose[2]), math.sin(pose[2])])
        aim = np.array([math.cos(target[2]), math.sin(target[2])])
        along, side = float(d @ aim), float(d @ np.array([-aim[1], aim[0]]))
        toward = math.atan2(d[1], d[0])
        travel = wrap(toward + math.pi) if abs(wrap(toward - pose[2])) > math.pi/2 else toward
        if (rough_side and dist >= SHORT_MOVE and abs(side) <= rough_side
                and min(abs(wrap(travel - target[2])), abs(wrap(travel - target[2] - math.pi))) > STEER_ONLY):
            self.u = aim if along >= 0 else -aim
            self.reverse = along < 0
            self.travel_yaw = target[2]
            self.side_left = side
            self.phase = 'turn' if abs(wrap(target[2] - pose[2])) > STEER_ONLY else 'move'
        elif dist < SHORT_MOVE:
            # A turn in place on carpet shifts the base by about as much as a short move (odometry does not see
            # it), so a 1-2 cm sideways error is left alone: go straight along the current heading only.
            self.u = heading if d @ heading >= 0 else -heading
            self.reverse = d @ heading < 0
            self.travel_yaw = pose[2]
            self.phase = 'move' if abs(d @ heading) > pos_tol else 'align'
        else:
            self.u = d / dist
            toward = math.atan2(d[1], d[0])
            self.reverse = abs(wrap(toward - pose[2])) > math.pi/2
            self.travel_yaw = wrap(toward + math.pi) if self.reverse else toward
            # Small heading changes are steered while moving instead of turning on the spot first.
            self.phase = 'turn' if abs(wrap(self.travel_yaw - pose[2])) > STEER_ONLY else 'move'

    def _turn(self, err):
        w = float(np.clip(1.2*err, -self.w_max, self.w_max))
        return math.copysign(max(abs(w), .08), w)

    def command(self, pose):
        if self.phase == 'turn':
            err = wrap(self.travel_yaw - pose[2])
            if abs(err) < STEER_ONLY / 2:
                self.phase = 'move'
            else:
                return 0., self._turn(err), False
        if self.phase == 'move':
            remaining = float((np.array(self.target[:2]) - pose[:2]) @ self.u)
            if remaining < self.pos_tol:
                self.phase = 'align'
            else:
                v = float(np.clip(.8*remaining, .015, self.v_max))
                w = float(np.clip(1.5*wrap(self.travel_yaw - pose[2]), -.2, .2))
                return (-v if self.reverse else v), w, False
        err = wrap(self.target[2] - pose[2])
        if abs(err) < self.yaw_tol:
            return 0., 0., True
        return 0., self._turn(err), False


def describe(result, pose):
    est = result['est']
    x, y, h, plan = result['docks'][0]
    fwd, left, turn = relative((x, y, h), pose)
    item_rel = relative((*est['origin'], 0.), pose)
    text = (f"물체: {'세움' if est['pose'] == 'upright' else '눕힘'} (높이 {est['height']*1000:.0f} mm, "
            f"길이 {est['length']*1000:.0f} mm, 폭 {est['width']*1000:.0f} mm, 점 {est['points']}개), "
            f"차체 앞면에서 {(item_rel[0] - FRONT_X)*1000:.0f} mm, 중심선 왼쪽 {item_rel[1]*1000:+.0f} mm")
    if est['pose'] == 'lying':
        text += f", 축 방향 {math.degrees(wrap(est['yaw'] - pose[2])):+.0f}도"
    text += (f"\n바닥 기울기 보정 {result['level']['tilt_deg']:.1f}도, 바닥 높이 보정 {result['level']['shift_m']*1000:+.0f} mm"
             f"\n도킹 이동: 앞 {fwd*1000:+.0f} mm, 왼쪽 {left*1000:+.0f} mm, 회전 {math.degrees(turn):+.1f}도"
             f" (도착하면 물체 중심이 차체 앞면에서 {(plan['grip'][0] + F.JOINT1_X - FRONT_X)*1000:.0f} mm)")
    return text, (fwd, left, turn)


def main():
    global ROUGH_SIDE
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--item', choices=['auto', 'can_slim', 'pet_bottle', 'paper_pack'], default='auto',
                        help='auto (default): decide from depth size and colour at the first look (item_identity.py)')
    parser.add_argument('--instruction', help='Choose a visible object by item name and optional pose/colour')
    parser.add_argument('--detector', type=Path, nargs='?', const=Path('/data/detect/runs/v1/weights/best.pt'),
                        help='Name the objects with the YOLO-seg item detector (learning/item_detector.py) on the wrist '
                             'colour frame instead of the depth size + colour rule: its masks pick the depth points, '
                             'its class gives item and pose. Optional weights path (default runs/v1)')
    parser.add_argument('--execute', action='store_true', help='Drive the base (default: look and print the plan)')
    parser.add_argument('--arm', action='store_true', help='Move the arm to the observation pose first')
    parser.add_argument('--camera-check', action='store_true',
                        help='Arm-only check of the camera model: look from the observation pose, from a pose 10 cm '
                             'closer and from the observation pose again (base still), compare, then stop')
    parser.add_argument('--item-left', type=float, default=0., metavar='M',
                        help='Dock the base this far to the right so the item ends up left of the gripper axis (m). The '
                             'wrist D435 sits 32 mm left of the arm axis: an item right of the gripper drifts to the image '
                             'edge as the arm comes down and v8 loses it (sim v8: item right 11/23, centre 23/25, left '
                             '26/32). Real v8 barely turns joint1, so tools/real_v8.sh defaults to centred (0).')
    parser.add_argument('--ahead', type=float, default=None, metavar='M',
                        help='Move the estimated item centre this far further along the approach, so the base docks '
                             'closer (m; default per item from AHEAD, now all 0). The whole descent moves with it: more '
                             'than ~10 mm puts the gripper body into the item. Prefer ros_student --arrival-reach')
    parser.add_argument('--stop-short', type=float, default=0., metavar='M',
                        help='Stop this far before the docking pose, on its heading (v9 hand-over: 0.20 m leaves the '
                             'item ~35 cm ahead of the bumper; v9 learned to drive in from 10-25 cm short). '
                             'The docked record keeps the full docking pose and adds stop_short.')
    parser.add_argument('--stop-short-lying', type=float, default=None, metavar='M',
                        help='Hand-over distance for an item the instruction calls lying (YOLO pose with --detector, '
                             'else the depth shape); --stop-short then applies to upright items only. v12: 0.05 '
                             '(it learned lying items from 3-8 cm short, upright ones from 10-25 cm)')
    parser.add_argument('--no-fold-drive', dest='fold_drive', action='store_false',
                        help='drive with the arm in the observe pose (default: fold it for every drive, unfold to look)')
    parser.add_argument('--rough-side', type=float, default=ROUGH_SIDE, metavar='M',
                        help='Sideways error (m) left alone instead of turning away to drive it out (0: exact, the old '
                             'spin-creep-spin correction)')
    parser.add_argument('--drift', type=float, default=.08,
                        help='Sideways drift of the base per metre driven (m/m, + = ends up right of odometry); the '
                             'final approach aims left by drift x distance (0 to turn off)')
    parser.add_argument('--camera-yaw', type=float, default=None,
                        help='Camera yaw correction (deg, + = turn left). Default: learning_runs/camera-yaw.json or 0')
    parser.add_argument('--yes', action='store_true', help='Do not ask before driving')
    parser.add_argument('--expect-distance', type=float, default=.15 + .29 + F.JOINT1_X,
                        help='Item distance ahead of base_footprint (m) where to search')
    parser.add_argument('--search-radius', type=float, default=.15,
                        help='Search radius (m) around --expect-distance for single-object docking without --instruction')
    parser.add_argument('--frames', type=int, default=3, help='Depth frames per look (median)')
    parser.add_argument('--rounds', type=int, default=0,
                        help='Extra correction looks at the verify pose (odometry of small moves is unreliable; default none)')
    parser.add_argument('--tolerance', type=float, nargs=2, default=(.02, 4.), metavar=('M', 'DEG'),
                        help='Second-look error below which no correction drive is made')
    parser.add_argument('--max-move', type=float, default=.75, help='Refuse docking poses further away (m). '
                        '0.45 until 2026-12-13: lying items across the view need ~0.5-0.6 m with the turn (user: 덜 엄격하게)')
    parser.add_argument('--max-turn', type=float, default=100., help='Refuse docking poses needing more turn (deg)')
    parser.add_argument('--strict', dest='lenient', action='store_false',
                        help='Stop on an unsure first look or a blocked verify / hand-over drive (default: carry on, '
                             'user 2026-12-13: 좀 틀어져도 VLA에 넘김)')
    parser.add_argument('--arm-time', type=float, default=3.)
    parser.add_argument('--arm-calibration', type=Path)
    parser.add_argument('--joint2-offset', type=float)
    parser.add_argument('--no-arm-calibration', dest='arm_calibration_on', action='store_false')
    parser.add_argument('--sag-file', type=Path, default=real_arm.RUNS/'arm-sag.json')
    parser.add_argument('--log', type=Path, default=real_arm.RUNS/('dock-' + datetime.now().strftime('%Y%m%d-%H%M%S')))
    parser.add_argument('--guard-map', type=Path,
                        help='Lidar corridor check on the drives (learning/drive_guard.py): the map Nav2 runs on, so walls '
                             'and bins are not obstacles (mission.py passes it; needs the map TF from AMCL)')
    parser.add_argument('--guard-wait', type=float, default=10., help='seconds to wait for a blocked drive to clear')
    args, ros_args = parser.parse_known_args()
    ROUGH_SIDE = max(0., args.rough_side)
    detector = None
    if args.detector is not None:
        import item_detector as DT
        detector = DT.Client(args.detector)
        print(f'물품 판별: YOLO {args.detector} ({detector.device})', flush=True)
    target = None
    if args.instruction is not None:
        try:
            target = parse_target(args.instruction)
        except ValueError as exc:
            parser.error(str(exc))
        if args.item not in ('auto', target.item):
            parser.error('--item과 지시문이 서로 다른 물품을 지정합니다.')
        if args.camera_check:
            parser.error('--instruction은 집기 도킹에서 사용하세요. 카메라 점검에는 --item을 사용하세요.')
    yaw_file = real_arm.RUNS/'camera-yaw.json'
    if args.camera_yaw is None:
        args.camera_yaw = json.loads(yaw_file.read_text())['yaw_deg'] if yaw_file.exists() else 0.
    if args.camera_check and not args.arm:
        parser.error('--camera-check moves the arm: add --arm')

    d2, d2_source = 0., 'off'
    if args.arm_calibration_on:
        d2, d2_source = real_arm.joint2_offset(args.arm_calibration, args.joint2_offset)
    sag = real_arm.load_sag(args.sag_file)
    chain = real_arm.UrdfChain('camera_link')

    import rclpy
    from builtin_interfaces.msg import Duration
    from geometry_msgs.msg import TwistStamped
    from nav_msgs.msg import Odometry
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
    from rcl_interfaces.srv import GetParameters, SetParameters
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import CameraInfo, CompressedImage, JointState
    from tf2_ros import Buffer, TransformListener
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
    from control_msgs.action import FollowJointTrajectory
    from control_msgs.msg import JointTrajectoryControllerState
    from rclpy.action import ActionClient

    rclpy.init(args=ros_args)
    node = rclpy.create_node('project3_precise_dock')
    log = node.get_logger()
    s = dict(joints=None, odom=None, info=None, frames=None, reference=None)

    def on_joints(msg):
        m = dict(zip(msg.name, msg.position))
        if all(j in m for j in JOINTS):
            s['joints'] = (time.monotonic(), np.array([m[j] for j in JOINTS]))

    def on_controller(msg):
        m = dict(zip(msg.joint_names, msg.reference.positions))
        if all(j in m for j in JOINTS):
            s['reference'] = (time.monotonic(), np.array([m[j] for j in JOINTS]))

    def on_odom(msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        s['odom'] = (time.monotonic(), np.array([p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z))]))

    def on_info(msg):
        s['info'] = (msg.k[0], msg.k[4], msg.k[2], msg.k[5])

    def on_depth(msg):
        if s['frames'] is not None:
            s['frames'].append(msg)

    node.create_subscription(JointState, 'joint_states', on_joints, qos_profile_sensor_data)
    node.create_subscription(Odometry, 'odom', on_odom, qos_profile_sensor_data)
    node.create_subscription(CameraInfo, '/camera/aligned_depth_to_color/camera_info', on_info, qos_profile_sensor_data)
    arm = ActionClient(node, FollowJointTrajectory, '/arm_controller/follow_joint_trajectory')
    node.create_subscription(JointTrajectoryControllerState, '/arm_controller/controller_state', on_controller,
                             qos_profile_sensor_data)
    base = node.create_publisher(TwistStamped, 'cmd_vel', 1)
    from std_msgs.msg import UInt8
    sound = node.create_publisher(UInt8, SOUND_TOPIC, 5)
    tf = Buffer()
    TransformListener(tf, node)
    guard = None
    if args.guard_map is not None:
        import drive_guard as DG
        guard = DG.LidarGuard(node, tf, args.guard_map, wait=args.guard_wait)

    def spin(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=min(.05, max(end - time.monotonic(), 0.)))

    def spin_until(future, seconds):
        end = time.monotonic() + seconds
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)

    def drive(v, w):
        msg = TwistStamped(); msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.angular.z = float(v), float(w)
        base.publish(msg)

    def camera_param(value=None):
        """Get (value None) or set the depth compressed format; returns the value before."""
        get = node.create_client(GetParameters, '/camera/get_parameters')
        if not get.wait_for_service(timeout_sec=5.):
            raise RuntimeError('/camera parameters unavailable; is the robot launch running?')
        future = get.call_async(GetParameters.Request(names=[FORMAT_PARAM]))
        rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
        before = future.result().values[0].string_value if future.result() else None
        if value is not None and value != before:
            put = node.create_client(SetParameters, '/camera/set_parameters')
            put.wait_for_service(timeout_sec=5.)
            future = put.call_async(SetParameters.Request(parameters=[Parameter(name=FORMAT_PARAM, value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=value))]))
            rclpy.spin_until_future_complete(node, future, timeout_sec=5.)
            if not (future.result() and future.result().results[0].successful):
                raise RuntimeError(f'could not set {FORMAT_PARAM}={value}')
        return before

    def link_to_optical():
        try:
            t = tf.lookup_transform('camera_link', 'camera_color_optical_frame', Time())
            q, p = t.transform.rotation, t.transform.translation
            R = np.array([[1 - 2*(q.y*q.y + q.z*q.z), 2*(q.x*q.y - q.z*q.w), 2*(q.x*q.z + q.y*q.w)],
                          [2*(q.x*q.y + q.z*q.w), 1 - 2*(q.x*q.x + q.z*q.z), 2*(q.y*q.z - q.x*q.w)],
                          [2*(q.x*q.z - q.y*q.w), 2*(q.y*q.z + q.x*q.w), 1 - 2*(q.x*q.x + q.y*q.y)]])
            T = np.eye(4); T[:3, :3] = R; T[:3, 3] = p.x, p.y, p.z
            return T
        except Exception:   # noqa: BLE001 (tf2 raises several types)
            log.warning('camera_link -> camera_color_optical_frame not in TF; using the stored D435 extrinsics')
            return real_arm.CAMERA_LINK_TO_OPTICAL

    def fresh(key, age=.8):
        return s[key] is not None and time.monotonic() - s[key][0] < age

    def still(seconds=.4):
        """Arm and base not moving (encoders within 0.003 rad, base within 2 mm / 0.3 deg)."""
        a, b = s['joints'][1].copy(), s['odom'][1].copy()
        spin(seconds)
        return (np.abs(s['joints'][1] - a).max() < .003 and np.linalg.norm(s['odom'][1][:2] - b[:2]) < .002
                and abs(wrap(s['odom'][1][2] - b[2])) < .005)

    def look(expect_xy, radius, tag, previous=None):
        if s.get('folded'):
            move_arm(F.OBSERVE, args.arm_time, '관찰 자세')
            s['folded'] = False
        for _ in range(30):
            if still():
                break
        else:
            raise RuntimeError('arm or base keeps moving; cannot take a depth look')
        s['frames'] = []
        sub = node.create_subscription(CompressedImage, DEPTH_TOPIC, on_depth, qos_profile_sensor_data)
        end = time.monotonic() + 6.
        while len(s['frames']) < args.frames + 1 and time.monotonic() < end:
            spin(.05)
        node.destroy_subscription(sub)
        frames, s['frames'] = s['frames'][1:], None     # the first one may predate the request
        rgb = None
        colour = []
        sub = node.create_subscription(CompressedImage, COLOR_TOPIC, lambda m: colour.append(m), qos_profile_sensor_data)
        end = time.monotonic() + 3.
        while len(colour) < 2 and time.monotonic() < end:
            spin(.05)
        node.destroy_subscription(sub)
        if colour:
            from PIL import Image
            rgb = np.asarray(Image.open(io.BytesIO(bytes(colour[-1].data))).convert('RGB'))
        else:
            log.warning(f'no colour frame on {COLOR_TOPIC}: item decided by size only')
        if not frames or not fresh('joints') or not fresh('odom') or s['info'] is None:
            raise RuntimeError(f'no depth / joint / odom / camera_info data ({len(frames)} depth frames)')
        q_real, pose = s['joints'][1].copy(), s['odom'][1].copy()
        q_sim = real_arm.to_sim(q_real, d2)
        cam_T = camera_to_odom(q_sim, pose, link_to_optical(), chain, math.radians(args.camera_yaw))
        depths = [decode_depth(f.data) for f in frames]
        found = None
        if detector is not None and rgb is not None:
            from PIL import Image
            args.log.mkdir(parents=True, exist_ok=True)
            Image.fromarray(rgb).save(args.log/f'{tag}_rgb.jpg', quality=95)
            found = detector.detect(args.log/f'{tag}_rgb.jpg', draw=args.log/f'{tag}_det.jpg')
            print(f'YOLO ({tag}): ' + (', '.join(f"{d['name']} {d['conf']:.2f}" for d in found) or '없음'), flush=True)
        elif detector is not None:
            raise RuntimeError(f'YOLO에 줄 컬러 영상이 없습니다 ({COLOR_TOPIC})')
        result = observe(depths, s['info'], cam_T, args.item, pose, expect_xy, radius, rgb,
                         target=target, previous=previous, found=found)
        args.log.mkdir(parents=True, exist_ok=True)
        np.savez_compressed(args.log/f'{tag}.npz', depth=np.stack(depths), K=np.array(s['info']), cam_T=cam_T,
                            q_real=q_real, q_sim=q_sim, pose=pose, rgb=rgb if rgb is not None else np.zeros(0))
        record = dict(tag=tag, item=args.item, pose=pose.tolist(), q_real=q_real.tolist(), expect_xy=list(map(float, expect_xy)),
                      level=result['level'], error=result.get('error'))
        if target is not None:
            record.update(requested_instruction=args.instruction, target=target._asdict(), candidates=[
                dict(centre=c['centre'].tolist(), identity=c['identity'], selected=c is result.get('selected'))
                for c in result['scene']])
        if result.get('identity'):
            ident = result['identity']
            record['identity'] = {k: ident[k] for k in ('item', 'pose', 'p', 'scores', 'size', 'colour', 'fractions',
                                                        'sure', 'instruction')}
            record['item'] = result['item']
        if 'est' in result:
            est = result['est']
            record.update(est={k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in est.items()},
                          dock=list(result['docks'][0][:3]), grip_xy=result['grip_xy'].tolist())
        with (args.log/'dock.jsonl').open('a') as f:
            f.write(json.dumps(record) + '\n')
        return result, pose

    def go(target, label, timeout=DRIVE_TIMEOUT, item=None):
        """item: odom (x, y) of the item driven to; the lidar guard does not stop for it (an upright PET is taller
        than the scan plane). With --arm the arm folds first (user 2026-12-13: the arm held out in the observe pose
        could hit something while the base turns); the next look unfolds it."""
        if args.arm and args.fold_drive and not s.get('folded'):
            move_arm(F.STOW, args.arm_time, '접힌 자세 (주행)')
            s['folded'] = True
        ctl = Drive(target, s['odom'][1], rough_side=ROUGH_SIDE)
        if ctl.side_left is not None:
            print(f'{label}: 옆 {ctl.side_left*1000:+.0f} mm는 그대로 두고 도킹 방향으로 곧게 갑니다 '
                  f'(옆으로 돌아 맞추지 않음, --rough-side {ROUGH_SIDE*100:.0f} cm)', flush=True)
        end = time.monotonic() + timeout
        try:
            while True:
                spin(PATH_STEP)
                if not fresh('odom', .5):
                    # Wi-Fi gaps: odometry paused > 0.5 s twice in one real run (mission-1207-174757) and the dock
                    # was abandoned. Stop, wait up to 3 s for it to come back, then carry on from the new reading.
                    for _ in range(3):
                        drive(0., 0.); spin(.05)
                    gap_end = time.monotonic() + 3.
                    while not fresh('odom', .2) and time.monotonic() < gap_end:
                        spin(.05)
                    if not fresh('odom', .2):
                        raise RuntimeError('odometry stopped while driving (no /odom for 3 s)')
                    print(f'{label}: odometry 끊김 - 멈췄다가 다시 받아서 이어 갑니다', flush=True)
                    end += 3.
                    continue
                v, w, done = ctl.command(s['odom'][1])
                if done:
                    break
                if time.monotonic() > end:
                    raise RuntimeError(f'{label}: drive timed out')
                if guard is not None:
                    ignore = None if item is None else relative((item[0], item[1], 0.), s['odom'][1])[:2]
                    end += guard.hold(v, relative(target, s['odom'][1])[0], spin, lambda: drive(0., 0.), label,
                                      ignore)
                drive(v, w)
        finally:
            for _ in range(3):
                drive(0., 0.); spin(.05)
        f, l, t = relative(target, s['odom'][1])
        print(f'{label} 도착: 남은 오차 앞 {f*1000:+.0f} mm, 왼쪽 {l*1000:+.0f} mm, 회전 {math.degrees(t):+.1f}도', flush=True)

    def move_arm(q_sim, t, label):
        """FollowJointTrajectory from the held command (no start drop) to a sag-compensated simulated pose."""
        q = real_arm.compensate(real_arm.to_real(q_sim, d2), sag)
        if not arm.wait_for_server(timeout_sec=8.):
            raise RuntimeError('팔 action 서버(/arm_controller/follow_joint_trajectory)가 없습니다.')
        end = time.monotonic() + 3.
        while not fresh('reference') and time.monotonic() < end:
            spin(.1)
        if not fresh('reference'):
            raise RuntimeError('/arm_controller/controller_state 가 들어오지 않습니다.')
        # Start from the held command, not the sagged encoder angle, so the arm does not drop first.
        points = [JointTrajectoryPoint(positions=list(map(float, s['reference'][1])), time_from_start=Duration()),
                  JointTrajectoryPoint(positions=list(map(float, q)),
                                       time_from_start=Duration(sec=int(t), nanosec=int((t % 1)*1e9)))]
        goal = FollowJointTrajectory.Goal(trajectory=JointTrajectory(joint_names=list(JOINTS), points=points))
        print(f'팔을 {label}로 옮깁니다 ({t:.0f}초).', flush=True)
        future = arm.send_goal_async(goal)
        # 30 s: precise_dock starts as a new ROS process mid-mission, and a start jams the Wi-Fi link for ~30 s
        # (2026-12-11 13:13 / 13:23 patrols took a 5 s silence for a refusal). An accepted goal answers in ms.
        spin_until(future, 30.)
        if not future.done():
            raise RuntimeError(f'팔 동작 서버가 {label} 명령에 30초 동안 응답하지 않았습니다 '
                               '(와이파이 지연이면 핑이 50 ms 밑으로 내려온 뒤 다시 시작하세요).')
        handle = future.result()
        if handle is None or not handle.accepted:
            raise RuntimeError(f'팔 동작 서버가 {label} 명령을 거부했습니다.')
        result = handle.get_result_async()
        spin_until(result, t + 10.)
        if result.result() is None:
            raise RuntimeError('팔 이동 결과가 오지 않았습니다.')
        if result.result().result.error_code != 0:
            log.warning(f'팔 이동 결과 코드 {result.result().result.error_code}: {result.result().result.error_string}')
        spin(1.)

    def camera_check(first, pose):
        """Same item seen from two camera distances with the base still: a camera yaw error shows as a sideways
        shift growing with distance; base odometry cannot cause it here (dock look0 -> look1 shifted 7-17 mm
        right per ~10 cm of approach, 2026-12-04)."""
        c, s_ = math.cos(pose[2]), math.sin(pose[2])
        rows = []
        for tag, q in (('near', NEAR_VIEW), ('again', F.OBSERVE)):
            move_arm(q, args.arm_time, '가까운 관찰 자세' if tag == 'near' else '관찰 자세')
            r, p = look(np.asarray(first['grip_xy']), .10, f'check-{tag}')
            if 'error' in r:
                raise RuntimeError(f"{tag}: {r['error']} (물체가 10 cm 안에서 다시 보이지 않음)")
            rows.append((tag, r, p))
        out = []
        for tag, r, p in [('observe', first, pose)] + rows:
            z = np.load(args.log/(('look0' if tag == 'observe' else f'check-{tag}') + '.npz'))
            v = np.asarray(r['grip_xy']) - pose[:2]
            fwd_, left_ = v[0]*c + v[1]*s_, -v[0]*s_ + v[1]*c
            dist = float(np.linalg.norm(np.asarray(r['grip_xy']) - z['cam_T'][:2, 3]))
            moved = float(np.linalg.norm(np.asarray(p[:2]) - pose[:2]))
            out.append(dict(tag=tag, fwd=fwd_, left=left_, cam_dist=dist, base_moved=moved))
            print(f"{tag:8s} 물체 앞 {fwd_*1000:6.1f} mm, 왼쪽 {left_*1000:+6.1f} mm (카메라에서 {dist*1000:.0f} mm, "
                  f"차체 이동 {moved*1000:.1f} mm)", flush=True)
        o, n, a = out
        if abs(o['cam_dist'] - n['cam_dist']) < .04:
            raise RuntimeError('두 자세의 카메라 거리 차이가 작아 판단할 수 없습니다')
        shift = n['left'] - o['left']
        yaw = math.degrees(-(o['left'] - n['left'])/(o['cam_dist'] - n['cam_dist'])) + args.camera_yaw
        repeat = math.hypot(a['left'] - o['left'], a['fwd'] - o['fwd'])
        print(f"\n가까이서 본 위치가 {shift*1000:+.1f} mm 옆 (카메라 거리 {(o['cam_dist'] - n['cam_dist'])*1000:.0f} mm 차이), "
              f"같은 자세 반복 차이 {repeat*1000:.1f} mm", flush=True)
        print(f"카메라 yaw 보정 추정: {yaw:+.1f}도 (지금 적용 {args.camera_yaw:+.1f}도)", flush=True)
        (args.log/'camera_check.json').write_text(json.dumps(dict(looks=out, yaw_deg=yaw, applied_deg=args.camera_yaw,
                                                                  repeat_m=repeat), indent=2))
        return 0

    previous_format = None
    try:
        end = time.monotonic() + 8.
        while time.monotonic() < end and not (fresh('joints') and fresh('odom') and s['info'] is not None):
            spin(.1)
        if not (fresh('joints') and fresh('odom') and s['info'] is not None):
            raise RuntimeError('joint_states, odom and aligned camera_info are all needed (ROS_DOMAIN_ID / peers?)')
        print(f'팔 보정: 2번 관절 영점 {math.degrees(d2):+.2f}도 ({d2_source})', flush=True)
        if args.arm:
            move_arm(F.OBSERVE, args.arm_time, '관찰 자세')
        error = np.abs(real_arm.to_sim(s['joints'][1], d2) - np.array(F.OBSERVE)).max()
        if error > .08:
            raise RuntimeError(f'팔이 관찰 자세에서 {math.degrees(error):.0f}도 벗어나 있습니다' + ('' if args.arm else ' (--arm 을 붙이세요)'))
        previous_format = camera_param('png')

        pose = s['odom'][1]
        expect = pose[:2] + args.expect_distance*np.array([math.cos(pose[2]), math.sin(pose[2])])
        result, pose = look(expect, args.search_radius, 'look0')
        if target is None and result.get('target') is not None:
            target = result['target']
            print(f"YOLO 대상: {I.KOREAN[target.pose]} {I.KOREAN[target.item]}", flush=True)
        if target is not None:
            print(describe_scene(result['scene'], result.get('selected'), pose), flush=True)
            closer = closer_look_pose(result.get('scene', []), target, pose) if 'error' in result and args.execute else None
            if closer is not None:
                # Unsure from afar: drive up and look again instead of giving up (user 2026-12-13).
                f, l, _ = relative(closer, pose)
                print(f'멀어서 판별이 불확실합니다: {math.hypot(f, l)*100:.0f} cm 더 다가가서 다시 봅니다.', flush=True)
                go(closer, '가까이 다가가기')
                expect = np.asarray(closer[:2]) + (FRONT_X + CLOSER_LOOK)*np.array([math.cos(closer[2]), math.sin(closer[2])])
                result, pose = look(expect, args.search_radius, 'look0')
                print(describe_scene(result['scene'], result.get('selected'), pose), flush=True)
            pick = unsure_pick(result.get('scene', []), target) if 'error' in result and args.lenient else None
            if pick is not None:
                ident = pick['identity']
                print(f"판별이 확실하진 않지만 ({ident.get('yolo', '')} {ident['p']:.2f}, 깊이 모양 "
                      f"{I.KOREAN[ident.get('depth_pose', ident['pose'])]}) 보이는 {I.KOREAN[target.item]}이 하나뿐이라 "
                      f"{I.KOREAN[ident['pose']]} 자세로 보고 그대로 진행합니다.", flush=True)
                docks, grip_xy = dock_candidates(target.item, pick['est'], pose[2], (pose[0], pose[1]))
                result = dict(level=result['level'], points=result['points'], scene=result['scene'], target=target,
                              est=pick['est'], docks=docks, grip_xy=grip_xy, identity=ident, item=target.item,
                              selected=pick)
            if 'error' in result:
                raise RuntimeError(f"{result['error']} 기록: {args.log}")
            args.item = target.item
        for _ in range(2):
            ident = result.get('identity')
            if 'error' in result or not (ident and ident['partial']):
                break
            e = result['est']
            seen = (f"물체가 일부만 보입니다 ({'세움' if e['pose'] == 'upright' else '눕힘'}, 길이 {e['length']*1000:.0f} mm, "
                    f"폭 {e['width']*1000:.0f} mm, 높이 {e['height']*1000:.0f} mm: 어떤 물건 크기와도 맞지 않음). 그리퍼 "
                    f"손가락 왼쪽 띠는 깊이 카메라가 거리를 못 재서 가까운 물체가 잘려 보입니다.")
            if not args.execute:
                raise RuntimeError(seen + f" 물체를 차체 앞면에서 40 cm 이상 떨어뜨리거나, --execute 로 실행하면 로봇이 "
                                          f"{STEP_BACK*100:.0f} cm 물러나서 다시 봅니다. log {args.log}")
            print(seen + f' {STEP_BACK*100:.0f} cm 물러나서 다시 봅니다.', flush=True)
            go(back_off(tuple(pose), STEP_BACK), '물러나기')
            expect = np.asarray(e['origin'], float)
            result, pose = look(expect, args.search_radius, 'look0')
        if 'error' in result:
            raise RuntimeError(f"{result['error']} within {max(args.search_radius, WIDE_RADIUS):.2f} m of the point "
                               f"{args.expect_distance:.2f} m ahead ({result['points']} depth points); log {args.log}\n"
                               f"관찰 자세의 카메라는 차체 앞면에서 약 {(VIEW_NEAR - FRONT_X)*100:.0f}~{(VIEW_FAR - FRONT_X)*100:.0f} cm "
                               f"바닥만 봅니다. 물체를 앞면에서 30~40 cm 정면에 두세요 (도킹을 마친 자리에서는 물체가 "
                               f"15 cm 앞이라 보이지 않습니다).")
        if result.get('wide'):
            print(f'예상 지점 {args.search_radius*100:.0f} cm 안에 물체가 없어 {WIDE_RADIUS*100:.0f} cm까지 넓혀 '
                  f'찾았습니다 (물건 크기에 맞는 것만).', flush=True)
        ident = result.get('identity')
        if ident:
            name = {'can_slim': '캔', 'pet_bottle': '페트병', 'paper_pack': '종이팩'}
            print(f"물체 판별: {name[ident['item']]} {'세움' if ident['pose'] == 'upright' else '눕힘'} "
                  f"(확률 {ident['p']:.2f}; 크기 " + ', '.join(f'{name[k]} {v:.2f}' for k, v in ident['size'].items())
                  + ('; 색 ' + ', '.join(f'{name[k]} {v:.2f}' for k, v in ident['colour'].items()) if ident['colour'] else '; 색 없음')
                  + f")\n지시문: {ident['instruction']}", flush=True)
            if ident['sure'] and args.execute:
                sound.publish(UInt8(data=SOUND_OK))
            if args.item == 'auto':
                if not ident['sure'] and not args.yes:
                    picks = {'can': 'can_slim', 'pet': 'pet_bottle', 'paper': 'paper_pack'}
                    while True:
                        answer = ask('판별이 확실하지 않습니다. Enter=그대로, can/pet/paper 입력=바꾸기 > ').strip().lower()
                        if not answer or answer in picks:
                            break
                        print(f'"{answer}" 은(는) 알 수 없는 입력입니다. Enter, can, pet, paper 중 하나를 입력하세요.')
                    pick = picks.get(answer)
                    if pick:
                        ident['item'], ident['instruction'] = pick, I.instruction(pick, ident['pose'])
                        print(f"지시문: {ident['instruction']}", flush=True)
                args.item = ident['item']
                if result['item'] != args.item:
                    look0 = np.load(args.log/'look0.npz')
                    result = observe(list(look0['depth']), tuple(look0['K']), look0['cam_T'], args.item, pose, expect,
                                     args.search_radius)
            instruction_pose = ident['pose']
        else:
            instruction_pose = result['est']['pose']
        instruction_text = I.instruction(args.item, instruction_pose)
        short = handover_short(instruction_pose, args.stop_short, args.stop_short_lying)
        text, (fwd, left, turn) = describe(result, pose)
        print(text, flush=True)
        if args.camera_check:
            return camera_check(result, pose)
        if math.hypot(fwd, left) > args.max_move or abs(math.degrees(turn)) > args.max_turn:
            raise RuntimeError('docking pose too far for a precise approach; drive closer first')
        dock = result['docks'][0][:3]
        verify_dock = back_off(dock, VERIFY_BACK)
        history = []
        if target is not None:
            check_target_route(result, pose, (verify_dock, dock))
        if not args.execute:
            print('계획만 출력했습니다 (--execute 없음). 차체는 움직이지 않았습니다.', flush=True)
            return 0
        # User 2026-12-06: Enter alone drives; any other input (or Ctrl+C / Ctrl+D) cancels.
        # A cancel exits non-zero so tools/real_v8.sh stops instead of starting the student on an older dock record.
        if not args.yes:
            try:
                answer = ask('주변을 비운 뒤 Enter=이동, 다른 입력=취소 > ')
            except EOFError:
                answer = 'cancel'
            if answer.strip() != '':
                print('취소했습니다. 차체는 움직이지 않았습니다.', flush=True)
                return 3
        import drive_guard as DG
        try:
            go(verify_dock, '확인 위치', item=result.get('grip_xy'))
        except DG.Blocked as exc:
            if not args.lenient:
                raise
            print(f'확인 위치로 못 감 ({exc}): 여기서 다시 봅니다.', flush=True)
        for round_ in range(args.rounds + 1):
            seen, pose = look(result['grip_xy'], .15, f'look{round_ + 1}', previous=result if target is not None else None)
            if 'error' in seen:
                # Combo 2026-12-10 16:04: at the verify pose a lying PET lay right behind the near finger, YOLO found
                # nothing at all and the dock stopped. With nothing else in view there is no other item to mistake
                # for it, so dock from the first look (the verify move ended within a few mm of its goal).
                if target is not None and args.detector and seen.get('scene') == []:
                    print('재관찰에서 YOLO가 아무것도 못 찾았습니다 (그리퍼 손가락에 가렸을 수 있음). '
                          '다른 물품도 안 보여 첫 관찰 결과로 들어갑니다.', flush=True)
                    break
                pick = tracked_pick(seen.get('scene', []), result, target) if target is not None and args.lenient else None
                if pick is not None:
                    print(f"재관찰: {seen['error']} - 같은 자리의 {I.KOREAN[target.item]}으로 보고 이어 갑니다.", flush=True)
                    docks, grip_xy = dock_candidates(target.item, pick['est'], pose[2], (pose[0], pose[1]))
                    seen = dict(level=seen['level'], points=seen['points'], scene=seen['scene'], target=target,
                                est=pick['est'], docks=docks, grip_xy=grip_xy, identity=pick['identity'],
                                item=target.item, selected=pick)
                elif target is not None:
                    print(describe_scene(seen['scene'], None, pose), flush=True)
                    raise RuntimeError(f"{seen['error']} 기록: {args.log}")
                else:
                    print('두 번째 관찰에서 물체를 찾지 못해 첫 관찰 결과로 들어갑니다.', flush=True)
                    break
            if target is not None:
                history.append(result)
            result = seen
            dock = result['docks'][0][:3]
            text, _ = describe(result, pose)
            print(text, flush=True)
            f, l, t = relative(back_off(dock, VERIFY_BACK), pose)
            if math.hypot(f, l) < args.tolerance[0] and abs(math.degrees(t)) < args.tolerance[1]:
                break
            if round_ == args.rounds:
                print('보정 횟수를 다 써서 마지막 계산으로 들어갑니다.', flush=True)
                break
            if target is not None:
                check_target_route(result, pose, (back_off(dock, VERIFY_BACK), dock), history)
            try:
                go(back_off(dock, VERIFY_BACK), f'보정 {round_ + 1}', item=result.get('grip_xy'))
            except DG.Blocked as exc:
                if not args.lenient:
                    raise
                print(f'보정 {round_ + 1} 주행이 막힘 ({exc}): 마지막 관찰로 들어갑니다.', flush=True)
                break
        # The base ends up right of where odometry puts it on the carpet: after the 3 deg camera yaw, look0 -> look1
        # still moved the item ~7-10 mm left per 10 cm driven (12 docks, 2026-12-04). Aim left by that much and
        # move the item the same way in the odom frame, so teacher_grasp (item - odom pose) stays right.
        h = dock[2]
        left = args.drift*math.hypot(dock[0] - pose[0], dock[1] - pose[1])
        shift = left*np.array([-math.sin(h), math.cos(h)])
        dock = (dock[0] + shift[0], dock[1] + shift[1], dock[2])
        if left:
            print(f'주행 쏠림 보정: 도킹 목표를 왼쪽으로 {left*1000:.0f} mm 옮깁니다.', flush=True)
        ahead = AHEAD.get(args.item, 0.) if args.ahead is None else args.ahead
        if ahead:
            fwd = ahead*np.array([math.cos(h), math.sin(h)])
            dock = (dock[0] + fwd[0], dock[1] + fwd[1], dock[2])
            shift = shift + fwd          # the item estimate moves with it (teacher_grasp reads grip_xy)
            print(f'물품 중심 추정을 {ahead*1000:.0f} mm 앞으로 보정해 그만큼 더 다가갑니다 ({args.item}).', flush=True)
        if args.item_left:
            # The item stays where it is (grip_xy unchanged): only the base moves right, so the student turns left.
            right = args.item_left*np.array([math.sin(h), -math.cos(h)])
            dock = (dock[0] + right[0], dock[1] + right[1], dock[2])
            print(f'물품을 그리퍼 축 왼쪽 {args.item_left*1000:.0f} mm에 두도록 차체를 오른쪽으로 옮깁니다 '
                  '(손목 카메라가 축 왼쪽에 있어 오른쪽 물품을 놓치기 쉬움).', flush=True)
        if target is not None:
            f, l, t = relative(dock, pose)
            if math.hypot(f, l) > args.max_move or abs(math.degrees(t)) > args.max_turn:
                raise RuntimeError('재관찰한 도킹 위치가 너무 멀거나 차체 회전이 너무 큽니다.')
            check_target_route(result, pose, (dock,), history)
        goal = back_off(dock, short) if short else dock
        try:
            go(goal, f'도킹 위치 {short*100:.0f} cm 앞 (VLA 인계, {I.KOREAN[instruction_pose]})' if short else '도킹 위치',
               item=result.get('grip_xy'))
        except DG.Blocked as exc:
            f, l, t = relative(goal, s['odom'][1])
            if not args.lenient or not (-.02 < f <= HANDOVER_SHORT_MAX and abs(l) <= .05 and abs(math.degrees(t)) <= 10.):
                raise
            short += max(f, 0.)
            print(f'인계 위치 {f*100:.0f} cm 전에서 막힘 ({exc}): 여기서 VLA에 넘깁니다 (도킹 위치 {short*100:.0f} cm 앞).',
                  flush=True)
        if 'grip_xy' in result:
            result['grip_xy'] = np.asarray(result['grip_xy']) + shift
        est = result.get('est') or {}
        with (args.log/'dock.jsonl').open('a') as f:      # read by learning/teacher_grasp.py
            f.write(json.dumps(dict(tag='docked', item=args.item, instruction=instruction_text, requested_instruction=args.instruction,
                                    pose=s['odom'][1].tolist(), dock=list(dock),
                                    grip_xy=np.asarray(result['grip_xy']).tolist() if 'grip_xy' in result else None,
                                    est={k: (v.tolist() if isinstance(v, np.ndarray) else v) for k, v in est.items()},
                                    drift_left=left, item_left=args.item_left, ahead=ahead, camera_yaw_deg=args.camera_yaw,
                                    stop_short=short, handover_pose=instruction_pose))
                    + '\n')
        print(f'정밀접근 완료. 이제 ros_student 또는 teacher_grasp를 실행하세요. 기록: {args.log}', flush=True)
        return 0
    except KeyboardInterrupt:
        print('\n중단했습니다.', flush=True)
        return 130
    except RuntimeError as exc:
        print(f'중단: {exc}', file=sys.stderr, flush=True)
        return 1
    finally:
        for _ in range(3):
            drive(0., 0.); spin(.05)
        if previous_format is not None and previous_format != 'png':
            try:
                camera_param(previous_format)
            except RuntimeError as exc:
                print(f'깊이 압축 형식 복원 실패: {exc}', file=sys.stderr)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
