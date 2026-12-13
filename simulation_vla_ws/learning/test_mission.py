"""Offline checks of the mission geometry (python3 -m pytest learning/test_mission.py)."""
import math
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(HERE.parent/'tools')]
import floor_grasp as F          # noqa: E402
import mission_geometry as G     # noqa: E402

ARENA = G.load_arena()


def test_se2_round_trip():
    T = G.SE2.from_poses((.55, .55, 0.), (.101, .131, math.radians(155.8)))
    p = np.array([[.8, .95], [2.2, 1.5]])
    assert np.allclose(T.inverse().point(T.point(p)), p)
    x, y, h = T.pose((.55, .55, 0.))
    assert math.isclose(x, .101, abs_tol=1e-9) and math.isclose(y, .131, abs_tol=1e-9)
    assert math.isclose(h, math.radians(155.8), abs_tol=1e-9)


def test_look_poses_clear_walls_and_items():
    remaining = list(ARENA['zones'])
    for zone in ARENA['zones']:
        others = [z for z in remaining if z is not zone]
        pose, gaps = G.choose_look(ARENA, zone, others)
        assert min(gaps.values()) >= .05
        # the zone centre is LOOK_DISTANCE straight ahead
        ahead = (zone['centre'] - pose[:2]) @ G.unit(pose[2])
        assert math.isclose(ahead, G.LOOK_DISTANCE, abs_tol=1e-9)
        remaining.remove(zone)


def test_look_pose_avoids_uncollected_item():
    # zone3 approached from the west would put the base on zone1 while zone1's item is still there
    zone3 = next(z for z in ARENA['zones'] if z['name'] == 'zone3')
    zone1 = next(z for z in ARENA['zones'] if z['name'] == 'zone1')
    west = G.look_pose(zone3, 0.)
    assert G.clearances(west, ARENA, [zone1])['zone'] < .05
    pose, gaps = G.choose_look(ARENA, zone3, [zone1])
    assert gaps['zone'] >= .05


def test_bin_approach_clears_the_inner_wall():
    for b in ARENA['bins']:
        pre, final, gap = G.choose_bin_pre(ARENA, b)
        assert G.clearances(pre, ARENA, bins=False)['wall'] >= .05
        assert G.BIN_VIEW - .03 <= gap <= G.BIN_PRE
        # final: bumper a few cm off the lip, bin centre at the release reach from joint1
        lip_gap = np.linalg.norm(np.asarray(final[:2]) - b['centre']) - ARENA['bin_size'][0]/2 - G.FRONT_X
        assert .03 <= lip_gap <= .08
    can = G.bin_for(ARENA, 'can_slim')
    assert G.choose_bin_pre(ARENA, can)[2] < G.BIN_PRE      # behind the I1 stub
    assert G.choose_bin_pre(ARENA, G.bin_for(ARENA, 'pet_bottle'))[2] == pytest.approx(G.BIN_PRE)


def test_release_pose_reachable_and_above_the_lip():
    from arm_pose import tip_target
    q = tip_target(*G.RELEASE)
    assert q is not None and F.within_limits(q, .03)
    assert F.lowest_above_floor(q) > G.BIN_LIP + .08     # an item hanging 75-85 mm below the grip clears the lip


def _raster(arena, T, res=.05, size=(80, 110), origin=(-2.5, -1.7)):
    """A map YAML-like grid with the drawn walls placed by T."""
    occ = np.zeros(size[::-1], bool)
    m = dict(occ=occ, free=~occ, res=res, origin=np.array(origin), shape=occ.shape)
    col, row = G.map_to_pixel(m, T.point(G.wall_samples(arena, .01)))
    ok = (col >= 0) & (col < size[0]) & (row >= 0) & (row < size[1])
    occ[row[ok], col[ok]] = True
    return m


def test_map_fit_recovers_transform_up_to_symmetry():
    truth = G.SE2(math.radians(155.75), .828, .406)
    m = _raster(ARENA, truth)
    fits = G.coarse_fits(m, ARENA)
    best = [T for _, T in fits[:2]]
    match = [T for T in best if abs(G.wrap(T.theta - truth.theta)) < math.radians(1.) and np.linalg.norm(T.t - truth.t) < .03]
    assert match, best
    # refine from a rough robot-based guess (10 cm, 5 deg off) lands on the truth
    rough = G.SE2(truth.theta + math.radians(5.), truth.t[0] + .1, truth.t[1] - .08)
    T, score = G.refine_fit(m, ARENA, rough)
    assert abs(G.wrap(T.theta - truth.theta)) < math.radians(1.) and np.linalg.norm(T.t - truth.t) < .03
    assert G.wall_coverage(m, ARENA, T) > .95


def _render_tag(tag_id, T_cam_tag, K, shape=(480, 640)):
    """Grey image of the printed 60 mm tag (with quiet zone) on a mid-grey wall, seen with camera intrinsics K."""
    import cv2
    from PIL import Image
    tex = np.asarray(Image.open(HERE.parent/f'textures/tag36h11_{tag_id:05d}.png').convert('L'))
    h = .030
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], float)
    cam = obj @ T_cam_tag[:3, :3].T + T_cam_tag[:3, 3]
    uv = np.stack([K[0]*cam[:, 0]/cam[:, 2] + K[2], K[1]*cam[:, 1]/cam[:, 2] + K[3]], axis=1).astype(np.float32)
    src = np.array([[0, 0], [tex.shape[1], 0], [tex.shape[1], tex.shape[0]], [0, tex.shape[0]]], np.float32)
    H = cv2.getPerspectiveTransform(src, uv)
    img = np.full(shape, 140, np.uint8)
    warped = cv2.warpPerspective(tex, H, shape[::-1], flags=cv2.INTER_AREA, borderValue=0)
    mask = cv2.warpPerspective(np.full(tex.shape, 255, np.uint8), H, shape[::-1], borderValue=0)
    img[mask > 0] = warped[mask > 0]
    return img


def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def test_tag_pose_and_bin_from_tag():
    K = (607.9, 607.8, 327.5, 241.7)
    # tag facing the camera, 0.40 m away, seen 40 deg from above (OBSERVE-like), 3 cm left of the axis
    T = np.eye(4)
    T[:3, :3] = _rot_x(math.radians(180 - 40)) @ np.diag([1., 1., 1.])
    T[:3, 3] = (-.03, -.05, .40)
    img = _render_tag(31, T, K)
    found = G.detect_tags(img, K, ids={31})
    assert 31 in found
    est = found[31]['T']
    assert np.linalg.norm(est[:3, 3] - T[:3, 3]) < .006
    # Only the tag normal is used (bin_from_tag). The in-plane turn depends on how the PNG was drawn relative to
    # OpenCV's code orientation (here 180 deg), which does not matter for the bin pose.
    assert math.degrees(math.acos(np.clip(est[:3, 2] @ T[:3, 2], -1, 1))) < 3.
    # bin from a tag whose z axis points along -x of the base (robot looking at the open side along +x)
    Tb = np.eye(4)
    Tb[:3, :3] = np.array([[0, 0, -1], [-1, 0, 0], [0, 1, 0]], float)   # x_tag -> -y_base, y_tag -> z, z_tag -> -x
    Tb[:3, 3] = (.60, .02, G.TAG_HEIGHT)
    x, y, opening, z = G.bin_from_tag(Tb, ARENA['bin_size'][0])
    assert math.isclose(opening, math.pi, abs_tol=1e-9)
    assert math.isclose(x, .60 - (ARENA['bin_size'][0]/2 - G.BIN_WALL), abs_tol=1e-9) and math.isclose(y, .02)


def _bin_cloud(bin_pose, size, item=None, n=4000, seed=0):
    """Points on the floor, walls and lip of an empty bin (base frame), plus an optional box-shaped item."""
    rng = np.random.default_rng(seed)
    D, W = size
    x0, y0, op = bin_pose
    pts = [np.c_[rng.uniform(-D/2, D/2, n), rng.uniform(-W/2, W/2, n), np.full(n, G.BIN_WALL)]]   # floor
    for sy in (-1, 1):                                                                             # side walls
        pts.append(np.c_[rng.uniform(-D/2, D/2, n), np.full(n, sy*(W/2 - G.BIN_WALL/2)), rng.uniform(0, .16, n)])
    pts.append(np.c_[np.full(n, -D/2 + G.BIN_WALL/2), rng.uniform(-W/2, W/2, n), rng.uniform(0, .16, n)])   # back
    pts.append(np.c_[np.full(n, D/2 - G.BIN_WALL/2), rng.uniform(-W/2, W/2, n), rng.uniform(0, G.BIN_LIP, n)])   # lip
    if item is not None:
        (cx, cy), (lx, ly, h) = item
        pts.append(np.c_[rng.uniform(cx - lx/2, cx + lx/2, n), rng.uniform(cy - ly/2, cy + ly/2, n), np.full(n, h)])
    local = np.concatenate(pts)
    c, s = math.cos(op), math.sin(op)
    xy = local[:, :2] @ np.array([[c, s], [-s, c]]) + (x0, y0)
    return np.c_[xy, local[:, 2]]


def test_bin_contents_ignores_walls_and_sees_an_item():
    pose = (.32, .01, math.pi)
    empty, info = G.item_in_bin(_bin_cloud(pose, ARENA['bin_size']), pose, ARENA['bin_size'])
    assert not empty, info
    # lying can 133 x 53 mm, top 53 mm, 3 cm off centre; bin pose off by 1.5 cm (margin 2 cm)
    cloud = _bin_cloud(pose, ARENA['bin_size'], item=((.03, -.02), (.133, .053, .053)))
    full, info = G.item_in_bin(cloud, (pose[0] + .015, pose[1] - .01, pose[2]), ARENA['bin_size'])
    assert full and 45 < info['top_mm'] < 60, info
    # empty real bin: floor plate and depth noise 16-31 mm above the floor (patrol-1213-230308) is not an item
    rng = np.random.default_rng(3)
    plate = _bin_cloud(pose, ARENA['bin_size'])
    floor = np.abs(plate[:, 2] - G.BIN_WALL) < 1e-9
    plate[floor, 2] = rng.uniform(.016, .031, floor.sum())
    empty, info = G.item_in_bin(plate, pose, ARENA['bin_size'])
    assert not empty, info


def test_depth_points_inverts_projection():
    K = (600., 600., 320., 240.)
    depth = np.zeros((480, 640))
    depth[200:280, 280:360] = .5
    T = np.eye(4)
    T[:3, 3] = (.1, .0, .3)
    pts = G.depth_points(depth, K, T, stride=1)
    assert np.allclose(pts[:, 2], .3 + .5)
    assert pts[:, 0].min() >= .1 + (280 - 320)/600*.5 - 1e-9


def test_never_pick_from_a_bin():
    zone3 = next(z for z in ARENA['zones'] if z['name'] == 'zone3')
    can_bin = G.bin_for(ARENA, 'can_slim')
    assert G.pick_refusal(ARENA, zone3, zone3['centre'] + (.08, -.05)) is None
    assert '수거함' in G.pick_refusal(ARENA, zone3, can_bin['centre'])
    assert '수거함' in G.pick_refusal(ARENA, zone3, can_bin['centre'] + (-.13, 0.))     # 3 cm outside the lip
    assert '구역 밖' in G.pick_refusal(ARENA, zone3, zone3['centre'] + (.25, 0.))


def test_survey_sees_every_tag_before_grasping():
    import real_arm
    from mission import plan_survey
    stops = plan_survey(ARENA, real_arm.UrdfChain('camera_link'), ARENA['zones'])
    tags = {t for _, views in stops for t, *_ in views}
    assert tags == {b['tag'] for b in ARENA['bins']}
    for base, views in stops:
        gap = G.clearances(base, ARENA, ARENA['zones'], bins=False)
        assert gap['wall'] >= .15 and gap['zone'] >= .03
        for tag, *_ in views:
            b = next(bb for bb in ARENA['bins'] if bb['tag'] == tag)
            from mission import tag_sight_clear
            assert tag_sight_clear(ARENA, base[:2], G.tag_point(ARENA, b)[:2])


def test_survey_retry_moves_at_least_10_cm_from_every_tried_stop():
    import real_arm
    from mission import plan_survey, survey_retry_base, REAL_K
    chain = real_arm.UrdfChain('camera_link')
    stops = plan_survey(ARENA, chain, [])          # patrol: no taped zones
    assert len(stops) == len(ARENA['bins'])
    for (base, views), b in zip(stops, ARENA['bins']):
        assert views[0][0] == b['tag']
        tried = [base]
        for _ in range(2):
            nxt = survey_retry_base(ARENA, chain, [], REAL_K, b, tried)
            assert nxt is not None and nxt[1][0][0] == b['tag']
            assert all(math.hypot(nxt[0][0] - t[0], nxt[0][1] - t[1]) >= .10 for t in tried)
            tried.append(nxt[0])


def test_survey_stop_moves_off_a_blocked_costmap_cell():
    """A survey stop whose centre Nav2 marks high cost (an item close by) is swapped for the next free candidate."""
    import real_arm
    from mission import plan_survey, survey_retry_base, REAL_K
    chain = real_arm.UrdfChain('camera_link')
    base, views = plan_survey(ARENA, chain, [])[2]
    b = next(bb for bb in ARENA['bins'] if bb['tag'] == views[0][0])
    blocked = lambda p: math.hypot(p[0] - base[0], p[1] - base[1]) < .12     # noqa: E731
    alt = survey_retry_base(ARENA, chain, [], REAL_K, b, [], apart=0., free=lambda p: not blocked(p))
    assert alt is not None and not blocked(alt[0]) and alt[1][0][0] == b['tag']


def test_robot_cost_at_reads_the_highest_cost_near_a_point():
    from types import SimpleNamespace
    from mission import Robot
    data = np.zeros((40, 40), np.int8)
    data[20, 25] = 99
    info = SimpleNamespace(resolution=.025, width=40, height=40, origin=SimpleNamespace(position=SimpleNamespace(x=-.5, y=-.5)))
    r = Robot.__new__(Robot)
    r.s = dict(costmap=SimpleNamespace(info=info, data=data.ravel().tolist()))
    assert r.cost_at((-.5 + 25.5*.025, -.5 + 20.5*.025)) == 99
    assert r.cost_at((-.5 + 23.5*.025, -.5 + 20.5*.025), radius=.03) == 99      # 2 cells away
    assert r.cost_at((-.5 + 10.5*.025, -.5 + 10.5*.025)) == 0
    r.s = {}
    assert r.cost_at((0., 0.)) is None


def test_reach_drop_stretches_the_arm_from_a_base_short_of_the_bin():
    b = next(bb for bb in ARENA['bins'] if bb['item'] == 'paper_pack')
    final = G.bin_poses(ARENA, b)[1]
    def rel(back):           # bin in base_footprint with the base `back` m short of the release pose
        base = (final[0] + back*math.cos(final[2] + math.pi), final[1] + back*math.sin(final[2] + math.pi), final[2])
        return G.SE2(base[2], base[0], base[1]).inverse().pose((*b['centre'], b['opening']))
    r0, yaw0 = G.reach_drop(ARENA, rel(0.), 'paper_pack')
    assert G.RELEASE_R_MIN - 1e-9 <= r0 <= G.RELEASE[0] + .01 and abs(yaw0) < .05
    r6, _ = G.reach_drop(ARENA, rel(.06), 'paper_pack')
    assert r0 + .04 < r6 <= G.REACH_MAX + 1e-9
    assert G.reach_drop(ARENA, rel(.15), 'paper_pack') is None
    # the drop point keeps the held carton inside the inner walls: nearest point, not the bin centre
    centre = math.hypot(rel(.06)[0] - G.JOINT1_X, rel(.06)[1])
    assert r6 < centre


def test_release_joints_flatten_the_wrist_for_a_longer_reach():
    import floor_grasp as F2
    from mission import release_joints
    near, far = release_joints(.30, .1), release_joints(.36, -.2)
    assert near is not None and far is not None and F2.within_limits(near) and F2.within_limits(far)
    assert abs(near[0] - .1) < 1e-9 and abs(far[0] + .2) < 1e-9
    assert release_joints(.42, 0.) is None


def test_guard_bins_adds_the_tag_bin_to_the_lidar_guard_map():
    from types import SimpleNamespace
    from mission import guard_bins
    truth = G.SE2(math.radians(155.75), .828, .406)
    m = _raster(ARENA, truth)
    occ, _ = G.add_bins(m, ARENA, truth)
    drawn = dict(m, occ=occ)
    guard = SimpleNamespace(m=drawn, field=G.distance_field(drawn))
    moved = [dict(b, centre=b['centre'] + (0., .15)) if b['item'] == 'paper_pack' else b for b in ARENA['bins']]
    wall = truth.point(G.bin_wall_samples(dict(ARENA, bins=[moved[2]])))
    c, r = G.map_to_pixel(drawn, wall)
    assert (guard.field[r, c] > .07).sum() > 10          # the real side wall reads as an unmapped obstacle
    guard_bins(SimpleNamespace(guard=guard), ARENA, truth, moved)
    assert (guard.field[r, c] > .07).sum() == 0
    guard_bins(SimpleNamespace(guard=guard), ARENA, truth, ARENA['bins'])     # starts again from the original map
    assert (guard.field[r, c] > .07).sum() > 10


def test_bins_drawn_into_the_map_where_the_drawing_puts_them():
    truth = G.SE2(math.radians(155.75), .828, .406)
    m = _raster(ARENA, truth)
    occ, added = G.add_bins(m, ARENA, truth)
    assert added > 0
    D, W = ARENA['bin_size']
    for b in ARENA['bins']:
        u = G.unit(b['opening'])
        side = np.array([-u[1], u[0]])
        # side walls occupied, the open side (lip below the scan) and the inside left free
        for p, want in ((b['centre'] + (W/2)*side, True), (b['centre'] - (W/2)*side, True),
                        (b['centre'] + (D/2 + .02)*u, False), (b['centre'], False)):
            col, row = G.map_to_pixel(m, truth.point(np.atleast_2d(p)))
            assert occ[row[0], col[0]] == want, (b['item'], p, want)


def test_keepout_leaves_every_goal_reachable():
    """Zones still holding an item are Nav2 keepout; every mission goal stays outside and reachable from the start."""
    import real_arm
    from mission import plan_survey
    from scipy.ndimage import distance_transform_edt, label
    T = G.SE2(math.radians(155.75), .828, .406)
    m = _raster(ARENA, T)
    occ, _ = G.add_bins(m, ARENA, T)
    clear = distance_transform_edt(~occ)*m['res'] >= .125       # Nav2 inscribed radius off walls and bins
    zones = {z['name']: z for z in ARENA['zones']}

    def reachable(pose, keep):
        ko = G.keepout_cells(m, ARENA, T, keep)
        near = G.keepout_cells(m, ARENA, T, keep, G.KEEPOUT_GROW + .125)    # Nav2 inflation: inscribed radius
        lab, _ = label(clear & ~near)
        (c,), (r,) = G.map_to_pixel(m, T.point(np.atleast_2d(pose[:2])))
        (sc,), (sr,) = G.map_to_pixel(m, T.point(np.atleast_2d(ARENA['start'][:2])))
        return not near[r, c] and lab[r, c] != 0 and lab[r, c] == lab[sr, sc]

    remaining = list(ARENA['zones'])
    for base, _ in plan_survey(ARENA, real_arm.UrdfChain('camera_link'), remaining):
        assert reachable(base, remaining)
    for name in ('zone1', 'zone3', 'zone2'):
        others = [z for z in remaining if z is not zones[name]]
        assert reachable(G.choose_look(ARENA, zones[name], others)[0], others), name
        remaining = others
        for b in ARENA['bins']:
            assert reachable(G.choose_bin_pre(ARENA, b, zones=remaining)[0], remaining), (name, b['item'])
    # the keepout covers the taped square itself
    (c,), (r,) = G.map_to_pixel(m, T.point(np.atleast_2d(zones['zone1']['centre'] + (.07, -.07))))
    assert G.keepout_cells(m, ARENA, T, [zones['zone1']])[r, c]


def test_holding_needs_the_fingers_stopped_part_way():
    """2026-12-07 18:49: the VLA never closed (+19 mm, 0 A) and the open gripper was taken as holding the can."""
    import mission as M

    class Fake:
        def __init__(self, pos, cur):
            self.state = (pos, cur)

        def gripper_state(self, seconds):
            return self.state
    assert not M.holding(Fake(F.GRIP_OPEN, 0.))[0]           # never closed
    assert not M.holding(Fake(-.0055, 0.))[0]                # closed on nothing (lower limit since 2026-12-09)
    assert M.holding(Fake(.008, 0.))[0]                      # stopped on a can, current not read
    assert M.holding(Fake(-.0025, 0.))[0]                    # 35 mm paper pack (contact ~-2.4 mm), current not read
    assert M.holding(Fake(-.0055, .1))[0]                    # current says held
    import real_arm as RA
    assert RA.empty_close(-.0054, .013) and RA.empty_close(-.0054, None)   # grip_probe 2026-12-09: empty close
    assert not RA.empty_close(-.0051, .24)                   # paper pack squeezed to the closed limit
    assert not RA.empty_close(-.0025, None)                  # stopped short on an item


def _drive_trail(poses, step=.005):
    """Odometry trail of a base driven through poses (x, y, h): straight legs, turns on the spot where only h changes."""
    trail = []
    for a, b in zip(poses[:-1], poses[1:]):
        a, b = np.asarray(a, float), np.asarray(b, float)
        n = max(2, int(np.hypot(*(b[:2] - a[:2]))/step), int(abs(G.wrap(b[2] - a[2]))/.01))
        for t in np.linspace(0, 1, n):
            G.trail_add(trail, (*(a[:2] + t*(b[:2] - a[:2])), a[2] + t*G.wrap(b[2] - a[2])))
    G.trail_add(trail, poses[-1], step=0.)
    return trail


def test_retrace_goes_back_a_set_distance_along_the_way_in():
    trail = _drive_trail([(0., 0., 0.), (.6, 0., 0.)])
    way, stop, _ = G.retrace_plan(trail, trail[-1], back=.10)
    assert abs(way[-1][0] - .50) < G.TRAIL_STEP + 1e-6
    assert np.allclose(trail[stop], way[-1])
    gaps = np.hypot(*np.diff(np.array([trail[-1]] + way)[:, :2], axis=0).T)
    assert gaps.max() <= G.RETRACE_STEP + G.TRAIL_STEP


def test_retrace_stops_where_there_is_room_to_turn_but_not_before_the_nav2_arrival():
    """In along +x, turn left on the spot at x=0.4, on to y=0.3 (the bin). Room to turn only below x=0.2."""
    trail = _drive_trail([(0., 0., 0.), (.4, 0., 0.), (.4, 0., math.pi/2), (.4, .3, math.pi/2)])
    keep = int(np.argmin([np.hypot(p[0] - .4, p[1] - .15) for p in trail]))       # Nav2 stopped half-way up
    room = lambda p: .05 if p[0] < .2 else -.10                                     # noqa: E731
    way, stop, why = G.retrace_plan(trail, trail[-1], keep=keep, room=room)
    assert stop <= keep and trail[stop][0] < .2 and trail[stop][0] > .2 - G.TRAIL_STEP - 1e-6
    turned = [p for p in way if abs(p[0] - .4) < 1e-6 and abs(p[1]) < 1e-6]
    assert turned and abs(G.wrap(turned[-1][2])) < G.RETRACE_TURN       # the turn on the spot is undone there
    assert 'cm' in why
    # room everywhere: stop at the Nav2 arrival, no farther
    way, stop, _ = G.retrace_plan(trail, trail[-1], keep=keep, room=lambda p: .2)
    assert stop == keep


def test_retrace_without_room_stops_at_the_roomiest_pose_in_reach():
    trail = _drive_trail([(0., 0., 0.), (2., 0., 0.)])
    room = lambda p: -abs(p[0] - 1.3)                    # best at x=1.3, never enough  # noqa: E731
    way, stop, why = G.retrace_plan(trail, trail[-1], keep=len(trail) - 1, room=room, longest=1.)
    assert abs(trail[stop][0] - 1.3) < G.TRAIL_STEP
    assert '가장 넓은' in why
    room = lambda p: -abs(p[0] - .5)                     # best beyond reach: stop 1 m back   # noqa: E731
    way, stop, _ = G.retrace_plan(trail, trail[-1], keep=len(trail) - 1, room=room, longest=1.)
    assert abs(trail[stop][0] - 1.) < G.TRAIL_STEP


def test_can_bin_leaves_no_room_to_turn_straight_back():
    """The can bin sits behind the I1 stub: no room to turn at the pre pose nor straight behind it (the 2026-12-07
    run got stuck reversing 25 cm straight); the other bins have room at the pre pose."""
    import mission as M
    if not M.BINS_MAP.exists() or not M.FRAME_FILE.exists():
        pytest.skip('bins map / frame not on this machine')
    arena = G.load_arena()
    T, _ = M.load_frame()
    m = G.load_map(M.BINS_MAP)
    field = G.distance_field(m)
    for b in arena['bins']:
        pre, final, _ = G.choose_bin_pre(arena, b)
        out = G.unit(b['opening'])
        if b['item'] == 'can_slim':
            for back in (0., .10, .25):
                xy = np.asarray(pre[:2]) + back*out
                assert G.turn_room(m, field, T.point(xy)) < G.TURN_ROOM, back
        else:
            assert G.turn_room(m, field, T.point(pre[:2])) >= G.TURN_ROOM, b['item']


def _held_inside(b, approach, half, margin=G.DROP_MARGIN):
    """The held item's rectangle (half extents along / across the arm) at the release, inside the bin's inner walls."""
    final, r, yaw = approach['final'], approach['r'], approach['yaw']
    h = final[2] + yaw
    joint1 = np.asarray(final[:2]) + G.JOINT1_X*G.unit(final[2])
    drop = joint1 + r*G.unit(h)
    corners = G.rect(drop, (2*half[0], 2*half[1]), h)
    D, W = ARENA['bin_size']
    inner = G.SE2(b['opening'], *b['centre']).inverse().point(corners)
    return (np.abs(inner[:, 0]) <= D/2 - G.BIN_WALL - margin + 1e-6).all() and \
        (np.abs(inner[:, 1]) <= W/2 - G.BIN_WALL - margin + 1e-6).all()


def test_bin_side_release_for_the_can_behind_the_stub():
    can = G.bin_for(ARENA, 'can_slim')
    straight = G.choose_bin_pre(ARENA, can, zones=ARENA['zones'])
    up = G.choose_bin_approach(ARENA, can, 'can_slim', 'upright', zones=ARENA['zones'])
    # beside the centre line, out of the pocket behind the I1 stub, with a much wider pre-pose gap
    assert abs(up['side']) > .1 and up['gap'] >= straight[2] + G.SIDE_GAIN
    assert G.footprint_at(up['final'])[:, 1].min() > .455 + .03
    assert G.RELEASE_R_MIN <= up['r'] <= G.RELEASE[0] + 1e-9
    assert F.within_limits(F.ik(up['r'], G.RELEASE[1] - F.SHOULDER_Z, G.RELEASE[2], up['yaw']), .0)
    assert _held_inside(can, up, G.UPRIGHT_HALF['can_slim'])
    # the drop moves with the base: the final pose keeps clear of the walls and the other bins
    fp = G.footprint_at(up['final'])
    others = [o for o in ARENA['bins'] if o is not can]
    assert min(G.polygon_distance(fp, G.rect(o['centre'], ARENA['bin_size'], o['opening'])) for o in others) > .02
    # a lying can (or an unknown pose) is too long to drop beside: straight, released at the bin centre as before
    for pose in ('lying', None):
        a = G.choose_bin_approach(ARENA, can, 'can_slim', pose, zones=ARENA['zones'])
        assert a['side'] == 0 and a['r'] == G.RELEASE[0] and a['yaw'] == 0 and a['gap'] == pytest.approx(straight[2])


def test_bin_side_release_only_where_needed():
    for item in ('pet_bottle', 'paper_pack'):
        b = G.bin_for(ARENA, item)
        a = G.choose_bin_approach(ARENA, b, item, 'upright', zones=ARENA['zones'])
        assert a['side'] == 0 and a['gap'] == pytest.approx(G.choose_bin_pre(ARENA, b, zones=ARENA['zones'])[2])


def test_v12_hands_over_by_the_named_pose(monkeypatch, tmp_path):
    """v12 learned lying items from 3-8 cm short and upright ones from 10-25 cm: precise_dock gets both distances and
    a lying hand-over keeps the base turn within 8 deg (combo 2026-12-11 12:27 turned 22 deg and lost the PET)."""
    from argparse import Namespace
    import mission as M
    calls = []
    monkeypatch.setattr(M.subprocess, 'call', lambda cmd, **kw: calls.append(cmd) or 0)

    def opt(cmd, name):
        return cmd[cmd.index(name) + 1] if name in cmd else None
    v12 = Namespace(student='v12', checkpoint=tmp_path/'p.pt', joint_speed=.6)
    v11 = Namespace(student='v11', checkpoint=tmp_path/'p.pt', joint_speed=.6)
    M.run_precise_dock(v12, tmp_path, .4)
    M.run_precise_dock(v11, tmp_path, .4)
    assert (opt(calls[0], '--stop-short'), opt(calls[0], '--stop-short-lying')) == ('0.00', '0.05')
    assert (opt(calls[1], '--stop-short'), opt(calls[1], '--stop-short-lying')) == ('0.20', None)
    calls.clear()
    lying = dict(instruction='누워 있는 페트병을 집어 들어 올려', stop_short=.05, handover_pose='lying')
    upright = dict(instruction='세워진 페트병을 집어 들어 올려', stop_short=0., handover_pose='upright')
    for args, record in ((v12, lying), (v12, upright), (v11, dict(lying, stop_short=.20))):
        M.run_student(args, tmp_path/'trace', tmp_path, record)
    assert [(opt(c, '--max-forward'), opt(c, '--max-turn')) for c in calls] == \
        [('0.150', '8'), ('0.050', '20'), ('0.300', '20')]
    assert all(opt(c, '--stow-after') == '0' for c in calls)       # the mission folds the arm itself (grasp_at)


def test_move_arm_tells_no_answer_from_a_refusal():
    """2026-12-11 13:13 / 13:23: the patrol said the arm server refused the stow while the goal had only gone unanswered
    for 5 s in a Wi-Fi jam. No answer now says so, and the first command of run / patrol waits START_WAIT."""
    pytest.importorskip('trajectory_msgs')
    import mission as M

    class Future:
        def __init__(self, handle):
            self.handle = handle

        def done(self):
            return self.handle is not None

        def result(self):
            return self.handle

    class Arm:
        def __init__(self, handle):
            self.handle, self.server_wait = handle, None

        def wait_for_server(self, timeout_sec):
            self.server_wait = timeout_sec
            return True

        def send_goal_async(self, goal):
            return Future(self.handle)

    def robot(handle):
        r = object.__new__(M.Robot)
        r.arm, r.d2, r.sag, r.waits = Arm(handle), 0., dict(k2=0., k3=0.), []
        r.s = dict(reference=None, joints=(0., np.zeros(4)))
        r.msgs = dict(FollowJointTrajectory=type('FJT', (), {'Goal': lambda self=None, **k: k}))
        r.spin = lambda seconds: None
        r.fresh = lambda key, age=.8: False
        r.spin_until = lambda future, seconds: (r.waits.append(seconds), future.done())[1]
        return r

    r = robot(None)
    with pytest.raises(RuntimeError, match='30초 동안 응답하지 않았습니다'):
        r.move_arm(F.STOW, 3., '접힌 자세 (주행)', answer=M.START_WAIT)
    assert r.waits == [30.] and r.arm.server_wait == 30.
    r = robot(type('Handle', (), {'accepted': False})())
    with pytest.raises(RuntimeError, match='거부했습니다'):
        r.move_arm(F.STOW, 3., '접힌 자세')
    assert r.waits == [5.] and r.arm.server_wait == 8.


def test_grasp_lifts_before_driving_and_does_not_fold_for_a_relook(monkeypatch, tmp_path):
    """2026-12-11 15:14: the grasped PET stayed down in the gripper and Nav2 backed the robot up with it. A held item
    is now carried to READY and folded before grasp_at returns; a miss only lifts the fingers to READY (no STOW, then
    OBSERVE again) before the back-off and the second look."""
    import mission as M
    moves, backs = [], []

    class R(M.Robot):
        def __init__(self, joints):
            self.s, self.d2, self.sag = dict(joints=(0., np.asarray(joints, float))), 0., dict(k2=0., k3=0.)

        def map_pose(self):
            return np.array([0., 0., 0.])

        def wait_data(self):
            pass

        def open_gripper(self, *a):
            moves.append('open')

        def move_arm(self, q, seconds, label, answer=5.):
            moves.append(label)
            self.s['joints'] = (0., M.real_arm.to_real(np.asarray(q, float), 0.))

    held = iter([False, True])
    record = dict(item='pet_bottle', instruction='세워진 페트병을 집어 들어 올려', stop_short=0., handover_pose='upright')
    monkeypatch.setattr(M, 'run_precise_dock', lambda *a, **k: 0)
    monkeypatch.setattr(M, 'docked_record', lambda d: record)
    low = np.array([0., 1.0, -.2, -.6])                      # where the VLA closed the gripper
    robot = R(M.real_arm.to_real(low, 0.))

    def student(*a, **k):                                    # each VLA run ends with the arm down
        robot.s['joints'] = (0., M.real_arm.to_real(low, 0.))
        return 0
    monkeypatch.setattr(M, 'run_student', student)
    monkeypatch.setattr(M, 'holding', lambda robot: (next(held), .005, .3))
    monkeypatch.setattr(M, 'relook_back', lambda *a, **k: backs.append(list(moves)))
    monkeypatch.setattr(M, 'mission_log', lambda *a, **k: None)
    args = type('A', (), dict(student='v12', ask_hold=False, T=None))()
    got = M.grasp_at(args, robot, None, (.3, 0.), (0., 0., 0.), 'item2', tmp_path, [],
                     refuse=lambda xy: None)
    assert got is record
    assert backs == [['open', '준비 자세 (다시 보기 전)']]       # miss: fingers up, not folded, then the back-off
    assert moves[2:] == ['준비 자세 (물품 들기)', '접힌 자세 (물품 들고 주행)']


K_640x360 = (455.96, 455.96, 320., 180.)     # wrist colour since 2026-12-09


def test_survey_plan_on_the_640x360_wrist_colour():
    import real_arm
    from mission import plan_survey
    stops = plan_survey(ARENA, real_arm.UrdfChain('camera_link'), ARENA['zones'], K_640x360)
    assert {t for _, views in stops for t, *_ in views} == {b['tag'] for b in ARENA['bins']}


def test_held_view_keeps_the_tag_left_of_the_held_item():
    import real_arm
    from mission import best_view, HELD_U
    chain = real_arm.UrdfChain('camera_link')
    for b in ARENA['bins']:
        pre = G.choose_bin_approach(ARENA, b, b['item'], 'lying', zones=ARENA['zones'])['pre']
        v = best_view(chain, ARENA, pre, b, K_640x360, held=True)
        assert v is not None, b['item']
        assert v[3][0] < HELD_U[1]*640, (b['item'], v[3])


def test_place_or_stop_updates_the_bin_from_the_tag_and_stops_when_not_placed(monkeypatch):
    import types
    import mission as M
    bins = {'can_slim': dict(pose=(1., 2., 0.), source='tag')}
    args = types.SimpleNamespace(auto=True)
    monkeypatch.setattr(M, 'mission_log', lambda *a, **k: None)
    monkeypatch.setattr(M, 'place_in_bin', lambda *a, **k: dict(placed=True, complete=True, tag_pose=[1.05, 2., .1]))
    res = M.place_or_stop(args, None, ARENA, 'can_slim', bins, [], None, None)
    assert res['placed'] and bins['can_slim']['pose'] == (1.05, 2., .1) and bins['can_slim']['source'] == 'tag-after'
    calls = []
    monkeypatch.setattr(M, 'place_in_bin', lambda *a, **k: calls.append(1) or dict(placed=False, reason='nav'))
    with pytest.raises(M.HeldItem):
        M.place_or_stop(args, None, ARENA, 'can_slim', bins, [], None, None)
    assert len(calls) == 1          # auto: no second try, no input()
    args.auto = False
    calls.clear()
    monkeypatch.setattr('builtins.input', lambda prompt='': '')
    with pytest.raises(M.HeldItem):
        M.place_or_stop(args, None, ARENA, 'can_slim', bins, [], None, None)
    assert len(calls) == 2          # interactive: Enter = one more try


def test_each_bin_tag_is_in_view_from_its_own_pre_pose():
    """look_bin_tag: at the bin's pre pose (holding the item) one arm view shows that bin's tag above the gripper,
    on the 640 x 360 wrist colour."""
    import real_arm
    from mission import best_view
    chain = real_arm.UrdfChain('camera_link')
    for b in ARENA['bins']:
        for held in ('upright', 'lying'):
            pre = G.choose_bin_approach(ARENA, b, b['item'], held, zones=ARENA['zones'])['pre']
            v = best_view(chain, ARENA, pre, b, K_640x360)
            assert v is not None, (b['item'], held)
            u, vv, side = v[3]
            assert 0 < u < 640 and 0 < vv < 360 and side >= 22


def test_bin_from_seen_own_tag_neighbour_tag_and_none():
    from mission import bin_from_seen
    T = G.SE2(math.radians(155.75), .828, .406)
    can = G.bin_for(ARENA, 'can_slim')
    pet = G.bin_for(ARENA, 'pet_bottle')
    drawn = lambda b: (*T.point(b['centre']), G.wrap(b['opening'] + T.theta))   # noqa: E731
    # own tag: taken as read
    own = (1.0, -.2, .3)
    assert bin_from_seen(ARENA, T, 'can_slim', {can['tag']: own}) == (own, 'tag', can['tag'])
    # only the PET bin's tag, read 10 cm / 5 deg off its drawing: the can bin moves the same way
    p = drawn(pet)
    pose, source, tag = bin_from_seen(ARENA, T, 'can_slim', {pet['tag']: (p[0] + .10, p[1] - .04, p[2] + math.radians(5))})
    c = drawn(can)
    assert source == 'neighbour-tag' and tag == pet['tag']
    assert np.allclose(pose[:2], (c[0] + .10, c[1] - .04)) and math.isclose(G.wrap(pose[2] - c[2]), math.radians(5))
    assert bin_from_seen(ARENA, T, 'can_slim', {}) is None


def test_tag_heading_keeps_the_estimate_heading_when_the_tag_yaw_is_far_off():
    from mission import tag_heading
    ref = (1., 2., math.radians(180.))
    assert tag_heading((1.03, 2.01, math.radians(-156.)), ref) == ((1.03, 2.01, ref[2]), True)
    pose, kept = tag_heading((1.03, 2.01, math.radians(175.)), ref)
    assert not kept and pose[2] == math.radians(175.)
