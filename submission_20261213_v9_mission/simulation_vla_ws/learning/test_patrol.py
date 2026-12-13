"""Offline checks for learning/patrol.py (no ROS).  python3 -m pytest -q learning/test_patrol.py

Real frames come from ~/waffle_mpx/learning_runs (skipped where missing): precise_dock looks with depth, colour,
camera pose and base pose saved together."""
import math
from pathlib import Path
import unittest
import warnings

import numpy as np

import mission_geometry as G
import patrol as P

RUNS = Path.home()/'waffle_mpx/learning_runs'


def real_view(rel):
    z = np.load(RUNS/rel)
    with warnings.catch_warnings():
        warnings.simplefilter('ignore', RuntimeWarning)
        depth = np.nanmedian(np.where(z['depth'] > 0, z['depth'], np.nan), 0) if z['depth'].ndim == 3 else z['depth']
    if z['depth'].dtype == np.uint16:          # patrol views store millimetres
        depth = depth/1000.
    view = P.scan_view(depth, z['rgb'], z['K'], z['T_cam'] if 'T_cam' in z else z['cam_T'], z['pose'])
    pose = z['pose']
    u = np.array([math.cos(pose[2]), math.sin(pose[2])])

    def rel_xy(c):
        d = np.asarray(c) - pose[:2]
        return float(d @ u), float(d @ np.array([-u[1], u[0]]))
    return view, rel_xy


def box_map(w=2.3, h=1.9, res=.05, stub=None):
    """Walled rectangle (inner size w x h), origin at the inner lower-left corner minus one cell of wall."""
    cols, rows = int(round(w/res)) + 2, int(round(h/res)) + 2
    occ = np.zeros((rows, cols), bool)
    occ[0, :] = occ[-1, :] = occ[:, 0] = occ[:, -1] = True
    m = dict(occ=occ, res=res, origin=np.array([-res, -res]), shape=occ.shape)
    if stub is not None:                      # ((x0, y0), (x1, y1)) wall stub in metres
        (x0, y0), (x1, y1) = stub
        for t in np.linspace(0, 1, 100):
            c, r = G.map_to_pixel(m, (x0 + t*(x1 - x0), y0 + t*(y1 - y0)))
            occ[r[0], c[0]] = True
    m['free'] = ~occ
    return m


def item(xy, pose='lying', axis=(1., 0.), kind='can_slim'):
    return dict(centre=np.array(xy, float), pose=pose, item=kind, est=dict(axis=np.array(axis, float)), dist=.5,
                points=500, start=np.array(xy, float), end=np.array(xy, float), identity=dict(sure=True))


class RealFrames(unittest.TestCase):
    def need(self, rel):
        if not (RUNS/rel).exists():
            self.skipTest(f'{rel} not on this machine')

    def test_lying_can_beside_the_fingers_is_found(self):
        rel = 'mission-1207-174757/zone1/dock-1/look0.npz'
        self.need(rel)
        view, rel_xy = real_view(rel)
        self.assertEqual(len(view['items']), 1)
        it = view['items'][0]
        self.assertEqual((it['item'], it['pose']), ('can_slim', 'lying'))
        ahead, left = rel_xy(it['centre'])
        self.assertAlmostEqual(ahead, .40, delta=.04)
        self.assertAlmostEqual(left, .18, delta=.04)

    def test_x_tape_and_a_can_cut_by_the_edge_are_not_items(self):
        """The look that sent the dock onto the X tape (2026-12-07 17:58): the can sits at the image edge."""
        for rel in ('mission-1207-175740/zone1/dock-1/look0.npz', 'mission-1207-175740/zone1/dock-2/look0.npz'):
            self.need(rel)
            view, rel_xy = real_view(rel)
            self.assertEqual(view['items'], [], rel)
            # cut by the edge, or (VIEW_FAR 0.85 since 12-10) the far can at 0.90 m left for a closer look
            self.assertTrue(all('잘림' in ig['reason'] or '멀어서' in ig['reason'] for ig in view['ignored']), rel)

    def test_tape_measure_is_ignored(self):
        """A tape measure on the floor: size says can / carton, colour PET (unsure); with its tape out the height
        fills only a third of its length."""
        rel = 'dock-20261204-231339/look0.npz'
        self.need(rel)
        view, _ = real_view(rel)
        self.assertEqual([(i['item'], i['pose']) for i in view['items']], [('can_slim', 'upright')])
        self.assertTrue(any('불확실' in ig['reason'] or '고르지' in ig['reason'] for ig in view['ignored']))
        rel = 'dock-20261204-221308/look1.npz'
        self.need(rel)
        view, rel_xy = real_view(rel)
        self.assertEqual(len(view['items']), 1)
        self.assertLess(view['items'][0]['dist'], .5)
        self.assertTrue(any('고르지' in ig['reason'] for ig in view['ignored']))


    def test_lying_can_end_on_is_found(self):
        """Patrol 18:29: a can lying end-on to the camera 0.70 m away; the depth smeared its far end into a low
        tail (fill .69 < .70) and it was ignored as a tape measure."""
        rel = 'patrol-1207-182905/r1-stop1/view7.npz'
        self.need(rel)
        view, _ = real_view(rel)
        self.assertEqual([(i['item'], i['pose']) for i in view['items']], [('can_slim', 'lying')])
        self.assertAlmostEqual(view['items'][0]['dist'], .70, delta=.05)

    def test_box_beside_the_robot_blocks_the_left_turn(self):
        """Patrol 18:29: a box 0.3 m to the front-left; turning left on the spot pushed the robot 24 cm."""
        rel = 'patrol-1207-182905/r1-stop1/view3.npz'
        self.need(rel)
        view, _ = real_view(rel)
        pose = np.load(RUNS/rel)['pose']
        self.assertTrue(len(view['obstacles']))
        self.assertFalse(P.turn_clear(pose, math.radians(40), view['obstacles'])[0])

    def test_open_floor_does_not_block(self):
        rel = 'patrol-1207-182610/r1-stop2/view3.npz'
        self.need(rel)
        view, _ = real_view(rel)
        pose = np.load(RUNS/rel)['pose']
        for a in (40, -40):
            self.assertTrue(P.turn_clear(pose, math.radians(a), view['obstacles'])[0], a)


class Turning(unittest.TestCase):
    def test_turn_into_a_box_is_refused_turning_away_is_not(self):
        pose = (0., 0., 0.)
        box = np.array([[x, y] for x in np.arange(.10, .30, .02) for y in np.arange(.22, .32, .02)])  # front-left
        self.assertFalse(P.turn_clear(pose, math.radians(40), box)[0])
        self.assertTrue(P.turn_clear(pose, math.radians(40), box + [0., .40])[0])     # 0.6 m away

    def test_relook_heading_puts_the_item_right_of_the_fingers(self):
        pose = (0., 0., 0.)
        h = P.relook_heading(pose, (.6, 0.))
        u = 320 + 607.9*math.tan(G.wrap(h - 0.))          # item bearing 0, camera turned left by h
        self.assertAlmostEqual(u, P.RELOOK_PX, delta=1.)


class Stops(unittest.TestCase):
    def test_stops_cover_the_floor_from_the_start(self):
        m = box_map(stub=((1.5, 0.), (1.5, .45)))
        start = np.array([.5, .5])
        zone = np.array([.8, .95])
        plan = P.plan_stops(m, start, avoid=[zone])
        self.assertTrue(np.allclose(plan['stops'][0], start))
        self.assertGreaterEqual(plan['coverage'], P.COVER_GOAL)
        for s in plan['stops'][1:]:
            c, r = G.map_to_pixel(m, s)
            self.assertGreaterEqual(plan['field'][r[0], c[0]], P.STOP_CLEARANCE)
            self.assertGreaterEqual(np.linalg.norm(s - zone), P.STOP_ITEM_GAP)

    def test_stop_moves_off_an_item(self):
        m = box_map()
        plan = P.plan_stops(m, np.array([.5, .5]))
        stop = plan['stops'][-1]
        moved = P.shift_stop(stop, [stop + [.05, 0.]], plan)
        self.assertIsNotNone(moved)
        self.assertGreaterEqual(np.linalg.norm(moved - (stop + [.05, 0.])), P.STOP_ITEM_GAP)
        self.assertTrue(np.allclose(P.shift_stop(stop, [stop + [1., 0.]], plan), stop))


class Approach(unittest.TestCase):
    def setUp(self):
        self.m = box_map()
        self.plan = P.plan_stops(self.m, np.array([.5, .5]))

    def poses(self, target, robot_xy, others=()):
        return P.approach_poses(target, robot_xy, self.m, self.plan['field'], self.plan['floor'], others)

    def test_lying_item_is_approached_along_its_axis(self):
        t = item((1.2, .95), axis=(0., 1.))
        poses = self.poses(t, (1.2, .2))
        (x, y, h), gap = poses[0]
        self.assertAlmostEqual(abs(math.sin(h)), 1., places=6)          # along the item axis (here +-y)
        self.assertAlmostEqual(h, math.pi/2, places=6)                   # from the robot's side first
        ahead = (t['centre'] - (x, y)) @ G.unit(h)
        self.assertAlmostEqual(ahead, P.APPROACH, places=6)
        self.assertGreaterEqual(gap, P.FOOT_MARGIN)

    def test_wall_side_end_is_skipped(self):
        """Item 30 cm from the east wall, axis east-west: the base cannot stand east of it."""
        t = item((2.0, .95), axis=(1., 0.))
        poses = self.poses(t, (2.0, .3))
        self.assertTrue(poses)
        self.assertAlmostEqual(poses[0][0][2], 0., places=6)            # facing east = standing west of it
        for (x, y, h), gap in poses:
            self.assertGreaterEqual(gap, P.FOOT_MARGIN)

    def test_other_items_keep_the_footprint_away(self):
        t = item((1.2, .95), pose='upright')
        other = np.array([1.2, .55])
        poses = self.poses(t, (1.2, .2), others=[other])
        self.assertTrue(poses)
        for (x, y, h), _ in poses:
            poly = G.footprint_at((x, y, h))
            self.assertFalse(G._inside(other, poly))


class Bookkeeping(unittest.TestCase):
    def test_merge_keeps_one_entry_with_the_nearest_view(self):
        known = []
        a = dict(item((1., 1.)), dist=1.0)
        b = dict(item((1.05, 1.)), dist=.6)
        c = dict(item((1.6, 1.)), dist=.8)
        self.assertEqual(len(P.merge(known, [a])), 1)
        self.assertEqual(P.merge(known, [b]), [])
        self.assertEqual(len(known), 1)
        self.assertEqual(known[0]['seen'], 2)
        self.assertAlmostEqual(known[0]['centre'][0], 1.05)
        self.assertEqual(len(P.merge(known, [c])), 1)
        self.assertEqual([k['id'] for k in known], [1, 2])

    def test_items_in_a_bin_are_refused(self):
        arena = G.load_arena()
        b = arena['bins'][0]
        self.assertIsNotNone(P.bin_refusal(arena, arena['bins'], b['centre']))
        self.assertIsNone(P.bin_refusal(arena, arena['bins'], np.asarray(b['centre']) - [.4, 0.]))


STOP1 = 'patrol-1210-173511/r1-stop1'     # start corner, detector on: can by a wall post, PET and carton far


def detector_view(stop, k, far=P.VIEW_FAR):
    """A patrol view with the detections the run logged (mission.jsonl names / scores, viewK_detJ.png masks)."""
    import json
    from PIL import Image
    import item_detector as DT
    run = RUNS/stop.split('/')[0]
    row = [r for r in map(json.loads, open(run/'mission.jsonl')) if r.get('step') == 'scan' and r.get('view') == k][0]
    dets = []
    for j, d in enumerate(row['detector'] or []):
        item, crushed, pose = DT.parse(d['name'])
        mask = np.asarray(Image.open(RUNS/stop/f'view{k}_det{j}.png')) > 127
        dets.append(dict(d, item=item, crushed=crushed, pose=pose, mask=mask))
    z = np.load(RUNS/stop/f'view{k}.npz')
    return P.scan_view(z['depth']/1000., z['rgb'], z['K'], z['T_cam'], z['pose'], far=far, detections=dets)


class Detector(unittest.TestCase):
    def setUp(self):
        if not (RUNS/STOP1/'view3_det0.png').exists():
            self.skipTest(f'{STOP1} not on this machine')

    def test_sure_detection_in_a_merged_cluster_is_measured_from_its_mask(self):
        """The crushed can (0.94) and the wall post behind it made one 23 cm cluster: refused as too big.
        Seen with the 1.10 m ring of that run; with VIEW_FAR 0.85 the same can is a place to look again."""
        view = detector_view(STOP1, 1, far=1.10)
        self.assertEqual([(i['item'], i['detector']['name']) for i in view['items']],
                         [('can_slim', 'can_crushed_upright')])
        self.assertAlmostEqual(view['items'][0]['dist'], .87, delta=.05)
        far = detector_view(STOP1, 1)['far']
        self.assertIn('can_crushed_upright', [f['name'] for f in far])
        can = next(f for f in far if f['name'] == 'can_crushed_upright')
        self.assertLess(np.linalg.norm(can['centre'] - view['items'][0]['centre']), .06)

    def test_far_detections_are_places_to_look_again(self):
        view = detector_view(STOP1, 2)
        far = {f['name']: f for f in view['far']}
        self.assertEqual(sorted(far), ['can_crushed_upright', 'pack_upright', 'pet_lying'])
        self.assertTrue(1.05 < far['pet_lying']['dist'] < 1.30, far['pet_lying']['dist'])   # depth 1.24, floor 1.12
        # no depth on the carton at 1.3 m: placed where its mask meets the floor; the 17:28 patrol found it
        # with the wrist at (-1.08, 0.00)
        self.assertLess(np.linalg.norm(far['pack_upright']['centre'] - [-1.084, -.001]), .12)

    def test_far_targets_one_per_place_and_none_known(self):
        f = lambda xy, conf, dist: dict(centre=np.array(xy), conf=conf, dist=dist, name='pet_lying')  # noqa: E731
        far = [f((1., 0.), .7, 1.3), f((1.05, 0.), .9, 1.2), f((0., 1.), .8, 1.5), f((2., 2.), .8, 2.)]
        out = P.far_targets(far, known=[dict(centre=np.array([2., 2.05]))], looked=[])
        self.assertEqual([(tuple(o['centre']), o['conf']) for o in out], [((1.05, 0.), .9), ((0., 1.), .8)])
        self.assertEqual(len(P.far_targets(far, [], looked=[np.array([1., 0.]), np.array([0., 1.])])), 1)


class Unblock(unittest.TestCase):
    def test_start_corner_turn_is_freed_by_backing_off(self):
        """17:35 patrol: after 7 views both turns were blocked by the corner walls."""
        if not (RUNS/STOP1/'view7.npz').exists():
            self.skipTest(f'{STOP1} not on this machine')
        obs = np.concatenate([np.load(RUNS/STOP1/f'view{k}.npz')['obstacles'] for k in range(1, 8)])
        pose = np.load(RUNS/STOP1/'view7.npz')['pose']
        self.assertFalse(P.turn_clear(pose, math.radians(40), obs)[0])
        self.assertFalse(P.turn_clear(pose, math.radians(-240), obs)[0])
        self.assertEqual(P.unblock_shift(pose, math.radians(40), obs), -.08)

    def test_no_shift_against_the_map_or_into_a_box(self):
        pose = (0., 0., 0.)
        box = np.array([[x, y] for x in np.arange(.10, .30, .02) for y in np.arange(.22, .32, .02)])  # front-left
        self.assertIsNone(P.unblock_shift(pose, math.radians(40), box, map_ok=lambda d: False))
        behind = np.array([[x, y] for x in np.arange(-.40, -.30, .02) for y in np.arange(-.10, .12, .02)])
        d = P.unblock_shift(pose, math.radians(40), np.concatenate([box, behind]))
        self.assertTrue(d is None or d > 0, d)       # backing would hit the box behind
        self.assertTrue(P.turn_clear((d or 0., 0., 0.), math.radians(40), box)[0] if d else True)


if __name__ == '__main__':
    unittest.main()


class Closer(unittest.TestCase):
    """A far detection still beyond the look ring after the far look: turn to it, drive straight on to FAR_LOOK."""

    def setUp(self):
        self.m = box_map()
        self.field, self.floor = G.distance_field(self.m), self.m['free'] if 'free' in self.m else ~self.m['occ']

    def drive(self, pose, target, m=None, field=None, floor=None, **kw):
        return P.closer_drive(pose, target, m or self.m, self.field if field is None else field,
                              self.floor if floor is None else floor, **kw)

    def test_straight_on_to_the_look_distance(self):
        turn, d = self.drive((1., .5, 1.4), (1., 1.41))
        self.assertAlmostEqual(turn, math.pi/2 - 1.4, places=6)
        self.assertAlmostEqual(d, .91 - P.FAR_LOOK, places=6)

    def test_half_way_when_an_item_is_in_the_way_and_none_when_near_enough(self):
        self.assertAlmostEqual(self.drive((1., .5, 1.4), (1., 1.41), others=[(1., .95)])[1], (.91 - P.FAR_LOOK)/2, places=6)
        self.assertIsNone(self.drive((1., .5, 1.4), (1., 1.07)))          # 0.57 m: close enough already
        self.assertIsNone(self.drive((1., .5, 1.4), (1., 1.41), others=[(1., .75)]))

    def test_real_far_looks_of_2026_12_10(self):
        """mission-1210-181514: the far can stayed 0.93 m (zone1, 18:25) and 0.85 m (zone3, 18:28) off."""
        path = Path.home()/'waffle_mpx/maps/project3_arena_bins.yaml'
        if not path.exists():
            self.skipTest(f'{path} not on this machine')
        m = G.load_map(path)
        field, floor = G.distance_field(m), m['free'] if 'free' in m else ~m['occ']
        # straight on to FAR_LOOK (0.927 / 0.854 m off): 0.377 / 0.304 m (0.227 / 0.154 with FAR_LOOK 0.70)
        for pose, can, d in (((-1.187, -.26, 1.91), (-1.229, .666), .377), ((-.542, .1, 2.889), (-1.252, .574), .304)):
            turn, got = self.drive(pose, can, m, field, floor)
            self.assertAlmostEqual(got, d, delta=.005)
            self.assertLess(abs(turn), math.radians(25.))



def test_scrape_plan_faces_the_wall_for_a_lying_item_along_it():
    m = box_map()
    field, floor = G.distance_field(m), m['free']
    t = item((1., .04), axis=(1., 0.))
    t['est']['height'] = .053
    sp = P.scrape_plan(t, m, field, floor)
    assert sp is not None
    assert np.allclose(sp['normal'], (0., 1.), atol=1e-6)
    assert abs(G.wrap(sp['stand'][2] + math.pi/2)) < 1e-6                     # facing the wall
    press = np.asarray(sp['stand'][:2]) + (P.SCRAPE_R + G.JOINT1_X)*np.array([0., -1.])
    assert np.allclose(press, (1., .04 - P.SCRAPE_PAST), atol=1e-6)            # just past the centre, wall side
    assert sp['pre'][1] > sp['stand'][1] and abs(sp['top'] - .053) < 1e-9
    assert P.footprint_gap(sp['stand'], m, field, floor) >= P.SCRAPE_STAND_GAP
    assert P.scrape_plan(item((1., .04), axis=(0., 1.)), m, field, floor) is None          # across: dock head-first
    assert P.scrape_plan(item((1., .30), axis=(1., 0.)), m, field, floor) is None          # off the wall
    assert P.scrape_plan(item((1., .04), pose='upright'), m, field, floor) is None
    assert P.scrape_plan(t, m, field, floor, at_bin=lambda xy: 'bin') is None
    assert P.scrape_plan(dict(t, scraped=True), m, field, floor) is None


def test_screen_lets_a_named_item_lie_against_the_wall():
    m = box_map()
    field, floor = G.distance_field(m), m['free']
    named = dict(item((1., .02)), detector=dict(name='pack_lying'))
    plain = item((1.2, .02))
    kept, off = P.screen([named, plain], m, field, floor)
    assert [k['centre'][0] for k in kept] == [1.] and len(off) == 1 and '붙음' in off[0]['reason']
