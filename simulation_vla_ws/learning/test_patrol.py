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
            self.assertTrue(all('잘림' in ig['reason'] for ig in view['ignored']), rel)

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


if __name__ == '__main__':
    unittest.main()
