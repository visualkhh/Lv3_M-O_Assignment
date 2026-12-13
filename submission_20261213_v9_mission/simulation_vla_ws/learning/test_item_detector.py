"""Offline checks for item_detector.py positions and detect_node.py tracks (no model needed).
python3 -m pytest -q learning/test_item_detector.py"""
import math
import unittest

import numpy as np

import detect_node as N
import item_detector as D


def project(T_cam, K, xyz):
    """Pixels (u, v) of points in the frame of T_cam (frame <- optical)."""
    cam = (np.linalg.inv(T_cam) @ np.c_[xyz, np.ones(len(xyz))].T).T[:, :3]
    return np.stack([K[0]*cam[:, 0]/cam[:, 2] + K[2], K[1]*cam[:, 1]/cam[:, 2] + K[3]], 1)


def item_mask(T_cam, K, centre, radius=.033, height=.12, shape=(300, 400)):
    """Mask of an upright cylinder standing on the floor at centre."""
    a = np.linspace(0, math.tau, 72, endpoint=False)
    pts = np.concatenate([np.c_[centre[0] + radius*np.cos(a), centre[1] + radius*np.sin(a), np.full(72, z)]
                          for z in np.linspace(0., height, 12)])
    uv = project(T_cam, K, pts)
    mask = np.zeros(shape, bool)
    import cv2
    hull = cv2.convexHull(np.round(uv).astype(np.int32))
    cv2.fillPoly(mask.view(np.uint8), [hull], 1)
    return mask


class Parse(unittest.TestCase):
    def test_names(self):
        self.assertEqual(D.parse('can_crushed_lying'), ('can_slim', True, 'lying'))
        self.assertEqual(D.parse('pet_upright'), ('pet_bottle', False, 'upright'))
        self.assertEqual(D.parse('pack_lying'), ('paper_pack', False, 'lying'))
        for c in D.CLASSES:
            item, crushed, pose = D.parse(c)
            self.assertIn(pose, ('upright', 'lying'))


class FloorPosition(unittest.TestCase):
    def test_upright_can_ahead(self):
        # A can drawn through the Pi model comes back within 2 cm, 3 cm at 0.7 m (one image row ~ 2.4 cm there).
        T = D.pi_T()
        for centre in ((.40, 0.), (.55, .12), (.70, -.15)):
            mask = item_mask(T, D.PI_K, centre)
            fp = D.floor_position(dict(mask=mask, pose='upright'), D.PI_K, T)
            self.assertLess(np.linalg.norm(fp['xy'] - centre), .02 if centre[0] < .6 else .03, (centre, fp['xy']))
            self.assertFalse(fp['cut'])

    def test_height(self):
        # upright can 12 cm reads 11-13 cm; a 6 cm tall lying thing reads 5-7 cm
        T = D.pi_T()
        for centre in ((.45, .05), (.65, -.1)):
            up = D.floor_position(dict(mask=item_mask(T, D.PI_K, centre), pose='upright'), D.PI_K, T)
            self.assertAlmostEqual(up['height'], .12, delta=.012, msg=centre)
            low = D.floor_position(dict(mask=item_mask(T, D.PI_K, centre, height=.06), pose='upright'), D.PI_K, T)
            self.assertAlmostEqual(low['height'], .06, delta=.01, msg=centre)
            self.assertFalse(low['top_cut'])

    def test_low_upright_is_lying(self):
        T = D.pi_T()
        mask = item_mask(T, D.PI_K, (.47, -.09), height=.059)
        det = dict(name='can_upright', item='can_slim', crushed=False, pose='upright', conf=.56, mask=mask,
                   others=[('pack_crushed_lying', .149)])
        fixed = D.fix_pose(det, D.floor_position(det, D.PI_K, T))
        self.assertEqual((fixed['name'], fixed['was'], fixed['conf']), ('pack_crushed_lying', 'can_upright', .56))
        self.assertEqual(fixed['pose'], 'lying')
        det = dict(det, others=[])
        self.assertEqual(D.fix_pose(det, D.floor_position(det, D.PI_K, T))['name'], 'can_lying')
        tall = dict(det, mask=item_mask(T, D.PI_K, (.47, -.09)))
        self.assertIs(D.fix_pose(tall, D.floor_position(tall, D.PI_K, T)), tall)

    def test_cut_at_the_bottom(self):
        T = D.pi_T()
        mask = item_mask(T, D.PI_K, (.25, 0.))          # nearer than the lowest image row sees
        fp = D.floor_position(dict(mask=mask, pose='upright'), D.PI_K, T)
        self.assertTrue(fp is None or fp['cut'])

    def test_above_horizon(self):
        mask = np.zeros((300, 400), bool)
        mask[20:60, 100:140] = True
        self.assertIsNone(D.floor_position(dict(mask=mask, pose='upright'), D.PI_K, D.pi_T()))


class DepthPosition(unittest.TestCase):
    def test_box_on_the_floor(self):
        # Camera 0.4 m up looking straight down at a 6 x 6 cm block 5 cm tall at (0.5, 0.1).
        K = (300., 300., 160., 120.)
        T = np.eye(4)
        T[:3, :3] = [[0, -1, 0], [-1, 0, 0], [0, 0, -1]]
        T[:3, 3] = (.5, .1, .4)
        depth = np.full((240, 320), .4, np.float32)
        u0, v0 = 160, 120
        depth[v0 - 22:v0 + 23, u0 - 22:u0 + 23] = .35
        mask = np.zeros((240, 320), bool)
        mask[v0 - 24:v0 + 25, u0 - 24:u0 + 25] = True
        p = D.depth_position(dict(mask=mask), depth, K, T)
        self.assertLess(np.linalg.norm(p['xy'] - (.5, .1)), .005)
        self.assertAlmostEqual(p['top'], .05, delta=.005)


class Match(unittest.TestCase):
    def test_cover(self):
        a = np.zeros((40, 60), bool)
        a[10:20, 10:20] = True
        b = np.zeros((40, 60), bool)
        b[10:30, 30:50] = True
        found = [dict(mask=a, conf=.9), dict(mask=b, conf=.8)]
        uv = np.array([[u, v] for u in range(32, 48, 2) for v in range(12, 28, 2)])
        self.assertIs(D.match(found, uv, (40, 60)), found[1])
        self.assertIsNone(D.match(found, np.array([[2, 2], [4, 4]]), (40, 60)))
        # a mask on a grid twice as fine
        big = np.kron(b, np.ones((2, 2), bool))
        self.assertIs(D.match([dict(mask=big, conf=.9)], uv, (40, 60))['conf'], .9)


class Dedupe(unittest.TestCase):
    def test_one_per_object(self):
        a = np.zeros((40, 60), bool)
        a[10:30, 10:30] = True
        b = a.copy()
        b[10:30, 30:32] = True                       # the same can, a slightly wider mask
        c = np.zeros((40, 60), bool)
        c[5:15, 40:55] = True
        d = lambda m, name, conf: dict(mask=m, name=name, conf=conf, others=[])   # noqa: E731
        kept = D.dedupe([d(a, 'can_lying', .7), d(b, 'can_crushed_lying', .9), d(c, 'pet_lying', .5)])
        self.assertEqual([k['name'] for k in kept], ['can_crushed_lying', 'pet_lying'])
        self.assertEqual(kept[0]['others'], [('can_lying', .7)])


class Tracks(unittest.TestCase):
    def test_merge_and_confirm(self):
        t = N.Tracks(merge=.15, hits=3)
        s = lambda x, y, name='can_lying', r=.5: dict(xy=(x, y), name=name, conf=.9, range=r)   # noqa: E731
        t.add([s(1., 1.), s(2., 0.)], 0.)
        t.add([s(1.05, 1.), s(2.3, 0.)], 1.)
        t.add([s(1.02, 1.02, 'can_crushed_lying', .4)], 2.)
        rows = {r['id']: r for r in t.rows()}
        self.assertEqual(len(rows), 3)
        self.assertTrue(rows[1]['confirmed'])
        self.assertEqual(rows[1]['name'], 'can_lying')         # 2 votes of 0.9 over 1
        self.assertLess(abs(rows[1]['xy'][0] - 1.02), .02)
        self.assertFalse(rows[2]['confirmed'])

    def test_other_item_close_by_stays_apart(self):
        # a pet bottle and a paper pack 12 cm apart, and two cans 8 cm apart in the same frame
        t = N.Tracks(merge=.15, hits=3)
        for k in range(3):
            t.add([dict(xy=(.50, .21), name='pet_upright', conf=.94, range=.39),
                   dict(xy=(.55, .32), name='pack_upright', conf=.93, range=.49),
                   dict(xy=(.70, .00), name='can_upright', conf=.9, range=.6),
                   dict(xy=(.70, .08), name='can_crushed_upright', conf=.6, range=.6)], float(k))
        names = sorted(r['name'] for r in t.rows() if r['confirmed'])
        self.assertEqual(names, ['can_crushed_upright', 'can_upright', 'pack_upright', 'pet_upright'])

    def test_drop_when_gone_from_view(self):
        t = N.Tracks(merge=.15, hits=3, misses=3)
        s = dict(xy=(.6, 0.), name='can_upright', conf=.9, range=.55)
        news = [t.add([s], float(k))[0] for k in range(3)]
        self.assertEqual([len(n) for n in news], [0, 0, 1])
        for k in range(2):
            self.assertEqual(t.add([], 3. + k, lambda xy: False), ([], []))    # turned away: kept
        self.assertEqual(len(t.rows()), 1)
        out = [t.add([], 5. + k, lambda xy: True)[1] for k in range(3)]
        self.assertEqual([len(o) for o in out], [0, 0, 1])
        self.assertEqual(t.rows(), [])
        t.add([dict(s, xy=(.9, .3))], 9.)
        self.assertEqual(t.rows()[0]['id'], 2)                              # elsewhere: a new number
        t.add([dict(s, xy=(.62, .01))], 10.)
        self.assertEqual(t.rows()[1]['id'], 1)                              # back where #1 was: #1 again
        self.assertTrue(t.rows()[1]['revived'])
        self.assertEqual([t.add([], 11. + k, lambda xy: xy[0] < .7)[1] for k in range(3)], [[], [], []])   # quietly
        t.add([dict(s, xy=(.6, 0.))], 15.)
        self.assertEqual(sorted(r['id'] for r in t.rows()), [1, 2])        # still #1 after a quiet drop

    def test_numbers_kept_after_both_were_hidden(self):
        # test 3: an upright can (#1) and a lying can (#2) 13 cm apart, hidden by a foot; the lying one shows first
        t = N.Tracks(merge=.12, hits=3, misses=3)
        up = dict(xy=(.615, .117), name='can_upright', conf=.8, range=.55)
        lie = dict(xy=(.578, .248), name='can_lying', conf=.9, range=.55)
        for k in range(3):
            t.add([up, lie], float(k))
        for k in range(3):
            t.add([], 3. + k, lambda xy: True)
        t.add([dict(up, name='can_crushed_upright')], 7.)
        t.add([dict(lie, name='can_crushed_lying')], 7.2)
        for k in range(3):
            t.add([lie, up], 7.4 + k*.2)
        ids = {r['pose']: r['id'] for r in t.rows()}
        self.assertEqual(ids, {'upright': 1, 'lying': 2})

    def test_unsure_item_stays_one_track(self):
        # an end-on lying pack: height-fixed sightings guessing pack or can at the same spot, next to a real lying can
        t = N.Tracks(merge=.12, hits=3)
        can = dict(xy=(.578, .248), name='can_lying', conf=.9, range=.48)
        for k, guess in enumerate(['pack_crushed_lying', 'can_lying', 'pack_crushed_lying', 'can_lying', 'pack_lying']):
            t.add([can, dict(xy=(.615, .117), name=guess, conf=.55, range=.51, unsure=True)], float(k))
        rows = sorted(t.rows(), key=lambda r: r['id'])
        self.assertEqual(len(rows), 2)
        self.assertEqual((rows[0]['name'], rows[0]['item_sure']), ('can_lying', True))
        self.assertEqual((rows[1]['item'], rows[1]['pose'], rows[1]['item_sure']), ('paper_pack', 'lying', False))

    def test_unconfirmed_flicker_is_silent(self):
        t = N.Tracks(merge=.15, hits=3, misses=2)
        for k in range(10):
            seen = [dict(xy=(.63, .16), name='pack_upright', conf=.5, range=.5)] if k % 4 == 0 else []
            confirmed, dropped = t.add(seen, float(k), lambda xy: True)
            self.assertEqual((confirmed, dropped), ([], []))

    def test_in_view(self):
        T, K = D.pi_T(), D.PI_K
        pose = ('odom', 1., 2., math.pi/2)                                  # facing +y
        self.assertTrue(N.in_view((1., 2.6), pose, K, (400, 300), T, .85))
        self.assertFalse(N.in_view((1., 3.2), pose, K, (400, 300), T, .85))   # farther than trusted
        self.assertFalse(N.in_view((1.6, 2.), pose, K, (400, 300), T, .85))   # beside the robot
        self.assertFalse(N.in_view((1., 2.2), pose, K, (400, 300), T, .85))   # below the image


if __name__ == '__main__':
    unittest.main()
