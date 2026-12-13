"""Offline checks for precise_dock.py / real_arm.py: synthetic depth frames, no ROS, nothing moves.

  python3 -m pytest -q learning/test_precise_dock.py
"""
import io
import math
import unittest

import numpy as np
from PIL import Image

import precise_dock as D
import real_arm as R
from instructions_v9 import Target

F = R.F
K = (607.94, 607.75, 327.5, 241.7)          # real aligned-depth intrinsics (2026-12-04)
CHAIN = R.UrdfChain('camera_link')


def render(cam_T, cylinder, shape=(480, 640)):
    """Depth (m along the optical axis) of the floor z=0 and one closed cylinder (base, axis, radius, length)."""
    fx, fy, cx, cy = K
    v, u = np.mgrid[0:shape[0], 0:shape[1]] + .5
    rays = np.stack([(u - cx)/fx, (v - cy)/fy, np.ones_like(u)], -1)          # optical frame, z = 1
    w = rays @ cam_T[:3, :3].T
    o = cam_T[:3, 3]
    t = np.where(w[..., 2] < -1e-9, -o[2]/np.minimum(w[..., 2], -1e-9), np.inf)  # floor
    base, axis, radius, length = cylinder
    a = np.asarray(axis, float) / np.linalg.norm(axis)
    oc = o - base
    wp = w - (w @ a)[..., None]*a
    op = oc - (oc @ a)*a
    A, B, C = (wp*wp).sum(-1), 2*(wp*op).sum(-1), op @ op - radius*radius
    disc = B*B - 4*A*C
    ok = (disc >= 0) & (A > 1e-12)
    ts = np.where(ok, (-B - np.sqrt(np.maximum(disc, 0))) / (2*np.maximum(A, 1e-12)), np.inf)
    along = (oc @ a) + ts*(w @ a)
    ts = np.where((ts > 0) & (along >= 0) & (along <= length), ts, np.inf)
    for cap in (0., length):                                                   # end caps
        denom = w @ a
        tc = np.where(np.abs(denom) > 1e-9, (cap - oc @ a)/np.where(np.abs(denom) > 1e-9, denom, 1.), np.inf)
        p = o + tc[..., None]*w - (base + cap*a)
        inside = (np.linalg.norm(p - (p @ a)[..., None]*a, axis=-1) <= radius) & (tc > 0)
        ts = np.minimum(ts, np.where(inside, tc, np.inf))
    t = np.minimum(t, ts)
    depth = t.astype(np.float32)          # rays have optical z = 1, so t is the depth
    depth[~np.isfinite(depth) | (depth > 3)] = np.nan
    return depth


class PreciseDockTests(unittest.TestCase):
    def scene(self, item_xy, lying_yaw=None, base_pose=(0., 0., 0.), q_err=None, d2=0.):
        """Depth at the observation pose. q_err: unmodelled joint error of the real arm (rad, 4)."""
        q_sim = np.array(F.OBSERVE, float)
        q_true = q_sim + (np.zeros(4) if q_err is None else np.asarray(q_err))
        q_real = R.to_real(q_sim, d2)           # what the encoders read
        true_T = D.camera_to_odom(q_true, base_pose, R.CAMERA_LINK_TO_OPTICAL, CHAIN)
        if lying_yaw is None:                   # upright slim can: r 33 mm, 120 mm tall
            cyl = (np.array([*item_xy, 0.]), [0, 0, 1], .033, .12)
        else:                                   # lying PET body: r 27 mm, 200 mm long, bottom end at item_xy
            a = np.array([math.cos(lying_yaw), math.sin(lying_yaw), 0.])
            cyl = (np.array([*item_xy, .027]), a, .027, .20)
        depth = render(true_T, cyl)
        model_T = D.camera_to_odom(R.to_sim(q_real, d2), base_pose, R.CAMERA_LINK_TO_OPTICAL, CHAIN)
        return depth, model_T

    def targeted_scene(self, target, objects, previous=None):
        pose = (0., 0., 0.)
        T = D.camera_to_odom(F.OBSERVE, pose, R.CAMERA_LINK_TO_OPTICAL, CHAIN)
        depth = render(T, (np.array([3., 3., 0.]), [0, 0, 1], .025, .13))
        rgb = np.full((*depth.shape, 3), 130, np.uint8)
        for cylinder, colour in objects:
            layer = render(T, cylinder)
            rgb[np.isfinite(layer) & (~np.isfinite(depth) | (layer < depth))] = colour
            depth = np.fmin(depth, layer)
        return D.observe([depth], K, T, 'auto', pose, [.36, 0.], .15, rgb, target=target, previous=previous)

    def test_targeted_docking_selects_the_requested_non_nearest_item(self):
        bottle = ((np.array([.36, -.04, 0.]), [0, 0, 1], .025, .17), (80, 120, 190))
        can = ((np.array([.42, .09, .026]), [1, 0, 0], .026, .133), (200, 20, 20))
        carton = ((np.array([.48, -.17, 0.]), [0, 0, 1], .020, .118), (240, 200, 30))
        result = self.targeted_scene(Target('can_slim', 'lying', 'red'), [bottle, can, carton])
        self.assertNotIn('error', result)
        self.assertEqual({c['identity']['item'] for c in result['scene'] if c['identity']},
                         {'can_slim', 'pet_bottle', 'paper_pack'})
        self.assertEqual(result['item'], 'can_slim')
        self.assertEqual(result['est']['pose'], 'lying')
        self.assertGreater(result['grip_xy'][1], .07)

    def test_targeted_docking_refuses_duplicates_and_lost_target(self):
        red = (200, 20, 20)
        standing = ((np.array([.36, .01, 0.]), [0, 0, 1], .026, .133), red)
        lying = ((np.array([.39, .12, .026]), [1, 0, 0], .026, .133), red)
        self.assertIn('여러 개', self.targeted_scene(Target('can_slim'), [standing, lying])['error'])
        target = Target('can_slim', 'lying')
        first = self.targeted_scene(target, [standing, lying])
        self.assertNotIn('error', first)
        self.assertIn('error', self.targeted_scene(target, [standing], previous=first))

    def test_targeted_docking_does_not_switch_to_known_neighbour(self):
        target = Target('can_slim', 'upright', 'red')
        cylinder = (np.array([.42, .00, 0.]), [0, 0, 1], .022, .133)
        neighbour = (np.array([.42, .071, 0.]), [0, 0, 1], .022, .133)
        red = (200, 20, 20)
        first = self.targeted_scene(target, [(cylinder, red), (neighbour, (95, 95, 95))])
        self.assertNotIn('error', first)
        # The neighbour now looks red and is inside the tracking radius. Its established position rules it out.
        second = self.targeted_scene(target, [(neighbour, red)], previous=first)
        self.assertIn('옆 물품', second['error'])

    def test_tracking_keeps_the_pose_depth_and_the_first_look_agree_on(self):
        # Combo 2026-12-10 16:33: the lying carton read 'pack_upright' at the verify look, depth still said lying.
        def cand(yolo_pose, depth_pose, x=.40):
            ident = dict(item='paper_pack', pose=yolo_pose, p=.89, scores={}, size={}, colour={}, fractions={},
                         sure=yolo_pose == depth_pose, partial=False, instruction='', yolo=f'pack_{yolo_pose}',
                         depth_pose=depth_pose)
            return dict(est=dict(pose=depth_pose), identity=ident, centre=np.array([x, 0.]))
        old = cand('lying', 'lying')
        previous = dict(selected=old, scene=[old])
        target = Target('paper_pack', 'lying', None)
        selected, error = D.select_target([cand('upright', 'lying', .41)], target, previous)
        self.assertIsNone(error)
        self.assertEqual(selected['identity']['pose'], 'lying')
        # Depth disagrees with the first look too: still refused.
        self.assertIsNotNone(D.select_target([cand('upright', 'upright', .41)], target, previous)[1])

    def test_targeted_docking_rejects_an_object_in_the_approach(self):
        target = Target('can_slim', 'upright', 'red')
        can = ((np.array([.47, .02, 0.]), [0, 0, 1], .026, .133), (200, 20, 20))
        clear = self.targeted_scene(target, [can])
        dock = clear['docks'][0][:3]
        pose = (0., 0., 0.)
        D.check_target_route(clear, pose, (D.back_off(dock, D.VERIFY_BACK), dock))
        # The 5 cm tall object is visible beside the route and too far from the jaws, but in the chassis sweep.
        obstacle = ((np.array([.29, .15, 0.]), [0, 0, 1], .026, .052), (95, 95, 95))
        blocked = self.targeted_scene(target, [can, obstacle])
        self.assertNotIn('error', blocked)
        with self.assertRaisesRegex(RuntimeError, '차체 이동 경로'):
            D.check_target_route(blocked, pose, (D.back_off(dock, D.VERIFY_BACK), dock))
        near_jaws = ((np.array([.38, .059, 0.]), [0, 0, 1], .020, .11), (240, 200, 30))
        blocked = self.targeted_scene(target, [can, near_jaws])
        self.assertNotIn('error', blocked)
        with self.assertRaisesRegex(RuntimeError, '그리퍼의 접근 구간'):
            D.check_target_route(blocked, pose, (D.back_off(dock, D.VERIFY_BACK), dock))

    def test_base_path_allows_clear_front_corner_but_checks_protruding_wheel(self):
        dock = (.20, 0., 0.)
        path = D.base_path((0., 0., 0.), (dock,))
        bottle_edge = np.array([[.310, .108]])
        circle_centre = np.array([dock[0] + D.BASE_CENTER, 0.])
        self.assertLess(np.linalg.norm(bottle_edge[0] - circle_centre), D.BASE_RADIUS + D.BASE_CLEARANCE)
        self.assertGreater(D.base_path_clearance(bottle_edge, path), D.BASE_CLEARANCE)

        beside_wheel = np.array([[.10, .165]])
        self.assertLess(D.base_path_clearance(beside_wheel, path), D.BASE_CLEARANCE)

    def test_urdf_chain_matches_floor_grasp(self):
        ee = R.UrdfChain('end_effector_link')
        for q in ([0, .2, .1, .3], [0, -.5, .2, .1], list(F.OBSERVE)):
            T = ee.fk(dict(zip(D.JOINTS, q)))
            (x, z), _ = F.fk(q)
            self.assertAlmostEqual(math.hypot(T[0, 3] - F.JOINT1_X, T[1, 3]), x, places=6)
            self.assertAlmostEqual(T[2, 3], z + F.SHOULDER_Z, places=6)

    def test_upright_item_docks_straight_ahead(self):
        pose = (0., 0., 0.)
        item = np.array([.36, .03])
        depth, T = self.scene(item, base_pose=pose)
        result = D.observe([depth], K, T, 'can_slim', pose, [.36, 0.], .30)
        self.assertNotIn('error', result)
        self.assertEqual(result['est']['pose'], 'upright')
        # The top cap centre is the item's floor origin for an upright item.
        self.assertLess(np.linalg.norm(result['est']['origin'] - item), .012)
        x, y, h, plan = result['docks'][0]
        # From the dock pose the grasp point is straight ahead at the planned radius.
        f, l, _ = D.relative((*item, 0.), (x, y, h))
        self.assertAlmostEqual(f, plan['grip'][0] + F.JOINT1_X, delta=.012)
        self.assertAlmostEqual(l, 0., delta=.012)

    def test_lying_item_is_approached_along_its_axis(self):
        pose = (1., -.5, .3)
        u = np.array([math.cos(.3), math.sin(.3)])
        item_bottom = np.array(pose[:2]) + .30*u + np.array([-u[1], u[0]])*.02
        yaw = .3 + .5
        depth, T = self.scene(item_bottom, lying_yaw=yaw, base_pose=pose)
        result = D.observe([depth], K, T, 'pet_bottle', pose, np.array(pose[:2]) + .36*u, .30)
        self.assertNotIn('error', result)
        est = result['est']
        self.assertEqual(est['pose'], 'lying')
        axis_err = abs(D.wrap(est['yaw'] - yaw))
        self.assertLess(min(axis_err, math.pi - axis_err), math.radians(5))
        x, y, h, _ = result['docks'][0]
        heading_err = abs(D.wrap(h - yaw))
        self.assertLess(min(heading_err, math.pi - heading_err), math.radians(6))

    def test_joint2_calibration_and_unmodelled_tilt(self):
        """Encoders read the real arm (sim - d2); a further 2 deg wrist error is levelled by the floor."""
        pose = (0., 0., 0.)
        item = np.array([.37, -.02])
        depth, T = self.scene(item, base_pose=pose, d2=.09, q_err=[0., 0., 0., math.radians(2)])
        result = D.observe([depth], K, T, 'can_slim', pose, [.36, 0.], .30)
        self.assertNotIn('error', result)
        self.assertGreater(result['level']['tilt_deg'], 1.)
        self.assertLess(np.linalg.norm(result['est']['origin'] - item), .02)

    def test_nothing_there(self):
        pose = (0., 0., 0.)
        depth, T = self.scene(np.array([2.5, 2.5]), base_pose=pose)
        self.assertIn('error', D.observe([depth], K, T, 'can_slim', pose, [.36, 0.], .30))

    def test_png_depth_decoding(self):
        mm = np.full((4, 5), 1234, np.uint16); mm[0, 0] = 0
        buf = io.BytesIO(); Image.fromarray(mm).save(buf, format='PNG')
        d = D.decode_depth(b'\x00' * 12 + buf.getvalue())     # compressed_image_transport may prefix a header
        self.assertTrue(np.isnan(d[0, 0]))
        self.assertAlmostEqual(float(d[1, 1]), 1.234, places=6)
        with self.assertRaises(ValueError):
            D.decode_depth(b'\xff\xd8 jpeg')

    def unicycle(self, target, pose, slip=1.):
        ctl = D.Drive(target, np.array(pose, float))
        p = np.array(pose, float)
        for _ in range(4000):
            v, w, done = ctl.command(p)
            if done:
                return p
            dt = .05
            p[0] += slip*v*math.cos(p[2])*dt; p[1] += slip*v*math.sin(p[2])*dt; p[2] = D.wrap(p[2] + w*dt)
            self.assertLessEqual(abs(v), .05 + 1e-9)
        self.fail('drive did not finish')

    def test_drive_reaches_targets_forward_reverse_and_turn_only(self):
        for target, start in [((.15, .03, .1), (0., 0., 0.)),          # ordinary approach
                              ((-.06, .01, 0.), (0., 0., 0.)),         # too close: back up, do not turn round
                              ((0., 0., .4), (0., 0., 0.))]:           # heading only
            p = self.unicycle(target, start)
            f, l, t = D.relative(target, p)
            self.assertLess(math.hypot(f, l), .008, (target, p))
            self.assertLess(abs(t), .02)
        ctl = D.Drive((-.06, .01, 0.), np.zeros(3))
        self.assertTrue(ctl.reverse)

    def test_short_sideways_error_is_not_turned_for(self):
        """1.6 cm forward / 1.4 cm left (the real correction of 2026-12-04): drive straight only, no spin."""
        ctl = D.Drive((.016, .014, 0.), np.zeros(3))
        p = np.zeros(3)
        for _ in range(400):
            v, w, done = ctl.command(p)
            if done:
                break
            self.assertEqual(w, 0.)
            p[0] += v*.05
        self.assertAlmostEqual(p[0], .016, delta=.005)

    def test_rough_side_drives_along_the_heading_without_a_side_spin(self):
        """User 2026-12-13: 4 cm left of the path, 2 cm ahead. Exact mode turns ~60 deg toward it and back;
        rough mode keeps the heading, drives the 2 cm and leaves the 4 cm."""
        target = (.02, .04, 0.)
        exact = D.Drive(target, np.zeros(3))
        self.assertEqual(exact.phase, 'turn')
        self.assertIsNone(exact.side_left)
        ctl = D.Drive(target, np.zeros(3), rough_side=.05)
        self.assertAlmostEqual(ctl.side_left, .04)
        p = np.zeros(3)
        for _ in range(400):
            v, w, done = ctl.command(p)
            if done:
                break
            self.assertEqual(w, 0.)
            p[0] += v*.05
        self.assertAlmostEqual(p[0], .02, delta=.005)
        self.assertEqual(p[1], 0.)

    def test_rough_side_turns_to_the_target_heading_then_drives_straight(self):
        target = (.15, .03, .3)                 # docking heading 17 deg left, 3 cm across it
        p = self.unicycle_rough(target, (0., 0., 0.))
        f, l, t = D.relative(target, p)
        self.assertLess(abs(f), .008)
        self.assertLess(abs(t), .02)

    def test_rough_side_keeps_exact_drive_beyond_the_limit(self):
        ctl = D.Drive((.02, .08, 0.), np.zeros(3), rough_side=.05)
        self.assertIsNone(ctl.side_left)
        self.assertEqual(ctl.phase, 'turn')

    def test_rough_side_leaves_ordinary_approaches_alone(self):
        ctl = D.Drive((.15, .03, .1), np.zeros(3), rough_side=.05)    # steered while moving already
        self.assertIsNone(ctl.side_left)

    def unicycle_rough(self, target, pose):
        ctl = D.Drive(target, np.array(pose, float), rough_side=.05)
        p = np.array(pose, float)
        for _ in range(4000):
            v, w, done = ctl.command(p)
            if done:
                return p
            p[0] += v*math.cos(p[2])*.05; p[1] += v*math.sin(p[2])*.05; p[2] = D.wrap(p[2] + w*.05)
        self.fail('drive did not finish')

    def test_small_heading_change_is_steered_not_spun(self):
        ctl = D.Drive((.11, .015, 0.), np.zeros(3))
        self.assertEqual(ctl.phase, 'move')
        p = self.unicycle((.11, .015, 0.), (0., 0., 0.))
        f, l, t = D.relative((.11, .015, 0.), p)
        self.assertLess(abs(f), .008); self.assertLess(abs(l), .008)

    def test_upright_round_item_is_faced_from_where_the_base_stands(self):
        pose = (0., 0., .25)                     # base turned 14 deg in odometry, item ahead
        u = np.array([math.cos(.25), math.sin(.25)])
        item = .43*u + np.array([-u[1], u[0]])*-.03
        depth, T = self.scene(item, base_pose=pose)
        result = D.observe([depth], K, T, 'can_slim', pose, .43*u, .30)
        x, y, h, _ = result['docks'][0]
        self.assertAlmostEqual(h, math.atan2(*(result['grip_xy'][::-1])), delta=1e-6)
        self.assertAlmostEqual(h, math.atan2(item[1], item[0]), delta=.03)
        self.assertAlmostEqual(math.atan2(y, x), h, delta=.02)   # dock on the line base -> item: one straight drive

    def test_upright_carton_may_be_gripped_across_either_face(self):
        """Real 48 x 25 mm juice carton: the 71.5 mm jaw also spans the long side, so the face needing least
        turn wins instead of a 90 deg detour (dock-20261204-203304)."""
        est = dict(pose='upright', height=.123, length=.048, width=.025, origin=np.array([.52, .09]),
                   axis=np.array([math.cos(1.81), math.sin(1.81)]), yaw=1.81)
        docks = D.dock_candidates('paper_pack', est, .25)
        self.assertLess(abs(D.wrap(docks[0][2] - .24)), .02)

    def test_flat_sheet_nearer_the_search_point_is_skipped(self):
        """A 10 mm flat disc right at the expected point and the can 6 cm beyond: the can is chosen."""
        pose = (0., 0., 0.)
        q = np.array(F.OBSERVE, float)
        T = D.camera_to_odom(q, pose, R.CAMERA_LINK_TO_OPTICAL, CHAIN)
        sheet = render(T, (np.array([.36, -.02, 0.]), [0, 0, 1], .05, .010))
        can = render(T, (np.array([.42, .03, 0.]), [0, 0, 1], .033, .12))
        result = D.observe([np.fmin(sheet, can)], K, T, 'can_slim', pose, [.36, 0.], .15)
        self.assertNotIn('error', result)
        self.assertLess(np.linalg.norm(result['est']['origin'] - [.42, .03]), .012)

    def test_handover_short_follows_the_named_pose(self):
        self.assertEqual(D.handover_short('lying', .20, .05), .05)
        self.assertEqual(D.handover_short('upright', .20, .05), .20)
        self.assertEqual(D.handover_short('lying', .20), .20)        # no lying distance: one for all (v9, v11)
        self.assertEqual(D.handover_short('upright', 0., .05), 0.)

    def test_back_off_keeps_heading(self):
        x, y, h = D.back_off((1., 2., math.pi/2), .1)
        self.assertAlmostEqual(x, 1.); self.assertAlmostEqual(y, 1.9); self.assertAlmostEqual(h, math.pi/2)


if __name__ == '__main__':
    unittest.main()


def test_closer_look_pose_drives_up_to_one_far_unsure_candidate():
    import types
    import math
    import numpy as np
    import precise_dock as PD
    target = types.SimpleNamespace(item='paper_pack')
    pose = (0., 0., 0.)
    far = dict(identity=dict(item='paper_pack', sure=False), centre=np.array([PD.FRONT_X + .53, .12]))
    goal = PD.closer_look_pose([far], target, pose)
    assert goal is not None
    f, l, _ = PD.relative((*far['centre'], 0.), goal)
    assert abs(f - (PD.FRONT_X + PD.CLOSER_LOOK)) < 1e-6 and abs(l) < 1e-6
    near = dict(far, centre=np.array([PD.FRONT_X + .38, 0.]))
    assert PD.closer_look_pose([near], target, pose) is None                  # already close: no drive
    sure = dict(far, identity=dict(item='paper_pack', sure=True))
    assert PD.closer_look_pose([sure], target, pose) is None
    assert PD.closer_look_pose([far, dict(far)], target, pose) is None        # two unsure: no guess
    side = dict(far, centre=np.array([.3, .5]))
    assert PD.closer_look_pose([side], target, pose) is None                  # far off the heading
    other = dict(far, identity=dict(item='can_slim', sure=False))
    assert PD.closer_look_pose([other], target, pose) is None


def test_lenient_picks_hand_the_one_item_of_its_kind_on():
    """User 2026-12-13: an unsure look (YOLO and depth shape disagree) still goes on to the VLA when only one item of
    the kind is in view, and the re-look keeps the one at the same spot."""
    import types
    import numpy as np
    import precise_dock as PD
    target = types.SimpleNamespace(item='paper_pack')
    pack = dict(identity=dict(item='paper_pack', sure=False, pose='lying'), centre=np.array([.45, 0.]))
    can = dict(identity=dict(item='can_slim', sure=True, pose='lying'), centre=np.array([.45, .2]))
    assert PD.unsure_pick([pack, can], target) is pack
    assert PD.unsure_pick([pack, dict(pack, centre=np.array([.5, -.2])), can], target) is None   # two: no guess
    assert PD.unsure_pick([can], target) is None
    previous = dict(selected=dict(centre=np.array([.45, 0.])))
    moved = dict(pack, centre=np.array([.45 + PD.TRACK_RADIUS*.5, 0.]))
    assert PD.tracked_pick([moved, can], previous, target) is moved
    gone = dict(pack, centre=np.array([.45 + PD.TRACK_RADIUS*1.5, 0.]))
    assert PD.tracked_pick([gone, can], previous, target) is None
