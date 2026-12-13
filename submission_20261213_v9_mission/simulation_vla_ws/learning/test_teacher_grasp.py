"""Offline checks for teacher_grasp.py (no ROS, nothing moves).

  python3 -m pytest -q learning/test_teacher_grasp.py
"""
import json
import math
import tempfile
import unittest
from pathlib import Path

import numpy as np

import real_arm as R
import teacher_grasp as G

F = R.F
EE = R.UrdfChain('end_effector_link')
ITEMS = [('can_slim', dict(pose='upright', height=.12, length=.066, width=.066)),
         ('paper_pack', dict(pose='upright', height=.123, length=.048, width=.025)),
         ('pet_bottle', dict(pose='lying', height=.055, length=.21, width=.055)),
         ('paper_pack', dict(pose='lying', height=.05, length=.118, width=.037, roll=90.))]


def docked_pose(plan, grip_xy, heading):
    u = np.array([math.cos(heading), math.sin(heading)])
    xy = np.asarray(grip_xy) - (plan['grip'][0] + F.JOINT1_X)*u
    return np.array([*xy, heading])


def tip_world(q, pose):
    T = R.planar(*pose) @ EE.fk(dict(zip(G.JOINTS, q)))
    return T[:3, 3]


class TeacherGraspTests(unittest.TestCase):
    def test_upright_can_descent_limits_extra_lateral_offset_near_cap(self):
        plan = F.plan('can_slim', 'upright')
        r, z, pitch = plan['pre']
        q = F.ik(r, z - F.SHOULDER_Z, pitch)
        for offset in (-.08, .08):
            applied = F.limit_can_descent_offset(q, offset, .133, plan['width'])
            self.assertAlmostEqual(r*math.sin(applied), math.copysign(.0075, offset), places=6)
        self.assertAlmostEqual(F.limit_can_descent_offset(q, .005, .133, plan['width']), .005)

    def test_upright_can_descent_keeps_exploration_above_and_tapers_towards_cap(self):
        r, z, pitch = F.plan('can_slim', 'upright')['home']
        q_above = F.ik(r, z - F.SHOULDER_Z, pitch)
        q_mid = F.ik(r, .180 - F.SHOULDER_Z, pitch)
        q_below = F.ik(r, .150 - F.SHOULDER_Z, pitch)
        offsets = [F.limit_can_descent_offset(q, .07, .133, .0525) for q in (q_above, q_mid, q_below)]
        self.assertAlmostEqual(offsets[0], .07)
        self.assertGreater(offsets[0], offsets[1])
        self.assertGreater(offsets[1], offsets[2])

    def test_exact_dock_reproduces_the_sim_plan(self):
        for item, est in ITEMS:
            plan = G.item_plan(item, est)
            grip_xy = np.array([.8, -.3])
            pose = docked_pose(plan, grip_xy, .7)
            targets, info = G.grasp_targets(plan, grip_xy, pose)
            self.assertAlmostEqual(info['joint1'], 0., places=6)
            self.assertAlmostEqual(info['reach'], plan['grip'][0], places=6)
            self.assertEqual([t[0] for t in targets], [s[0] for s in F.stages(plan)])
            for (name, q, _, _), (_, (r, z, pitch), _, _) in zip(targets, F.stages(plan)):
                np.testing.assert_allclose(q, F.ik(r, z - F.SHOULDER_Z, pitch), atol=1e-9)
            self.assertEqual(G.check(targets, info, plan), [], item)

    def test_docking_error_is_taken_up_by_joint1_and_reach(self):
        plan = G.item_plan('paper_pack', ITEMS[1][1])
        grip_xy = np.array([.5, .1])
        pose = docked_pose(plan, grip_xy, 0.) + [-.015, -.02, math.radians(3)]   # 15 mm short, 20 mm right, 3 deg
        targets, info = G.grasp_targets(plan, grip_xy, pose)
        approach = dict((t[0], t[1]) for t in targets)['approach']
        tip = tip_world(approach, pose)
        np.testing.assert_allclose(tip[:2], grip_xy, atol=1e-6)        # fingertip on the grasp point
        self.assertAlmostEqual(tip[2], plan['grip'][1], places=6)
        self.assertGreater(info['joint1'], 0.)                          # item is to the left now
        self.assertEqual(G.check(targets, info, plan), [])

    def test_pre_waypoint_stays_on_the_radial_line(self):
        plan = G.item_plan('pet_bottle', ITEMS[2][1])
        grip_xy = np.array([.19, .02])
        pose = np.array([0., 0., 0.])
        targets, info = G.grasp_targets(plan, grip_xy, pose)
        for name, q, _, _ in targets:
            tip = tip_world(q, pose)
            bearing = math.atan2(tip[1], tip[0] - F.JOINT1_X)
            self.assertAlmostEqual(bearing, info['joint1'], places=6, msg=name)

    def test_nose_down_base_lowers_nothing(self):
        """With the base pitched nose-down the fingertip still reaches the floor-frame grasp height."""
        plan = G.item_plan('can_slim', ITEMS[0][1])
        grip_xy = np.array([.22, 0.])
        tilt = math.radians(2)
        targets, _ = G.grasp_targets(plan, grip_xy, (0., 0., 0.), tilt)
        q = dict((t[0], t[1]) for t in targets)['approach']
        T = EE.fk(dict(zip(G.JOINTS, q)))
        Ry = np.array([[math.cos(tilt), 0, math.sin(tilt)], [0, 1, 0], [-math.sin(tilt), 0, math.cos(tilt)]])
        tip = Ry @ T[:3, 3]                                            # base frame -> floor frame
        self.assertAlmostEqual(tip[0], .22, delta=.001)
        self.assertAlmostEqual(tip[2], plan['grip'][1], delta=.001)

    def test_far_misses_are_refused(self):
        plan = G.item_plan('can_slim', ITEMS[0][1])

        def refused(grip_xy, word):
            try:
                targets, info = G.grasp_targets(plan, grip_xy, (0., 0., 0.))
            except ValueError:
                return True                       # outside the joint limits: also refused
            return any(word in p for p in G.check(targets, info, plan))
        self.assertTrue(refused([.215, .10], 'joint1'))
        self.assertTrue(refused([.17, 0.], 'planned'))
        self.assertTrue(refused([.27, 0.], 'planned'))

    def test_latest_dock_reads_the_docked_record(self):
        with tempfile.TemporaryDirectory() as d:
            f = Path(d)/'dock.jsonl'
            f.write_text(json.dumps(dict(tag='look0', item='can_slim')) + '\n')
            with self.assertRaises(ValueError):
                G.latest_dock(d)
            with f.open('a') as out:
                out.write(json.dumps(dict(tag='docked', item='paper_pack', pose=[0, 0, 0], grip_xy=[.2, 0],
                                          est=ITEMS[1][1])) + '\n')
            record, path = G.latest_dock(d)
            self.assertEqual(record['item'], 'paper_pack')
            self.assertEqual(path, f)


if __name__ == '__main__':
    unittest.main()
