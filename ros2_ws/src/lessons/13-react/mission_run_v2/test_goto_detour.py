"""우회 뒤 실제 odom 재계산·실패 전파 시험. ROS/SSH/LLM/구동 없음."""
import math
import unittest
from unittest.mock import patch
import tempfile
from pathlib import Path
import llm_mission as L


class Robot:
    def __init__(self, pose=(0, 0, 0), offset=(0, 0), lose_pose=False, rc=0, stuck=False):
        self.p, self.offset = list(pose), offset
        self.lose_pose, self.rc, self.stuck = lose_pose, rc, stuck
        self.moved, self.calls = False, []

    def check(self):
        return True, 'mock'

    def pose(self):
        return None if self.lose_pose and self.moved else tuple(self.p)

    def leg(self, kind, val, move_alt=None):
        self.calls.append((kind, val, move_alt))
        if self.rc:
            return 'mock', self.rc, {}
        if kind == 'turn':
            self.p[2] += math.radians(val)
            return 'mock', 0, {}
        if self.stuck:
            return 'mock', 0, {}
        self.p[0] += val * math.cos(self.p[2])
        self.p[1] += val * math.sin(self.p[2])
        detour = not self.moved and self.offset != (0, 0)
        if detour:
            self.p[0] += self.offset[0]
            self.p[1] += self.offset[1]
        self.moved = True
        return 'mock', 0, {'move_detour': True} if detour else {}


class GotoTests(unittest.TestCase):
    def test_start_detour_recalculates_actual_pose(self):
        r = Robot(pose=(.8, .4, 0), offset=(.1, .12))
        rows = []
        self.assertEqual(L.do_goto(r, (0, 0, 0), rows.append, '출발 지점'), 0)
        self.assertLess(math.hypot(*r.p[:2]), L.ARRIVE_M)
        self.assertGreaterEqual(sum(k == 'move' for k, *_ in r.calls), 2)
        self.assertTrue(all(a == 0 for k, _, a in r.calls if k == 'move'))
        self.assertTrue(any(x.get('detoured') for x in rows))

    def test_view_accepts_observed_alternate_and_sets_heading(self):
        r = Robot(offset=(.0, .14))
        self.assertEqual(L.do_goto(r, (.583, 0, .5), lambda x: None, '처음 보기 자리'), 0)
        self.assertEqual(sum(k == 'move' for k, *_ in r.calls), 1)
        self.assertAlmostEqual(r.calls[0][2], .3)
        self.assertLess(abs(r.p[2] - .5), math.radians(3))

    def test_pose_loss_after_motion_does_not_send_remaining_turn(self):
        r = Robot(lose_pose=True)
        self.assertEqual(L.do_goto(r, (.5, 0, 1), lambda x: None, '출발 지점'), 10)
        self.assertEqual(len(r.calls), 1)

    def test_nonzero_leg_ends_goto(self):
        r = Robot(rc=15)
        self.assertEqual(L.do_goto(r, (.5, 0, 1), lambda x: None, '출발 지점'), 15)
        self.assertEqual(len(r.calls), 1)

    def test_false_success_cannot_loop_forever(self):
        r = Robot(stuck=True)
        self.assertEqual(L.do_goto(r, (.5, 0, 0), lambda x: None, '출발 지점'), 10)
        self.assertEqual(len(r.calls), L.GOTO_MAX_LEGS)

    def test_plain_move_has_no_detour_marker(self):
        self.assertNotIn('move_detour', L.M.parse_first_view_out('이동 끝: 0.583 m'))
        self.assertTrue(L.M.parse_first_view_out('이동 끝: 0.49 m (우회 — 목표 자리에서 0.14 m)')['move_detour'])

    def test_missing_start_disables_first_view_in_actual_main(self):
        with tempfile.TemporaryDirectory() as td:
            with patch.object(L.M, 'OUT_ROOT', Path(td)), \
                 patch.object(L.M, 'ssh_reader', return_value=lambda: ''), \
                 patch.object(L.M, 'pi_state', return_value=(True, True, 'mock')), \
                 patch.object(L.M, 'get_start_odom', return_value=(None, 'mock: no odom')), \
                 patch.object(L.M, 'run_mission', return_value={'stopped': None}) as run:
                self.assertEqual(L.M.main(['--items', 'coke250', '--first-view', '--run'], ask=lambda q: 'n'), 0)
                self.assertFalse(run.call_args.kwargs['first_view'])
                self.assertIsNone(run.call_args.kwargs['mem'])

    def test_invalid_start_rejects_before_network(self):
        with patch.object(L.M, 'ssh_reader') as read:
            for spec in ['nan,0,0', '0,inf,0', '0,0,99']:
                self.assertEqual(L.M.main(['--items', 'coke250', '--start-odom', spec, '--run']), 2)
            read.assert_not_called()


if __name__ == '__main__':
    unittest.main()
