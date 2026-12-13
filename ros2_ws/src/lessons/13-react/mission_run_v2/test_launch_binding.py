"""launch 좌표계·명시적 Pi 대상 연결 회귀. ROS/SSH/LLM/실물 없음."""
import contextlib
import io
import json
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import llm_mission as L
M = L.M


def state(launch):
    return ('\n'.join(h + ' ' + n for n, h in M.APPROVED_PI_SHA.items())
            + '\n' + M.TAGS_MARK + '\n' + json.dumps({'confirmed': True, 'provisional': False})
            + '\n' + M.LAUNCH_MARK + '\n' + launch)


def pose(launch, xyz='0.0000 0.0000 0.00000'):
    return f'LAUNCH {launch}\nPOSE {xyz}\nAGE 0.100\n'


class Tests(unittest.TestCase):
    def test_same_numeric_pose_different_launch_rejects_entire_mission(self):
        for first in [[], ['--first-view']]:
            with self.subTest(first=first), tempfile.TemporaryDirectory() as td:
                def reader(pi, cmd):
                    return lambda: pose('launch_B') if cmd == M.START_CMD else state('launch_B')
                with patch.object(M, 'OUT_ROOT', Path(td)), patch.object(M, 'ssh_reader', reader), \
                     patch.object(M, 'run_mission') as run:
                    rc = M.main(['--items', 'coke250', '--run', '--start-odom', '0,0,0',
                                 '--start-launch', 'launch_A'] + first)
                self.assertEqual(rc, 2)
                run.assert_not_called()

    def test_state_guard_rejects_missing_or_changed_launch(self):
        self.assertTrue(M.pi_state(lambda: state('launch_A'), expected_launch='launch_A')[0])
        for raw in [state('launch_B'), state('')]:
            self.assertFalse(M.pi_state(lambda: raw, expected_launch='launch_A')[0])

    def test_launch_change_between_main_and_first_leg_sends_nothing(self):
        with tempfile.TemporaryDirectory() as td:
            states = iter([state('launch_A'), state('launch_B')])
            calls = []
            def reader(pi, cmd):
                if cmd == M.START_CMD: return lambda: pose('launch_A')
                return lambda: next(states)
            with patch.object(M, 'OUT_ROOT', Path(td)), patch.object(M, 'ssh_reader', reader), \
                 patch.object(M, 'ssh_runner', return_value=lambda *a, **k: calls.append(a) or 0):
                rc = M.main(['--items', 'coke250', '--run', '--first-view', '--start-odom', '0,0,0',
                             '--start-launch', 'launch_A'])
            self.assertEqual(rc, 1)
            self.assertEqual(calls, [])

    def test_actual_robot_pose_rejects_launch_change(self):
        r = L.Robot('mock', runner=lambda *a, **k: (0, ''), state_reader=lambda: state('launch_A'),
                    pose_reader=lambda: pose('launch_B'))
        r.start_launch = 'launch_A'
        self.assertIsNone(r.pose())

    def test_goto_launch_change_after_one_leg_stops_remaining(self):
        samples = iter([pose('launch_A', '0.5000 0.0000 0.00000'), pose('launch_B')])
        calls = []
        r = L.Robot('mock', runner=lambda *a, **k: calls.append(a) or (0, ''),
                    state_reader=lambda: state('launch_A'), pose_reader=lambda: next(samples))
        r.start_launch = 'launch_A'
        self.assertEqual(L.do_goto(r, (0, 0, 0), lambda x: None, '출발 지점'), 10)
        self.assertEqual(len(calls), 1)

    def test_explicit_pi_survives_LLM_to_actual_mission_main(self):
        selected = 'pa23@pi-selected.test'
        readers, runners = [], []
        def reader(pi, cmd):
            readers.append(pi)
            return lambda: pose('launch_A') if cmd == M.START_CMD else state('launch_A')
        class Robot:
            start_launch = 'launch_A'
            def start_odom(self, ask): return ((0., 0., 0.), 'mock')
            def pose(self): return (0., 0., 0.)
        says = iter(['콜라 서 있는 거 치워', 'q'])
        plan = json.dumps({'action': 'mission', 'items': [{'kind': 'can', 'orientation': 'standing'}]})
        with tempfile.TemporaryDirectory() as td, patch.dict(os.environ, {'P3_PI': 'pa23@other.test'}), \
             patch.object(M, 'OUT_ROOT', Path(td) / 'mission'), patch.object(M, 'ssh_reader', reader), \
             patch.object(M, 'ssh_runner', side_effect=lambda pi: runners.append(pi) or (lambda *a, **k: 0)), \
             patch.object(M, 'run_mission', return_value={'stopped': None}) as run:
            L.main(['--pi', selected], llm=lambda msgs: plan, read=lambda q='': next(says),
                   robot=Robot(), talk_dir=Path(td) / 'talk')
            self.assertTrue(run.called)
        self.assertTrue(readers)
        self.assertEqual(set(readers + runners), {selected})


if __name__ == '__main__':
    with contextlib.redirect_stdout(io.StringIO()):
        unittest.main()
