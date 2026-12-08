"""Offline regression checks; no ROS imports, subscriptions or motion commands."""

import math
from contextlib import redirect_stdout
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np

import calibrate_arm as tool
from calibrate_arm import (Calibration, PROBES, check_high_path, nominal, tip_ik,
                           parse_measurement, preserve_support_reference)


def truth(value):
    """Synthetic ruler reading: 38 mm low with a slope, fingers 12 mm further forward."""
    return np.asarray(value) + [-38. - .08*(value[0] - 250.), 12.]


class CalibrationTests(unittest.TestCase):
    def model(self):
        samples = []
        for r, z, p in PROBES:
            value = nominal(tip_ik(r, z, p))
            samples.append({'encoder_geometry': value.tolist(), 'measured': truth(value).tolist()})
        return Calibration(samples, use_reach=True)

    def test_unseen_pose_prediction_and_corrected_goal(self):
        model = self.model()
        for value in ([255., 145.], [245., 150.]):
            np.testing.assert_allclose(model.predict(value), truth(value), atol=1.)
        for lean in (0., -.012, .01):
            q = model.corrected(*tool.VALIDATION, lean)
            np.testing.assert_allclose(truth(nominal(q, lean)), tool.VALIDATION[:2], atol=1.)
            self.assertAlmostEqual(tool.pitch_deg(q, lean), tool.VALIDATION[2], places=6)

    def test_one_pose_fits_only_bias(self):
        model = Calibration([{'encoder_geometry': [290., 140.], 'measured': [256., 152.]}], use_reach=True)
        self.assertEqual(model.affine, [False, False])
        np.testing.assert_allclose(model.predict([270., 150.]), [236., 162.])

    def test_repeated_pose_cannot_identify_slopes(self):
        row = {'encoder_geometry': [290., 140.], 'measured': [256., 152.]}
        model = Calibration([row] * 10, use_reach=True)
        self.assertEqual(model.affine, [False, False])

    def test_intercept_follows_latest_readings(self):
        """Offset shifted 3 mm between sessions; the latest three readings set it."""
        rows = [{'encoder_geometry': [250. + i % 3, 145.], 'measured': [214. + i % 3, None]} for i in range(10)]
        rows += [{'encoder_geometry': [251., 145.], 'measured': [212., None]} for _ in range(3)]
        model = Calibration(rows)
        self.assertAlmostEqual(model.predict([251., 145.])[0], 212., places=6)
        few = Calibration(rows[:5])
        self.assertEqual(few.recent_offset, [0., 0.])

    def test_low_check_pose_is_reachable_and_path_stays_above_floor(self):
        # Real arm: ruler ~= encoder FK - 37 mm, flat over 180-290 mm.
        model = Calibration([{'encoder_geometry': [h, 145.], 'measured': [h - 37., None]}
                             for h in (215., 230., 245., 260., 290.)])
        start = model.corrected(*tool.VALIDATION, 0.)
        for lean in (-.015, 0., .005):
            model.corrected(*tool.LOW_CHECK, lean)
        goal = model.corrected(*tool.LOW_CHECK, 0.)
        self.assertTrue(tool.geometry.within_limits(goal, margin=.015))
        self.assertLess(np.max(np.abs(goal - start)), .45)
        np.testing.assert_allclose(model.predict(nominal(goal))[0], tool.LOW_CHECK[0], atol=1.)
        # A straight 4-point path between the poses passes the path check ...
        check_high_path(self.trajectory(start, goal), start, goal, model, 0.)
        # ... but a target near the floor does not.
        low = tip_ik(.29, .09, .45)
        with self.assertRaises(RuntimeError):
            check_high_path(self.trajectory(start, low), start, low, model, 0.)

    def test_typed_reach_is_stored_but_not_fitted_by_default(self):
        model = Calibration([{'encoder_geometry': [290., 140.], 'measured': [256., 155.]}])
        np.testing.assert_allclose(model.predict([270., 150.]), [236., 150.])
        self.assertEqual(model.rows(1), [])

    def test_height_only_keeps_design_reach(self):
        model = Calibration([{'encoder_geometry': [290., 140.], 'measured': [256., None]}])
        q = model.corrected(220., 145., 12., 0.)
        np.testing.assert_allclose(nominal(q), [254., 145.], atol=.5)
        self.assertEqual(model.summary()['fit_mode'], ['constant_bias', 'none'])

    def test_floor_target_rejected(self):
        with self.assertRaises(ValueError):
            self.model().corrected(30., 145., 12., 0.)

    def trajectory(self, start, target):
        # Deliberately reordered joints: safety checking must use names.
        order = [2, 0, 3, 1]
        points = []
        for i, q in enumerate(np.linspace(start, target, 4)):
            points.append(NS(positions=[float(q[j]) for j in order],
                             time_from_start=NS(sec=i*3, nanosec=0)))
        return NS(joint_names=[('joint1', 'joint2', 'joint3', 'joint4')[j] for j in order], points=points)

    def test_safe_high_path_with_reordered_joints(self):
        start = np.zeros(4)
        target = tip_ik(*PROBES[0])
        self.assertEqual(check_high_path(self.trajectory(start, target), start, target, self.model(), 0.), 9.)

    def test_loaded_start_keeps_support_and_reaches_command_goal(self):
        held = np.zeros(4)
        actual = np.array([0., .04, .035, .003])
        command_goal = tip_ik(*PROBES[0])
        physical = self.trajectory(actual, command_goal + actual)
        reference = preserve_support_reference(physical, actual, held)
        order = [reference.joint_names.index(j) for j in tool.JOINTS]
        np.testing.assert_allclose([reference.points[0].positions[i] for i in order], held)
        np.testing.assert_allclose([reference.points[-1].positions[i] for i in order], command_goal)
        self.assertEqual(reference.points[-1].time_from_start.sec, 9)
        check_high_path(reference, held, command_goal, self.model(), 0.)
        # Input physical plan is kept intact for collision/start-state checks.
        np.testing.assert_allclose([physical.points[0].positions[i] for i in order], actual)

    def test_excessive_support_error_rejected(self):
        actual = np.array([0., .08, .035, .003])
        path = self.trajectory(actual, tip_ik(*PROBES[0]) + actual)
        with self.assertRaises(RuntimeError):
            preserve_support_reference(path, actual, np.zeros(4))

    def test_ruler_only_and_human_formatted_measurements(self):
        for raw in ('215', '215 ?', '높이 215 mm'):
            self.assertEqual(parse_measurement(raw), (215., None))
        for raw in ('255 160', '255 / 160', '255 mm / 앞 160 mm', '높이 255 mm, 앞쪽 160 mm'):
            self.assertEqual(parse_measurement(raw), (255., 160.))
        for raw in ('', 'nan', 'inf', '0', '200 10 5', '21 cm', '215 450', '215 -8', '215 ? 12'):
            with self.assertRaises(ValueError):
                parse_measurement(raw)

    def test_planner_excursion_rejected(self):
        start = np.zeros(4)
        target = tip_ik(*PROBES[0])
        path = self.trajectory(start, target)
        path.points[1].positions[1] = .4  # yaw, which must remain forward
        with self.assertRaises(RuntimeError):
            check_high_path(path, start, target, self.model(), 0.)

    def test_wrong_start_stale_plan_rejected(self):
        start = np.zeros(4)
        target = tip_ik(*PROBES[0])
        path = self.trajectory(start, target)
        with self.assertRaises(RuntimeError):
            check_high_path(path, start + .03, target, self.model(), 0.)

    def test_fast_path_and_nonfinite_values_rejected(self):
        start = np.zeros(4)
        target = tip_ik(*PROBES[0])
        path = self.trajectory(start, target)
        for i, p in enumerate(path.points):
            p.time_from_start = NS(sec=0, nanosec=i*1000000)
        with self.assertRaises(RuntimeError):
            check_high_path(path, start, target, self.model(), 0.)
        path = self.trajectory(start, target)
        path.points[1].positions[0] = math.nan
        with self.assertRaises(RuntimeError):
            check_high_path(path, start, target, self.model(), 0.)

    def test_interactive_loop_persists_measurements_and_validation(self):
        class FakeRobot:
            def __init__(self, _):
                self.q = np.zeros(4)

            def snapshot(self, *_):
                return {'q': self.q.copy(), 'command': self.q.copy(), 'lean': 0.}

            def move(self, target, *_):
                self.q = np.array(target)
                return self.snapshot()

            def close(self):
                pass

        def reading(q):
            return '{} {}'.format(*truth(nominal(q)))

        answers = [reading(np.zeros(4))]
        for probe in PROBES:
            answers += ['', 'move', reading(tip_ik(*probe))]
        # After the probes Enter must select the corrected physical target.
        answers += ['', 'move', '220 145', 'q']
        with tempfile.TemporaryDirectory() as folder:
            output = Path(folder) / 'session.json'
            with patch.object(tool, 'Robot', FakeRobot), patch('builtins.input', side_effect=answers), \
                    patch('sys.argv', ['calibrate_arm.py', '--output', str(output)]), \
                    patch.dict('os.environ', {'ROS_DOMAIN_ID': '198'}), redirect_stdout(io.StringIO()):
                self.assertEqual(tool.main(), 0)
            data = json.loads(output.read_text())
            self.assertEqual(len(data['samples']), 7)
            self.assertEqual(data['samples'][-1]['requested_height_reach_mm_pitch_deg'], list(tool.VALIDATION))
            self.assertFalse(data['model']['production_calibration_approved'])
            self.assertLess(abs(data['samples'][-1]['prediction_error_before_fit'][0]), 1.)
            resumed = Path(folder) / 'continued.json'
            # A resumed run must go straight to a corrected validation target,
            # preserve old samples, and leave the original file untouched.
            with patch.object(tool, 'Robot', FakeRobot), \
                    patch('builtins.input', side_effect=['', 'move', '220 145', 'q']), \
                    patch('sys.argv', ['calibrate_arm.py', '--resume', str(output), '--output', str(resumed)]), \
                    patch.dict('os.environ', {'ROS_DOMAIN_ID': '198'}), redirect_stdout(io.StringIO()):
                self.assertEqual(tool.main(), 0)
            continued = json.loads(resumed.read_text())
            self.assertEqual(len(continued['samples']), 8)
            self.assertEqual(continued['samples'][-1]['requested_height_reach_mm_pitch_deg'], list(tool.VALIDATION))
            self.assertEqual(json.loads(output.read_text()), data)

    def test_v1_session_upgrade_drops_hand_read_angle(self):
        q = tip_ik(*PROBES[0])
        old = {'command_rad': q.tolist(), 'encoder_rad': (q + [0, .03, .02, 0]).tolist(),
               'base_pitch_rad': -.01, 'nominal': [1., 2.], 'encoder_geometry': [3., 4.],
               'measured': [215., 12.]}
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder) / 'v1.json'
            path.write_text(json.dumps({'schema': tool.LEGACY_SCHEMA, 'ros_domain_id': '51', 'samples': [old]}))
            with patch.dict('os.environ', {'ROS_DOMAIN_ID': '51'}):
                model, probe = tool.load_session(path)
        sample = model.samples[0]
        self.assertEqual(probe, 1)
        self.assertEqual(sample['measured'], [215., None])
        self.assertEqual(sample['legacy_v1']['measured'], [215., 12.])
        np.testing.assert_allclose(sample['encoder_geometry'], nominal(np.array(old['encoder_rad']), -.01))
        self.assertEqual(model.rows(1), [])

    def test_loaded_arm_reaches_encoder_goal_after_correction(self):
        """Constant sag: first move falls short, one correction lands on goal."""
        model = self.model()
        sag = np.array([0., .045, .035, .003])
        goal = model.corrected(*tool.VALIDATION, 0.)
        command = goal + 0.  # pretend the start load error was zero
        state = {'q': command + sag, 'command': command, 'lean': 0.}  # real: encoder > command
        nxt, ruler_error, _ = tool.loop_correction(model, state, goal)
        self.assertLess(ruler_error[0], -5.)
        state = {'q': nxt + sag, 'command': nxt, 'lean': 0.}
        nxt, ruler_error, error = tool.loop_correction(model, state, goal)
        self.assertIsNone(nxt)
        self.assertLess(np.max(np.abs(error)), 1e-9)
        with self.assertRaisesRegex(RuntimeError, '0.08'):
            tool.loop_correction(model, {'q': goal - .09, 'command': goal, 'lean': 0.}, goal)

    def test_real_session_offset_is_tighter_on_encoder_basis(self):
        path = Path.home() / 'waffle_mpx/learning_runs/arm-calibration-20261204-173310.json'
        if not path.exists():
            self.skipTest('real session file absent')
        samples = json.loads(path.read_text())['samples']
        spread = {k: np.std([s['measured'][0] - s[k][0] for s in samples]) for k in ('nominal', 'encoder_geometry')}
        self.assertLess(spread['encoder_geometry'], 2.)
        self.assertGreater(spread['nominal'], 3 * spread['encoder_geometry'])

    def run_resumed(self, robot_class, answers):
        samples = []
        for pose in PROBES:
            q = tip_ik(*pose)
            samples.append({'command_rad': q.tolist(), 'encoder_rad': q.tolist(), 'base_pitch_rad': 0.,
                            'nominal': nominal(q).tolist(), 'encoder_geometry': nominal(q).tolist(),
                            'measured': [nominal(q)[0] - 37., None]})
        with tempfile.TemporaryDirectory() as folder:
            start = Path(folder) / 'start.json'
            start.write_text(json.dumps({'schema': tool.SCHEMA, 'ros_domain_id': '7', 'samples': samples}))
            out = Path(folder) / 'out.json'
            text = io.StringIO()
            with patch.object(tool, 'Robot', robot_class), patch('builtins.input', side_effect=answers), \
                    patch('sys.argv', ['calibrate_arm.py', '--resume', str(start), '--output', str(out)]), \
                    patch.dict('os.environ', {'ROS_DOMAIN_ID': '7'}), redirect_stdout(text):
                self.assertEqual(tool.main(), 0)
            return json.loads(out.read_text())['samples'][-1], text.getvalue()

    def test_large_move_that_stops_short_gets_one_correction(self):
        """Real 19:32 behaviour: big moves stop short by up to ~0.045 rad; continuing works."""
        class StickingRobot:
            moves = 0

            def __init__(self, _):
                self.command = self.q = tip_ik(*PROBES[-1])

            def snapshot(self, *_):
                return {'q': self.q.copy(), 'command': self.command.copy(), 'lean': 0.}

            def move(self, target, _model, state):
                StickingRobot.moves += 1
                physical = np.array(target) - (state['command'] - state['q'])
                travel = physical - self.q
                self.q = self.q + travel - np.clip(.3 * travel, -.045, .045)
                self.command = np.array(target)
                return self.snapshot()

            def close(self):
                pass

        last, text = self.run_resumed(StickingRobot, ['l', 'move', 'move', 'move', '150', 'q'])
        self.assertGreaterEqual(StickingRobot.moves, 2, text)
        model_height = last['encoder_geometry'][0] - 37.
        self.assertLess(abs(model_height - tool.LOW_CHECK[0]), tool.CORRECT_MM + .5, text)

    def test_small_gap_is_only_reported(self):
        class ExactRobot:
            moves = 0

            def __init__(self, _):
                self.command = self.q = tip_ik(*PROBES[-1])

            def snapshot(self, *_):
                return {'q': self.q.copy(), 'command': self.command.copy(), 'lean': 0.}

            def move(self, target, _model, state):
                ExactRobot.moves += 1
                self.command = np.array(target)
                self.q = self.command + [0., .002, .002, 0.]
                return self.snapshot()

            def close(self):
                pass

        last, text = self.run_resumed(ExactRobot, ['', 'move', '219', 'q'])
        self.assertEqual(ExactRobot.moves, 1, text)
        self.assertIn('엔코더 기준 목표와의 차이', text)
        self.assertNotIn('보정 이동', text)
        self.assertEqual(last['measured'], [219., None])

    def test_finger_lowest_and_joint_offset_fit(self):
        F = tool.geometry
        q = tip_ik(.29, .22, .2)
        r_f, z_f = F.finger_end(*q[1:4])
        r_l, z_l = F.finger_lowest(*q[1:4])
        # The 58 mm finger reaches 10-29 mm below the finger-end point at usual pitches.
        self.assertTrue(.010 < z_f - z_l < .030)
        qs = [tip_ik(*pose) for pose in PROBES] + [tip_ik(.29, .19, .5)]
        leans = [0., -.01, .005, 0., -.008, .002]
        for joint in (1, 3):
            true = .08
            heights = [F.lowest_above_floor(np.asarray(q) + np.eye(4)[joint] * true, l) for q, l in zip(qs, leans)]
            d, rms = F.fit_joint_offset(qs, leans, heights, joint)
            self.assertAlmostEqual(d, true, places=5)
            self.assertLess(rms, 1e-6)

    def test_wrist_probe_is_kept_out_of_the_height_fit(self):
        class ExactRobot:
            def __init__(self, _):
                self.command = self.q = tip_ik(*PROBES[-1])

            def snapshot(self, *_):
                return {'q': self.q.copy(), 'command': self.command.copy(), 'lean': 0.}

            def move(self, target, _model, state):
                self.command = np.array(target)
                self.q = self.command.copy()
                return self.snapshot()

            def close(self):
                pass

        samples, text = None, None
        with patch.object(tool, 'save', wraps=tool.save) as saver:
            last, text = self.run_resumed(ExactRobot, ['', 'move', '219', 'w', 'move', '262', 'q'])
            model = saver.call_args[0][1]
        self.assertEqual(last.get('probe'), 'wrist_up')
        self.assertNotIn(last, model.rows(0))
        self.assertEqual(len(model.rows(0)), len(model.samples) - 1)
        self.assertLess(last['encoder_rad'][3] - model.samples[-2]['encoder_rad'][3], -.4)
        self.assertIn('손목 든 자세 1회 평균 오차', text)
        self.assertIn('4번 관절(손목) 영점이 원인이면', text)

    def test_measurement_rejected_when_arm_moved_during_ruler_reading(self):
        model = Calibration()
        state = {'q': np.zeros(4), 'command': np.zeros(4), 'lean': 0.}
        changed = {'q': np.ones(4)*.02, 'command': np.zeros(4), 'lean': 0.}
        with patch('builtins.input', return_value='256 8'):
            with self.assertRaisesRegex(RuntimeError, '측정 도중'):
                tool.measure(model, state, nominal(state['q']), lambda: changed)
        self.assertEqual(model.samples, [])


if __name__ == '__main__':
    unittest.main()
