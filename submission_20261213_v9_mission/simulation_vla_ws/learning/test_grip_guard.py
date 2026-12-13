"""Offline checks for real_arm.GripGuard (no ROS).  python3 -m pytest -q learning/test_grip_guard.py"""
import unittest

import numpy as np

import real_arm as R

F = R.F
DT = .05


def run(commands, stop_at=None, lag=.15, delay=0., spring_back=None):
    """Simulated gripper: follows the guarded target (first order, `lag` s) after `delay`, cannot close past
    stop_at (the item). spring_back=(t, gap): torque off at t, the item pushes the fingers open to gap.
    commands(t) -> raw target. Returns (guard, readings, sent)."""
    guard, reading, sent_hist, read_hist = R.GripGuard(), F.GRIP_OPEN, [], []
    target = F.GRIP_OPEN
    for k in range(int(6/DT)):
        t = k*DT
        target = guard.update(commands(t), reading, t)
        if spring_back and t >= spring_back[0]:
            reading = min(spring_back[1], reading + .002)
        elif t >= delay:
            reading += (target - reading)*min(1., DT/lag)
            if stop_at is not None:
                reading = max(reading, stop_at)
        sent_hist.append(target); read_hist.append(reading)
    return guard, np.array(read_hist), np.array(sent_hist)


def close_at(t0):
    return lambda t: F.GRIP_OPEN if t < t0 else F.GRIP_CLOSE


def ramp(t0, speed=.04):
    return lambda t: max(F.GRIP_CLOSE, F.GRIP_OPEN - max(0., t - t0)*speed)


class GripGuardTests(unittest.TestCase):
    def test_squeeze_is_limited_on_an_item(self):
        """grasp-20261204-221031: upright PET bottle, the fingers stopped at +0.9 mm."""
        for commands in (close_at(1.), ramp(1.)):
            guard, reading, sent = run(commands, stop_at=.0009)
            self.assertAlmostEqual(guard.contact, .0009, delta=.0005)
            self.assertGreaterEqual(sent[-1], .0009 - R.GRIP_SQUEEZE - 1e-9)
            self.assertFalse(guard.lost)

    def test_empty_close_reaches_the_target(self):
        guard, reading, sent = run(close_at(1.))
        self.assertIsNone(guard.contact)
        self.assertAlmostEqual(sent[-1], F.GRIP_CLOSE)

    def test_slow_start_is_not_contact(self):
        """The fingers not moving yet right after the close command is not an item at the open position."""
        guard, reading, sent = run(close_at(1.), stop_at=-.003, delay=1.8)
        self.assertAlmostEqual(guard.contact, -.003, delta=.0005)

    def test_slow_real_close_is_not_contact(self):
        """mission-1207-173645 zone1 v9-1: the real gripper closed at 2-4 mm/s and joint_states repeated 13.5 mm for
        0.3 s; the 0.3 s stall test called that contact, held the fingers at 12.7 mm and the lying can was never
        gripped (current never above 0.06 A). (s, VLA command, reading, A) from the trace, then still closing."""
        rows = [(21.75, .0128, .0177, .0108), (21.85, .0129, .0174, .0054), (21.98, .0123, .0174, .0108),
                (22.12, .0111, .0167, 0), (22.28, .0092, .0162, .0054), (22.42, .0072, .0164, 0),
                (22.58, .0043, .0156, .0027), (22.72, .0040, .0151, .0108), (22.82, .0043, .0151, 0),
                (22.98, .0010, .0139, .0027), (23.15, -.0009, .0135, .0054), (23.28, -.0030, .0135, .0054),
                (23.45, -.0038, .0122, .0054), (23.58, -.0038, .0118, .0296), (23.72, -.0044, .0115, .0269),
                (23.82, -.0054, .0110, 0)]
        rows += [(23.82 + .13*k, -.003, max(.0005, .0110 - .0004*k), 0.) for k in range(1, 30)]
        guard = R.GripGuard()
        for t, command, reading, amps in rows:
            sent = guard.update(command, reading, t, amps)
        self.assertIsNone(guard.contact)
        self.assertLess(sent, .0005)

    def test_torque_loss_is_noticed(self):
        guard, reading, sent = run(close_at(1.), stop_at=.0009, spring_back=(3., .0056))
        self.assertTrue(guard.lost)

    def test_opening_clears_the_contact(self):
        guard, reading, sent = run(lambda t: F.GRIP_CLOSE if 1. <= t < 3. else F.GRIP_OPEN, stop_at=.0009)
        self.assertIsNone(guard.contact)
        self.assertGreater(reading[-1], F.GRIP_OPEN - .002)

    def test_current_drop_is_torque_loss(self):
        """With the motor current reported: a held grasp draws ~0.13 A, a tripped motor 0 A (no spring-back)."""
        guard = R.GripGuard()
        reading, t = F.GRIP_OPEN, 0.
        for k in range(120):
            t = k*DT
            amps = .02 if t < 1. else (.13 if t < 4. else 0.)
            cmd = guard.update(F.GRIP_OPEN if t < 1. else F.GRIP_CLOSE, reading, t, amps)
            reading = max(-.0025, reading + (cmd - reading)*.3) if t >= 1. else reading
            if t < 4.:
                self.assertFalse(guard.lost, t)
        self.assertIsNotNone(guard.contact)
        self.assertTrue(guard.lost)

    def test_zero_current_driver_raises_no_alarm(self):
        guard, reading, sent = run(close_at(1.), stop_at=.0009)
        guard2 = R.GripGuard()
        r = F.GRIP_OPEN
        for k in range(120):
            t = k*DT
            cmd = guard2.update(close_at(1.)(t), r, t, 0.)
            r = max(.0009, r + (cmd - r)*.3) if t >= 1. else r
        self.assertIsNotNone(guard2.contact)
        self.assertFalse(guard2.lost)

    def test_current_is_regulated_without_goal_current(self):
        """grasp-20261204-224100: the gripper ignores its goal current and pushed 1.88 A on a PET bottle. Model it as
        position control (about 0.7 A per mm of target past the item, stall 1.9 A): the guard must bring the hold
        current into GRIP_HOLD within a second and keep it there."""
        guard, reading, amps, seen = R.GripGuard(), F.GRIP_OPEN, .02, []
        for k in range(int(6/DT)):
            t = k*DT
            target = guard.update(F.GRIP_OPEN if t < 1. else F.GRIP_CLOSE, reading, t, amps)
            reading = max(.0009, reading + (target - reading)*.5)
            amps = min(1.9, 700*max(0., reading - target)) if reading <= .0009 + 1e-6 else .1
            seen.append((t, amps))
        self.assertAlmostEqual(guard.contact, .0009, delta=.0005)
        late = [a for t, a in seen if t > 3.]
        self.assertLess(max(late), R.GRIP_HOLD[1] + .05)
        self.assertGreater(min(late), R.GRIP_HOLD[0] - .05)
        self.assertFalse(guard.lost)

    def test_dead_gripper_does_not_open(self):
        self.assertTrue(R.gripper_opened(.019))
        self.assertFalse(R.gripper_opened(.0056))


if __name__ == '__main__':
    unittest.main()
