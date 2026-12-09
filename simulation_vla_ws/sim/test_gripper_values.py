"""python3 -m pytest sim/test_gripper_values.py -- real gripper command <-> Isaac finger joint."""
import numpy as np

import floor_grasp as F


def test_real_gap_matches_the_measurements():
    for value, gap_mm in ((-.003, 34.), (.019, 70.), (-.0055, 29.)):
        assert abs(F.jaw_gap(value)*1000 - gap_mm) < 1.2, (value, F.jaw_gap(value))


def test_round_trip():
    for value in np.linspace(F.GRIP_CLOSE, F.GRIP_OPEN, 9):
        assert abs(F.real_gripper(F.sim_finger(value)) - value) < 1e-12


def test_sim_gap_equals_real_gap():
    for value in (F.GRIP_CLOSE, 0., .016, F.GRIP_OPEN):
        assert abs(F.SIM_GAP0 + 2*F.sim_finger(value) - F.jaw_gap(value)) < 1e-12


def test_command_range_fits_the_sim_finger_limits():
    lo, hi = -.010, .019                       # robot/project3.urdf gripper_left_joint limits
    assert lo <= F.sim_finger(F.GRIP_CLOSE) and F.sim_finger(F.GRIP_OPEN) <= hi
