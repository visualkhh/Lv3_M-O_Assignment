"""v12 pieces of sim/approach_v10.py without Isaac: the real code around the student (StudentBaseCode), the
deadband switched off while the arm goes down, the start turn limit and the upright carton docking headings.

  python3 sim/test_approach_v12.py      (or python3 -m pytest sim/test_approach_v12.py)
"""
import math
from pathlib import Path
import sys
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import approach_v10 as A   # noqa: E402

DT, HZ = 1/60, 10
LOOK_J2, OPEN = A.F.LOOK[1], A.F.GRIP_OPEN


def action(v=0., w=0., down=False, closing=False):
    a = np.array([v, w, 0., LOOK_J2, 0., 0., OPEN])
    if down:
        a[3] += .3
    if closing:
        a[6] -= .01
    return a


def run_student(actions, code=None, seed=0, seconds_per=1/HZ):
    """Drive a carpet base from rest with a list of student actions (one per decision): (base travel m, turn rad)."""
    base = A.CarpetBase(np.random.default_rng(seed), DT, gain=0., delay=0.)
    xy, h = np.zeros(2), 0.
    pose = lambda: (float(xy[0]), float(xy[1]), h)
    if code is not None:
        code.start(pose())
    limit = code.limit_at(pose) if code is not None else None
    for k, a in enumerate(actions):
        if code is not None:
            twist, boost = code.decide(a, pose(), seconds_per, k*seconds_per)
        else:
            twist, boost = (float(a[0]), float(a[1])), True
        for _ in range(round(seconds_per/DT)):
            ex = base.step(twist, boost, limit)
            h += ex[1]*DT
            xy = xy + ex[0]*DT*np.array([math.cos(h), math.sin(h)])
    return float(xy[0]), h


def test_carpet_base_boost_off():
    # 5 mm/s from rest: the deadband code pushes the base on; without it the base never breaks away.
    moved_on = run_student([action(.005)]*60)[0]
    base = A.CarpetBase(np.random.default_rng(0), DT, gain=0., delay=0.)
    x = 0.
    for _ in range(360):
        x += base.step((.005, 0.), boost=False)[0]*DT
    assert moved_on > .015 and x < 1e-4, (moved_on, x)


def test_failure_2_creep_while_lowering():
    """12-10 real failure 2: arm comes down while the student asks 1-2 mm/s for 21 s (27 mm in all). The real base
    stood still; the v11 sim (deadband always on) pushed it in. With StudentBaseCode the sim stands still too."""
    lowering = [action(.0015, down=True)]*210
    v11_sim = run_student(lowering)[0]
    code = A.StudentBaseCode(LOOK_J2, OPEN, max_forward=.30, max_turn=math.radians(20))
    v12_sim = run_student(lowering, code)[0]
    assert v11_sim > .015, v11_sim
    assert v12_sim < .002, v12_sim
    assert abs(code.descent_forward_m - .0315) < 1e-3, code.descent_forward_m
    assert code.descent_at == 0.


def test_descending_rule():
    code = A.StudentBaseCode(LOOK_J2, OPEN)
    assert not code.descending(action())
    assert code.descending(action(down=True)) and code.descending(action(closing=True))
    _, boost = code.decide(action(.005, down=True), (0., 0., 0.), .1)
    assert boost is False
    _, boost = code.decide(action(.005), (0., 0., 0.), .1)
    assert boost is True and code.descent_at is None      # not sticky (ros_student pops descent_at)


def test_min_turn():
    code = A.StudentBaseCode(LOOK_J2, OPEN)
    twists = [code.decide(action(0., -.003), (0., 0., 0.), .1)[0] for _ in range(10)]
    assert all(t[1] == -.003 for t in twists[:7]) and all(abs(t[1] + .03) < 1e-12 for t in twists[7:])
    assert code.min_turns == 3
    # not while driving or going down, and off with min_turn 0
    code = A.StudentBaseCode(LOOK_J2, OPEN)
    assert all(code.decide(action(.02, -.003), (0., 0., 0.), .1)[0][1] == -.003 for _ in range(10))
    code = A.StudentBaseCode(LOOK_J2, OPEN)
    assert all(code.decide(action(0., -.003, down=True), (0., 0., 0.), .1)[0][1] == -.003 for _ in range(10))
    code = A.StudentBaseCode(LOOK_J2, OPEN, min_turn=0.)
    assert all(code.decide(action(0., -.003), (0., 0., 0.), .1)[0][1] == -.003 for _ in range(10))


def test_fence():
    """Forward stops at max_forward, turning at max_turn; at the forward limit the deadband is off."""
    code = A.StudentBaseCode(LOOK_J2, OPEN, max_forward=.15, max_turn=math.radians(20), min_turn=0.)
    x, _ = run_student([action(.05)]*80, code)
    assert .13 < x < .16, x
    _, boost = code.decide(action(.005), (x, 0., 0.), .1)
    assert boost is False and code.fence.at_limit
    code = A.StudentBaseCode(LOOK_J2, OPEN, max_forward=.15, max_turn=math.radians(20), min_turn=0.)
    _, h = run_student([action(0., .3)]*40, code)
    assert math.radians(19) < h < math.radians(23), math.degrees(h)
    assert code.fence_clipped[1] > 0
    info = code.info()
    assert info['fence_max'][1] == 20. and 'descent_forward_m' in info


def test_no_fence_no_change():
    """Without fence and base code the student's twist passes unchanged (v11 behaviour)."""
    code = A.StudentBaseCode(LOOK_J2, OPEN, min_turn=0.)
    assert code.fence is None and code.limit_at(lambda: (0., 0., 0.)) is None
    twist, boost = code.decide(action(.123, .9), (0., 0., 0.), .1)
    assert twist == (A.V_MAX, A.W_MAX) and boost


def test_upright_pack_headings():
    hs = A.upright_pack_headings(.3, math.radians(30))
    assert len(hs) == 4
    for k, h in enumerate(hs):
        assert abs(A.wrap(h - .3 - math.radians(30) - k*math.pi/2)) < 1e-12


def test_predicted_turn():
    # Upright item straight ahead, start heading 15 deg off: the teacher turns back about 15 deg.
    reach = .30
    grip = np.zeros(2)
    xy = grip - (reach + A.F.JOINT1_X + .15)*np.array([1., 0.])
    t = A.predicted_turn(xy, math.radians(15), grip, reach)
    assert -17 < math.degrees(t) < -13, math.degrees(t)
    # sideways start: more turning
    t2 = A.predicted_turn(xy + np.array([0., .08]), math.radians(15), grip, reach)
    assert math.degrees(t2) < math.degrees(t) - 5, (math.degrees(t), math.degrees(t2))
    # lying item along +x (axis drive): ends near the axis (drive() stops within 5 deg of misalignment)
    t3 = A.predicted_turn(xy + np.array([0., .03]), math.radians(-10), grip, .272, np.array([1., 0.]))
    assert 4 < math.degrees(t3) < 16, math.degrees(t3)


def test_start_filter():
    """v12 start draw (pipeline: --approach-noise .06 20 --approach-max-deg 20 --max-start-turn 18): enough starts
    survive and none needs more than 18 deg of turning; each check is fast enough for 40 tries per trial."""
    rng = np.random.default_rng(3)
    reach, grip = .30, np.zeros(2)
    kept, tried, t0 = [], 0, time.time()
    for _ in range(150):
        tried += 1
        dl = float(np.clip(rng.normal(0, .06), -.15, .15))
        dh = float(rng.normal(0, 20))
        if abs(dh) > 20:
            continue
        back = rng.uniform(.10, .25)
        xy = grip - (reach + A.F.JOINT1_X + back)*np.array([1., 0.]) + np.array([0., dl])
        t = A.predicted_turn(xy, math.radians(dh), grip, reach)
        if abs(t) <= math.radians(18):
            kept.append(math.degrees(t))
    per = (time.time() - t0)/tried
    assert len(kept)/tried > .4, len(kept)/tried
    assert max(abs(k) for k in kept) <= 18
    assert per < .1, per


if __name__ == '__main__':
    for name, fn in list(globals().items()):
        if name.startswith('test_'):
            fn()
            print('ok', name, flush=True)
