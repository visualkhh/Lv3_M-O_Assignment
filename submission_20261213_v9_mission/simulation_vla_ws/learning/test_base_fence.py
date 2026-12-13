"""real_arm.BaseFence: the v9 base stays near where it was handed over.

  python3 -m pytest -q learning/test_base_fence.py
"""
import json
import math
from pathlib import Path
import sys

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim')]
from real_arm import BaseFence   # noqa: E402

RUNS = Path.home()/'waffle_mpx/learning_runs'
PUSH = RUNS/'patrol-1207-184648/item1-1/v9-1/trace.jsonl'     # v9 crept 49 cm, turned -50 deg, pushed the can


def drive(commands, fence, dt=1/7.5, tau=.35, start=(1., 2., .5)):
    """Unicycle with a first-order lag behind its commands (the real base: ~0.5 s to 75 %)."""
    pose, vel = np.array(start, float), np.zeros(2)
    fence.start(pose)
    for c in commands:
        sent = fence.limit(c, pose)
        vel += (np.asarray(sent) - vel)*min(1., dt/tau)
        pose += np.array([vel[0]*math.cos(pose[2]), vel[0]*math.sin(pose[2]), vel[1]])*dt
    return pose


def test_forward_stops_at_the_fence_and_reverse_stays_free():
    f = BaseFence(.25, math.radians(20))
    drive([(.07, 0.)]*150, f)
    assert .23 < f.forward <= .255 and f.at_limit
    assert f.limit((.05, 0.), (1. + .25*math.cos(.5), 2. + .25*math.sin(.5), .5)) == (0., 0.)
    assert f.limit((-.03, 0.), (1., 2., .5)) == (-.03, 0.)


def test_turn_stops_either_way_and_turning_back_is_free():
    f = BaseFence(.25, math.radians(20))
    drive([(0., -.2)]*200, f)
    assert -math.radians(23) < f.turn < -math.radians(17)
    assert f.limit((0., -.1), (1., 2., .5 - math.radians(21)))[1] == 0.
    assert f.limit((0., +.1), (1., 2., .5 - math.radians(21)))[1] == .1


def test_the_push_run_would_have_stopped_at_30_cm_and_20_deg():
    if not PUSH.exists():
        pytest.skip('patrol 18:46 trace not on this machine')
    rows = [json.loads(line) for line in PUSH.open()]
    commands = [r['action'][:2] for r in rows if r.get('action')]
    f = BaseFence(.30, math.radians(20))
    drive(commands, f)
    assert f.forward <= .305
    assert abs(f.turn) <= math.radians(21)
    free = BaseFence(math.inf, math.inf)
    drive(commands, free)
    assert free.forward > .35 and abs(free.turn) > math.radians(30)     # what the student asked for


def test_the_patrol_grasp_that_worked_is_not_fenced():
    """Patrol 19:20: upright can, v9 drove 27 cm from the 20 cm stop-short hand-over before it started down."""
    run = RUNS/'patrol-1207-191909/item1-1/v9-1/trace.jsonl'
    if not run.exists():
        pytest.skip('patrol 19:20 trace not on this machine')
    rows = [json.loads(line) for line in run.open()]
    f = BaseFence(.30, math.radians(20))
    pose = np.zeros(3)            # the base as odometry measured it (the carpet ignores the slowest commands)
    f.start(pose)
    for a, b in zip(rows[:-1], rows[1:]):
        v, w = a['state'][:2]
        sent = f.limit(a['action'][:2], pose)
        assert not any(f.clipped), (b['time'] - rows[0]['time'], f.forward, sent)
        dt = b['time'] - a['time']
        pose = pose + np.array([v*math.cos(pose[2]), v*math.sin(pose[2]), w])*dt
    assert .25 < f.forward < .29
