"""python3 tools/test_twin_plan.py"""
import json
import math
import sys
import tempfile
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import twin_plan as T


def write_run(root, est, rows, pose=(2., 1., math.pi/2), item='can_slim'):
    (root/'dock').mkdir(parents=True); (root/'v11').mkdir()
    with open(root/'dock/dock.jsonl', 'w') as f:
        f.write(json.dumps(dict(tag='look', est=est)) + '\n')
        f.write(json.dumps(dict(tag='docked', item=item, pose=list(pose), est=None)) + '\n')
    with open(root/'v11/trace.jsonl', 'w') as f:
        for r in rows:
            f.write(json.dumps(r) + '\n')


def test_straight_drive_integrates_along_the_heading():
    rows = [dict(time=k*.1, state=[.1, 0, 0, 0, 0, 0, .02], image=f'{k:05d}.jpg') for k in range(21)]
    track = T.base_track((0., 0., math.pi/2), rows)
    assert np.allclose(track[-1], (0., .2, math.pi/2), atol=1e-9)


def test_gaps_longer_than_half_a_second_are_capped():
    rows = [dict(time=t, state=[.1, 0, 0, 0, 0, 0, .02]) for t in (0., 5.)]
    assert np.allclose(T.base_track((0., 0., 0.), rows)[-1], (.05, 0., 0.))


def test_turn_in_place_changes_only_the_heading():
    rows = [dict(time=k*.1, state=[0, .05, 0, 0, 0, 0, .02]) for k in range(21)]
    track = T.base_track((1., 1., 0.), rows)
    assert np.allclose(track[-1], (1., 1., .1))


def test_base_keeps_its_place_relative_to_the_item():
    est = dict(pose='lying', origin=[2.10, 1.30], axis=[1., 0.], length=.13, height=.054, yaw=0.)
    rows = [dict(time=0., state=[0, 0, 0, .1, .2, .3, .02], image='00000.jpg')]
    with tempfile.TemporaryDirectory() as d:
        write_run(Path(d), est, rows)
        p = T.plan(d, item_at=(1.2, 1.0), heading=0.)
    base = p['frames'][0]['base']
    # real: base (2, 1) facing +y, item centre (2.165, 1.30): 0.30 m ahead and 0.165 m to the right
    ahead = np.array([1.2, 1.0]) - np.array(base[:2])
    assert abs(base[2]) < 1e-9
    assert np.allclose(ahead, (.30, -.165), atol=1e-9)
    rec = p['item_record']
    # lying can along real +x = to the robot's right = sim -y; bottom half a can length from the centre
    assert math.isclose(rec['yaw_deg'], -90., abs_tol=1e-6)
    assert np.allclose((rec['x_m'], rec['y_m']), (1.2, 1.0 + .133/2), atol=1e-9)
    assert rec['pitch_deg'] == 90. and math.isclose(rec['z_m'], .02625 + .0005)
    assert p['frames'][0]['joints'] == [0, .1, .2, .3]


def test_flip_turns_the_item_around():
    est = dict(pose='lying', origin=[0., 0.], axis=[0., 1.], length=.17, height=.05, yaw=0.)
    with tempfile.TemporaryDirectory() as d:
        write_run(Path(d), est, [dict(time=0., state=[0]*7, image='a.jpg')], pose=(0., -.3, math.pi/2), item='pet_bottle')
        a, b = T.plan(d), T.plan(d, flip=True)
    assert math.isclose((a['item_record']['yaw_deg'] - b['item_record']['yaw_deg']) % 360, 180., abs_tol=1e-6)


def test_lying_carton_roll_from_the_measured_height():
    c, ax = np.zeros(2), np.array([1., 0.])
    tall = T.item_record('paper_pack', dict(pose='lying', height=.047), c, ax)
    flat = T.item_record('paper_pack', dict(pose='lying', height=.035), c, ax)
    assert tall['roll_deg'] == 0. and flat['roll_deg'] == 90.
    assert tall['z_m'] > flat['z_m']


if __name__ == '__main__':
    tests = [v for k, v in list(globals().items()) if k.startswith('test_')]
    for t in tests:
        t(); print('PASS', t.__name__)
