"""Offline checks of the mission's recovery paths with a stand-in robot (no ROS):
python3 -m pytest -q learning/test_mission_search.py

  back_off      straight reverse only where the footprint keeps clear of the map walls
  grasp_at      a failed dock backs off and looks again instead of a Nav2 goal to where the robot already is
  zone_search   after a zone fails twice: look round here, then from the patrol stop nearest the zone
  keepout       items seen and not in a bin become Nav2 keepout discs (with the taped zones)
"""
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(HERE.parent/'tools')]
import mission as M              # noqa: E402
import patrol as P               # noqa: E402
from test_patrol import box_map  # noqa: E402


class Robot:
    """Base pose in the map, straight drives and Nav2 goals recorded."""

    def __init__(self, pose=(1., 1., 0.)):
        self.pose = np.array(pose, float)
        self.calls = []

    def map_pose(self):
        return self.pose.copy()

    def wait_map_pose(self, *_):
        return self.pose.copy()

    def straight(self, d, label):
        self.calls.append(('straight', round(d, 3)))
        self.pose[:2] += d*np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])

    def navigate(self, goal, label, **_):
        self.calls.append(('navigate', tuple(round(float(v), 3) for v in goal[:2])))
        self.pose = np.array(goal, float)
        return True, 'ok'

    def wait_data(self, *_):
        pass

    def move_arm(self, *_):
        pass


def test_back_off_takes_the_longest_reverse_that_fits():
    m = box_map()                                  # inner 2.3 x 1.9 m, walls at x = 0 / 2.3
    room = M.room(m)
    free = Robot((1.0, 1.0, 0.))
    assert M.back_off(free, room, M.RELOOK_BACKS, 'test') == .20
    assert free.calls == [('straight', -.2)]
    gap = lambda x: P.footprint_gap((x, 1., 0.), m, room['field'], room['floor'])   # noqa: E731
    near = Robot((.45, 1.0, 0.))                   # wall 0.45 m behind the centre
    d = M.back_off(near, room, M.RELOOK_BACKS, 'test')
    assert 0. < d < .20
    assert gap(.45 - d) >= P.UNBLOCK_WALL
    assert all(gap(.45 - longer) < P.UNBLOCK_WALL for longer in M.RELOOK_BACKS if longer > d)
    wall = Robot((.30, 1.0, 0.))
    assert M.back_off(wall, room, M.RELOOK_BACKS, 'test') == 0. and wall.calls == []


def test_failed_dock_backs_off_instead_of_turning_on_the_spot(monkeypatch):
    robot = Robot((1.0, 1.0, 0.))
    monkeypatch.setattr(M, 'run_precise_dock', lambda *a, **k: 1)
    with tempfile.TemporaryDirectory() as d:
        log = Path(d)
        args = SimpleNamespace(room=M.room(box_map()))
        out = M.grasp_at(args, robot, None, (1.4, 1.0), (1.0, 1.0, 0.), 'zone2', log/'zone2', log,
                         refuse=lambda xy: None)
    assert out is None
    assert robot.calls == [('straight', -.2)]          # no Nav2 goal to the pose it stood on


def test_zone_search_moves_to_a_new_stop_when_nothing_is_found_here(monkeypatch):
    m = box_map()
    plan = P.plan_stops(m, (.5, .5))
    robot = Robot((.5, .5, 0.))
    known, scans, kept = [], [], []

    def scan_stop(robot_, m_, plan_, known_, refuse, out_dir, events, where, detector=None, focus=None, far_out=None):
        scans.append(where)
        if len(scans) == 1:
            return []                                  # nothing where the zone failed
        entry = dict(id=1, centre=np.array([1.6, 1.2]), state='pending', item='pet_bottle', pose='lying', dist=.6)
        known_.append(entry)
        return [entry]

    def collect_item(args, robot_, arena, m_, plan_, t, known_, bins, log):
        t['state'], t['result'] = 'collected', dict(complete=True)

    monkeypatch.setattr(M, 'scan_stop', scan_stop)
    monkeypatch.setattr(M, 'collect_item', collect_item)
    zone_centre = np.array([1.7, 1.3])
    with tempfile.TemporaryDirectory() as d:
        s = SimpleNamespace(args=None, robot=robot, arena=None, m=m, plan=plan, known=known, bins={}, refuse=None,
                            log=Path(d), detector=None, stops_used=set(), zone_centre=lambda n: zone_centre,
                            keepout=lambda label, extra=(): kept.append([tuple(k['centre']) for k in known
                                                                         if k['state'] == 'pending']))
        out = M.zone_search(s, 'zone2', Path(d)/'zone2')
    assert len(scans) == 2 and out['spots'] == 2 and out['complete']
    assert [c['id'] for c in out['collected']] == [1]
    nearest = min(range(len(plan['stops'])), key=lambda k: np.linalg.norm(plan['stops'][k] - zone_centre))
    assert s.stops_used == {nearest}
    assert ('navigate', tuple(np.round(plan['stops'][nearest], 3))) in robot.calls
    assert [(1.6, 1.2)] in kept                       # the item was a keepout disc while it was on the floor


def test_keepout_points_items_on_the_floor_and_new_pi_tracks():
    known = [dict(centre=[1., 1.], state='pending'), dict(centre=[2., 1.], state='collected'),
             dict(centre=[1., 2.], state='failed')]
    tracks = [dict(xy=[1.05, 1.0], confirmed=True), dict(xy=[.5, .5], confirmed=True), dict(xy=[.3, .3], confirmed=False)]
    pts = [tuple(np.round(p, 2)) for p in P.keepout_points(known, tracks)]
    assert pts == [(1., 1.), (1., 2.), (.5, .5)]


def test_keepout_mask_has_the_item_discs_and_the_zones():
    from PIL import Image
    m = box_map()
    zone = np.zeros(m['shape'], bool)
    zone[5:8, 5:8] = True
    with tempfile.TemporaryDirectory() as d:
        path = P.write_item_keepout(m, [(1.0, 1.0)], Path(d)/'k.yaml', extra=zone)
        img = np.asarray(Image.open(path.with_suffix('.pgm')))
    assert (img[zone] == 0).all()
    from mission_geometry import map_to_pixel
    col, row = map_to_pixel(m, np.array([[1.0, 1.0], [1.0 + P.KEEPOUT_RADIUS + .06, 1.0]]))
    assert img[row[0], col[0]] == 0 and img[row[1], col[1]] == 254
