"""Offline checks of the mission's recovery paths with a stand-in robot (no ROS):
python3 -m pytest -q learning/test_mission_search.py

  back_off      straight reverse only where the floor behind keeps clear of the map walls and the floor items
  grasp_at      a failed dock or a missed grasp backs off (checked) and looks again instead of a Nav2 goal to
                where the robot already is
  leave_bin     a reverse out of the bin stopped by the lidar guard ends there; the mission goes on
  zone_search   after a zone fails twice: look round here, then from the patrol stop nearest the zone
  keepout       items seen and not in a bin become Nav2 keepout discs (with the taped zones)
  ask at once   a look round asks about each new item when it sees it; 'now' collects it, then the headings left
"""
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(HERE.parent/'tools')]
import drive_guard as DG         # noqa: E402
import mission as M              # noqa: E402
import mission_geometry as G     # noqa: E402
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

    def turn_by(self, angle, label):
        self.calls.append(('turn', round(angle, 3)))
        self.pose[2] += angle

    def wait_data(self, *_):
        pass

    def move_arm(self, *_, **__):
        pass

    def arm_near(self, *_, **__):
        return False

    def fold_arm(self, *_, **__):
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


def test_back_off_keeps_off_items_on_the_floor_and_ignores_a_bin_in_front():
    """The lidar guard lets mapped walls / bins pass and floor items are below it: back_off checks the floor behind."""
    m = box_map()
    items = [np.array([.55, 1.0])]                 # a lying can behind the robot (rear edge at x 0.795)
    room = M.room(m, lambda: items)                # read at each check
    r = Robot((1.0, 1.0, 0.))
    assert M.back_off(r, room, M.RELOOK_BACKS, 'test') == .10      # 20 / 15 cm would come within 13 cm of it
    items[:] = [np.array([.62, 1.0])]
    r = Robot((1.0, 1.0, 0.))
    assert M.back_off(r, room, M.RELOOK_BACKS, 'test') == 0. and r.calls == []
    # After a bin drop the footprint front overlaps the bin: only the floor the base backs onto counts.
    front = Robot((2.3 - .10, 1.0, 0.))
    assert P.footprint_gap(tuple(front.pose), m, room['field'], room['floor']) < 0.
    assert M.back_off(front, room, (M.CLEAR_BACK, .10, .05), 'test') == M.CLEAR_BACK
    # drive_gap looks the way the base goes: an item ahead blocks a forward shift, not a reverse.
    ahead = [np.array([1.0 + .125 + .05, 1.0])]
    pose = (1.0, 1.0, 0.)
    assert P.drive_gap(pose, .10, m, room['field'], room['floor'], ahead) < P.UNBLOCK_WALL
    assert P.drive_gap(pose, -.10, m, room['field'], room['floor'], ahead) >= P.UNBLOCK_WALL


def test_missed_grasp_backs_off_like_a_failed_dock(monkeypatch):
    """A missed grasp reversed 20 cm unchecked (RETRY_BACK): now the same checked back-off as a failed dock."""
    robot = Robot((.45, 1.0, 0.))                  # wall 0.45 m behind the centre: 20 cm does not fit
    robot.open_gripper = lambda *a, **k: 0.
    monkeypatch.setattr(M, 'run_precise_dock', lambda *a, **k: 0)
    monkeypatch.setattr(M, 'docked_record', lambda d: dict(item='can', instruction='pick up the can'))
    monkeypatch.setattr(M, 'run_student', lambda *a, **k: 0)
    monkeypatch.setattr(M, 'holding', lambda r: (False, -.0055, .01))
    with tempfile.TemporaryDirectory() as d:
        log = Path(d)
        args = SimpleNamespace(room=M.room(box_map()), student='v11', ask_hold=False)
        out = M.grasp_at(args, robot, None, (.9, 1.0), (.45, 1.0, 0.), 'item1', log/'item1', log,
                         refuse=lambda xy: None)
        steps = [json.loads(line) for line in (log/'mission.jsonl').read_text().splitlines()]
    assert out is None
    backs = [c for c in robot.calls if c[0] == 'straight']
    assert len(backs) == 1 and -.20 < backs[0][1] < 0.
    assert [s['back'] for s in steps if s['step'] == 'grasp-back'] == [-backs[0][1]]


class StoppedRobot(Robot):
    """Its reverse out of the bin is stopped by the lidar guard (drive_guard.Blocked) after `moved` m."""

    def __init__(self, pose, moved=.04):
        super().__init__(pose)
        self.moved = moved

    @property
    def s(self):
        return dict(odom=(0., self.pose.copy()))

    def map_T_odom(self):
        return G.SE2(0., 0., 0.)

    def stop(self, label):
        self.pose[:2] -= self.moved*np.array([math.cos(self.pose[2]), math.sin(self.pose[2])])
        raise DG.Blocked(f'{label}: 라이다 통로 막힘 (5점이 10초 넘게 남아 있음)')

    def retrace(self, trail, label, **plan):
        self.calls.append(('retrace', plan.get('keep')))
        self.stop(label)

    def straight(self, d, label):
        self.calls.append(('straight', round(d, 3)))
        self.stop(label)


def test_a_stopped_reverse_out_of_the_bin_does_not_end_the_mission():
    """2026-12-10 21:17: an upright PET behind the robot stopped the retrace out of the bin (drive_guard.Blocked) and
    the exception ended the mission with the item already in its bin. Now the reverse ends there and it goes on."""
    m = box_map()
    retrace = StoppedRobot((1.5, 1.0, 0.))
    straight = StoppedRobot((1.5, 1.0, 0.))
    with tempfile.TemporaryDirectory() as d:
        log = Path(d)
        M.leave_bin(SimpleNamespace(room=None), retrace, [(1.2, 1., 0.), (1.35, 1., 0.), (1.5, 1., 0.)], 1, m,
                    'paper_pack', log)
        M.leave_bin(SimpleNamespace(room=None), straight, [(1.5, 1., 0.)], 0, m, 'can', log)   # no way in
        steps = [json.loads(line) for line in (log/'mission.jsonl').read_text().splitlines()]
    assert retrace.calls == [('retrace', 1)] and straight.calls == [('straight', -M.CLEAR_BACK)]
    assert [(s['step'], s['how'], s['moved']) for s in steps] == [('bin-leave', 'blocked', .04)]*2
    assert all('라이다 통로 막힘' in s['detail'] for s in steps)


def test_zone_search_moves_to_a_new_stop_when_nothing_is_found_here(monkeypatch):
    m = box_map()
    plan = P.plan_stops(m, (.5, .5))
    robot = Robot((.5, .5, 0.))
    known, scans, kept = [], [], []

    def scan_stop(robot_, m_, plan_, known_, refuse, out_dir, events, where, detector=None, focus=None, far_out=None,
                  ask=None, progress=None):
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


class Live(dict):
    """robot.s with 'odom' read from the stand-in robot."""

    def __init__(self, robot, **kw):
        super().__init__(**kw)
        self.robot = robot

    def __getitem__(self, key):
        return (0., self.robot.odom.copy()) if key == 'odom' else super().__getitem__(key)


class ScanRobot:
    """Stand-in for a look round: turns in the odom frame, map = odom moved by `offset` (drifts while collecting)."""

    def __init__(self, odom=(1., 1., 0.)):
        self.odom = np.array(odom, float)
        self.offset = np.zeros(3)
        self.depth_moving = 0.
        self.s = Live(self, depth_info=None, color_info=None, joints=(0., np.zeros(5)))
        self.looks = []

    def map_pose(self):
        c, s_ = math.cos(self.offset[2]), math.sin(self.offset[2])
        x, y, h = self.odom
        return np.array([c*x - s_*y + self.offset[0], s_*x + c*y + self.offset[1], math.remainder(h + self.offset[2], math.tau)])

    def wait_map_pose(self, *_):
        return self.map_pose()

    def place(self, pose_map):
        """Put the robot at a map pose (Nav2 back to the round)."""
        c, s_ = math.cos(-self.offset[2]), math.sin(-self.offset[2])
        x, y = pose_map[0] - self.offset[0], pose_map[1] - self.offset[1]
        self.odom = np.array([c*x - s_*y, s_*x + c*y, pose_map[2] - self.offset[2]])

    def turn_by(self, angle, label):
        self.odom[2] += angle

    def __getattr__(self, name):        # move_arm, camera_param, spin, ...: nothing to do
        if name in ('move_arm', 'spin', 'straight'):
            return lambda *a, **k: None
        if name == 'camera_param':
            return lambda *a, **k: 'png'
        if name == 'grab_depth':
            return lambda *a, **k: np.zeros((48, 64))
        if name == 'grab_color':
            return lambda *a, **k: np.zeros((48, 64, 3), np.uint8)
        if name == 'camera_T':
            return lambda: np.eye(4)
        raise AttributeError(name)


def test_round_asks_at_once_collects_then_looks_at_the_headings_left(monkeypatch):
    """Item at map heading 120 deg (4th of 9 looks): asked right after that look, Enter = now; collected; back at the
    spot (odom drifted 5 deg meanwhile) the round goes on with the five map headings left, views 5-9."""
    m = box_map()
    plan = P.plan_stops(m, (.5, .5))
    robot = ScanRobot((1., 1., 0.))
    item_xy = np.array([1. + .6*math.cos(math.radians(120.)), 1. + .6*math.sin(math.radians(120.))])

    def scan_view(depth, rgb, K, T_cam, pose, far=None, detections=None):
        robot.looks.append(round(math.degrees(pose[2])) % 360)
        rel = item_xy - pose[:2]
        items = []
        if abs(math.remainder(math.atan2(rel[1], rel[0]) - pose[2], math.tau)) < math.radians(20.):
            items.append(dict(centre=item_xy.copy(), dist=float(np.linalg.norm(rel)), item='can', pose='upright'))
        return dict(items=items, ignored=[], far=[], level=0., obstacles=np.zeros((0, 2)))

    monkeypatch.setattr(P, 'scan_view', scan_view)
    asked = []
    monkeypatch.setattr('builtins.input', lambda prompt: asked.append(prompt) or '')
    known, collected, backs = [], [], []

    def collect_now():
        for t in known:
            if t.get('now'):
                t['state'] = 'collected'
                collected.append((t['id'], len(robot.looks)))
        robot.offset = np.array([.03, -.02, math.radians(5.)])      # odom drift on the way to the bin
        robot.place((2.0, .4, 1.))

    def back():
        backs.append(len(robot.looks))
        robot.place((1., 1., math.radians(200.)))
        return True

    with tempfile.TemporaryDirectory() as d:
        out = Path(d)/'stop1'
        scan = lambda pr: M.scan_stop(robot, m, plan, known, None, out, Path(d), 'test',   # noqa: E731
                                      ask=M.ask_item, progress=pr)
        new = M.scan_round(scan, collect_now, back, 'test', known)
        views = sorted(int(f.stem[4:]) for f in out.glob('view*.jpg'))
        log = (Path(d)/'mission.jsonl').read_text()
    assert len(asked) == 1 and len(robot.looks) == 9
    assert collected == [(1, 4)] and backs == [4]                  # asked and collected after the 4th look
    assert robot.looks[:4] == [0, 40, 80, 120]
    assert sorted(robot.looks[4:]) == [160, 200, 240, 280, 320]    # the map headings left, despite the drift
    assert views == list(range(1, 10))                             # no view overwritten after the break
    assert [t['id'] for t in new] == [1] and '"answer": "now"' in log


def test_ask_later_or_skip_keeps_the_round_going(monkeypatch):
    t = dict(id=3, item='pet_bottle', pose='lying', dist=.7, state='pending')
    monkeypatch.setattr('builtins.input', lambda prompt: 'l')
    assert M.ask_item(dict(t)) == 'later'
    monkeypatch.setattr('builtins.input', lambda prompt: 's')
    u = dict(t)
    assert M.ask_item(u) == 'skip' and u['state'] == 'skipped'


def test_collect_item_does_not_ask_twice(monkeypatch):
    """An item answered during the round is not asked about again; a retry after a failed approach is."""
    from mission_geometry import SE2

    class NoNav(Robot):
        def navigate(self, goal, label, **_):
            return False, 'blocked'

    m = box_map()
    plan = P.plan_stops(m, (.5, .5))
    t = dict(id=1, centre=np.array([1.5, 1.0]), item='can', pose='upright', dist=.5, seen=1, attempts=0,
             state='pending', approved=True, now=True)
    asked = []
    monkeypatch.setattr('builtins.input', lambda prompt: asked.append(prompt) or '')
    args = SimpleNamespace(auto=False, T=SE2.from_poses((0., 0., 0.), (0., 0., 0.)))
    with tempfile.TemporaryDirectory() as d:
        M.collect_item(args, NoNav((1., 1., 0.)), None, m, plan, t, [t], {}, Path(d))
        assert asked == [] and t['state'] == 'pending' and 'now' not in t
        M.collect_item(args, NoNav((1., 1., 0.)), None, m, plan, t, [t], {}, Path(d))
    assert len(asked) == 1


def test_far_look_drives_closer_while_the_item_is_still_far(monkeypatch):
    """Nav2 stopped 0.91 m from the far can (2026-12-10 18:25): drive straight on to FAR_LOOK, look again, item."""
    m = box_map()
    plan = P.plan_stops(m, (.5, .5))
    robot = Robot((1., .5, 1.4))
    can = np.array([1., 1.41])
    known, scans = [], []

    def scan_stop(robot_, m_, plan_, known_, refuse, out_dir, events, where, detector=None, focus=None, far_out=None,
                  ask=None, progress=None):
        dist = float(np.linalg.norm(can - robot_.pose[:2]))
        scans.append((out_dir.name, round(dist, 3)))
        if dist > P.VIEW_FAR:
            far_out.append(dict(centre=can + (.02, .03), dist=dist, name='can_upright', conf=.9))
            return []
        entry = dict(id=1, centre=can.copy(), state='pending', item='can_slim', pose='upright', dist=dist)
        known_.append(entry)
        return [entry]

    monkeypatch.setattr(M, 'scan_stop', scan_stop)
    with tempfile.TemporaryDirectory() as d:
        new = M.far_look(robot, m, plan, known, None, Path(d)/'far1', Path(d), 'test', None, can)
        log = (Path(d)/'mission.jsonl').read_text()
    assert [n for n, _ in scans] == ['far1', 'far1-closer1']
    assert scans[1][1] < P.VIEW_FAR and [t['id'] for t in new] == [1]
    assert [c[0] for c in robot.calls] == ['turn', 'straight'] and '"far-closer"' in log


def test_far_look_stops_when_nothing_far_is_left(monkeypatch):
    m = box_map()
    plan = P.plan_stops(m, (.5, .5))
    robot = Robot((1., .5, 1.4))
    scans = []
    monkeypatch.setattr(M, 'scan_stop', lambda *a, **k: scans.append(1) or [])
    with tempfile.TemporaryDirectory() as d:
        M.far_look(robot, m, plan, [], None, Path(d)/'far1', Path(d), 'test', None, (1., 1.41))
    assert scans == [1] and robot.calls == []

