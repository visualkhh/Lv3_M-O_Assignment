"""Offline checks of the lidar corridor check (python3 -m pytest learning/test_drive_guard.py)."""
from pathlib import Path
import sys
from types import SimpleNamespace

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent/'sim'), str(HERE.parent/'tools')]
import drive_guard as DG         # noqa: E402
import mission_geometry as G     # noqa: E402


def test_corridor_front_and_back():
    pts = np.array([[.10, 0.], [.30, .18], [.30, .20], [.45, 0.], [-.25, 0.], [.05, 0.]])
    fwd = DG.corridor(pts, 1, .20)
    assert fwd.tolist() == [True, True, False, False, False, False]     # 0.45 > 0.125 + 0.20 + 0.10
    back = DG.corridor(pts, -1, .10)
    assert back.tolist() == [False, False, False, False, True, False]


def _box_map():
    """1 x 1 m map, 1 cm cells, a wall along x = 0.5."""
    occ = np.zeros((100, 100), bool)
    occ[:, 50] = True
    return dict(occ=occ, free=~occ, res=.01, origin=np.array([0., 0.]), shape=occ.shape)


def test_unmapped_points():
    m = _box_map()
    field = G.distance_field(m)
    pts = np.array([[.52, .5], [.60, .5], [.30, .5], [2., 2.]])
    assert DG.unmapped(pts, m, field).tolist() == [False, True, True, False]


class FakeGuard(DG.LidarGuard):
    """No ROS: scans come from a list, one per spin; base_footprint = scan frame = map."""
    def __init__(self, scans, wait=1.):
        self.tf, self.wait, self.log, self.warned = None, wait, lambda *_: None, set()
        self.m = self.field = None
        self.queue = list(scans)
        self.scan = None
        self.feed()

    def feed(self):
        if self.queue:
            pts = self.queue.pop(0)
            ang = np.arctan2(pts[:, 1], pts[:, 0]) if len(pts) else np.zeros(0)
            msg = SimpleNamespace(ranges=[], header=SimpleNamespace(frame_id='base_footprint'), range_min=.05,
                                  range_max=12., angle_min=0., angle_increment=1., pts=pts, ang=ang)
            self.scan = (DG.time.monotonic(), msg)

    def _transform(self, target, source):
        return G.SE2()


@pytest.fixture(autouse=True)
def points_from_fake(monkeypatch):
    monkeypatch.setattr(DG, 'scan_points', lambda msg: msg.pts)


def _run(guard, v=.05, remaining=.3, ignore=None):
    stops = []
    spin = lambda s: guard.feed()            # noqa: E731
    return guard.hold(v, remaining, spin, lambda: stops.append(1), 'test', ignore), stops


def test_clear_corridor_drives_on():
    g = FakeGuard([np.array([[1., 0.], [.2, .5]])])
    assert _run(g) == (0., [])


def test_box_stops_then_drives_on_when_removed():
    box = np.array([[.3, y] for y in np.linspace(-.05, .05, 8)])
    g = FakeGuard([box, box, np.zeros((0, 2)), np.zeros((0, 2)), np.zeros((0, 2))], wait=5.)
    waited, stops = _run(g)
    assert waited >= 0 and stops


def test_box_that_stays_raises():
    box = np.array([[.3, y] for y in np.linspace(-.05, .05, 8)])
    g = FakeGuard([box]*1000, wait=.3)
    with pytest.raises(DG.Blocked):
        _run(g)


def test_turning_on_the_spot_is_not_checked():
    box = np.array([[.3, y] for y in np.linspace(-.05, .05, 8)])
    assert _run(FakeGuard([box]), v=0.)[0] == 0.


def test_reverse_ignores_what_is_ahead():
    box = np.array([[.3, y] for y in np.linspace(-.05, .05, 8)])
    assert _run(FakeGuard([box]), v=-.05)[1] == []


def test_the_item_driven_to_does_not_stop_the_base():
    # Upright PET (taller than the scan plane) 22 cm ahead at the docking pose: its near face is in the corridor.
    pet = np.array([[.22 - .027*np.cos(a), .027*np.sin(a)] for a in np.linspace(-1., 1., 7)])
    assert _run(FakeGuard([pet]*1000, wait=.3), remaining=.05, ignore=(.22, 0.)) == (0., [])
    with pytest.raises(DG.Blocked):
        _run(FakeGuard([pet]*1000, wait=.3), remaining=.05)
    # Something else beside it still stops the base.
    box = np.array([[.25, y] for y in np.linspace(.11, .16, 6)])
    with pytest.raises(DG.Blocked):
        _run(FakeGuard([np.vstack([pet, box])]*1000, wait=.3), remaining=.05, ignore=(.22, 0.))
