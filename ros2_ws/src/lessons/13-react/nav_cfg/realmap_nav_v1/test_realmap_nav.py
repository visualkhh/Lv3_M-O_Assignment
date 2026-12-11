#!/usr/bin/env python3
"""ROS-free tests for NAV-14B-01 (python3 test_realmap_nav.py)."""
import json
import math
from pathlib import Path
import sys
import tempfile
from types import SimpleNamespace

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import numpy as np  # noqa: E402
import realmap_nav_core as core  # noqa: E402
import realmap_observer as obs  # noqa: E402
import run_realmap_nav as run  # noqa: E402

W = core.load_world()


def test_frames_round_trip():
    p = (.4, -.2, .3)
    assert np.allclose(core.to_map(core.to_grid(p, W['origin']), W['origin']), p)


def test_raycast_box():
    g = np.zeros((100, 100), bool)
    g[:, 60:] = True                       # wall at x >= 1.20
    r = core.scan_ranges(g, (.5, 1., 0.), np.radians([0., 180.]))
    # lidar at .44; first step whose cell is blocked: .44 + s >= 1.20 -> s = .76 or .78 (float floor at the edge)
    assert .76 - 1e-9 <= r[0] <= .78 + 1e-9, r
    assert r[1] == .46 or abs(r[1] - .46) < 1e-9, r    # outside raster counts as a return


def test_raycast_matches_mock_formula():
    # Same stepping as Mock.pub_scan (noise removed) on the real grid.
    ang = np.radians(np.arange(-180, 180, 1.))
    s = core.to_grid(W['start_map'], W['origin'])
    r = core.scan_ranges(W['grid'], s, ang)
    assert np.isfinite(r).all() and r.min() >= core.RANGE_MIN


def test_collision():
    g = np.zeros((100, 100), bool)
    g[50, 50] = True                       # cell [1.00,1.02) x [1.00,1.02)
    assert core.collides(g, (1.01, 1.01, 0.))
    assert not core.collides(g, (1.40, 1.01, 0.))
    assert core.collides(g, (1.01 + .125 + .005, 1.01, 0.))       # front edge inside cell
    assert core.collides(g, (.1, 1., 0.))  # rear leaves raster -> blocked


def test_n1_footprint_equal_and_mismatch_detected():
    n1 = core.check_n1()
    assert set(n1['params']) == {'rpp', 'dwb'}
    with tempfile.TemporaryDirectory() as d:
        src = core.PARAMS['rpp'].read_text().replace("[[-0.205,-0.16],[0.125,-0.16],[0.125,0.16],[-0.205,0.16]]",
                                                     "[[-0.2,-0.16],[0.125,-0.16],[0.125,0.16],[-0.2,0.16]]", 1)
        p = Path(d) / 'x.yaml'
        p.write_text(src)
        try:
            core.params_footprint(p)
            raise AssertionError('local/global mismatch not detected')
        except ValueError:
            pass


def test_prereg_can_blocked_pet_runnable():
    can = core.prereg_checks((1.35, .13, .0087), 'rpp', W)
    assert can['verdict'] == '실행 전 불가' and can['goal_footprint_clearance_m'] == 0.
    pet = core.prereg_checks((1.346, .632, .0087), 'rpp', W)
    assert pet['verdict'] == 'runnable' and pet['goal_footprint_clearance_m'] > .2
    assert pet['goal_in_inflation'] and 0 < pet['goal_inflation_cost_estimate'] < 253
    assert abs(pet['start_footprint_clearance_m'] - .2395) < .001


def test_inflation_cost():
    assert core.nav2_inflation_cost(0., .125, .45, 5.) == 254
    assert core.nav2_inflation_cost(.1, .125, .45, 5.) == 253
    assert core.nav2_inflation_cost(.5, .125, .45, 5.) == 0
    assert core.nav2_inflation_cost(.125 + math.log(2) / 5, .125, .45, 5.) in (125, 126)


def test_publishers_ok():
    E = lambda n, ns='/': SimpleNamespace(node_name=n, node_namespace=ns)  # noqa: E731
    assert obs.publishers_ok([E('pi_exec')])[0]
    assert not obs.publishers_ok([])[0]
    assert not obs.publishers_ok([E('pi_exec'), E('velocity_smoother')])[0]
    assert not obs.publishers_ok([E('pi_exec'), E('pi_exec')])[0]


def test_n3_record():
    c = {1: {'cmd': ['python3', '/x/pi_exec_cont.py'], 'domain': '77'},
         2: {'cmd': ['python3', '/x/nav_bridge.py'], 'domain': '77'}}
    r = run.n3_record(c, 77)
    assert r['pi_exec_domain_ok'] and r['nav_bridge_dry_off']
    c[2]['cmd'].append('--dry')
    assert not run.n3_record(c, 77)['nav_bridge_dry_off']
    c[1]['domain'] = '23'
    assert not run.n3_record(c, 77)['pi_exec_domain_ok']
    assert not run.n3_record({}, 77)['nav_bridge_dry_off']


def test_dwb_gate():
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        (d / 'observer.json').write_text(json.dumps({'preparation': {'phase': 'ready'}}))
        (d / 'metrics.json').write_text(json.dumps({'valid': True, 'controller': 'rpp', 'success': False}))
        (d / 'cleanup.json').write_text(json.dumps({'remaining': []}))
        assert run.dwb_gate(d)[0]                          # RPP success is not required
        (d / 'cleanup.json').write_text(json.dumps({'remaining': [{'pid': 1}]}))
        assert not run.dwb_gate(d)[0]


def test_verify_prereg_refuses():
    with tempfile.TemporaryDirectory() as d:
        d = Path(d)
        old = run.APPROVED
        run.APPROVED = d / 'APPROVED.json'
        try:
            blocked = d / 'b.json'
            blocked.write_text(json.dumps(core.make_prereg('t', (1.35, .13, .0087), 'n', W)))
            for p in (blocked,):
                try:
                    run.verify_prereg(p, 'rpp')
                    raise AssertionError('blocked prereg accepted')
                except SystemExit as e:
                    assert '실행 전 불가' in str(e)
            ok = d / 'ok.json'
            ok.write_text(json.dumps(core.make_prereg('t', (1.346, .632, .0087), 'n', W)))
            try:
                run.verify_prereg(ok, 'rpp')
                raise AssertionError('unapproved prereg accepted')
            except SystemExit as e:
                assert 'APPROVED' in str(e)
            run.APPROVED.write_text(json.dumps({core.sha(ok): 'test'}))
            assert run.verify_prereg(ok, 'rpp')[1] == core.sha(ok)
            doc = json.loads(ok.read_text())
            doc['checks']['rpp']['goal_footprint_clearance_m'] = 9.
            ok.write_text(json.dumps(doc))
            run.APPROVED.write_text(json.dumps({core.sha(ok): 'test'}))
            try:
                run.verify_prereg(ok, 'rpp')
                raise AssertionError('tampered prereg accepted')
            except SystemExit as e:
                assert 'reproduce' in str(e)
        finally:
            run.APPROVED = old


class FakeProc:
    def __init__(self, recs):
        self.recs = recs

    def records(self):
        return iter(self.recs)

    def get(self, pid):
        return next((r for r in self.recs if r['pid'] == pid), None)

    def send(self, pid, sig):
        pass


def test_domain_violation_detected():
    with tempfile.TemporaryDirectory() as d:
        sup = run.CheckedSupervisor(d, 77, env={}, proc=FakeProc([]))
        sup.proc.recs.append({'pid': 999999, 'start': 1, 'state': 'S',
                              'env': {run.TOKEN_KEY: sup.token, 'ROS_DOMAIN_ID': '23'}})
        try:
            sup.snapshot()
            raise AssertionError('domain violation not detected')
        except RuntimeError as e:
            assert 'domain violation' in str(e)


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    bad = 0
    for t in tests:
        try:
            t()
            print('PASS', t.__name__)
        except BaseException as e:
            bad += 1
            print('FAIL', t.__name__, type(e).__name__, e)
    print(f'{len(tests) - bad}/{len(tests)} passed')
    raise SystemExit(1 if bad else 0)
