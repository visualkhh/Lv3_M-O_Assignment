"""NAV-14B-01 ROS-free core: map B world, Nav2 footprint (N1), ray-cast, collision, prereg (N2).

Frames: map = map file frame (AMCL/Nav2). grid = map - origin (mock world, Mock.occ uses floor(v/RES)).
Mock only. "모의 통과"만 쓰고 팀 평가표 Nav 증빙으로 쓰지 않는다 (Lv3 N5).
"""
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml
from scipy.ndimage import distance_transform_edt, label

HERE = Path(__file__).resolve().parent
NAV_CFG = HERE.parent
LESSON = NAV_CFG.parent
ROOT = LESSON.parents[1]
sys.path.insert(0, str(NAV_CFG / 'compare_dwb_rpp'))
import compare_map  # noqa: E402  (unchanged; exact rectangle/cell clearance)

WORLD = ROOT / 'artifacts/realmap_world_v1/B'
PARAMS = {'rpp': NAV_CFG / 'compare_dwb_rpp/rpp_draft.yaml',
          'dwb': NAV_CFG / 'compare_dwb_rpp/dwb_draft.yaml'}
RES = .02
LIDAR_X = -.06          # base_footprint -> base_scan (Mock static TF)
RANGE_MIN, RANGE_MAX = .12, 3.5
PI_STOP = .30           # pi_exec_cont stop_dist (front +-20 deg)
PI_FRONT_HALF_DEG = 20.
CRITERIA = {'xy_m': .12, 'yaw_rad': .20, 'collision_ticks': 0, 'observation_valid': True}
NOTE_N1 = 'collision footprint = Nav2 params footprint (base rectangle only); drive-pose arm protrusion is NOT modelled'
NOTE_N5 = '모의 통과만 표기. 팀 평가표 Nav(SLAM·Nav·장애물) 증빙으로 쓰지 않는다. 실물 Nav2 근거 아님.'
NOTE_BIN = 'bin 명목 위치(layout fit inverse). strict 도달 근거 아님 (L3-47/L3-48).'
NOTE_CARRY = 'carry gate(R3 외곽 .127·carry_evidence_v3)는 빈 손 Nav2 주행이라 쓰지 않음.'


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def load_world(world=WORLD):
    world = Path(world)
    manifest = json.loads((world / 'manifest.json').read_text())
    for name, digest in manifest['files'].items():
        if sha(world / name) != digest:
            raise ValueError(f'world file changed: {name}')
    grid = np.load(world / 'collision_grid.npy', allow_pickle=False)
    meta = yaml.safe_load((world / 'world.yaml').read_text())
    if grid.dtype != bool or list(grid.shape) != manifest['shape'] or meta['resolution'] != RES:
        raise ValueError('world grid/resolution mismatch')
    if manifest['rules']['unknown'] != 'blocked':
        raise ValueError('unknown must be blocked')
    origin = tuple(float(v) for v in meta['origin'][:2])
    return {'grid': grid, 'origin': origin, 'manifest': manifest,
            'start_map': tuple(manifest['start_map']), 'files': dict(manifest['files'])}


def params_footprint(path):
    """Footprint strings of local+global costmaps; both must exist and be equal."""
    doc = yaml.safe_load(Path(path).read_text())
    prints = []
    for cm in ('local_costmap', 'global_costmap'):
        p = doc[cm][cm]['ros__parameters']
        if 'robot_radius' in p and 'footprint' not in p:
            raise ValueError(f'{cm}: robot_radius without footprint')
        prints.append(np.array(yaml.safe_load(p['footprint']), dtype=float))
    if not np.array_equal(prints[0], prints[1]):
        raise ValueError('local/global footprint differ')
    return prints[0]


def check_n1():
    """Lv3 N1: mock collision footprint == Nav2 params footprint, with SHAs."""
    out = {'mock_footprint': compare_map.FOOTPRINT.tolist(),
           'compare_map_sha256': sha(compare_map.__file__), 'params': {}}
    for kind, path in PARAMS.items():
        fp = params_footprint(path)
        if not np.array_equal(fp, compare_map.FOOTPRINT):
            raise ValueError(f'N1: {kind} params footprint != mock footprint')
        out['params'][kind] = {'path': str(path.relative_to(ROOT)), 'sha256': sha(path),
                               'footprint': fp.tolist()}
    out['note'] = NOTE_N1
    return out


def costmap_params(path):
    doc = yaml.safe_load(Path(path).read_text())
    g = doc['global_costmap']['global_costmap']['ros__parameters']
    loc = doc['local_costmap']['local_costmap']['ros__parameters']
    infl = g['inflation_layer']
    return {'inflation_radius': float(infl['inflation_radius']),
            'cost_scaling_factor': float(infl['cost_scaling_factor']),
            'local_resolution': float(loc['resolution']), 'global_resolution': float(g['resolution']),
            'track_unknown_space': bool(g.get('track_unknown_space', False)),
            'allow_unknown': bool(doc['planner_server']['ros__parameters']
                                  ['GridBased'].get('allow_unknown', True))}


def to_grid(pose, origin):
    return (pose[0] - origin[0], pose[1] - origin[1], pose[2])


def to_map(gpose, origin):
    return (gpose[0] + origin[0], gpose[1] + origin[1], gpose[2])


def collides(grid, gpose):
    """Exact footprint polygon vs blocked cell boxes; outside raster is blocked; touching counts."""
    return compare_map.clearance(grid, RES, gpose, cap=1e-6) <= 0.


def footprint_clearance(grid, gpose, cap=.8):
    return compare_map.clearance(grid, RES, gpose, cap=cap)


def scan_ranges(grid, gpose, angles, range_min=RANGE_MIN, range_max=RANGE_MAX):
    """Noise-free grid ray-cast from base_scan, same stepping as Mock.pub_scan. inf = no return."""
    x, y, th = gpose
    sx, sy = x + LIDAR_X * math.cos(th), y + LIDAR_X * math.sin(th)
    steps = np.arange(range_min, range_max, RES)
    a = np.asarray(angles, dtype=float) + th
    xs = sx + np.outer(np.cos(a), steps)
    ys = sy + np.outer(np.sin(a), steps)
    r = np.floor(ys / RES).astype(int)
    c = np.floor(xs / RES).astype(int)
    inside = (r >= 0) & (c >= 0) & (r < grid.shape[0]) & (c < grid.shape[1])
    hit = np.ones_like(inside)
    hit[inside] = grid[r[inside], c[inside]]
    first = np.where(hit.any(axis=1), hit.argmax(axis=1), -1)
    return np.where(first >= 0, steps[np.clip(first, 0, None)], np.inf)


def pi_front_min(grid, gpose):
    ang = np.radians(np.arange(-PI_FRONT_HALF_DEG, PI_FRONT_HALF_DEG + .5, 1.))
    return float(np.min(scan_ranges(grid, gpose, ang)))


def nav2_inflation_cost(d, inscribed, radius, factor):
    """Nav2 InflationLayer cost for centre distance d to nearest obstacle (no footprint)."""
    if d <= 0:
        return 254
    if d <= inscribed:
        return 253
    if d > radius:
        return 0
    return int(252 * math.exp(-factor * (d - inscribed)))


def connected(free, a, b):
    lab, _ = label(free)
    return bool(free[a] and free[b] and lab[a] == lab[b])


def cell(gpose):
    return int(math.floor(gpose[1] / RES)), int(math.floor(gpose[0] / RES))


def prereg_checks(goal_map, controller='rpp', world=None):
    """Lv3 N2 pre-run checks. Any blocking failure -> verdict '실행 전 불가' (do not run)."""
    w = world or load_world()
    grid, origin = w['grid'], w['origin']
    cp = costmap_params(PARAMS[controller])
    fp = compare_map.FOOTPRINT
    inscribed = float(min(np.abs(fp[:, 0]).min(), np.abs(fp[:, 1]).min()))
    circumscribed = float(np.linalg.norm(fp, axis=1).max())
    s, g = to_grid(w['start_map'], origin), to_grid(goal_map, origin)
    edt = distance_transform_edt(~grid) * RES
    d_goal = float(edt[cell(g)])
    blocking, warnings = [], []
    start_clr, goal_clr = footprint_clearance(grid, s), footprint_clearance(grid, g)
    if start_clr <= 0:
        blocking.append('start footprint overlaps blocked/unknown cells')
    if goal_clr <= 0:
        blocking.append('goal footprint overlaps blocked/unknown cells (clearance 0)')
    elif goal_clr < cp['local_resolution']:
        warnings.append(f'goal clearance {goal_clr:.3f} < local costmap cell {cp["local_resolution"]} (quantisation risk)')
    if cp['allow_unknown'] or not cp['track_unknown_space']:
        warnings.append('planner unknown handling differs from unknown=blocked grid')
    inscribed_free = edt > inscribed
    conn_inscribed = connected(inscribed_free, cell(s), cell(g))
    conn_circ = connected(edt > circumscribed + math.sqrt(2) * RES, cell(s), cell(g))
    if not conn_inscribed:
        blocking.append('start/goal not connected for inscribed-radius centre (planner cannot path)')
    if not conn_circ:
        warnings.append('not connected for circumscribed disk: in-place rotation not guaranteed along route')
    front = pi_front_min(grid, g)
    if front < PI_STOP:
        blocking.append(f'Pi front-stop: front range at goal {front:.3f} < {PI_STOP} (forward approach blocked)')
    return {
        'goal_map': list(goal_map), 'start_map': list(w['start_map']), 'controller': controller,
        'start_footprint_clearance_m': start_clr, 'goal_footprint_clearance_m': goal_clr,
        'start_clearance_note': 'unknown=blocked grid; single-pose sample',
        'goal_centre_dist_to_blocked_m': d_goal,
        'goal_in_inflation': d_goal < cp['inflation_radius'],
        'goal_inflation_cost_estimate': nav2_inflation_cost(d_goal, inscribed, cp['inflation_radius'],
                                                            cp['cost_scaling_factor']),
        'inscribed_radius_m': inscribed, 'circumscribed_radius_m': circumscribed,
        'connected_inscribed_centre': conn_inscribed, 'connected_circumscribed_disk': conn_circ,
        'pi_front_min_at_goal_m': front, 'costmap': cp,
        'blocking': blocking, 'warnings': warnings,
        'verdict': 'runnable' if not blocking else '실행 전 불가'}


def make_prereg(label_, goal_map, note, world=None):
    w = world or load_world()
    doc = {'schema': 'nav14b_prereg_v1', 'label': label_, 'goal_note': note,
           'criteria': CRITERIA, 'runs': 'RPP 1회 -> (준비 ready·관측 valid·잔류 0일 때만) DWB 1회, 재실행·튜닝 없음',
           'n1': check_n1(),
           'world': {'path': str(WORLD.relative_to(ROOT)), 'files': w['files']},
           'checks': {k: prereg_checks(goal_map, k, w) for k in ('rpp', 'dwb')},
           'notes': [NOTE_BIN, NOTE_CARRY, NOTE_N5,
                     'N4: 실패를 (i) 수거함 명목 기하 (ii) 미지=막힘 가장자리 (iii) 제어기로 나눌 근거가 없으면 미분류']}
    verdicts = {doc['checks'][k]['verdict'] for k in doc['checks']}
    doc['verdict'] = 'runnable' if verdicts == {'runnable'} else '실행 전 불가'
    return doc
