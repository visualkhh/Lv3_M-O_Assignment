#!/usr/bin/env python3
"""NAV-14B-01: one bounded Nav2 mock run on map B (domain 77/78 only). Default prints the plan.

  prereg  : python3 run_realmap_nav.py prereg --label pet_v1 --goal 1.346 .632 .0087 --note '...'
  plan    : python3 run_realmap_nav.py plan --prereg <file> --controller rpp
  run     : python3 run_realmap_nav.py run --prereg <file> --controller rpp
            python3 run_realmap_nav.py run --prereg <file> --controller dwb --after <rpp out dir>

A run needs: prereg verdict 'runnable', prereg SHA listed in APPROVED.json (written only after Lv3),
recomputed checks identical, no GPU compute process, domain empty, `ros2 node list` empty.
Path: Nav2 -> /nav_cmd_vel -> nav_bridge -> /robot_task -> mock Pi (pi_exec) -> /cmd_vel -> mock.
Cleanup: own token/PGID only (compare_runtime.Supervisor), never by name.
"""
import argparse
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import sys
import time
import uuid

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / 'compare_dwb_rpp'))
import realmap_nav_core as core  # noqa: E402
from compare_metrics import assess  # noqa: E402
from compare_runtime import Supervisor, TOKEN_KEY  # noqa: E402

OUTPUT_ROOT = core.ROOT / 'artifacts/nav14b_v1'
APPROVED = OUTPUT_ROOT / 'APPROVED.json'


def sha_text(s):
    return hashlib.sha256(s.encode()).hexdigest()


def commands(kind, out, prereg):
    py = sys.executable
    start, goal = prereg['checks'][kind]['start_map'], prereg['checks'][kind]['goal_map']
    return [
        ('mock', [py, str(HERE / 'realmap_mock.py'), '--truth', str(out / 'truth.jsonl')]),
        ('pi', [py, str(core.LESSON / 'pi_exec_cont.py')]),
        ('nav', ['ros2', 'launch', str(core.LESSON / 'nav2_lab.launch.py'), 'loc:=amcl',
                 f'map:={out}/map/world.yaml', f'params:={core.PARAMS[kind]}']),
        ('observer', [py, str(HERE / 'realmap_observer.py'), '--out', str(out),
                      '--start', *map(str, start), '--goal', *map(str, goal)])]


class CheckedSupervisor(Supervisor):
    """Adds: every token process must carry our domain (else invalid); record cmdlines for N3."""
    def __init__(self, *a, **k):
        super().__init__(*a, **k)
        self.cmdlines = {}
        self.domain_violations = []

    def snapshot(self):
        for r in self.proc.records():
            if r['env'].get(TOKEN_KEY) == self.token:
                dom = r['env'].get('ROS_DOMAIN_ID')
                if dom != str(self.domain):
                    self.domain_violations.append({'pid': r['pid'], 'domain': dom})
                if r['pid'] not in self.cmdlines:
                    try:
                        raw = (Path('/proc') / str(r['pid']) / 'cmdline').read_bytes()
                        self.cmdlines[r['pid']] = {'cmd': [x.decode(errors='replace') for x in raw.split(b'\0') if x],
                                                   'domain': dom}
                    except OSError:
                        pass
        super().snapshot()
        if self.domain_violations:
            raise RuntimeError(f'domain violation (invalid run): {self.domain_violations}')


def n3_record(cmdlines, domain):
    procs = list(cmdlines.values())
    pi = [p for p in procs if any(x.endswith('pi_exec_cont.py') for x in p['cmd'])]
    bridge = [p for p in procs if any(x.endswith('nav_bridge.py') for x in p['cmd'])]
    return {'pi_exec_processes': len(pi), 'pi_exec_domain_ok': bool(pi) and all(p['domain'] == str(domain) for p in pi),
            'nav_bridge_processes': len(bridge),
            'nav_bridge_dry_off': bool(bridge) and not any('--dry' in p['cmd'] for p in bridge),
            'nav_bridge_cmd': [p['cmd'] for p in bridge]}


def gpu_busy():
    try:
        r = subprocess.run(['nvidia-smi', '--query-compute-apps=pid,process_name', '--format=csv,noheader'],
                           capture_output=True, text=True, timeout=15)
    except (OSError, subprocess.TimeoutExpired) as e:
        return f'nvidia-smi failed: {e}'
    if r.returncode:
        return f'nvidia-smi exit {r.returncode}'
    lines = [x for x in r.stdout.splitlines() if x.strip()]
    return f'GPU compute processes: {lines}' if lines else None


def verify_prereg(path, kind):
    path = Path(path)
    prereg = json.loads(path.read_text())
    digest = core.sha(path)
    if prereg.get('verdict') != 'runnable' or prereg['checks'][kind]['verdict'] != 'runnable':
        raise SystemExit(f'실행 전 불가: prereg verdict {prereg.get("verdict")} {prereg["checks"][kind]["blocking"]}')
    approved = json.loads(APPROVED.read_text()) if APPROVED.is_file() else {}
    if digest not in approved:
        raise SystemExit(f'prereg {digest[:8]} not in APPROVED.json (Lv3 approval required)')
    fresh = core.make_prereg(prereg['label'], prereg['checks'][kind]['goal_map'], prereg['goal_note'])
    if json.dumps(fresh, sort_keys=True) != json.dumps(prereg, sort_keys=True):
        raise SystemExit('prereg no longer reproduces from current sources (world/params/footprint changed)')
    return prereg, digest


def dwb_gate(after):
    after = Path(after)
    obs = json.loads((after / 'observer.json').read_text())
    met = json.loads((after / 'metrics.json').read_text())
    rem = json.loads((after / 'cleanup.json').read_text())['remaining']
    ok = (obs.get('preparation', {}).get('phase') == 'ready' and met.get('valid') is True and rem == []
          and met.get('controller') == 'rpp')
    return ok, {'rpp_out': str(after), 'ready': obs.get('preparation', {}).get('phase'),
                'valid': met.get('valid'), 'remaining': rem}


def summarize(out, prereg, kind):
    world = core.load_world()
    observer = json.loads((out / 'observer.json').read_text())
    truth = [json.loads(line) for line in (out / 'truth.jsonl').read_text().splitlines()]
    start, end = observer['start'], observer['end']
    if start is None or end is None or observer['error']:
        raise RuntimeError(f'observer failed: {observer.get("error")}')
    streams = observer['streams']
    streams['truth'] = [r['t'] for r in truth]
    m = assess(streams, start, end)
    before = [r for r in truth if r['t'] <= start]
    after = [r for r in truth if r['t'] >= end]
    records = [r for r in truth if start <= r['t'] <= end]
    if not records or not before or not after:
        m['valid'] = False
        m['reasons'].append('truth boundaries missing')
    gx, gy, gyaw = prereg['checks'][kind]['goal_map']
    if before and after:
        b, f = before[-1], after[0]
        interval = [b, *records, f]
        m['true_distance_m'] = f['distance'] - b['distance']
        m['collision_ticks'] = f['collisions'] - b['collisions']
        m['accumulated_rotation_rad'] = sum(abs(math.remainder(q['yaw'] - p['yaw'], 2 * math.pi))
                                            for p, q in zip(interval, interval[1:]))
        m['goal_xy_error_m'] = math.hypot(f['x'] - gx, f['y'] - gy)
        m['goal_yaw_error_rad'] = abs(math.remainder(f['yaw'] - gyaw, 2 * math.pi))
        m['sampled_min_clearance_m'] = min(core.footprint_clearance(world['grid'], core.to_grid(
            (r['x'], r['y'], r['yaw']), world['origin'])) for r in interval)
        m['clearance_note'] = '0.1 s sampled poses, cap .8 m, base rectangle only; no swept/arm guarantee'
    checks = observer.get('cmd_vel_checks', [])
    m['cmd_vel_publisher_checks'] = {'count': len(checks), 'all_ok': bool(checks) and all(c['ok'] for c in checks),
                                     'invalid': observer.get('cmd_vel_invalid')}
    if not m['cmd_vel_publisher_checks']['all_ok']:
        m['valid'] = False
        m['reasons'].append('/cmd_vel publisher check failed')
    pilog = (out / 'pi.log').read_text(errors='replace') if (out / 'pi.log').is_file() else ''
    m['pi_block_lines'] = sum('BLOCK' in line for line in pilog.splitlines())
    navlog = (out / 'nav.log').read_text(errors='replace')
    m['missed_rate_warning_lines'] = sum('missed its desired rate' in line for line in navlog.splitlines())
    success = (m['valid'] and observer['outcome'] == 'action_succeeded' and before and after
               and m['goal_xy_error_m'] <= core.CRITERIA['xy_m'] and m['goal_yaw_error_rad'] <= core.CRITERIA['yaw_rad']
               and m['collision_ticks'] == 0)
    m.update(controller=kind, outcome=observer['outcome'], success=bool(success), wall_time_s=end - start,
             preparation=observer.get('preparation'), pi_params=observer.get('pi_params'),
             nav_cmd_vel_publishers=observer.get('nav_cmd_vel_publishers'),
             label='모의 통과' if success else '모의 실패',
             failure_class=None if success else '미분류',
             failure_note=None if success else 'N4: (i)~(iii) 근거가 없으면 미분류로 둔다',
             hardware_validated=False, notes=[core.NOTE_N1, core.NOTE_N5, core.NOTE_BIN, core.NOTE_CARRY])
    (out / 'metrics.json').write_text(json.dumps(m, indent=2, ensure_ascii=False))
    overview(out, world, truth, prereg, kind)
    return m


def overview(out, world, truth, prereg, kind):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    import numpy as np
    g, (ox, oy) = world['grid'], world['origin']
    fig, ax = plt.subplots(figsize=(7, 6))
    ax.imshow(np.where(g, .2, 1.), cmap='gray', vmin=0, vmax=1, origin='lower',
              extent=[ox, ox + g.shape[1] * core.RES, oy, oy + g.shape[0] * core.RES])
    for name, b in world['manifest']['bins'].items():
        c = np.array(b['corners_map'] + b['corners_map'][:1])
        ax.plot(c[:, 0], c[:, 1], '-', lw=1, label=f'bin {name} (nominal)')
    if truth:
        ax.plot([r['x'] for r in truth], [r['y'] for r in truth], 'b-', lw=1, label='truth path')
    for pose, col, lab in ((prereg['checks'][kind]['start_map'], 'g', 'start'),
                           (prereg['checks'][kind]['goal_map'], 'r', 'goal')):
        poly = core.compare_map.polygon(pose)
        poly = np.vstack([poly, poly[:1]])
        ax.plot(poly[:, 0], poly[:, 1], col + '-', lw=1.5, label=lab)
    ax.set_aspect('equal')
    ax.legend(fontsize=7, loc='upper left')
    ax.set_title(f'NAV-14B {kind} map B (mock only)')
    fig.savefig(out / 'overview.png', dpi=110)
    plt.close(fig)


def run(prereg_path, kind, domain, after):
    prereg, digest = verify_prereg(prereg_path, kind)
    gate = None
    if kind == 'dwb':
        ok, gate = dwb_gate(after)
        if not ok:
            raise SystemExit(f'DWB gate closed: {gate}')
    busy = gpu_busy()
    if busy:
        raise SystemExit(f'GPU check refused: {busy}')
    out = OUTPUT_ROOT / (time.strftime('%Y%m%dT%H%M%S') + f'_{kind}_' + uuid.uuid4().hex[:8])
    out.mkdir(parents=True, exist_ok=False)
    sup = CheckedSupervisor(out, domain)
    error = None
    try:
        sup.preflight()
        r = subprocess.run(['ros2', 'node', 'list', '--no-daemon'], env=sup.env, capture_output=True,
                           text=True, timeout=30)
        (out / 'preflight_node_list.txt').write_text(r.stdout + r.stderr)
        if r.returncode or r.stdout.strip():
            raise RuntimeError(f'domain {domain} node list not empty: {r.stdout.strip()!r}')
        (out / 'map').mkdir()
        for name in ('world.yaml', 'world.pgm'):
            shutil.copy2(core.WORLD / name, out / 'map' / name)
        sources = [*HERE.glob('*.py'), core.PARAMS[kind], core.LESSON / 'pi_exec_cont.py',
                   core.LESSON / 'nav2_lab.launch.py', core.LESSON / 'nav_bridge.py',
                   core.LESSON / 'lidar_explore_mock.py', *(HERE.parent / 'compare_dwb_rpp').glob('*.py')]
        manifest = {'controller': kind, 'domain': domain, 'prereg': str(prereg_path), 'prereg_sha256': digest,
                    'dwb_gate': gate, 'commands': commands(kind, out, prereg),
                    'sources': {str(p.relative_to(core.ROOT)): core.sha(p) for p in sources},
                    'token': sup.token, 'ros_distro': os.environ.get('ROS_DISTRO'),
                    'env': {k: sup.env.get(k) for k in ('ROS_DOMAIN_ID', 'ROS_AUTOMATIC_DISCOVERY_RANGE',
                                                        'RMW_IMPLEMENTATION', 'CYCLONEDDS_URI')},
                    'notes': [core.NOTE_N1, core.NOTE_N5, core.NOTE_BIN, core.NOTE_CARRY]}
        (out / 'manifest.json').write_text(json.dumps(manifest, indent=2, ensure_ascii=False))
        for name, cmd in commands(kind, out, prereg):
            child = sup.start(name, cmd)
            if name == 'observer':
                sup.wait(child, 260)
        sup.sleep(.25)
    except BaseException as e:
        error = f'{type(e).__name__}: {e}'
    finally:
        try:
            sup.cleanup()
        except BaseException as e:
            error = str(error) + ' cleanup:' + str(e)
        try:   # Lv3 D3: after cleanup the isolated domain must list no nodes.
            r = subprocess.run(['ros2', 'node', 'list', '--no-daemon'], env=sup.env, capture_output=True,
                               text=True, timeout=30)
            (out / 'postflight_node_list.txt').write_text(r.stdout + r.stderr)
            if r.returncode or r.stdout.strip():
                error = str(error) + f' postflight: node list not empty {r.stdout.strip()!r}'
        except BaseException as e:
            error = str(error) + f' postflight: {e}'
        (out / 'n3_record.json').write_text(json.dumps(
            {**n3_record(sup.cmdlines, domain), 'domain_violations': sup.domain_violations,
             'processes_seen': len(sup.cmdlines)}, indent=2))
        tmp = out / 'requests'
        if tmp.is_dir():
            n = sum(1 for _ in tmp.rglob('*'))
            shutil.rmtree(tmp)
            (out / 'tmp_removed.json').write_text(json.dumps({'requests_dir_entries_removed': n}))
    if not error:
        try:
            n3 = json.loads((out / 'n3_record.json').read_text())
            if not (n3['pi_exec_domain_ok'] and n3['nav_bridge_dry_off']):
                raise RuntimeError(f'N3 record failed: {n3}')
            summarize(out, prereg, kind)
        except BaseException as e:
            error = f'metrics: {type(e).__name__}: {e}'
    (out / 'run_result.json').write_text(json.dumps({'error': error, 'out': str(out)}, indent=2))
    print(json.dumps({'error': error, 'out': str(out)}))
    return 2 if error else 0


def signal_guard(action):
    previous = {s: signal.getsignal(s) for s in (signal.SIGINT, signal.SIGTERM)}

    def terminate(signum, frame):
        for s in previous:
            signal.signal(s, signal.SIG_IGN)
        raise SystemExit(128 + signum)
    try:
        for s in previous:
            signal.signal(s, terminate)
        return action()
    finally:
        for s, h in previous.items():
            signal.signal(s, h)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='mode', required=True)
    pr = sub.add_parser('prereg')
    pr.add_argument('--label', required=True)
    pr.add_argument('--goal', type=float, nargs=3, required=True)
    pr.add_argument('--note', required=True)
    for name in ('plan', 'run'):
        s = sub.add_parser(name)
        s.add_argument('--prereg', required=True)
        s.add_argument('--controller', choices=['rpp', 'dwb'], required=True)
        s.add_argument('--domain', type=int, choices=[77, 78], default=77)
        s.add_argument('--after')
    a = p.parse_args()
    if a.mode == 'prereg':
        OUTPUT_ROOT.mkdir(parents=True, exist_ok=True)
        path = OUTPUT_ROOT / f'prereg_{a.label}.json'
        doc = core.make_prereg(a.label, tuple(a.goal), a.note)
        with open(path, 'x') as f:
            json.dump(doc, f, indent=2, ensure_ascii=False)
        print(json.dumps({'prereg': str(path), 'sha256': core.sha(path), 'verdict': doc['verdict'],
                          'blocking': {k: v['blocking'] for k, v in doc['checks'].items()}}, ensure_ascii=False))
        return 0
    if a.mode == 'plan':
        prereg = json.loads(Path(a.prereg).read_text())
        print(json.dumps({'mode': 'plan only; no processes or files created', 'verdict': prereg['verdict'],
                          'commands': commands(a.controller, OUTPUT_ROOT / 'RUN_ID', prereg)}, indent=2,
                         ensure_ascii=False))
        return 0
    if a.controller == 'dwb' and not a.after:
        raise SystemExit('dwb requires --after <rpp out dir>')
    return signal_guard(lambda: run(a.prereg, a.controller, a.domain, a.after))


if __name__ == '__main__':
    raise SystemExit(main())
