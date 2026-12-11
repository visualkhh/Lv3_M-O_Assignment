#!/usr/bin/env python3
"""DATASET-REC-01 R1 (12-10): team-spec rosbag recorder (PC disk only, publishes nothing).

    python3 rec_bag.py --scene reproduce --mode 0 --position "front 25cm" --floor "grey carpet" --light "ceiling" --secs 5 \
        --calib-yaml calib/d435_640x360.yaml   [--no-ref | (ref_check.py check passed today)]

1. Preflight (all must pass, else refuse = nothing recorded): every topic visible, measured >= 0.9 x --fps (15 default, or 30) over a 3 s window, decoded
   sizes (colour jpeg 640x360, aligned depth png uint16 640x360, camera_info 640x360; picam 400x300 only with --with-picam),
   camera-node parameters (colour 640,360,<fps> / depth 424,240,<fps> / jpeg 60 / colour jpeg / depth png), /cmd_vel and
   /tf_static visible, URDF readable from the robot_state_publisher parameter (Q1: saved once into the bag folder),
   PC disk >= 3x expected, no bag with the same name, today's reference check PASS (or --no-ref).
2. Record: `ros2 bag record -s mcap` (no file compression) into <out>/<name>; Ctrl+C or --secs stops it.
   D3: 2 s after start the recorder node's publishers are read; anything besides ROS infrastructure stops the bag (FAILED).
3. Post-check: `ros2 bag info` saved; camera topics count within +-10 % of duration x fps, state topics >= 0.9 x fps,
   header/receive time never goes backwards, no gap > 1 s. Failure writes FAILED; the bag is never deleted.
--set-jpeg (D1, real robot only when the user says so): sets jpeg 60 / png on the camera node, re-reads, logs before/after.
D2 (12-11): Pi CPU (/proc/stat, loadavg, top) and ros2_control overrun (max, count > 200 ms, same-length window before) are read
   over ssh before/after recording and stored in meta pi_health (read only, never blocks recording; unknown is None, not 0).
   --no-pi-health turns it off (mock tests).
Exit: 0 recorded+post ok, 1 refused (nothing recorded), 3 recorded but FAILED, 2 ROS/usage error.
"""
import argparse
import datetime
import os
import shutil
import signal
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import spec  # noqa: E402
import pi_health  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
DEFAULT_OUT = os.path.join(REPO, 'artifacts', 'dataset_rec_v1', 'bags')
DEFAULT_REF = os.path.join(REPO, 'artifacts', 'dataset_rec_v1', 'ref')


def team_commit(path):
    try:
        h = subprocess.run(['git', '-C', path, 'rev-parse', 'HEAD'], capture_output=True, text=True, timeout=10).stdout.strip()
        d = subprocess.run(['git', '-C', path, 'status', '--porcelain'], capture_output=True, text=True, timeout=10).stdout
        return dict(path=path, commit=h or None, dirty_files=len([x for x in d.splitlines() if x.strip()]))
    except Exception as e:  # noqa: BLE001
        return dict(path=path, commit=None, error=str(e))


def load_latest_ref(ref_dir, camera):
    p = os.path.join(ref_dir, camera, 'latest_check.json')
    if not os.path.exists(p):
        return None, p
    import json
    with open(p) as f:
        d = json.load(f)
    d['sha256'] = spec.sha256_file(p)
    return d, p


def read_params(pr, node):
    vals = pr.all_params(node)
    return vals


def preflight(a, pr, table, name, bag):
    from std_msgs.msg import String  # noqa: F401  (import check only)
    topics = pr.topics()
    visible = set(topics)
    # parameters (D1 set first only if asked)
    jpeg_change = None
    cam_params = read_params(pr, a.camera_node)
    if cam_params is None:
        params_result = (False, [f'FAIL camera node {a.camera_node}: parameter service not reachable'], {})
    else:
        if a.set_jpeg:
            before = {k: v for k, v in cam_params.items() if k.endswith(spec.P_COLOR_JPEG) or k.endswith(spec.P_DEPTH_FMT) or k.endswith(spec.P_COLOR_FMT)}
            results = {}
            for k in before:
                want = spec.JPEG_QUALITY if k.endswith(spec.P_COLOR_JPEG) else ('png' if k.endswith(spec.P_DEPTH_FMT) else 'jpeg')
                results[k] = pr.set_param(a.camera_node, k, want)
            cam_params = read_params(pr, a.camera_node) or {}
            after = {k: cam_params.get(k) for k in before}
            jpeg_change = dict(before=before, set_ok=results, after=after)
        pic = None
        if a.with_picam:
            pic = read_params(pr, a.picam_node)
            if pic is None:
                pic = {}
            elif a.set_jpeg:
                for k in [k for k in pic if k.endswith(spec.P_PICAM_JPEG)]:
                    b = pic[k]
                    ok = pr.set_param(a.picam_node, k, spec.JPEG_QUALITY)
                    pic = read_params(pr, a.picam_node) or {}
                    jpeg_change = (jpeg_change or {}) | {'picam': dict(name=k, before=b, set_ok=ok, after=pic.get(k))}
        params_result = spec.judge_params(cam_params, a.with_picam, pic, a.allow_unverified_depth_profile)
    rates, samples, bps = pr.sample(table, spec.PREFLIGHT_SECS)
    expected = sum(bps.values()) * a.secs * 1.05 + 5e6
    os.makedirs(a.out, exist_ok=True)
    free = shutil.disk_usage(a.out).free
    if os.environ.get('DATASET_REC_TEST_DISK_FREE') and os.environ.get('ROS_DOMAIN_ID') in ('77', '78'):
        free = int(os.environ['DATASET_REC_TEST_DISK_FREE'])   # R4 test only (mock domains)
    # URDF (Q1): read once from the RSP parameter
    urdf = None
    rsp = pr.get_params(a.rsp_node, ['robot_description'])
    if rsp and isinstance(rsp.get('robot_description'), str) and rsp['robot_description'].strip():
        urdf = rsp['robot_description']
        urdf_ok = (True, f'ok   URDF from {a.rsp_node} robot_description ({len(urdf)} chars, sha {spec.sha256_bytes(urdf.encode())[:12]})')
    else:
        urdf_ok = (False, f'FAIL URDF: {a.rsp_node} parameter robot_description not readable')
    latest, ref_path = (None, None) if a.no_ref else load_latest_ref(a.ref_dir, a.ref_camera)
    ref_ok, ref_line, ref_sha = spec.judge_ref_gate(latest, a.no_ref, allow_offline=os.environ.get('ROS_DOMAIN_ID') in ('77', '78'))
    ok, lines = spec.judge_preflight(table, visible, rates, samples, params_result, free, expected, os.path.exists(bag),
                                     urdf_ok, (ref_ok, ref_line))
    info = dict(visible_topics=sorted(visible), rates_hz=rates, samples=samples, bytes_per_s=bps, expected_bytes=expected,
                disk_free=free, params_used={k: v for k, v in params_result[2].items()}, jpeg_change=jpeg_change,
                camera_params_all=cam_params, ref=dict(path=ref_path, sha256=ref_sha, line=ref_line,
                                                       latest=latest), urdf_line=urdf_ok[1])
    return ok, lines, info, urdf


def find_recorder(pr, before):
    after = set(pr.nodes())
    new = [n for n in after - before if 'rosbag2' in n[0] or 'recorder' in n[0]]
    return new


def stop_group(proc, sig=signal.SIGINT, wait=20.0):
    try:
        os.killpg(proc.pid, sig)
    except ProcessLookupError:
        return proc.poll()
    try:
        return proc.wait(wait)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGTERM)
        try:
            return proc.wait(10)
        except subprocess.TimeoutExpired:
            os.killpg(proc.pid, signal.SIGKILL)
            return proc.wait(5)


def postcheck(bag, table):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    msg_cls = {}
    counts, back, gaps, last_recv, last_stamp, first_t, last_t = {}, {}, {}, {}, {}, None, None
    while reader.has_next():
        topic, data, t_ns = reader.read_next()[:3]
        counts[topic] = counts.get(topic, 0) + 1
        if topic != '/tf_static':
            first_t = t_ns if first_t is None else min(first_t, t_ns)
            last_t = t_ns if last_t is None else max(last_t, t_ns)
        if topic in last_recv:
            if t_ns < last_recv[topic]:
                back[topic] = back.get(topic, 0) + 1
            gaps[topic] = max(gaps.get(topic, 0.0), (t_ns - last_recv[topic]) / 1e9)
        last_recv[topic] = t_ns
        if topic in table:
            cls = msg_cls.get(topic) or msg_cls.setdefault(topic, get_message(types[topic]))
            m = deserialize_message(data, cls)
            h = getattr(m, 'header', None)
            if h is not None:
                s = h.stamp.sec * 1_000_000_000 + h.stamp.nanosec
                if topic in last_stamp and s < last_stamp[topic]:
                    back[topic] = back.get(topic, 0) + 1
                last_stamp[topic] = s
    dur = (last_t - first_t) / 1e9 if first_t is not None and last_t is not None else 0.0
    for t in table:                       # a stream that stops before the end: tail gap counts too
        if t in last_recv and last_t is not None:
            gaps[t] = max(gaps.get(t, 0.0), (last_t - last_recv[t]) / 1e9)
    ok, lines = spec.judge_postcheck(dur, counts, table, back, gaps)
    return ok, lines, dict(duration_s=dur, counts=counts, backwards=back, max_gap_s=gaps, types=types)


def write_yaml(path, obj):
    import yaml
    with open(path, 'w') as f:
        yaml.safe_dump(obj, f, allow_unicode=True, sort_keys=False, default_flow_style=None)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--scene', required=True, choices=spec.SCENES)
    ap.add_argument('--mode', required=True, type=int, choices=sorted(spec.MODES))
    ap.add_argument('--position', required=True, help='cm or words, e.g. "front 25cm"')
    ap.add_argument('--floor', required=True)
    ap.add_argument('--light', required=True)
    ap.add_argument('--memo', default='')
    ap.add_argument('--secs', type=float, required=True, help='maximum length; Ctrl+C stops earlier')
    ap.add_argument('--out', default=DEFAULT_OUT)
    ap.add_argument('--name', help='override bag name (tests); default r23_<scene>_m<mode>_<time>')
    ap.add_argument('--with-picam', action='store_true', help='record /pi_camera too (team spec; our side does not use it, user 12-09)')
    ap.add_argument('--camera-node', default='/camera')
    ap.add_argument('--picam-node', default='/pi_camera')
    ap.add_argument('--rsp-node', default='/robot_state_publisher')
    ap.add_argument('--team-repo', default=os.path.expanduser('~/git/team/Lv3_M-O_Assignment'))
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--calib-yaml', help='board calibration yaml (comparison value, Q4)')
    g.add_argument('--no-calib', action='store_true')
    ap.add_argument('--ref-dir', default=DEFAULT_REF)
    ap.add_argument('--ref-camera', default='d435', choices=('d435', 'picam'))
    ap.add_argument('--no-ref', action='store_true')
    ap.add_argument('--set-jpeg', action='store_true', help='D1: real robot only when the user says so')
    ap.add_argument('--allow-unverified-depth-profile', action='store_true')
    ap.add_argument('--fps', type=int, default=15, choices=spec.FPS_CHOICES,
                    help='recording rate = camera launch fps for this session (team: 15 for rosbag; camera launches otherwise 30)')
    ap.add_argument('--preflight-only', action='store_true')
    ap.add_argument('--pi', default=os.environ.get('P3_PI', 'pa23@pa23.local'), help='D2: Pi to read CPU/overrun from (ssh, read only)')
    ap.add_argument('--pi-log-dir', default=pi_health.DEFAULT_LOG_DIR, help='D2: Pi ROS_LOG_DIR of the camera/robot launch')
    ap.add_argument('--no-pi-health', action='store_true', help='D2 off (mock tests only)')
    a = ap.parse_args(argv)

    try:
        from ros_io import Probe
    except Exception as e:  # noqa: BLE001
        print('ROS not available:', e)
        return 2
    spec.configure(a.fps)
    table = spec.topic_table(a.with_picam)
    name = a.name or spec.bag_name(a.scene, a.mode)
    bag = os.path.join(a.out, name)
    pr = Probe()
    t0 = datetime.datetime.now()
    ok, lines, info, urdf = preflight(a, pr, table, name, bag)
    print('\n'.join(lines))
    meta = dict(robot=spec.ROBOT_ID, scene=a.scene, mode=a.mode, mode_text=spec.MODES[a.mode], position=a.position,
                floor=a.floor, light=a.light, memo=a.memo, name=name, started_local=t0.isoformat(timespec='seconds'),
                ros_domain_id=os.environ.get('ROS_DOMAIN_ID'), rmw=os.environ.get('RMW_IMPLEMENTATION'),
                tool=dict(rec_bag=spec.sha256_file(os.path.abspath(__file__)), spec=spec.sha256_file(spec.__file__),
                          pi_health=spec.sha256_file(pi_health.__file__)),
                team_repo=team_commit(a.team_repo), with_picam=a.with_picam,
                picam_note=None if a.with_picam else 'excluded: our side does not use the Pi camera (user 12-09 18:40)',
                topics=spec.record_topics(a.with_picam), fps=a.fps, preflight=dict(ok=ok, lines=lines))
    if a.calib_yaml:
        meta['calibration'] = calib_meta(a.calib_yaml, info['samples'].get('/camera/color/camera_info'))
    else:
        meta['calibration'] = 'none (--no-calib)'
    meta['reference'] = info['ref']['sha256'] or info['ref']['line']
    meta['jpeg_change'] = info['jpeg_change']
    if not ok:
        rdir = os.path.join(a.out, '_refused')
        os.makedirs(rdir, exist_ok=True)
        p = os.path.join(rdir, name + '_preflight.json')
        with open(p, 'w') as f:
            f.write(spec.dumps(dict(meta=meta, info=info)))
        print(f'REFUSED — nothing recorded. details: {p}')
        pr.close()
        return 1
    if a.preflight_only:
        print('PREFLIGHT OK (--preflight-only, nothing recorded)')
        pr.close()
        return 0
    pi_run = None if a.no_pi_health else pi_health.ssh_runner(a.pi)
    hb = pi_health.before(pi_run) if pi_run else None
    if hb is not None:
        print('info D2 Pi before:', f"load {hb['loadavg']}" if hb.get('ok') else hb.get('why'), flush=True)
    nodes_before = set(pr.nodes())
    cmd = ['ros2', 'bag', 'record', '-s', 'mcap', '-o', bag, '--disable-keyboard-controls', '--topics'] + spec.record_topics(a.with_picam)
    proc = subprocess.Popen(cmd, start_new_session=True, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    meta['record_cmd'] = ' '.join(cmd)
    meta['recorder_pid'] = proc.pid
    stop_reason, d3 = 'secs', None
    interrupted = []
    old = signal.signal(signal.SIGINT, lambda *_: interrupted.append(1))
    try:
        t_start = time.monotonic()
        checked = False
        while time.monotonic() - t_start < a.secs and proc.poll() is None and not interrupted:
            pr.spin_for(0.2)
            if not checked and time.monotonic() - t_start > 2.0:
                checked = True
                rec = find_recorder(pr, nodes_before)
                pubs = []
                for n, ns in rec:
                    pubs += pr.node_publishers(n, ns)
                good, extra = spec.judge_recorder_publishers(pubs)
                ctl = {t: [dict(node=i.node_name, ns=i.node_namespace) for i in pr.node.get_publishers_info_by_topic(t)]
                       for t in ('/cmd_vel', '/robot_task')}   # Lv3 12-10 D3: record who publishes the control topics
                d3 = dict(nodes=[f'{ns.rstrip("/")}/{n}' for n, ns in rec], publishers=sorted(set(pubs)), extra=extra, ok=good and bool(rec),
                          allow_exact=sorted(spec.INFRA_PUBLISHERS), control_topic_publishers=ctl)
                print(f'{"ok  " if d3["ok"] else "FAIL"} D3 recorder {d3["nodes"]} publishers {d3["publishers"]} (non-infrastructure {extra})')
                print(f'info control topic publishers {ctl}')
                if not d3['ok']:
                    stop_reason = 'D3 recorder publisher check failed'
                    break
        if interrupted:
            stop_reason = 'Ctrl+C'
        if proc.poll() is not None and stop_reason == 'secs' and time.monotonic() - t_start < a.secs:
            stop_reason = f'recorder exited early rc={proc.returncode}'
    finally:
        rc = stop_group(proc) if proc.poll() is None else proc.returncode
        signal.signal(signal.SIGINT, old)
    out = proc.stdout.read() if proc.stdout else ''
    pr.close()
    if pi_run:
        meta['pi_health'] = pi_health.after(pi_run, hb, a.pi_log_dir)
        print('info D2', pi_health.one_line(meta['pi_health']), flush=True)
    else:
        meta['pi_health'] = 'off (--no-pi-health)'
    os.makedirs(bag, exist_ok=True)
    with open(os.path.join(bag, 'recorder_output.txt'), 'w') as f:
        f.write(out)
    if urdf:
        with open(os.path.join(bag, 'robot_description.urdf'), 'w') as f:
            f.write(urdf)
        meta['urdf_sha256'] = spec.sha256_bytes(urdf.encode())
    meta.update(stop_reason=stop_reason, recorder_rc=rc, d3=d3, ended_local=datetime.datetime.now().isoformat(timespec='seconds'))
    try:
        bi = subprocess.run(['ros2', 'bag', 'info', bag], capture_output=True, text=True, timeout=60)
        with open(os.path.join(bag, 'bag_info.txt'), 'w') as f:
            f.write(bi.stdout + bi.stderr)
        pok, plines, pinfo = postcheck(bag, table)
    except Exception as e:  # noqa: BLE001
        pok, plines, pinfo = False, [f'FAIL post-check error: {e!r}'], {}
    if d3 is None or not d3.get('ok'):
        pok = False
        plines.append('FAIL D3 recorder publisher check did not pass' if d3 else 'FAIL D3 recorder check not done (bag shorter than 2 s?)')
    print('\n'.join(plines))
    meta['postcheck'] = dict(ok=pok, lines=plines, **pinfo)
    write_yaml(os.path.join(bag, 'meta.yaml'), meta)
    with open(os.path.join(bag, 'README_bag.txt'), 'w') as f:
        f.write(f'{name}\nrobot {spec.ROBOT_ID} scene {a.scene} mode {a.mode} ({spec.MODES[a.mode]})\nposition {a.position}\n'
                f'floor {a.floor}\nlight {a.light}\nmemo {a.memo}\n\nreplay:\n  ros2 bag play {name} --clock\n\n'
                f'post-check: {"PASS" if pok else "FAILED (see FAILED)"}\nmeta: meta.yaml, bag_info.txt\n')
    if not pok:
        with open(os.path.join(bag, 'FAILED'), 'w') as f:
            f.write('\n'.join(plines) + '\n')
        print(f'RECORDED BUT FAILED — bag kept: {bag}')
        return 3
    print(f'OK {bag}')
    return 0


def calib_meta(path, info_sample):
    import yaml
    with open(path) as f:
        y = yaml.safe_load(f)
    K = y['camera_matrix']['data']
    m = dict(path=os.path.abspath(path), sha256=spec.sha256_file(path), board=y.get('x_board'), rms_px=y.get('x_rms_px'),
             calib_K=dict(fx=K[0], fy=K[4], cx=K[2], cy=K[5]), converted=y.get('x_converted'))
    if info_sample and info_sample.get('k'):
        k = info_sample['k']
        m['driver_K_main'] = dict(fx=k[0], fy=k[4], cx=k[2], cy=k[5])
        m['diff_pct_calib_vs_driver'] = {n: spec.pct_diff(m['calib_K'][n], m['driver_K_main'][n]) for n in ('fx', 'fy', 'cx', 'cy')}
    return m


if __name__ == '__main__':
    sys.exit(main())
