#!/usr/bin/env python3
"""DATASET-REC-01 R4 tests (12-10). Pure + calibration + reference (offline) + mock ROS domain 78 (LOCALHOST).
Real cameras / Pi / robot: 0. Only processes started here are stopped (own process groups).

    source ../../../tools/lyrical_env.bash && python3 test_dataset_rec.py [--no-ros]
"""
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import numpy as np  # noqa: E402
import spec  # noqa: E402
import synth  # noqa: E402
import calib_board  # noqa: E402

RESULTS = []
K360 = (454.388061523438, 454.259918212891, 323.274353027344, 183.854370117188)


def check(name, cond, detail=''):
    RESULTS.append((name, bool(cond), detail))
    print(f'{"PASS" if cond else "FAIL"} {name} {detail}', flush=True)


# ---------------- pure ----------------
def t_pure():
    check('P1 parse_profile', spec.parse_profile('640,360,30') == (640, 360, 30) and spec.parse_profile('424x240x30.0') == (424, 240, 30)
          and spec.parse_profile('640x360') is None)
    check('P2 find_param suffix / ambiguous', spec.find_param(['camera.color.image_raw.compressed.jpeg_quality'], spec.P_COLOR_JPEG)
          == 'camera.color.image_raw.compressed.jpeg_quality'
          and spec.find_param(['a.color.image_raw.compressed.jpeg_quality', 'b.color.image_raw.compressed.jpeg_quality'], spec.P_COLOR_JPEG) is None)
    good = {'rgb_camera.color_profile': '640,360,15', 'depth_module.depth_profile': '424,240,15',
            'color.image_raw.compressed.jpeg_quality': 60, 'color.image_raw.compressed.format': 'jpeg',
            'aligned_depth_to_color.image_raw.compressed.format': 'png'}
    check('P3 params ok', spec.judge_params(good, False)[0])
    bad = dict(good)
    bad.pop('depth_module.depth_profile')
    check('P4 depth profile missing -> refuse', not spec.judge_params(bad, False)[0])
    r = spec.judge_params(bad, False, allow_unverified_depth=True)
    check('P5 depth profile missing + allow -> ok, unverified', r[0] and r[2][spec.P_DEPTH_PROFILE][1] == 'unverified')
    check('P6 jpeg 95 -> refuse', not spec.judge_params(dict(good, **{'color.image_raw.compressed.jpeg_quality': 95}), False)[0])
    check('P7 depth rvl -> refuse', not spec.judge_params(dict(good, **{'aligned_depth_to_color.image_raw.compressed.format': 'rvl'}), False)[0])
    check('P8 picam needs param', not spec.judge_params(good, True, {})[0] and
          spec.judge_params(good, True, {'pi_camera.image_raw.compressed.jpeg_quality': 60})[0])
    ok, _ = spec.judge_sample('/x', 'png16', (640, 360), dict(fmt='16UC1; compressedDepth rvl', w=640, h=360, dtype='uint16'))
    check('P9 sample rvl -> refuse', not ok)
    table = spec.topic_table(False)
    counts = {t: 150 for t in table}
    check('P10 post ok', spec.judge_postcheck(10.0, counts, table, {}, {})[0])
    check('P11 post count low', not spec.judge_postcheck(10.0, dict(counts, **{'/camera/color/camera_info': 130}), table, {}, {})[0])
    check('P12 post backwards', not spec.judge_postcheck(10.0, counts, table, {'/odom': 1}, {})[0])
    check('P13 post gap', not spec.judge_postcheck(10.0, counts, table, {}, {'/camera/color/image_raw/compressed': 1.5})[0])
    check('P14 recorder publishers', spec.judge_recorder_publishers(['/rosout', '/events/write_split', '/parameter_events'])[0]
          and not spec.judge_recorder_publishers(['/rosout', '/cmd_vel'])[0]
          and not spec.judge_recorder_publishers(['/rosout_extra'])[0] and not spec.judge_recorder_publishers(['/events/write_split/x'])[0])
    today = '2026-12-10'
    check('P15 ref gate', spec.judge_ref_gate(dict(verdict='PASS', date=today), False, today)[0]
          and not spec.judge_ref_gate(dict(verdict='PASS', date='2026-12-09'), False, today)[0]
          and not spec.judge_ref_gate(dict(verdict='REFUSE', date=today), False, today)[0]
          and not spec.judge_ref_gate(None, False, today)[0] and spec.judge_ref_gate(None, True, today)[0]
          and not spec.judge_ref_gate(dict(verdict='PASS', date=today, offline=True), False, today)[0]
          and spec.judge_ref_gate(dict(verdict='PASS', date=today, offline=True), False, today, allow_offline=True)[0])
    import re
    check('P16 bag name', re.fullmatch(r'r23_approach_m3_\d{6}_\d{6}', spec.bag_name('approach', 3)) is not None)
    check('P17 calib gate', spec.judge_calib(15, 0.4, 7)[0] and not spec.judge_calib(14, 0.4, 9)[0]
          and not spec.judge_calib(20, 0.6, 9)[0] and not spec.judge_calib(20, 0.3, 6)[0])
    check('P18 default fps 15 (rosbag)', spec.FPS == 15.0 and spec.COLOR_PROFILE == (640, 360, 15) and spec.HZ_MIN_PREFLIGHT == 13.5)
    spec.configure(30)
    ok30 = spec.COLOR_PROFILE == (640, 360, 30) and spec.HZ_MIN_PREFLIGHT == 27.0 and spec.judge_params(dict(good, **{'rgb_camera.color_profile': '640,360,30', 'depth_module.depth_profile': '424,240,30'}), False)[0]
    spec.configure(15)
    check('P19 configure(30) / back to 15', ok30 and spec.FPS == 15.0 and spec.judge_params(good, False)[0])


# ---------------- calibration ----------------
def write_imgs(d, imgs):
    import cv2
    os.makedirs(d, exist_ok=True)
    for i, g in enumerate(imgs):
        cv2.imwrite(os.path.join(d, f'{i:02d}.png'), g)


def t_calib(tmp):
    import yaml
    d = os.path.join(tmp, 'c360')
    write_imgs(d, synth.calib_views(K360, (640, 360), n=18))
    out = os.path.join(tmp, 'c360.yaml')
    info = os.path.join(tmp, 'drv.json')
    with open(info, 'w') as f:
        json.dump(dict(k=[K360[0], 0, K360[2], 0, K360[1], K360[3], 0, 0, 1]), f)
    rc = calib_board.main(['calib', d, '--camera', 'd435_color', '--out', out, '--driver-info', info])
    y = yaml.safe_load(open(out)) if rc == 0 else None
    if y:
        k = y['camera_matrix']['data']
        errs = [abs(spec.pct_diff(v, w)) for v, w in zip((k[0], k[4], k[2], k[5]), K360)]
    check('C1 640x360 recover +-1 %', rc == 0 and max(errs) <= 1.0, f'max err % {max(errs):.3f}' if y else '')
    check('C1b yaml records board/rms/compare', y and y['x_board']['square_mm'] == 25.0 and y['x_rms_px'] <= 0.5 and y['x_compare']['diff_pct'])
    Kp = (316.5, 316.5, 199.0, 151.0)
    d = os.path.join(tmp, 'cpi')
    write_imgs(d, synth.calib_views(Kp, (400, 300), n=18))
    out = os.path.join(tmp, 'cpi.yaml')
    rc = calib_board.main(['calib', d, '--camera', 'picam', '--out', out])
    y = yaml.safe_load(open(out)) if rc == 0 else None
    errs = [abs(spec.pct_diff(v, w)) for v, w in zip((y['camera_matrix']['data'][0], y['camera_matrix']['data'][4],
                                                     y['camera_matrix']['data'][2], y['camera_matrix']['data'][5]), Kp)] if y else [99]
    check('C2 picam 400x300 recover +-1 % + prior compare', rc == 0 and max(errs) <= 1.0 and 'prior_fx_316.5_diff_pct' in y['x_compare'],
          f'max err % {max(errs):.3f}')
    d = os.path.join(tmp, 'cblur')
    write_imgs(d, synth.calib_views(K360, (640, 360), n=18, blur=2.5))
    out = os.path.join(tmp, 'cblur.yaml')
    rc = calib_board.main(['calib', d, '--camera', 'd435_color', '--out', out])
    check('C3 blurred -> refused, no yaml', rc == 1 and not os.path.exists(out) and os.path.exists(out + '.REFUSED.json'))
    d = os.path.join(tmp, 'cfew')
    write_imgs(d, synth.calib_views(K360, (640, 360), n=10))
    out = os.path.join(tmp, 'cfew.yaml')
    rc = calib_board.main(['calib', d, '--camera', 'd435_color', '--out', out])
    check('C4 10 images -> refused', rc == 1 and not os.path.exists(out))
    # coverage: all views centred
    rng = np.random.default_rng(3)
    imgs = []
    for i in range(18):
        R = synth.rot(rng.normal(0, .25), rng.normal(0, .25), rng.normal(0, .1))
        t = np.array([0, 0, rng.uniform(.55, .65)]) - R @ np.array([0.1, 0.0625, 0])
        imgs.append(synth.render(K360, (640, 360), R, t))
    d = os.path.join(tmp, 'ccent')
    write_imgs(d, imgs)
    out = os.path.join(tmp, 'ccent.yaml')
    rc = calib_board.main(['calib', d, '--camera', 'd435_color', '--out', out])
    rj = json.load(open(out + '.REFUSED.json')) if os.path.exists(out + '.REFUSED.json') else {}
    check('C5 corners in < 7/9 cells -> refused', rc == 1 and rj.get('result', {}).get('cells', 9) < 7, f'cells {rj.get("result", {}).get("cells")}')
    K480 = (K360[0], K360[1], K360[2], K360[3] + 60)
    d = os.path.join(tmp, 'c480')
    write_imgs(d, synth.calib_views(K480, (640, 480), n=18))
    out = os.path.join(tmp, 'c480.yaml')
    rc = calib_board.main(['calib', d, '--camera', 'd435_color', '--out', out, '--convert-from-480', '--driver-info', info])
    y = yaml.safe_load(open(out)) if rc == 0 else None
    ok = y and (y['image_width'], y['image_height']) == (640, 360) and abs(spec.pct_diff(y['camera_matrix']['data'][5], K360[3])) <= 1.0 \
        and y['x_converted'] and y['x_compare']['diff_pct']
    check('C6 480 -> 360 crop conversion recorded', bool(ok), f'cy {y["camera_matrix"]["data"][5]:.2f}' if y else '')
    rc = calib_board.main(['calib', os.path.join(tmp, 'c480'), '--camera', 'd435_color', '--out', os.path.join(tmp, 'x.yaml')])
    check('C7 640x480 without --convert-from-480 -> refused', rc == 1)


# ---------------- reference (offline) ----------------
def t_ref(tmp):
    import ref_check

    def folder(name, **kw):
        d = os.path.join(tmp, 'ref_' + name)
        imgs = [synth.render(K360, (640, 360), *synth.front_pose(**{k: v for k, v in kw.items() if k in ('dist', 'dx', 'rot_deg')}),
                             noise_px=kw.get('noise', 0.15), seed=i + kw.get('seed', 0)) for i in range(6)]
        write_imgs(d, imgs)
        return d
    kk = ','.join(str(x) for x in K360)
    rd = os.path.join(tmp, 'refdir')
    base = folder('base')
    rc = ref_check.main(['save', '--camera', 'd435', '--ref-dir', rd, '--from-folder', base, '--from-folder2', folder('base2', seed=50), '--K', kk])
    check('R1 first reference two still takes -> saved', rc == 0 and os.path.exists(os.path.join(rd, 'd435', 'reference.json')))
    rd2 = os.path.join(tmp, 'refdir2')
    rc = ref_check.main(['save', '--camera', 'd435', '--ref-dir', rd2, '--from-folder', base, '--from-folder2', folder('moved', dist=0.508), '--K', kk])
    check('R2 takes differ (0.8 cm) -> reference impossible', rc == 1 and not os.path.exists(os.path.join(rd2, 'd435', 'reference.json')))
    cases = [('R3 same spot', {}, 0), ('R4 sideways 0.2 cm (1.8 px)', dict(dx=0.002), 0), ('R5 sideways 0.5 cm (4.5 px)', dict(dx=0.005), 1),
             ('R6 turn 0.5 deg', dict(rot_deg=0.5), 0), ('R7 turn 1.5 deg', dict(rot_deg=1.5), 1),
             ('R8 farther 0.5 cm', dict(dist=0.505), 0), ('R9 farther 1.5 cm', dict(dist=0.515), 1)]
    for i, (name, kw, want) in enumerate(cases):
        rc = ref_check.main(['check', '--camera', 'd435', '--ref-dir', rd, '--from-folder', folder(f'c{i}', seed=100 + 10 * i, **kw), '--K', kk])
        lc = json.load(open(os.path.join(rd, 'd435', 'latest_check.json')))
        check(name + (' -> PASS' if want == 0 else ' -> REFUSE'), rc == want, json.dumps({k: round(v, 4) for k, v in (lc['diff'] or {}).items()}))


# ---------------- mock ROS (domain 78) ----------------
ENV = None


def ros_env():
    env = dict(os.environ, ROS_DOMAIN_ID='78', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
               PYTHONUNBUFFERED='1')
    return env


class Fake:
    def __init__(self, args, log):
        self.f = open(log, 'w')
        self.p = subprocess.Popen([sys.executable, os.path.join(HERE, 'fake_pub.py')] + args, env=ros_env(), stdout=self.f,
                                  stderr=subprocess.STDOUT, start_new_session=True)
        t_end = time.time() + 15
        while time.time() < t_end:
            if 'fake_pub ready' in open(log).read():
                break
            time.sleep(0.2)
        time.sleep(1.5)

    def stop(self):
        for sig, w in ((signal.SIGINT, 5), (signal.SIGKILL, 3)):
            try:
                os.killpg(self.p.pid, sig)
                self.p.wait(w)
                break
            except (ProcessLookupError, subprocess.TimeoutExpired):
                continue
        self.f.close()


def rec(args, env_extra=None, timeout=120):
    env = ros_env()
    env.update(env_extra or {})
    p = subprocess.run([sys.executable, os.path.join(HERE, 'rec_bag.py')] + args, env=env, capture_output=True, text=True, timeout=timeout)
    return p.returncode, p.stdout + p.stderr


def base_args(out, secs=4, extra=(), pi_health=False):
    return ['--scene', 'reproduce', '--mode', '0', '--position', 'front 25cm', '--floor', 'carpet', '--light', 'ceiling',
            '--secs', str(secs), '--no-calib', '--out', out] + ([] if pi_health else ['--no-pi-health']) + list(extra)


def one(name, fake_args, rec_extra, want_rc, tmp, secs=4, env_extra=None, post=None, no_ref=True, pi_health=False):
    out = os.path.join(tmp, 'bags_' + name.split()[0])
    fk = Fake(fake_args, os.path.join(tmp, f'fake_{name.split()[0]}.log'))
    try:
        rc, txt = rec(base_args(out, secs, (['--no-ref'] if no_ref else []) + rec_extra, pi_health), env_extra)
        extra = post(out, txt) if post else (True, '')
    finally:
        fk.stop()
    with open(os.path.join(tmp, f'rec_{name.split()[0]}.log'), 'w') as f:
        f.write(txt)
    check(name, rc == want_rc and extra[0], f'rc {rc} (want {want_rc}) {extra[1]}')
    return out, txt


def bagdir(out):
    ds = [os.path.join(out, x) for x in os.listdir(out) if x.startswith('r23_') and os.path.isdir(os.path.join(out, x))] if os.path.isdir(out) else []
    return ds[0] if ds else None


def t_ros(tmp):
    import yaml

    def post_ok(out, txt):
        b = bagdir(out)
        if not b:
            return False, 'no bag'
        m = yaml.safe_load(open(os.path.join(b, 'meta.yaml')))
        good = (m['postcheck']['ok'] and m['d3']['ok'] and m['robot'] == 23 and m['urdf_sha256'] and os.path.exists(os.path.join(b, 'bag_info.txt'))
                and 'ros2 bag play' in open(os.path.join(b, 'README_bag.txt')).read() and not os.path.exists(os.path.join(b, 'FAILED'))
                and m['reference'].startswith('기준 비교 없음') and m['preflight']['ok']
                and [x['node'] for x in m['d3']['control_topic_publishers']['/cmd_vel']] == ['fake_base']
                and m['d3']['control_topic_publishers']['/robot_task'] == []
                and m['d3']['allow_exact'] == sorted(spec.INFRA_PUBLISHERS))
        return good, f'counts {m["postcheck"]["counts"]} d3 {m["d3"]["publishers"]}'
    one('I1 normal 4 s record', [], [], 0, tmp, post=post_ok)

    # D2 (12-11): Pi CPU·overrun 기록 — 가짜 ssh(PATH 심): 상태 명령은 이 PC에서 그대로, 로그 명령은 지금−2 s(구간 안)·지금−100 s(밖) 줄
    shim = os.path.join(tmp, 'sshshim')
    os.makedirs(shim, exist_ok=True)
    with open(os.path.join(shim, 'ssh'), 'w') as f:
        f.write('#!/usr/bin/env python3\nimport subprocess, sys, time\ncmd = sys.argv[-1]\n'
                'if "Overrun detected" in cmd:\n    n = time.time()\n    print("---CTL---")\n    print("#FILE /dev/shm/ros_log/ros2_control_node_1.log")\n'
                '    w = "[WARN] [%.9f] [controller_manager]: Overrun detected! The controller manager missed its desired rate of 50 Hz. '
                'The loop took %s ms (missed cycles : %d)."\n    print(w % (n - 2, "250.5", 12))\n    print(w % (n - 100, "999.0", 49))\n'
                '    print("---LAUNCH---")\nelse:\n    sys.exit(subprocess.call(["bash", "-c", cmd]))\n')
    os.chmod(os.path.join(shim, 'ssh'), 0o755)

    def post_pi(out, txt):
        b = bagdir(out)
        if not b:
            return False, 'no bag'
        h = yaml.safe_load(open(os.path.join(b, 'meta.yaml')))['pi_health']
        o = h.get('overrun') or {}
        good = (h['ok'] and o.get('n_overrun') == 1 and o.get('max_ms') == 250.5 and o.get('n_over_200ms') == 1
                and h['overrun_before_same_length']['n_overrun'] == 0 and h['cpu_busy_pct'] is not None and 'info D2 Pi 상태: CPU' in txt)
        return good, f'pi_health overrun {o} cpu {h.get("cpu_busy_pct")}'
    one('I22 D2 pi_health (fake ssh): overrun in window 1, max 250.5, >200 1, before-window 0, CPU recorded', [], ['--pi', 'x@localhost'], 0, tmp,
        env_extra={'PATH': shim + os.pathsep + os.environ.get('PATH', '')}, post=post_pi, pi_health=True)

    def post_pi_fail(out, txt):
        b = bagdir(out)
        h = yaml.safe_load(open(os.path.join(b, 'meta.yaml')))['pi_health'] if b else {}
        return (b is not None and h.get('ok') is False and 'why' in h and 'overrun' not in h), f'why {h.get("why")}'
    one('I23 D2 Pi unreachable -> still records (rc 0), pi_health ok false + why, no overrun numbers', [],
        ['--pi', 'nobody@pi-health-test.invalid'], 0, tmp, post=post_pi_fail, pi_health=True)

    def post_refused(out, txt):
        return (bagdir(out) is None and os.path.isdir(os.path.join(out, '_refused'))), 'nothing recorded'
    one('I2 jpeg 95 -> refuse', ['--jpeg', '95'], [], 1, tmp, post=post_refused)
    one('I3 640x480 -> refuse', ['--size', '640x480'], [], 1, tmp, post=post_refused)
    one('I4 /odom missing -> refuse', ['--omit', '/odom'], [], 1, tmp, post=post_refused)
    one('I5 9 Hz -> refuse', ['--hz', '9', '--profile-fps', '15'], [], 1, tmp, post=post_refused)
    one('I6 disk short -> refuse', [], [], 1, tmp, env_extra={'DATASET_REC_TEST_DISK_FREE': '1000000'}, post=post_refused)
    same = os.path.join(tmp, 'bags_I7')
    os.makedirs(os.path.join(same, 'r23_reproduce_m0_same'), exist_ok=True)
    one('I7 same name -> refuse', [], ['--name', 'r23_reproduce_m0_same'], 1, tmp)
    one('I8 no parameter service -> refuse', ['--no-params'], [], 1, tmp, post=post_refused)
    one('I9 depth rvl -> refuse', ['--depth-format', 'rvl'], [], 1, tmp, post=post_refused)
    one('I10 URDF not readable -> refuse', ['--no-rsp'], [], 1, tmp, post=post_refused)
    one('I11 depth profile param missing -> refuse', ['--no-depth-profile-param'], [], 1, tmp, post=post_refused)

    def post_unver(out, txt):
        b = bagdir(out)
        m = yaml.safe_load(open(os.path.join(b, 'meta.yaml'))) if b else {}
        return (b is not None and any('UNVERIFIED' in x for x in m['preflight']['lines'])), 'meta has UNVERIFIED'
    one('I12 ... + --allow-unverified-depth-profile -> record, marked', ['--no-depth-profile-param'], ['--allow-unverified-depth-profile'], 0, tmp,
        post=post_unver)
    one('I13 no reference result (no --no-ref) -> refuse', [], ['--ref-dir', os.path.join(tmp, 'empty_ref')], 1, tmp, no_ref=False, post=post_refused)

    def post_failed(out, txt):
        b = bagdir(out)
        return (b is not None and os.path.exists(os.path.join(b, 'FAILED')) and any(f.endswith('.mcap') for f in os.listdir(b))), \
            (open(os.path.join(b, 'FAILED')).read().strip().replace('\n', ' | ') if b and os.path.exists(os.path.join(b, 'FAILED')) else '')
    one('I14 colour stream stops mid-recording -> FAILED, bag kept', ['--stop-topic', '/camera/color/image_raw/compressed', '--stop-after', '11'], [], 3,
        tmp, secs=10, post=post_failed)
    one('I15 header time goes back mid-recording -> FAILED, bag kept', ['--stamp-back-at', '11'], [], 3, tmp, secs=10, post=post_failed)

    def post_setjpeg(out, txt):
        b = bagdir(out)
        m = yaml.safe_load(open(os.path.join(b, 'meta.yaml'))) if b else {}
        jc = m.get('jpeg_change') or {}
        bv = [v for k, v in (jc.get('before') or {}).items() if k.endswith('jpeg_quality')]
        av = [v for k, v in (jc.get('after') or {}).items() if k.endswith('jpeg_quality')]
        return (bv == [95] and av == [60]), f'before {bv} after {av}'
    one('I16 --set-jpeg 95 -> 60 recorded before/after', ['--jpeg', '95'], ['--set-jpeg'], 0, tmp, post=post_setjpeg)
    one('I17 --with-picam 400x300', ['--picam'], ['--with-picam'], 0, tmp, post=post_ok)
    one('I17b --fps 30 with a 30 fps camera', ['--hz', '30'], ['--fps', '30'], 0, tmp, post=post_ok)
    one('I17c --fps 15 but camera launched at 30 -> refuse', ['--hz', '30'], [], 1, tmp, post=post_refused)

    # I18 D3 by `ros2 node info` while recording; /cmd_vel publishers = fake only
    out = os.path.join(tmp, 'bags_I18')
    fk = Fake([], os.path.join(tmp, 'fake_I18.log'))
    try:
        env = ros_env()
        p = subprocess.Popen([sys.executable, os.path.join(HERE, 'rec_bag.py')] + base_args(out, 9, ['--no-ref']), env=env,
                             stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, start_new_session=True)
        time.sleep(7.5)
        ni = subprocess.run(['ros2', 'node', 'info', '/rosbag2_recorder'], env=env, capture_output=True, text=True, timeout=30).stdout
        ti = subprocess.run(['ros2', 'topic', 'info', '/cmd_vel', '-v'], env=env, capture_output=True, text=True, timeout=30).stdout
        txt = p.communicate(timeout=120)[0]
    finally:
        fk.stop()
    pubs, sec = [], None
    for line in ni.splitlines():
        s = line.strip()
        if s.endswith(':') and not s.startswith('/'):
            sec = s
            continue
        if sec == 'Publishers:' and s.startswith('/'):
            pubs.append(s.split(':')[0])
    good, extra = spec.judge_recorder_publishers(pubs)
    cmd_pub_nodes = [l.split(':', 1)[1].strip() for l in ti.splitlines() if l.strip().startswith('Node name:')]
    pub_section = ti.split('Subscription count')[0]
    cmd_pubs = [l.split(':', 1)[1].strip() for l in pub_section.splitlines() if l.strip().startswith('Node name:')]
    with open(os.path.join(tmp, 'I18_node_info.txt'), 'w') as f:
        f.write(ni + '\n----\n' + ti + '\n----\n' + txt)
    check('I18 D3 ros2 node info: recorder publishes infrastructure only; /cmd_vel publisher = fake_base only',
          p.returncode == 0 and good and bool(pubs) and cmd_pubs == ['fake_base'], f'recorder pubs {pubs}, /cmd_vel pubs {cmd_pubs}')

    # I19 live reference: D4 refuse when not folded, save+check with fake board, then rec_bag with ref gate
    import ref_check  # noqa: F401
    rd = os.path.join(tmp, 'live_ref')
    fk = Fake(['--j3', '0.5', '--board'], os.path.join(tmp, 'fake_I19a.log'))
    try:
        r = subprocess.run([sys.executable, os.path.join(HERE, 'ref_check.py'), 'save', '--camera', 'd435', '--ref-dir', rd], env=ros_env(),
                           capture_output=True, text=True, timeout=60)
    finally:
        fk.stop()
    import glob as _g
    rf = sorted(_g.glob(os.path.join(rd, 'd435', 'refused_*.json')))
    jl = json.load(open(rf[-1]))['joints_logical'] if rf else {}
    check('I19 D4 arm not folded -> ref refuse, no photo, joints 1-4 kept', r.returncode == 1 and 'NOT folded' in r.stdout
          and not os.path.exists(os.path.join(rd, 'd435', 'reference.json')) and sorted(jl) == ['joint1', 'joint2', 'joint3', 'joint4'], f'{jl}')
    fk = Fake(['--board', '--board-noise-px', '0.2'], os.path.join(tmp, 'fake_I20.log'))
    try:
        r1 = subprocess.run([sys.executable, os.path.join(HERE, 'ref_check.py'), 'save', '--camera', 'd435', '--ref-dir', rd], env=ros_env(),
                            capture_output=True, text=True, timeout=60)
        r2 = subprocess.run([sys.executable, os.path.join(HERE, 'ref_check.py'), 'check', '--camera', 'd435', '--ref-dir', rd], env=ros_env(),
                            capture_output=True, text=True, timeout=60)
        rc, txt = rec(base_args(os.path.join(tmp, 'bags_I20'), 4, ['--ref-dir', rd]))
    finally:
        fk.stop()
    with open(os.path.join(tmp, 'I20.log'), 'w') as f:
        f.write(r1.stdout + r1.stderr + '\n----\n' + r2.stdout + r2.stderr + '\n----\n' + txt)
    check('I20 live ref save -> check PASS -> recorder accepts today PASS', r1.returncode == 0 and r2.returncode == 0 and rc == 0,
          f'save {r1.returncode} check {r2.returncode} rec {rc}')


def main():
    tmp = tempfile.mkdtemp(prefix='dsrec_test_', dir=os.environ.get('DSREC_TMP'))
    print('tmp', tmp)
    t_pure()
    t_calib(tmp)
    t_ref(tmp)
    if '--no-ros' not in sys.argv:
        t_ros(tmp)
    n_fail = sum(1 for _, ok, _ in RESULTS if not ok)
    print(f'\n{len(RESULTS) - n_fail}/{len(RESULTS)} PASS' + ('' if n_fail == 0 else f'  ({n_fail} FAIL)'))
    print('logs', tmp)
    return 1 if n_fail else 0


if __name__ == '__main__':
    sys.exit(main())
