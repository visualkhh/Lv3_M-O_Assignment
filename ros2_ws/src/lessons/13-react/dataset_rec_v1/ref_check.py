#!/usr/bin/env python3
"""DATASET-REC-01 R3 (12-10): reference-spot photo compare (robot on the tape mark, arm ALREADY folded, checkerboard
standing vertically 50 cm in front of the bumper centre). Subscribe only; never moves the arm (D4: no fold command).

    save  : python3 ref_check.py save  --camera d435|picam      # first time: two 3 s takes while still (Lv3 Q3)
    check : python3 ref_check.py check --camera d435|picam      # before every data day
    offline tests: --from-folder DIR [--from-folder2 DIR2] --K fx,fy,cx,cy

save: take1, wait 2 s, take2. If take1-take2 exceeds HALF of the limits (1.5 px mean corner / 0.5 cm / 0.5 deg) the reference
is impossible (REF_IMPOSSIBLE, nothing saved). check: PASS when mean corner shift <= 3 px, board position <= 1 cm,
board angle <= 1 deg, else REFUSE. Result -> <ref-dir>/<camera>/latest_check.json (rec_bag needs PASS dated today).
D4 gate: /joint_states_urdf joint3 >= 1.30 (folded, logical) else refuse without taking photos. Exit 0 ok, 1 refused.
"""
import argparse
import datetime
import glob
import json
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import spec  # noqa: E402
from calib_board import detect, obj_points, parse_inner  # noqa: E402

REPO = os.path.abspath(os.path.join(HERE, '..', '..', '..'))
DEFAULT_REF = os.path.join(REPO, 'artifacts', 'dataset_rec_v1', 'ref')
TOPICS = dict(d435=('/camera/color/image_raw/compressed', '/camera/color/camera_info'),
              picam=('/pi_camera/image_raw/compressed', '/pi_camera/camera_info'))


def measure(grays, K, D, inner, square_m):
    """Median corners over frames with the board -> solvePnP. None if found in < half of the frames."""
    import cv2
    cs = []
    for g in grays:
        ok, c, _ = detect(g, inner)
        if ok:
            cs.append(c.reshape(-1, 2))
    if not grays or len(cs) < max(1, len(grays) // 2):
        return None, dict(n_frames=len(grays), n_found=len(cs))
    med = np.median(np.stack(cs), axis=0)
    Km = np.array([[K[0], 0, K[2]], [0, K[1], K[3]], [0, 0, 1]], float)
    ok, rv, tv = cv2.solvePnP(obj_points(inner, square_m), med.reshape(-1, 1, 2).astype(np.float32), Km, np.asarray(D, float))
    if not ok:
        return None, dict(n_frames=len(grays), n_found=len(cs), pnp='failed')
    R, _ = cv2.Rodrigues(rv)
    return dict(corners=med.tolist(), R=R.tolist(), t=tv.ravel().tolist(), K=list(K)), dict(n_frames=len(grays), n_found=len(cs))


def load_folder(d):
    import cv2
    files = sorted(glob.glob(os.path.join(d, '*.jpg')) + glob.glob(os.path.join(d, '*.png')))
    grays = [cv2.imread(f, cv2.IMREAD_GRAYSCALE) for f in files]
    sha = spec.sha256_file(files[0]) if files else None
    return [g for g in grays if g is not None], sha


def live_take(pr, camera, secs):
    from sensor_msgs.msg import CompressedImage
    from ros_io import decode_to_gray
    msgs = pr.collect(TOPICS[camera][0], CompressedImage, secs)
    grays = [decode_to_gray(m) for m in msgs]
    sha = spec.sha256_bytes(bytes(msgs[0].data)) if msgs else None
    return [g for g in grays if g is not None], sha


def arm_gate(pr):
    from sensor_msgs.msg import JointState
    m = pr.latest('/joint_states_urdf', JointState, 3.0)
    if m is None:
        return False, 'FAIL D4: /joint_states_urdf not received -> folded state unknown, no photo taken', None
    j = dict(zip(m.name, m.position))
    j3 = j.get('joint3')
    joints = {k: round(float(j[k]), 5) for k in ('joint1', 'joint2', 'joint3', 'joint4') if k in j}   # Lv3 12-10: keep all four
    if j3 is None:
        return False, 'FAIL D4: joint3 missing on /joint_states_urdf', joints
    ok = j3 >= spec.FOLD_J3_MIN
    return ok, (f'{"ok  " if ok else "FAIL"} D4: joint3 logical {j3:.3f} ({"folded" if ok else "NOT folded"}, need >= {spec.FOLD_J3_MIN}); '
                f'joints {joints} {"" if ok else "- do not fold by command, tell the user"}'), joints


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('cmd', choices=('save', 'check'))
    ap.add_argument('--camera', default='d435', choices=('d435', 'picam'),
                    help='Lv3 12-10: d435 by default while the user decision "Pi camera not used" stands; picam only when the user says so')
    ap.add_argument('--ref-dir', default=DEFAULT_REF)
    ap.add_argument('--inner', default='9x6')
    ap.add_argument('--square-mm', type=float, default=25.0)
    ap.add_argument('--from-folder')
    ap.add_argument('--from-folder2')
    ap.add_argument('--K', help='fx,fy,cx,cy (offline only)')
    a = ap.parse_args(argv)
    inner, sq = parse_inner(a.inner), a.square_mm / 1000.0
    d = os.path.join(a.ref_dir, a.camera)
    os.makedirs(d, exist_ok=True)
    offline = bool(a.from_folder)
    lines, pr, j3 = [], None, None
    if offline:
        if not a.K:
            print('FAIL --from-folder needs --K')
            return 1
        K, D = tuple(float(x) for x in a.K.split(',')), [0.0] * 5
        lines.append('info offline folder mode (no D4 arm gate) - not valid for a real data day')
    else:
        from ros_io import Probe
        from sensor_msgs.msg import CameraInfo
        pr = Probe('dataset_rec_ref_check')
        ok, line, j3 = arm_gate(pr)
        lines.append(line)
        if not ok:
            os.makedirs(d, exist_ok=True)
            with open(os.path.join(d, f'refused_{datetime.datetime.now().strftime("%y%m%d_%H%M%S")}.json'), 'w') as f:
                f.write(spec.dumps(dict(cmd=a.cmd, verdict='REFUSED_D4', lines=lines, joints_logical=j3)))
            print('\n'.join(lines))
            pr.close()
            return 1
        info = pr.latest(TOPICS[a.camera][1], CameraInfo, 3.0)
        if info is None:
            print('\n'.join(lines + [f'FAIL no camera_info on {TOPICS[a.camera][1]}']))
            pr.close()
            return 1
        K, D = (info.k[0], info.k[4], info.k[2], info.k[5]), list(info.d) or [0.0] * 5

    def take(folder):
        return load_folder(folder) if offline else live_take(pr, a.camera, spec.REF_SECS)

    now = datetime.datetime.now()
    base = dict(camera=a.camera, date=now.date().isoformat(), time=now.isoformat(timespec='seconds'), offline=offline,
                board=dict(inner=list(inner), square_mm=a.square_mm), K=list(K), joints_logical=j3,
                tool_sha256=spec.sha256_file(os.path.abspath(__file__)))
    if a.cmd == 'save':
        g1, sha1 = take(a.from_folder)
        m1, n1 = measure(g1, K, D, inner, sq)
        if not offline:
            time.sleep(2.0)
        g2, sha2 = take(a.from_folder2 or a.from_folder)
        m2, n2 = measure(g2, K, D, inner, sq)
        if m1 is None or m2 is None:
            lines.append(f'FAIL board not found enough (take1 {n1}, take2 {n2})')
            verdict = 'REF_IMPOSSIBLE'
            diff = None
        else:
            diff = spec.compare_ref(m1, m2)
            ok, jl = spec.judge_ref(diff, scale=0.5)
            lines += [f'take1-take2 {x}' for x in jl]
            verdict = 'REF_SAVED' if ok else 'REF_IMPOSSIBLE'
        res = dict(base, verdict=verdict, take_diff=diff, takes=[n1, n2], photo_sha256=[sha1, sha2], lines=lines)
        p = os.path.join(d, f'save_{now.strftime("%y%m%d_%H%M%S")}.json')
        with open(p, 'w') as f:
            f.write(spec.dumps(res))
        if verdict == 'REF_SAVED':
            with open(os.path.join(d, 'reference.json'), 'w') as f:
                f.write(spec.dumps(dict(res, measure=m1)))
        print('\n'.join(lines))
        print(verdict, p)
        if pr:
            pr.close()
        return 0 if verdict == 'REF_SAVED' else 1
    rp = os.path.join(d, 'reference.json')
    if not os.path.exists(rp):
        print('FAIL no reference.json (run save first)')
        if pr:
            pr.close()
        return 1
    with open(rp) as f:
        ref = json.load(f)
    g, sha = take(a.from_folder)
    m, n = measure(g, K, D, inner, sq)
    if m is None:
        verdict, diff = 'REFUSE', None
        lines.append(f'FAIL board not found enough {n}')
    elif ref.get('offline') != offline:
        verdict, diff = 'REFUSE', None
        lines.append('FAIL reference and check differ in offline/live mode')
    elif max(abs(x - y) for x, y in zip(ref['K'], K)) > 0.5:
        verdict, diff = 'REFUSE', None
        lines.append(f'FAIL camera K changed since the reference {ref["K"]} -> {list(K)}')
    else:
        diff = spec.compare_ref(ref['measure'], m)
        ok, jl = spec.judge_ref(diff)
        lines += jl
        verdict = 'PASS' if ok else 'REFUSE'
    res = dict(base, verdict=verdict, diff=diff, frames=n, photo_sha256=sha, reference_sha256=spec.sha256_file(rp), lines=lines)
    p = os.path.join(d, f'check_{now.strftime("%y%m%d_%H%M%S")}.json')
    with open(p, 'w') as f:
        f.write(spec.dumps(res))
    with open(os.path.join(d, 'latest_check.json'), 'w') as f:
        f.write(spec.dumps(res))
    print('\n'.join(lines))
    print(verdict, p)
    if pr:
        pr.close()
    return 0 if verdict == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
