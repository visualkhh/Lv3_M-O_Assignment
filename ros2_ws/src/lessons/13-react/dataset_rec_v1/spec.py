"""DATASET-REC-01 (12-10): fixed team-spec values and pure judge functions shared by rec_bag / calib_board / ref_check.

Pure = no ROS, no files except where a path is passed in. The tests import this module directly.
Lv3 conditions (12-09, request SHA 36483788): Q1 /tf_static topic + URDF read once into meta, Q2 depth profile param or
refuse (explicit --allow-unverified-depth-profile only), Q3 thresholds (+ calib >=15 imgs and >=7/9 cells; first reference
twice, diff > half threshold = reference impossible), Q4 driver camera_info is the main value / board calib is a
comparison, Q5 code here, D1 --set-jpeg only when explicit, D3 recorder publishes nothing but ROS infrastructure,
D4 reference photo only when the arm is already folded (no fold command anywhere).
"""
import datetime
import hashlib
import json
import math
import re

ROBOT_ID = 23
# Camera launches are 30 fps (team, user 12-10). rosbag recording: team says 15 is fine (size); --fps 15|30, default 15.
# configure(fps) sets the values below; the camera must be launched at the same fps for the recording session.
FPS_CHOICES = (15, 30)
FPS = 15.0
HZ_MIN_PREFLIGHT = 13.5         # = 0.9 x FPS; 3 s window rate must be >= this (Wi-Fi short -> refuse and tell the user)
COUNT_TOL = 0.10                # post-check: camera topics count within +-10 % of duration*FPS
MAX_GAP_S = 1.0                 # post-check: a gap longer than this inside one topic = stream broke
PREFLIGHT_SECS = 3.0
DISK_FACTOR = 3.0

SCENES = ('reproduce', 'approach', 'grasp_try', 'drive', 'diversity')
MODES = {0: 'can standing', 1: 'can lying', 2: 'pet standing', 3: 'pet lying cap toward robot',
         4: 'pet lying cap away', 5: 'pack standing', 6: 'pack lying', 7: 'none'}

# topic -> (kind, expected size or None, rate-checked)
D435_TOPICS = {
    '/camera/color/image_raw/compressed': ('jpeg', (640, 360), True),
    '/camera/aligned_depth_to_color/image_raw/compressed': ('png16', (640, 360), True),
    '/camera/color/camera_info': ('info', (640, 360), True),
}
PICAM_TOPICS = {
    '/pi_camera/image_raw/compressed': ('jpeg', (400, 300), True),
    '/pi_camera/camera_info': ('info', (400, 300), True),
}
STATE_TOPICS = {
    '/joint_states': ('state', None, True),
    '/odom': ('state', None, True),
}
VISIBLE_ONLY = ('/cmd_vel', '/tf_static')      # /cmd_vel recorded only (never published by us); /tf_static = Q1

COLOR_PROFILE = (640, 360, 15)
DEPTH_PROFILE = (424, 240, 15)   # aligned depth comes out at colour size; 424x240 is checked only through this param (Q2)


def configure(fps):
    global FPS, HZ_MIN_PREFLIGHT, COLOR_PROFILE, DEPTH_PROFILE
    fps = int(fps)
    assert fps in FPS_CHOICES, fps
    FPS, HZ_MIN_PREFLIGHT = float(fps), 0.9 * fps
    COLOR_PROFILE, DEPTH_PROFILE = (640, 360, fps), (424, 240, fps)
JPEG_QUALITY = 60
# camera-node parameter suffixes (namespace differs between launches: 'color...' or 'camera.color...')
P_COLOR_PROFILE = 'rgb_camera.color_profile'
P_DEPTH_PROFILE = 'depth_module.depth_profile'
P_COLOR_JPEG = 'color.image_raw.compressed.jpeg_quality'
P_COLOR_FMT = 'color.image_raw.compressed.format'
P_DEPTH_FMT = 'aligned_depth_to_color.image_raw.compressed.format'
P_PICAM_JPEG = 'image_raw.compressed.jpeg_quality'

# infrastructure publishers every ROS 2 node / rosbag2 recorder owns (D3: anything else = refuse)
INFRA_PUBLISHERS = {'/parameter_events', '/rosout', '/events/write_split', '/events/rosbag2_messages_lost'}

# Q3 thresholds
CALIB_RMS_MAX = 0.5
CALIB_MIN_IMAGES = 15
CALIB_MIN_CELLS = 7              # of 3x3
SHARPNESS_MAX_PX = 3.0           # cv2.estimateChessboardSharpness mean edge width; blurrier images are dropped
REF_CORNER_MEAN_PX = 3.0
REF_POS_M = 0.01
REF_ANG_DEG = 1.0
REF_SECS = 3.0
FOLD_J3_MIN = 1.30               # D4: logical joint3 on /joint_states_urdf; folded state measured 1.39..1.69 (demo launch note)

PICAM_FX_PRIOR = 316.5           # user's picam calib 12-09 scaled to 400x300 (artifacts/picam_fov_v1)


def sha256_bytes(b):
    return hashlib.sha256(b).hexdigest()


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, 'rb') as f:
        for chunk in iter(lambda: f.read(1 << 20), b''):
            h.update(chunk)
    return h.hexdigest()


def topic_table(with_picam):
    t = dict(D435_TOPICS)
    if with_picam:
        t.update(PICAM_TOPICS)
    t.update(STATE_TOPICS)
    return t


def record_topics(with_picam):
    return list(topic_table(with_picam)) + list(VISIBLE_ONLY)


def bag_name(scene, mode, now=None):
    now = now or datetime.datetime.now()
    return f'r{ROBOT_ID}_{scene}_m{mode}_{now.strftime("%y%m%d_%H%M%S")}'


def parse_profile(s):
    """'640,360,15' / '640x360x15' / '640x360x15.0' -> (640, 360, 15) or None."""
    nums = re.findall(r'\d+(?:\.\d+)?', str(s))
    if len(nums) != 3:
        return None
    return tuple(int(round(float(x))) for x in nums)


def find_param(names, suffix):
    """Exactly one parameter name equal to suffix or ending with '.'+suffix -> that name, else None (0 or ambiguous)."""
    hit = [n for n in names if n == suffix or n.endswith('.' + suffix)]
    return hit[0] if len(hit) == 1 else None


def judge_params(params, with_picam, picam_params=None, allow_unverified_depth=False):
    """params: camera-node {name: value}. -> (ok, lines, used) ; used = {suffix: (name, value)} for meta."""
    ok, lines, used = True, [], {}
    names = list(params)

    def need(suffix, test, want_txt, optional_flag=False, src=params, src_names=names):
        nonlocal ok
        name = find_param(src_names, suffix)
        if name is None:
            if optional_flag:
                lines.append(f'UNVERIFIED {suffix}: parameter not found (allowed by --allow-unverified-depth-profile)')
                used[suffix] = (None, 'unverified')
                return
            ok = False
            lines.append(f'FAIL {suffix}: parameter not found on camera node (want {want_txt})')
            return
        v = src[name]
        good = test(v)
        ok &= good
        used[suffix] = (name, v)
        lines.append(f'{"ok  " if good else "FAIL"} {name} = {v!r} (want {want_txt})')

    need(P_COLOR_PROFILE, lambda v: parse_profile(v) == COLOR_PROFILE, ','.join(map(str, COLOR_PROFILE)))
    need(P_DEPTH_PROFILE, lambda v: parse_profile(v) == DEPTH_PROFILE, ','.join(map(str, DEPTH_PROFILE)), optional_flag=allow_unverified_depth)
    need(P_COLOR_JPEG, lambda v: _int(v) == JPEG_QUALITY, str(JPEG_QUALITY))
    need(P_COLOR_FMT, lambda v: str(v).lower() in ('jpeg', 'jpg'), 'jpeg')
    need(P_DEPTH_FMT, lambda v: str(v).lower() == 'png', 'png')
    if with_picam:
        pp = picam_params or {}
        need(P_PICAM_JPEG, lambda v: _int(v) == JPEG_QUALITY, str(JPEG_QUALITY), src=pp, src_names=list(pp))
    return ok, lines, used


def _int(v):
    try:
        return int(v)
    except (TypeError, ValueError):
        return None


def judge_sample(topic, kind, want_size, sample):
    """sample: dict from the live check (fmt string, decoded width/height/dtype for images; width/height for info)."""
    if sample is None:
        return False, f'FAIL {topic}: no message received'
    if kind == 'jpeg':
        good = 'jpeg' in sample.get('fmt', '').lower() and (sample.get('w'), sample.get('h')) == want_size
        return good, f'{"ok  " if good else "FAIL"} {topic}: format {sample.get("fmt")!r} decoded {sample.get("w")}x{sample.get("h")} (want jpeg {want_size[0]}x{want_size[1]})'
    if kind == 'png16':
        fmt = sample.get('fmt', '').lower()
        good = ('png' in fmt and 'rvl' not in fmt and 'compresseddepth' not in fmt and sample.get('dtype') == 'uint16'
                and (sample.get('w'), sample.get('h')) == want_size)
        return good, (f'{"ok  " if good else "FAIL"} {topic}: format {sample.get("fmt")!r} decoded {sample.get("w")}x{sample.get("h")} '
                      f'{sample.get("dtype")} (want png uint16 {want_size[0]}x{want_size[1]})')
    if kind == 'info':
        good = (sample.get('w'), sample.get('h')) == want_size
        return good, f'{"ok  " if good else "FAIL"} {topic}: camera_info {sample.get("w")}x{sample.get("h")} (want {want_size[0]}x{want_size[1]})'
    return True, f'ok   {topic}: received'


def judge_preflight(table, visible, rates, samples, params_result, disk_free, expected_bytes, bag_exists,
                    urdf_ok, ref_result, recorder_guard_ok=True):
    """All refuse reasons in one list. ref_result: (ok, line). Returns (ok, lines)."""
    lines, ok = [], True
    for t, (kind, size, rate_checked) in table.items():
        if t not in visible:
            ok = False
            lines.append(f'FAIL {t}: topic not visible')
            continue
        g, line = judge_sample(t, kind, size, samples.get(t))
        ok &= g
        lines.append(line)
        if rate_checked:
            hz = rates.get(t, 0.0)
            good = hz >= HZ_MIN_PREFLIGHT
            ok &= good
            lines.append(f'{"ok  " if good else "FAIL"} {t}: {hz:.1f} Hz over {PREFLIGHT_SECS:.0f} s (need >= {HZ_MIN_PREFLIGHT})')
    for t in VISIBLE_ONLY:
        good = t in visible
        ok &= good
        lines.append(f'{"ok  " if good else "FAIL"} {t}: {"visible" if good else "not visible"} (recorded only)')
    pok, plines, _ = params_result
    ok &= pok
    lines += plines
    need = DISK_FACTOR * expected_bytes
    good = disk_free >= need
    ok &= good
    lines.append(f'{"ok  " if good else "FAIL"} disk free {disk_free / 1e9:.2f} GB (need >= {DISK_FACTOR:.0f} x expected {expected_bytes / 1e9:.2f} GB)')
    if bag_exists:
        ok = False
        lines.append('FAIL bag folder with the same name already exists')
    if not urdf_ok[0]:
        ok = False
    lines.append(urdf_ok[1])
    ok &= ref_result[0]
    lines.append(ref_result[1])
    if not recorder_guard_ok:
        ok = False
        lines.append('FAIL recorder guard')
    return ok, lines


def judge_ref_gate(latest, no_ref, today=None, allow_offline=False):
    """latest: dict loaded from ref latest_check.json or None. -> (ok, line, meta_value).
    An offline (folder) check is accepted only in the mock domains (allow_offline)."""
    if no_ref:
        return True, 'ok   reference check skipped by --no-ref (meta: 기준 비교 없음)', '기준 비교 없음 (--no-ref)'
    today = today or datetime.date.today().isoformat()
    if latest is None:
        return False, 'FAIL no reference check result (run ref_check.py check first, or --no-ref)', None
    if latest.get('verdict') != 'PASS':
        return False, f'FAIL latest reference check is {latest.get("verdict")!r}, not PASS', None
    if latest.get('offline') and not allow_offline:
        return False, 'FAIL latest reference check was an offline folder test, not a live check', None
    if str(latest.get('date')) != today:
        return False, f'FAIL latest reference check is from {latest.get("date")}, not today {today}', None
    return True, f'ok   reference check PASS today ({latest.get("sha256", "")[:12]})', latest.get('sha256')


def expected_counts(duration_s, table):
    out = {}
    for t, (kind, size, _) in table.items():
        if kind in ('jpeg', 'png16', 'info'):
            out[t] = ('band', duration_s * FPS)
        else:
            out[t] = ('min', duration_s * HZ_MIN_PREFLIGHT)
    return out


def judge_postcheck(duration_s, counts, table, stamp_backwards, gaps):
    """counts: topic -> n; stamp_backwards: topic -> number of backward header/recv steps; gaps: topic -> max gap s."""
    lines, ok = [], True
    for t, (mode, n_exp) in expected_counts(duration_s, table).items():
        n = counts.get(t, 0)
        if mode == 'band':
            good = abs(n - n_exp) <= COUNT_TOL * n_exp
            want = f'{n_exp:.0f} +-{COUNT_TOL * 100:.0f} %'
        else:
            good = n >= (1 - COUNT_TOL) * n_exp
            want = f'>= {(1 - COUNT_TOL) * n_exp:.0f} (= {HZ_MIN_PREFLIGHT} Hz x {duration_s:.1f} s -10 %)'
        ok &= good
        lines.append(f'{"ok  " if good else "FAIL"} {t}: {n} messages (want {want})')
    for t in table:
        b = stamp_backwards.get(t, 0)
        if b:
            ok = False
            lines.append(f'FAIL {t}: time went backwards {b} times')
        g = gaps.get(t)
        if g is not None and g > MAX_GAP_S:
            ok = False
            lines.append(f'FAIL {t}: gap {g:.2f} s > {MAX_GAP_S} s (stream broke during recording)')
    if '/tf_static' in counts and counts['/tf_static'] < 1:
        ok = False
        lines.append('FAIL /tf_static: 0 messages')
    return ok, lines


def judge_recorder_publishers(pub_topics):
    """D3: publishers of the recorder node(s) other than ROS infrastructure -> refuse."""
    extra = sorted(set(pub_topics) - INFRA_PUBLISHERS)
    return (not extra), extra


# ---------- calibration ----------
def coverage_cells(corner_lists, size, n=3):
    W, H = size
    cells = set()
    for c in corner_lists:
        for x, y in c:
            cells.add((min(n - 1, int(n * y / H)), min(n - 1, int(n * x / W))))
    return len(cells)


def judge_calib(n_used, rms, cells):
    lines, ok = [], True
    for good, txt in ((n_used >= CALIB_MIN_IMAGES, f'images used {n_used} (need >= {CALIB_MIN_IMAGES})'),
                      (cells >= CALIB_MIN_CELLS, f'corner cells {cells}/9 (need >= {CALIB_MIN_CELLS})'),
                      (rms is not None and rms <= CALIB_RMS_MAX, f'reprojection rms {rms if rms is None else round(rms, 3)} px (limit {CALIB_RMS_MAX})')):
        ok &= good
        lines.append(f'{"ok  " if good else "FAIL"} {txt}')
    return ok, lines


def crop_480_to_360(K, D=None):
    """D435 640x360 = vertical crop of 640x480 (same fx, cx; cy - 60). Used only when --convert-from-480 (Q4)."""
    return dict(fx=K[0], fy=K[1], cx=K[2], cy=K[3] - 60.0)


def pct_diff(a, b):
    return 100.0 * (a - b) / b if b else float('nan')


# ---------- reference ----------
def rot_angle_deg(R1, R2):
    import numpy as np
    R = np.asarray(R1).T @ np.asarray(R2)
    c = max(-1.0, min(1.0, (float(np.trace(R)) - 1.0) / 2.0))
    return math.degrees(math.acos(c))


def compare_ref(ref, cur):
    """ref/cur: dict(corners Nx2, R 3x3, t 3). -> dict(mean_px, max_px, pos_m, ang_deg)."""
    import numpy as np
    a, b = np.asarray(ref['corners'], float), np.asarray(cur['corners'], float)
    d = np.linalg.norm(a - b, axis=1)
    return dict(mean_px=float(d.mean()), max_px=float(d.max()),
                pos_m=float(np.linalg.norm(np.asarray(ref['t'], float) - np.asarray(cur['t'], float))),
                ang_deg=float(rot_angle_deg(ref['R'], cur['R'])))


def judge_ref(diff, scale=1.0):
    """scale 1.0 = data-day check; 0.5 = first-reference repeatability (Lv3 Q3)."""
    lim = dict(mean_px=REF_CORNER_MEAN_PX * scale, pos_m=REF_POS_M * scale, ang_deg=REF_ANG_DEG * scale)
    lines, ok = [], True
    for k, v in lim.items():
        good = diff[k] <= v
        ok &= good
        lines.append(f'{"ok  " if good else "FAIL"} {k} {diff[k]:.4f} (limit {v:.4f})')
    lines.append(f'info max_px {diff["max_px"]:.2f}')
    return ok, lines


def dumps(obj):
    return json.dumps(obj, indent=1, ensure_ascii=False, sort_keys=True, default=str)
