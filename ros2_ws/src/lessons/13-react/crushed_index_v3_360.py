#!/usr/bin/env python3
"""CRUSHED-INDEX v3 for REAL 640x360 captures (CAPTURE-360, 12-09 night). Copy of crushed_index_v2.py (02b992ff, unchanged)
with only what the camera size needs:
  - photos: artifacts/orbit_multi_360/run_*/<lap> (CRUSHED_CAPTURE_COMMANDS_360.md), 640x360 rgb + aligned depth,
    camera_info = the factory 640x360 K (+-.5 px) -> anything else is rejected (no 480 folder can enter).
  - gripper mask: made from the 360 photos themselves by make_gripper_mask_360.py (12-07/12-09 method, ONE source lap =
    the earliest usable lap, recorded in gripper_mask_360.json; Lv3 M2: the source is not evidence, every other lap must pass
    C9 cover .95 / IoU .70). The 480 masks cannot be used: 640x360 sees 80 px more on each side (the right finger).
  - M3: every frame's gripper joint within +-.002 rad of the source lap median (value recorded; 12-09 was .0145).
  - automatic box = find_roi (camera_scale) + box_v2_360 (orbit_box_v2.box_v2 with its pixel constants moved by camera_scale
    and the 360 mask) -> first guess only, the user reviews every picked frame.
  - M4 and the review box check use 640x360. No "report" mode (evaluation is a separate, later prereg).
Everything else (I1-I9, pick 3 deg, auto_none 5 %, capture_notes, env label, no overwrite, rules freeze) is v2.

    python3 lessons/13-react/make_gripper_mask_360.py       # once, after all photos are copied (M2, M3)
    python3 lessons/13-react/crushed_index_v3_360.py rules  # once
    python3 lessons/13-react/crushed_index_v3_360.py draft
    python3 lessons/13-react/crushed_box_review_v3_360.py   # user, http://127.0.0.1:8767
    python3 lessons/13-react/crushed_index_v3_360.py final  # -> Lv3 report before any extract

Everything is written to artifacts/crushed_index_v3_360/ and never overwritten. A defect found after the photos arrive is
reported to Lv3 before the code is touched.
"""
import argparse, hashlib, json, math, re, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
from PIL import Image
from scipy import ndimage as ndi

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_scale as CS          # noqa: E402
import orbit_auto_roi as AR        # noqa: E402

REPO = Path(__file__).resolve().parents[2]
L = REPO / 'lessons/13-react'
MULTI, OUT = REPO / 'artifacts/orbit_multi_360', REPO / 'artifacts/crushed_index_v3_360'
MASK = OUT / 'gripper_mask_360.png'                             # made from the 360 photos (make_gripper_mask_360.py)
MASK_META = OUT / 'gripper_mask_360.json'                       # source run/lap (M2) and gripper joint (M3)
GRIP_TOL = .002                                                 # M3, around the source lap median
SIZE = (640, 360)                                               # CAPTURE-360 fixed colour (aligned depth same size)
K360 = (454.388061523438, 454.259918212891, 323.274353027344, 183.854370117188)   # factory fx fy cx cy, 12-09
K_TOL = .5
M4_MAX = .01                                                    # M4
RULE_FILES = [L / n for n in ('capture360/SHA256SUMS', 'CRUSHED_INDEX_REQUEST.md', 'CRUSHED_CAPTURE_COMMANDS_360.md', 'crushed_index_v3_360.py',
                              'crushed_box_review_v3_360.py', 'make_gripper_mask_360.py', 'orbit_box_review.py', 'orbit_box_v2.py',
                              'orbit_auto_roi.py', 'camera_scale.py')] + [MASK, MASK_META]
TYPE_OF_ITEM = {'coke250': 'can', 'pokeball_soda220_label': 'pet', 'pokeball_soda220_nolabel': 'pet',
                'chocoemong190_choco': 'pack', 'chocoemong190_matcha': 'pack'}
STEP_DEG = 3.0                                                  # I4
MIN_LAP_DEG = 360.0                                             # I2
BAD_REASON = ('arm_moved', 'sensor_', 'save_error', 'error')    # I2: pose or record not trustworthy
# I2 예외(Lv3 12-10 CRUSHED-INDEX v3 360 I2 (b) 조건부 승인, 일반 규칙): sensor_* 정지 회차라도 저장된 모든 장이 아래를 모두
# 만족하면 사용, partial=true. 하나라도 어기면 제외. 특정 lap 이름 목록은 쓰지 않는다.
SENSOR_GAP_MAX = .5         # 인접 장 t_color 간격, 그리고 run의 max_gap_s(odom·js)가 정지 사건 하나뿐인지 볼 때의 기준(js_stale_s .5)
SENSOR_ARM_TOL = .05        # 장마다 팔 j1~j4가 summary arm_start에서 이 안(orbit_multi_v1 arm_tol 기본) — 그리퍼는 M3
# (0) Lv3 D1: 저장 전 나이 검사(orbit_multi_v1 d46e53f6 610~613행)는 그 도구로 찍은 회차에만 근거가 된다. summary에 도구 SHA가
# 없으므로 Pi 설치 묶음 SHA256SUMS(da6ba62f, 그 파일 자체 SHA 대조)의 orbit_multi_v1.py 줄로 확인한다. 다르거나 없으면 제외.
CAPTURE_TOOL = 'orbit_multi_v1.py'
CAPTURE_TOOL_SHA = 'd46e53f68dfe0368627f60c74deec8028241e0518fba4c03aec7fcbf7cb714e7'
CAPTURE_SUMS = L / 'capture360/SHA256SUMS'
CAPTURE_SUMS_SHA = 'da6ba62f4690eb6f4eafd49c333dac0fa3576a676e7d05c41602412adfa94730'
MASK_COVER, MASK_IOU, MASK_STEP = .95, .70, 12                  # I5
AUTO_NONE_MAX = .05                                             # I6
SPLIT = 'crushed_eval'                                          # C6: never train / val / gap
RULES = dict(
    I1='one capture folder = one lap (never split into laps)',
    I2=dict(counts='rgb == depth == frames, every PNG opens', camera=list(SIZE), camera_k=list(K360), k_tol_px=K_TOL, min_lap_deg=MIN_LAP_DEG,
            bad_reason_prefix=list(BAD_REASON), partial='reason != lap_complete', use='every folder that passes (C3)',
            sensor_stop_exception=dict(
                rule='sensor_* 정지라도 저장된 모든 장이 다음을 모두 만족하면 사용(partial=true), 하나라도 어기면 제외. lap 이름 목록 없음',
                t_color_gap_max_s=SENSOR_GAP_MAX, stop_after_last_frame='summary ended(초 내림) > 마지막 장 t_color, 같은 초면 증명 불가로 제외',
                lap_from_saved_frames_min_deg=MIN_LAP_DEG, arm_tol_rad=SENSOR_ARM_TOL, gripper='M3 그대로',
                tool=dict(file=CAPTURE_TOOL, sha256=CAPTURE_TOOL_SHA, evidence='summary tool_sha256, 없으면 Pi 설치 SHA256SUMS 줄',
                          sums_sha256=CAPTURE_SUMS_SHA, summary_version='multi_v1'),
                odom_js='frames.jsonl에 장마다 odom·js 스탬프 없음 → 그 도구가 매 루프 저장 전에 나이 검사(d46e53f6 610~613행, Lv3 D1 코드 불변식)',
                reference_only='max_gap_s(odom·js)가 정지 나이와 같은지는 기록만(Lv3 D2, 통과 조건 아님)',
                pass_conditions='(0) 도구 SHA (a) t_color 간격 (c) ended > 마지막 장 (d) 저장 lap (e) 팔·그리퍼',
                lv3='12-10 (b) 일반 규칙형 조건부 승인 C1~C5, 대체 근거 D1~D3')),
    I3='same folder name in two runs: same content -> one, different content -> stop',
    I4=dict(step_deg=STEP_DEG, phase='orbit', by='angle only, never replaced by a neighbour (C2)'),
    I5=dict(box='find_roi -> box_v2_360 (camera_scale constants), 360 mask from the 360 photos', cover_min=MASK_COVER, iou_min=MASK_IOU, frame_step=MASK_STEP,
            fail='stop and report, no new mask, no lower limit (C9)'),
    I6=dict(auto_none='excluded and counted', stop_fraction=AUTO_NONE_MAX),
    I7=dict(schema='index_v1c fields + base_item, shape_id, run, partial, exclude_reason', split=SPLIT, view=None),
    I8='capture_notes.json; date and floor stated separately; floor not given -> not environment independent',
    I9='every picked frame reviewed, input and output SHA recorded, no overwrite',
    C4='auto condition also scored with auto_none counted as wrong (report step)',
    C5='a type with < 2 shape_ids -> "(참고: 모양 1개)" whatever the number of laps',
    M=dict(mask='gripper_mask_360.png from ONE source lap (the earliest usable 360 lap), 12-07 method (step 25, V<70, 95 %)',
           M2='source lap recorded, not evidence; every other used lap must pass C9',
           M3=f'gripper joint within {GRIP_TOL} rad of the source lap median in every frame',
           M4=f'final: mask px inside reviewed boxes / box px > {M4_MAX} per folder -> stop; overlay per folder',
           M5='later evaluation report: crushed and gripper-open differ together from the 12-07 model'))


class Stop(SystemExit):
    """Refusal: nothing was written."""
    def __init__(self, msg):
        super().__init__('stop: ' + msg)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def dump(p, obj):
    if p.exists():
        raise Stop(f'{p.name} exists (no overwrite)')
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(obj, indent=1, ensure_ascii=False))


def jsonl(p):
    return [json.loads(x) for x in Path(p).read_text().splitlines() if x.strip()]


def tree_sha(d):
    """Content hash of a capture folder (relative names + bytes)."""
    h = hashlib.sha256()
    for p in sorted(x for x in d.rglob('*') if x.is_file()):
        h.update(str(p.relative_to(d)).encode() + b'\0' + hashlib.sha256(p.read_bytes()).digest())
    return h.hexdigest()


def crushed_folders():
    return sorted(p for p in MULTI.glob('*/*') if p.is_dir() and '_crushed' in p.name) if MULTI.exists() else []


def base_item(item):
    m = re.fullmatch(r'(.+)_crushed\d+', item)
    if not m or m[1] not in TYPE_OF_ITEM:
        raise Stop(f'item name {item!r} is not <known item>_crushed<N>')
    return m[1]


# ---------------------------------------------------------------- C1 rules
def versions():
    import PIL, scipy
    return dict(python=sys.version.split()[0], numpy=np.__version__, pillow=PIL.__version__, scipy=scipy.__version__)


def rules():
    if not MASK.exists() or not MASK_META.exists():
        raise Stop('run make_gripper_mask_360.py first (M2)')
    dump(OUT / 'RULES_v3_360.json', dict(schema='crushed_index_rules_v3_360', written=time.strftime('%Y-%m-%d %H:%M:%S'), rules=RULES,
                                     why='CAPTURE-360 12-09: real 640x360 photos; rules = v2 + 360 size/K, 360 mask, box_v2_360',
                                     files={str(p.relative_to(REPO)): sha(p) for p in RULE_FILES}, versions=versions()))
    print('RULES_v3_360.json', sha(OUT / 'RULES_v3_360.json')[:8])


def check_rules():
    p = OUT / 'RULES_v3_360.json'
    if not p.exists():
        raise Stop('RULES_v3_360.json missing (run "rules" after make_gripper_mask_360.py)')
    r = json.loads(p.read_text())
    want = {str(q.relative_to(REPO)) for q in RULE_FILES}
    bad = [k for k in sorted(want | set(r['files'])) if k not in want or k not in r['files'] or sha(REPO / k) != r['files'][k]]
    if bad or r['rules'] != json.loads(json.dumps(RULES)):
        raise Stop(f'changed after RULES_v3_360.json: {bad or "rule values"} -> report to Lv3 first (C1)')
    return sha(p)


# ---------------------------------------------------------------- I2, I3 folders
def check_folder(d):
    """-> (info, why). why = [] when usable. copy_suspect: re-copy from the Pi and judge again before giving up (C3)."""
    info = dict(lap=d.name, run=d.parent.name, copy_suspect=False)
    try:
        S, F = json.loads((d / 'summary.json').read_text()), jsonl(d / 'frames.jsonl')
        K = json.loads((d / 'camera_info.json').read_text())
        ids = [f['i'] for f in F]
    except (OSError, ValueError, KeyError) as e:
        return dict(info, copy_suspect=True), [f'unreadable: {type(e).__name__} {e}'[:160]]
    info.update(item=S.get('item'), orientation=S.get('orientation'), reason=S.get('reason'), lap_deg=S.get('lap_deg'),
                started=S.get('started'), frames=len(F))
    why = []
    names = sorted(f'{i:06d}.png' for i in ids)
    for k in ('rgb', 'depth'):
        have = sorted(p.name for p in (d / k).glob('*.png'))
        if have != names or not names:
            why.append(f'{k} {len(have)} files, frames {len(F)}')
            info['copy_suspect'] = True
            continue
        for n in names:
            try:
                im = Image.open(d / k / n)
                im.load()
                ok = im.size == SIZE and (im.mode == 'RGB' if k == 'rgb' else im.mode.startswith('I'))
            except (OSError, SyntaxError, ValueError):
                info['copy_suspect'] = True
                ok = False
            if not ok:
                why.append(f'{k}/{n} broken or not {SIZE[0]}x{SIZE[1]}')
                break
    try:
        if (K['width'], K['height']) != SIZE:
            raise CS.CameraScaleError(f"camera_info {K['width']}x{K['height']}")
        CS.scale(K['k'], K['width'], K['height'])
        k = K['k']
        dk = max(abs(a - b) for a, b in zip((k[0], k[4], k[2], k[5]), K360))
        if dk > K_TOL:
            raise CS.CameraScaleError(f'K differs from the factory 640x360 K by {dk:.2f} px')
    except (CS.CameraScaleError, KeyError, TypeError) as e:
        why.append(f'camera_info: {e}')
    if not d.name.startswith(f"{S.get('item')}_{S.get('orientation')}_"):
        why.append('folder name does not match item/orientation in summary.json')
    reason = str(S.get('reason') or '')
    if reason.startswith('sensor_'):
        ok, ev = sensor_stop_check(S, F)
        info['sensor_stop_exception'] = ev
        if not ok:
            why.append(f"stopped by {S.get('reason')} (I2 예외 불충족: {'; '.join(ev['fail'])})")
    elif reason.startswith(BAD_REASON) or not reason:
        why.append(f"stopped by {S.get('reason')}")
    if not isinstance(S.get('lap_deg'), (int, float)) or abs(S['lap_deg']) < MIN_LAP_DEG:
        why.append(f"lap {S.get('lap_deg')} deg < {MIN_LAP_DEG:.0f}")
    info['partial'] = S.get('reason') != 'lap_complete'
    return info, why


def _stop_ages(reason):
    """'sensor_stale(odom 0.55 s, scan 0.02 s, joint_states 0.55 s)' -> {'odom': .55, 'scan': .02, 'js': .55}"""
    out = {}
    for name, key in (('odom', 'odom'), ('scan', 'scan'), ('joint_states', 'js')):
        m = re.search(name + r' ([0-9.]+) s', reason)
        if m:
            out[key] = float(m.group(1))
    return out


def sensor_stop_check(S, F):
    """I2 예외(Lv3 12-10). S = summary, F = frames(저장 순서). -> (ok, evidence with 'fail' list)."""
    fail, ev = [], {}
    F = sorted(F, key=lambda f: f['i'])
    if not F:
        return False, dict(fail=['저장 장 없음'])
    tool = S.get('tool_sha256')                                         # (0) Lv3 D1
    if tool is not None:
        ev['tool_sha256'] = dict(source='summary', value=tool)
        if tool != CAPTURE_TOOL_SHA:
            fail.append(f'summary 도구 SHA {str(tool)[:8]} ≠ {CAPTURE_TOOL_SHA[:8]}')
    else:
        try:
            raw = CAPTURE_SUMS.read_bytes()
            line = next((ln.split()[0] for ln in raw.decode().splitlines() if ln.split()[1:] == [CAPTURE_TOOL]), None)
            sums_ok = hashlib.sha256(raw).hexdigest() == CAPTURE_SUMS_SHA
        except (OSError, UnicodeDecodeError, IndexError):
            line, sums_ok = None, False
        ev['tool_sha256'] = dict(source=f'{CAPTURE_SUMS.name} {CAPTURE_SUMS_SHA[:8]}', value=line, sums_ok=sums_ok,
                                 summary_version=S.get('version'))
        if not sums_ok or line != CAPTURE_TOOL_SHA or S.get('version') != 'multi_v1':
            fail.append(f'도구 SHA 확인 불가(설치 묶음 {sums_ok}, 줄 {str(line)[:8]}, version {S.get("version")})')
    t = [f['t_color'] for f in F]
    gaps = [b - a for a, b in zip(t, t[1:])]
    ev['t_color_gap_max_s'] = round(max(gaps), 3) if gaps else None
    if not gaps or max(gaps) >= SENSOR_GAP_MAX:
        fail.append(f"t_color 간격 최대 {ev['t_color_gap_max_s']} s ≥ {SENSOR_GAP_MAX}")
    if any(b <= a for a, b in zip(t, t[1:])):
        fail.append('t_color가 늘지 않는 장 있음')
    ages = _stop_ages(str(S.get('reason')))
    mg = S.get('max_gap_s') or {}
    ev.update(stop_ages_s=ages, max_gap_s=mg)
    ev['reference_max_gap_is_stop_event'] = {                         # Lv3 D2: 참고 기록만, 통과 조건 아님
        k: (isinstance(mg.get(k), (int, float)) and (mg[k] < SENSOR_GAP_MAX or (k in ages and abs(mg[k] - ages[k]) <= .01)))
        for k in ('odom', 'js')}
    try:
        ended = time.mktime(time.strptime(str(S.get('ended')), '%Y-%m-%d %H:%M:%S'))
    except (ValueError, OverflowError):
        ended = None
    ev['ended'] = S.get('ended'); ev['last_frame_t'] = round(t[-1], 3)
    ev['ended_minus_last_frame_s'] = None if ended is None else round(ended - t[-1], 3)    # ended는 초 내림이라 실제 차이는 이 값 이상
    if ended is None or not ended > t[-1]:
        fail.append(f"정지 시각 {S.get('ended')}이 마지막 장({time.strftime('%H:%M:%S', time.localtime(t[-1]))}.{int(t[-1] % 1 * 1000):03d})보다 뒤라고 증명 못 함")
    lap = abs(math.degrees(F[-1].get('lap_rad') or 0.0))
    ev['lap_saved_deg'] = round(lap, 1)
    if lap < MIN_LAP_DEG:
        fail.append(f'저장 장 기준 lap {lap:.1f}° < {MIN_LAP_DEG:.0f}')
    a0 = S.get('arm_start')
    if not (isinstance(a0, list) and len(a0) >= 4):
        fail.append('summary arm_start 없음')
    else:
        dev = max(abs(f['joints'][j] - a0[j]) for f in F for j in range(4))
        ev['arm_dev_max_rad'] = round(dev, 4)
        if dev > SENSOR_ARM_TOL:
            fail.append(f'팔 j1~j4 변화 {dev:.4f} rad > {SENSOR_ARM_TOL}')
    g = [f['joints'][4] for f in F]
    ev['grip_min_max'] = [round(min(g), 5), round(max(g), 5)]          # 판정은 M3(원천 중앙 ±GRIP_TOL)
    ev['fail'] = fail
    return not fail, ev


def collect():
    """-> (usable [(dir, info)], rejected [info], duplicates [names])."""
    by = {}
    for d in crushed_folders():
        by.setdefault(d.name, []).append(d)
    if not by:
        raise Stop(f'no crushed folder under {MULTI}')
    good, bad, dup = [], [], []
    for name, ds in sorted(by.items()):
        h = [tree_sha(d) for d in ds]
        if len(set(h)) > 1:
            raise Stop(f'{name}: {[str(d.parent.name) for d in ds]} have different content -> report (I3)')
        if len(ds) > 1:
            dup.append(dict(lap=name, used=ds[0].parent.name, same=[d.parent.name for d in ds[1:]]))
        info, why = check_folder(ds[0])
        info['tree_sha256'] = h[0]
        if why:
            bad.append(dict(info, why=why))
        else:
            base_item(info['item'])
            good.append((ds[0], info))
    return good, bad, dup


# ---------------------------------------------------------------- I4 frames, I5 mask and boxes
def pick(frames):
    """Angle only (C2): first orbit frame, then the first one at least STEP_DEG further. -> set of i"""
    out, last = set(), None
    for f in sorted(frames, key=lambda f: f['i']):
        if f['phase'] != 'orbit':
            continue
        a = abs(math.degrees(f['lap_rad']))
        if last is None or a - last >= STEP_DEG - 1e-9:
            out.add(f['i'])
            last = a
    return out


def mask_match(d, frames):
    """360 gripper mask vs the mask of this folder (dark in >= 95 % of every 12th orbit frame)."""
    G = mask_g()
    o = [f for f in frames if f['phase'] == 'orbit'][::MASK_STEP]
    m = np.mean([np.asarray(Image.open(d / f"rgb/{f['i']:06d}.png").convert('HSV'))[..., 2] < 70 for f in o], 0) >= .95
    return dict(n=len(o), cover=round(float((m & G).sum() / G.sum()), 3), iou=round(float((m & G).sum() / (m | G).sum()), 3))


def box_v2_360(rgb, dbox, uv, K):
    """orbit_box_v2.box_v2 (6a98178a) with its 640x480 pixel constants moved by camera_scale and the 360 gripper mask
    (orbit_box_v2 itself loads the 12-07 480 mask at import, so it cannot take a 360 photo). First guess only."""
    W, H = SIZE
    ln = lambda c: CS.length(c, K, W, H)
    if not _GMD:
        _GMD.append(ndi.binary_dilation(mask_g(), iterations=ln(12)))
    gmd = _GMD[0]
    a = np.asarray(rgb.convert('RGB')).astype(np.float32)
    hsv = np.asarray(rgb.convert('HSV')).astype(np.float32)
    lum = a.mean(2)
    cl = np.median(lum[~gmd])
    m = (((hsv[..., 1] > 85) & (hsv[..., 2] > 70)) | (lum > cl + 45)) & ~gmd
    m = ndi.binary_closing(ndi.binary_opening(m, iterations=1), iterations=max(1, ln(3)))
    lab, _ = ndi.label(m)
    if dbox:
        x, y, w, h = dbox
        p = ln(25)
        seed = (x - p, y - p, x + w + p, y + h + p)
    else:
        cx, cy = uv
        seed = (cx - ln(60), cy - ln(80), cx + ln(60), cy + ln(60))
    lo, hi = CS.count(40, K, W, H), CS.count(40000, K, W, H)
    keep = np.zeros_like(m)
    for k, sl in enumerate(ndi.find_objects(lab), 1):
        if sl is None:
            continue
        n = int((lab[sl] == k).sum())
        ys, xs = sl
        if lo <= n <= hi and xs.start < seed[2] and xs.stop > seed[0] and ys.start < seed[3] and ys.stop > seed[1]:
            keep |= lab == k
    pts = []
    ys, xs = np.nonzero(keep)
    if len(xs):
        pts += [(xs.min(), ys.min()), (xs.max() + 1, ys.max() + 1)]
    if dbox:
        pts += [(dbox[0], dbox[1]), (dbox[0] + dbox[2], dbox[1] + dbox[3])]
    if not pts:
        return None, 'none'
    P = np.array(pts)
    x0, y0 = P.min(0)
    x1, y1 = P.max(0)
    src = 'depth+colour' if dbox and len(xs) else ('depth' if dbox else 'colour_at_target_uv')
    return [int(x0), int(y0), int(x1 - x0), int(y1 - y0)], src


_GMD = []


def boxes(job):
    """One frame. job = (folder, frame dict, K) -> dict for the index row."""
    d, f, K = job
    r = AR.find_roi(np.asarray(Image.open(d / f"depth/{f['i']:06d}.png")), K, f['cam_to_odom'], f['odom'][:2])
    box = [int(v) for v in r['roi']] if r['ok'] else None
    uv = f.get('target_uv')
    if box is None and uv is None:                 # box_v2 needs one of them
        auto, src = None, 'none'
    else:
        auto, src = box_v2_360(Image.open(d / f"rgb/{f['i']:06d}.png"), box, uv, K)
    gf = None
    if box:
        x, y, w, h = box
        gf = round(float(mask_g()[y:y + h, x:x + w].mean()), 3)
    return dict(box=box, box_fail=None if box else r['reason'], gripper_frac=gf, box_auto=auto, box_auto_src=src)


_M = []


def mask_g():
    if not _M:
        g = np.asarray(Image.open(MASK)) > 0
        if g.shape != (SIZE[1], SIZE[0]):
            raise Stop(f'mask {g.shape} is not {SIZE[1]}x{SIZE[0]}')
        _M.append(g)
    return _M[0]


def mask_meta():
    """-> (source run, source lap, gripper joint median of the source lap) from gripper_mask_360.json."""
    m = json.loads(MASK_META.read_text())
    return m['source_run'], m['source_lap'], float(m['gripper_median'])


def rows_of(d, info, run_boxes):
    """Index rows of one folder. run_boxes: list of jobs -> list of box dicts (Pool.map in draft)."""
    F = sorted(jsonl(d / 'frames.jsonl'), key=lambda f: f['i'])
    K = json.loads((d / 'camera_info.json').read_text())['k']
    sel = pick(F)
    B = dict(zip(sorted(sel), run_boxes([(d, f, K) for f in F if f['i'] in sel])))
    item, base = info['item'], base_item(info['item'])
    none = dict(box=None, box_fail='not_run', gripper_frac=None, box_auto=None, box_auto_src=None)
    out = []
    for f in F:
        i, b = f['i'], B.get(f['i'], none)
        ex = ('align' if f['phase'] != 'orbit' else 'not_selected') if i not in sel else \
            'auto_none' if b['box_auto'] is None else None
        p = f'{d.parent.name}/{d.name}'
        out.append(dict(
            lap=d.name, item=item, orientation=info['orientation'], label=f"{item}|{info['orientation']}",
            orientation_original=info['orientation'], orientation_fix_reason=None,
            rgb=f'{p}/rgb/{i:06d}.png', depth=f'{p}/depth/{i:06d}.png', i=i, phase=f['phase'],
            angle_deg=round(math.degrees(f['lap_rad']), 2), split='excluded' if ex else SPLIT, blocks_deg=None,
            box=b['box'], box_quality=None if not b['box'] else ('transparent_partial' if base.endswith('_nolabel') else 'depth'),
            box_fail=b['box_fail'], gripper_frac=b['gripper_frac'], target_uv=f.get('target_uv'),
            box_auto=b['box_auto'], box_auto_src=b['box_auto_src'], box_rev=None, review=None, box_edited=None, occluded=None,
            view=None, view_deg=None, crushed=True, camera='real_640x360',
            base_item=base, shape_id=item, run=d.parent.name, partial=info['partial'], exclude_reason=ex))
    return out


def per_folder(rows):
    out = {}
    for r in rows:
        c = out.setdefault(r['lap'], dict(item=r['item'], orientation=r['orientation'], frames=0, selected=0, auto_none=0,
                                          user_x=0, used=0, edited=0))
        c['frames'] += 1
        c['selected'] += r['split'] == SPLIT or r['exclude_reason'] == 'auto_none'
        c['auto_none'] += r['exclude_reason'] == 'auto_none'
        c['user_x'] += r['review'] == 'unusable'
        c['used'] += r['review'] == 'ok'
        c['edited'] += bool(r['box_edited'])
    for c in out.values():
        c['auto_none_frac'] = round(c['auto_none'] / c['selected'], 4)
    return out


# ---------------------------------------------------------------- modes
def draft(procs=12):
    rs = check_rules()
    p = OUT / 'draft_crushed_v3_360.jsonl'
    if p.exists() or (OUT / 'DRAFT_crushed_v3_360.json').exists() or (OUT / 'review').exists():
        raise Stop('a draft or a review exists (no overwrite)')
    good, bad, dup = collect()
    for b in bad:
        print('rejected', b['run'], b['lap'], b['why'], '-> re-copy from the Pi and judge again (C3)' if b['copy_suspect'] else '')
    if not good:
        raise Stop('no usable folder')
    src_run, src_lap, GRIP = mask_meta()
    grip = {}
    for d, _ in good:                                                       # M3
        g = [f['joints'][4] for f in jsonl(d / 'frames.jsonl')]
        grip[d.name] = dict(min=round(min(g), 5), max=round(max(g), 5), ok=all(abs(v - GRIP) <= GRIP_TOL for v in g))
    if not all(v['ok'] for v in grip.values()):
        raise Stop(f'gripper joint outside {GRIP:.5f} +- {GRIP_TOL} (source lap median, M3): {grip}')
    masks = {d.name: dict(mask_match(d, jsonl(d / 'frames.jsonl')), self_source=(d.parent.name, d.name) == (src_run, src_lap))
             for d, _ in good}
    if not any(m['self_source'] for m in masks.values()) or all(m['self_source'] for m in masks.values()):
        raise Stop(f'mask source {src_run}/{src_lap} must be used and at least one other lap must be checked (M2)')
    off = {k: m for k, m in masks.items() if not m['self_source'] and (m['cover'] < MASK_COVER or m['iou'] < MASK_IOU)}
    if off:
        raise Stop(f'gripper mask moved {off} (limits cover {MASK_COVER}, IoU {MASK_IOU}) -> report, no automatic new mask (C9)')
    rows = []
    with Pool(procs) as pool:
        for d, info in good:
            rows += rows_of(d, info, lambda jobs: pool.map(boxes, jobs, chunksize=4))
    cnt = per_folder(rows)
    groups = {}
    for x in [i for _, i in good] + bad:
        groups.setdefault(f"{x.get('item')}|{x.get('orientation')}", []).append(x['lap'])
    OUT.mkdir(parents=True, exist_ok=True)
    p.write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows))
    dump(OUT / 'DRAFT_crushed_v3_360.json', dict(
        schema='crushed_index_draft_v3_360', mask_source=[src_run, src_lap], gripper_source_median=GRIP, gripper_joint=grip, rules_sha256=rs, draft_sha256=sha(p), versions=versions(), per_folder=cnt,
        used=[i for _, i in good], rejected=bad, duplicates=dup, masks=masks,
        sensor_stop_exceptions=[dict(run=i['run'], lap=i['lap'], partial=i['partial'], evidence=i['sensor_stop_exception'])
                                for _, i in good if 'sensor_stop_exception' in i],                 # Lv3 12-10 I2 C3
        recaptured={k: v for k, v in groups.items() if len(v) > 1},
        auto_none_over_limit=[k for k, c in cnt.items() if c['auto_none_frac'] > AUTO_NONE_MAX]))
    for k, c in cnt.items():
        print(k, c)
    print('draft', len(rows), 'frames, to review', sum(r['split'] == SPLIT for r in rows))


def env_label(started, floor_same):
    """I8: date and floor stated separately. Independent only when both the day and the floor differ."""
    day = None if not started else started[:10] != '2026-12-07'
    s = ('날짜 모름' if day is None else '다른 날' if day else '같은 날') + ', ' + \
        {None: '바닥 정보 없음', True: '같은 바닥', False: '다른 바닥'}[floor_same]
    return dict(date=(started or '')[:10] or None, statement=s,
                use='독립 검증용' if day and floor_same is False else '환경 독립 아님(추가 학습용)')


def final(auto_none_ruling=None):
    rs = check_rules()
    D = json.loads((OUT / 'DRAFT_crushed_v3_360.json').read_text()) if (OUT / 'DRAFT_crushed_v3_360.json').exists() else None
    if D is None:
        raise Stop('no draft')
    out, dp, ep, notes_p = (OUT / 'index_crushed_v3_360.jsonl', OUT / 'draft_crushed_v3_360.jsonl', OUT / 'review/events.jsonl',
                        OUT / 'capture_notes.json')
    if out.exists() or (OUT / 'INDEX_crushed_v3_360.json').exists():
        raise Stop('index_crushed_v3_360 exists (no overwrite)')
    if D['rules_sha256'] != rs or D['draft_sha256'] != sha(dp):
        raise Stop('draft or rules changed after the draft')
    now = {d.name for d in crushed_folders()}
    if now != {x['lap'] for x in D['used'] + D['rejected']}:
        raise Stop('the set of crushed folders changed after the draft')
    for x in D['used']:
        if tree_sha(MULTI / x['run'] / x['lap']) != x['tree_sha256']:
            raise Stop(f"photos of {x['lap']} changed after the draft")
    if D['auto_none_over_limit'] and not auto_none_ruling:
        raise Stop(f"auto box missing in > {AUTO_NONE_MAX:.0%} of the picked frames: {D['auto_none_over_limit']} -> report to Lv3 "
                   '(I6); after the ruling: final --auto-none-ruling "<text>"')
    if not ep.exists() or not notes_p.exists():
        raise Stop(f'missing {ep.name if not ep.exists() else notes_p.name}')
    ev = {e['key']: e for e in jsonl(ep)}
    notes = json.loads(notes_p.read_text())
    rows = jsonl(dp)
    todo = {f"{r['lap']}/{r['i']}": r for r in rows if r['split'] == SPLIT}
    if set(ev) - set(todo):
        raise Stop(f'review of unknown frames {sorted(set(ev) - set(todo))[:3]}')
    miss = [k for k in todo if k not in ev]
    if miss:
        raise Stop(f'{len(miss)} frames not reviewed, first {miss[0]}')
    for k, r in todo.items():
        e = ev[k]
        b = e.get('box')
        if e.get('auto') != r['box_auto']:
            raise Stop(f'{k}: reviewed against another automatic box')
        if e['status'] == 'ok' and not (isinstance(b, list) and len(b) == 4 and all(isinstance(v, int) for v in b)
                                        and b[2] > 0 and b[3] > 0 and b[0] < SIZE[0] and b[1] < SIZE[1] and b[0] + b[2] > 0 and b[1] + b[3] > 0):
            raise Stop(f'{k}: reviewed box {b} is not a box')
        r.update(review=e['status'], box_rev=b if e['status'] == 'ok' else None,
                 box_edited=bool(e['status'] == 'ok' and b != r['box_auto']), occluded=bool(e.get('occluded')))
    shapes = sorted({r['shape_id'] for r in rows})
    lost = [s for s in shapes if not notes.get('shapes', {}).get(s, {}).get('description')]
    if lost:
        raise Stop(f'capture_notes.json has no description for {lost}')
    env = {x['lap']: env_label(x['started'], notes['shapes'][x['item']].get('floor_same_as_1207')) for x in D['used']}
    m4 = m4_check(rows)                                                     # M4 (after the user review)
    if any(v['frac'] > M4_MAX for v in m4.values()):
        raise Stop(f'mask overlaps reviewed boxes > {M4_MAX:.0%} (M4): {m4} -> report to Lv3')
    n_shape = {}
    for s in shapes:
        n_shape.setdefault(TYPE_OF_ITEM[base_item(s)], []).append(s)
    out.write_text(''.join(json.dumps(r, ensure_ascii=False) + '\n' for r in rows))
    dump(OUT / 'INDEX_crushed_v3_360.json', dict(
        schema='crushed_index_v3_360', camera='real_640x360', m4=m4, frames=len(rows), index_sha256=sha(out), src_root=str(MULTI), versions=versions(),
        inputs={'RULES_v3_360.json': rs, dp.name: sha(dp), 'DRAFT_crushed_v3_360.json': sha(OUT / 'DRAFT_crushed_v3_360.json'),
                'review/events.jsonl': sha(ep), notes_p.name: sha(notes_p),
                **{f"{x['run']}/{x['lap']}/{n}": sha(MULTI / x['run'] / x['lap'] / n) for x in D['used'] for n in
                   ('summary.json', 'frames.jsonl', 'camera_info.json')}},
        per_folder=per_folder(rows), shapes_by_type=n_shape, notes=notes, environment=env, rejected=D['rejected'],
        sensor_stop_exceptions=[dict(run=x['run'], lap=x['lap'], partial=x['partial'], evidence=x['sensor_stop_exception'])
                                for x in D['used'] if 'sensor_stop_exception' in x],
        gripper_source_median=D['gripper_source_median'], gripper_joint=D['gripper_joint'],
        recaptured=D['recaptured'], auto_none_ruling=auto_none_ruling))
    print('index', len(rows), sha(out)[:8], 'M4', m4, '\nnext: report to Lv3 before any extract (evaluation is a separate prereg)')


def m4_check(rows):
    """M4: per folder, mask pixels inside the user-reviewed boxes / reviewed box pixels; one overlay PNG per folder."""
    G = mask_g()
    out = {}
    for lap in sorted({r['lap'] for r in rows}):
        ok = [r for r in rows if r['lap'] == lap and r['review'] == 'ok' and r['box_rev']]
        inside = area = 0
        worst = (0., None)
        for r in ok:
            x, y, w, h = r['box_rev']
            x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, SIZE[0]), min(y + h, SIZE[1])
            a = max(0, x1 - x0) * max(0, y1 - y0)
            n = int(G[y0:y1, x0:x1].sum()) if a else 0
            inside, area = inside + n, area + a
            if a and n / a > worst[0]:
                worst = (n / a, r['i'])
        out[lap] = dict(frames=len(ok), frac=round(inside / area, 5) if area else None, worst_frame=worst[1], worst_frac=round(worst[0], 4))
        if ok:
            r = ok[len(ok) // 2]
            im = np.asarray(Image.open(MULTI / r['rgb']).convert('RGB')).copy()
            im[G] = (im[G] * .4 + np.array([0, 255, 0]) * .6).astype(np.uint8)
            x, y, w, h = r['box_rev']
            im[max(y, 0):y + h, [max(x, 0), min(x + w, SIZE[0] - 1)]] = (255, 0, 0)
            im[[max(y, 0), min(y + h, SIZE[1] - 1)], max(x, 0):x + w] = (255, 0, 0)
            p = OUT / f'm4_overlay_{lap}.png'
            if p.exists():
                raise Stop(f'{p.name} exists (no overwrite)')
            Image.fromarray(im).save(p)
            out[lap]['overlay'] = p.name
    return out


def caveats(shapes_by_type):
    """C5 (independent of the lap count) next to the missing types."""
    out = [f'{t} 없음' for t in ('can', 'pet', 'pack') if t not in shapes_by_type]
    if any(len(v) < 2 for v in shapes_by_type.values()):
        out.append('참고: 모양 1개')
    return out


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=('rules', 'draft', 'final'))
    ap.add_argument('--auto-none-ruling')
    a = ap.parse_args()
    final(a.auto_none_ruling) if a.mode == 'final' else dict(rules=rules, draft=draft)[a.mode]()
