#!/usr/bin/env python3
"""CRUSHED-INDEX v2 (12-09, Lv3 C9 (a) M1-M5): crushed_index_v1.py stopped by C9 (12-07 gripper mask vs 12-09 photos with the
gripper open, cover/IoU 0, artifacts/crushed_index_v1_draft.log). v1 stays byte-identical (M1). Only the gripper mask
(path + source) changes: artifacts/crushed_index_v2/gripper_mask_1209_open.png made by make_gripper_mask_1209.py from
run_1209_1814 only (M2). C9 limits (cover .95, IoU .70, step 12) and every other rule are the v1 values.
M2: the mask source lap is recorded but is not evidence; every other used lap must pass C9.  M3: gripper joint .0145 +- .002.
M4: at final, mask pixels inside the user-reviewed boxes > 1 % of the box area (per folder) -> stop; overlay image per folder.
CPU only. Photos, the 12-07 index, the frozen evaluation code and its prereg are only read.

    python3 lessons/13-react/make_gripper_mask_1209.py     # once: the mask (M2, M3)
    python3 lessons/13-react/crushed_index_v2.py rules    # once: RULES_v2.json (after the mask)
    python3 lessons/13-react/crushed_index_v2.py draft    # check folders, pick frames, automatic boxes
    python3 lessons/13-react/crushed_box_review_v2.py     # the user reviews every picked frame
    python3 lessons/13-react/crushed_index_v2.py final    # index_crushed_v2.jsonl (input of crushed_eval_v1 extract_crushed)
    --- after crushed_eval_v1.py eval ---
    python3 lessons/13-react/crushed_index_v2.py report   # C4 counts / auto_none-as-wrong column, C5 wording

Everything is written to artifacts/crushed_index_v2/ and never overwritten. draft/final/report stop if any file named in
RULES_v2.json changed. A defect found after the photos arrive is reported to Lv3 before the code is touched.
"""
import argparse, hashlib, json, math, re, sys, time
from multiprocessing import Pool
from pathlib import Path
import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parent))
import camera_scale as CS          # noqa: E402
import orbit_auto_roi as AR        # noqa: E402

REPO = Path(__file__).resolve().parents[2]
L = REPO / 'lessons/13-react'
MULTI, OUT = REPO / 'artifacts/orbit_multi_v1', REPO / 'artifacts/crushed_index_v2'
MASK = OUT / 'gripper_mask_1209_open.png'                      # Lv3 C9 (a)
MASK_META = OUT / 'gripper_mask_1209_open.json'
MASK_SRC_RUN = 'run_1209_1814'                                  # M2: not evidence for its own mask
V1_STOP_LOG = REPO / 'artifacts/crushed_index_v1_draft.log'
GRIP, GRIP_TOL = .0145, .002                                    # M3
M4_MAX = .01                                                    # M4
RESULTS = REPO / 'artifacts/crushed_eval_v1/results.json'
RULE_FILES = [L / n for n in ('CRUSHED_INDEX_REQUEST.md', 'crushed_index_v2.py', 'crushed_box_review_v2.py', 'make_gripper_mask_1209.py',
                              'orbit_box_review.py', 'orbit_box_v2.py', 'orbit_auto_roi.py', 'camera_scale.py')] + [MASK, MASK_META, V1_STOP_LOG]
TYPE_OF_ITEM = {'coke250': 'can', 'pokeball_soda220_label': 'pet', 'pokeball_soda220_nolabel': 'pet',
                'chocoemong190_choco': 'pack', 'chocoemong190_matcha': 'pack'}
STEP_DEG = 3.0                                                  # I4
MIN_LAP_DEG = 360.0                                             # I2
BAD_REASON = ('arm_moved', 'sensor_', 'save_error', 'error')    # I2: pose or record not trustworthy
MASK_COVER, MASK_IOU, MASK_STEP = .95, .70, 12                  # I5
AUTO_NONE_MAX = .05                                             # I6
SPLIT = 'crushed_eval'                                          # C6: never train / val / gap
RULES = dict(
    I1='one capture folder = one lap (never split into laps)',
    I2=dict(counts='rgb == depth == frames, every PNG opens', camera=[640, 480], min_lap_deg=MIN_LAP_DEG,
            bad_reason_prefix=list(BAD_REASON), partial='reason != lap_complete', use='every folder that passes (C3)'),
    I3='same folder name in two runs: same content -> one, different content -> stop',
    I4=dict(step_deg=STEP_DEG, phase='orbit', by='angle only, never replaced by a neighbour (C2)'),
    I5=dict(box='find_roi -> box_v2, 12-09 open-gripper mask (Lv3 C9 a)', cover_min=MASK_COVER, iou_min=MASK_IOU, frame_step=MASK_STEP,
            fail='stop and report, no new mask, no lower limit (C9)'),
    I6=dict(auto_none='excluded and counted', stop_fraction=AUTO_NONE_MAX),
    I7=dict(schema='index_v1c fields + base_item, shape_id, run, partial, exclude_reason', split=SPLIT, view=None),
    I8='capture_notes.json; date and floor stated separately; floor not given -> not environment independent',
    I9='every picked frame reviewed, input and output SHA recorded, no overwrite',
    C4='auto condition also scored with auto_none counted as wrong (report step)',
    C5='a type with < 2 shape_ids -> "(참고: 모양 1개)" whatever the number of laps',
    M=dict(mask='gripper_mask_1209_open.png from run_1209_1814 only, 12-07 method (step 25, V<70, 95 %)',
           M2='source lap recorded, not evidence; every other used lap must pass C9', M3=f'gripper joint {GRIP} +- {GRIP_TOL} rad in every frame',
           M4=f'final: mask px inside reviewed boxes / box px > {M4_MAX} per folder -> stop; overlay per folder',
           M5='E1/E2 report: crushed and gripper-open differ together from the 12-07 model'))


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
        raise Stop('run make_gripper_mask_1209.py first (M2)')
    dump(OUT / 'RULES_v2.json', dict(schema='crushed_index_rules_v2', written=time.strftime('%Y-%m-%d %H:%M:%S'), rules=RULES,
                                     why='Lv3 C9 (a) 12-09: v1 draft stopped by C9 (gripper open); photos already exist, rules = v1 + new mask',
                                     files={str(p.relative_to(REPO)): sha(p) for p in RULE_FILES}, versions=versions()))
    print('RULES_v2.json', sha(OUT / 'RULES_v2.json')[:8])


def check_rules():
    p = OUT / 'RULES_v2.json'
    if not p.exists():
        raise Stop('RULES_v2.json missing (run "rules" after make_gripper_mask_1209.py)')
    r = json.loads(p.read_text())
    want = {str(q.relative_to(REPO)) for q in RULE_FILES}
    bad = [k for k in sorted(want | set(r['files'])) if k not in want or k not in r['files'] or sha(REPO / k) != r['files'][k]]
    if bad or r['rules'] != json.loads(json.dumps(RULES)):
        raise Stop(f'changed after RULES_v2.json: {bad or "rule values"} -> report to Lv3 first (C1)')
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
                ok = im.size == (640, 480) and (im.mode == 'RGB' if k == 'rgb' else im.mode.startswith('I'))
            except (OSError, SyntaxError, ValueError):
                info['copy_suspect'] = True
                ok = False
            if not ok:
                why.append(f'{k}/{n} broken or not 640x480')
                break
    try:
        if (K['width'], K['height']) != (640, 480):
            raise CS.CameraScaleError(f"camera_info {K['width']}x{K['height']}")
        CS.scale(K['k'], K['width'], K['height'])
    except (CS.CameraScaleError, KeyError, TypeError) as e:
        why.append(f'camera_info: {e}')
    if not d.name.startswith(f"{S.get('item')}_{S.get('orientation')}_"):
        why.append('folder name does not match item/orientation in summary.json')
    if str(S.get('reason')).startswith(BAD_REASON) or not S.get('reason'):
        why.append(f"stopped by {S.get('reason')}")
    if not isinstance(S.get('lap_deg'), (int, float)) or abs(S['lap_deg']) < MIN_LAP_DEG:
        why.append(f"lap {S.get('lap_deg')} deg < {MIN_LAP_DEG:.0f}")
    info['partial'] = S.get('reason') != 'lap_complete'
    return info, why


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
    """12-09 open-gripper mask vs the mask of this folder (dark in >= 95 % of every 12th orbit frame)."""
    G = mask_g()
    o = [f for f in frames if f['phase'] == 'orbit'][::MASK_STEP]
    m = np.mean([np.asarray(Image.open(d / f"rgb/{f['i']:06d}.png").convert('HSV'))[..., 2] < 70 for f in o], 0) >= .95
    return dict(n=len(o), cover=round(float((m & G).sum() / G.sum()), 3), iou=round(float((m & G).sum() / (m | G).sum()), 3))


def boxes(job):
    """One frame, same calculation as 12-07. job = (folder, frame dict, K) -> dict for the index row."""
    import orbit_box_v2 as BV
    d, f, K = job
    r = AR.find_roi(np.asarray(Image.open(d / f"depth/{f['i']:06d}.png")), K, f['cam_to_odom'], f['odom'][:2])
    box = [int(v) for v in r['roi']] if r['ok'] else None
    uv = f.get('target_uv')
    if box is None and uv is None:                 # box_v2 needs one of them
        auto, src = None, 'none'
    else:
        auto, src = BV.box_v2(Image.open(d / f"rgb/{f['i']:06d}.png"), box, uv)
    gf = None
    if box:
        x, y, w, h = box
        gf = round(float(mask_g()[y:y + h, x:x + w].mean()), 3)
    return dict(box=box, box_fail=None if box else r['reason'], gripper_frac=gf, box_auto=auto, box_auto_src=src)


_M = []


def mask_g():
    if not _M:
        _M.append(np.asarray(Image.open(MASK)) > 0)
    return _M[0]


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
            view=None, view_deg=None, crushed=True,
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
    p = OUT / 'draft_crushed_v2.jsonl'
    if p.exists() or (OUT / 'DRAFT_crushed_v2.json').exists() or (OUT / 'review').exists():
        raise Stop('a draft or a review exists (no overwrite)')
    good, bad, dup = collect()
    for b in bad:
        print('rejected', b['run'], b['lap'], b['why'], '-> re-copy from the Pi and judge again (C3)' if b['copy_suspect'] else '')
    if not good:
        raise Stop('no usable folder')
    grip = {}
    for d, _ in good:                                                       # M3
        g = [f['joints'][4] for f in jsonl(d / 'frames.jsonl')]
        grip[d.name] = dict(min=round(min(g), 5), max=round(max(g), 5), ok=all(abs(v - GRIP) <= GRIP_TOL for v in g))
    if not all(v['ok'] for v in grip.values()):
        raise Stop(f'gripper joint outside {GRIP} +- {GRIP_TOL} (M3): {grip}')
    masks = {d.name: dict(mask_match(d, jsonl(d / 'frames.jsonl')), self_source=d.parent.name == MASK_SRC_RUN) for d, _ in good}
    if not any(m['self_source'] for m in masks.values()) or all(m['self_source'] for m in masks.values()):
        raise Stop(f'mask source {MASK_SRC_RUN} must be used and at least one other lap must be checked (M2)')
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
    dump(OUT / 'DRAFT_crushed_v2.json', dict(
        schema='crushed_index_draft_v2', gripper_joint=grip, rules_sha256=rs, draft_sha256=sha(p), versions=versions(), per_folder=cnt,
        used=[i for _, i in good], rejected=bad, duplicates=dup, masks=masks,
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
    D = json.loads((OUT / 'DRAFT_crushed_v2.json').read_text()) if (OUT / 'DRAFT_crushed_v2.json').exists() else None
    if D is None:
        raise Stop('no draft')
    out, dp, ep, notes_p = (OUT / 'index_crushed_v2.jsonl', OUT / 'draft_crushed_v2.jsonl', OUT / 'review/events.jsonl',
                        OUT / 'capture_notes.json')
    if out.exists() or (OUT / 'INDEX_crushed_v2.json').exists():
        raise Stop('index_crushed_v2 exists (no overwrite)')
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
                                        and b[2] > 0 and b[3] > 0 and b[0] < 640 and b[1] < 480 and b[0] + b[2] > 0 and b[1] + b[3] > 0):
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
    dump(OUT / 'INDEX_crushed_v2.json', dict(
        schema='crushed_index_v2', m4=m4, frames=len(rows), index_sha256=sha(out), src_root=str(MULTI), versions=versions(),
        inputs={'RULES_v2.json': rs, dp.name: sha(dp), 'DRAFT_crushed_v2.json': sha(OUT / 'DRAFT_crushed_v2.json'),
                'review/events.jsonl': sha(ep), notes_p.name: sha(notes_p),
                **{f"{x['run']}/{x['lap']}/{n}": sha(MULTI / x['run'] / x['lap'] / n) for x in D['used'] for n in
                   ('summary.json', 'frames.jsonl', 'camera_info.json')}},
        per_folder=per_folder(rows), shapes_by_type=n_shape, notes=notes, environment=env, rejected=D['rejected'],
        recaptured=D['recaptured'], auto_none_ruling=auto_none_ruling))
    print('index', len(rows), sha(out)[:8], 'M4', m4, '\nnext (after Lv3): crushed_eval_v1.py extract_crushed', out, MULTI)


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
            x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, 640), min(y + h, 480)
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
            im[max(y, 0):y + h, [max(x, 0), min(x + w, 639)]] = (255, 0, 0)
            im[[max(y, 0), min(y + h, 479)], max(x, 0):x + w] = (255, 0, 0)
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


def with_none(acc, used, none):
    """Accuracy with the auto_none frames counted as wrong (C4). acc may be rounded to 3 digits: hits are recovered."""
    return None if used + none == 0 else round(round(acc * used) / (used + none), 3)


def report():
    check_rules()
    I = json.loads((OUT / 'INDEX_crushed_v2.json').read_text())
    R = json.loads(RESULTS.read_text())
    C = I['per_folder']
    e1 = {}
    for k, v in R['e1'].items():
        if not k.startswith('auto_'):
            continue
        hit = {l: round(a * C[l]['used']) for l, a in v['per_lap'].items()}
        n = sum(C[l]['used'] + C[l]['auto_none'] for l in hit)
        e1[k] = dict(acc=v['acc'], acc_auto_none_wrong=round(sum(hit.values()) / n, 3),
                     per_lap={l: with_none(a, C[l]['used'], C[l]['auto_none']) for l, a in v['per_lap'].items()})
    e2 = {}
    for name, s in R['e2']['auto']['crushed'].items():
        for var in [k for k in s if k != 'alpha']:
            by = {}
            for l, d in s[var]['per_lap'].items():
                by.setdefault(d['cls'], []).append(d['acc'] * d['n'] / (d['n'] + C[l]['auto_none']))
            e2[f'{name}_{var}'] = dict(score=s[var]['score'], score_auto_none_wrong=float(np.mean([np.mean(v) for v in by.values()])))
    cav = caveats(I['shapes_by_type'])
    concl = {c: {v: d['verdict'] + ''.join(f' ({x})' for x in cav) for v, d in R['e2'][c]['decision'].items()} for c in R['e2']}
    dump(OUT / 'REPORT_crushed_v2.json', dict(
        schema='crushed_report_v2', m5='찌그러짐과 그리퍼 열림이 12-07 모델과 동시에 다르다: E1 하락을 찌그러짐 탓으로만 말하지 않는다', first_line=f"{'·'.join(sorted(I['shapes_by_type']))}만, " + ', '.join(cav) if cav else '',
        per_folder=C, conclusions=concl, e1_auto=e1, e2_auto=e2, environment=I['environment'], rejected=I['rejected'],
        recaptured=I['recaptured'], results_sha256=sha(RESULTS),
        note='auto_none frames never reached the user review: counting all of them as wrong is a lower bound, not a measurement'))
    print(json.dumps(concl, ensure_ascii=False, indent=1))


if __name__ == '__main__':
    ap = argparse.ArgumentParser()
    ap.add_argument('mode', choices=('rules', 'draft', 'final', 'report'))
    ap.add_argument('--auto-none-ruling')
    a = ap.parse_args()
    final(a.auto_none_ruling) if a.mode == 'final' else dict(rules=rules, draft=draft, report=report)[a.mode]()
