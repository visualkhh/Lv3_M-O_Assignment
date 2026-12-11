#!/usr/bin/env python3
"""CAPTURE-360 tests of crushed_index_v3_360 / make_gripper_mask_360 / crushed_box_review_v3_360 (CPU, python3, no pytest).
Fake 640x360 laps = real 12-09 crushed laps converted by orbit_convert_360 (.75 + 80 px grey bands, factory-equal K) into a
TEMPORARY folder; artifacts/orbit_multi_v1 and every original file are only read.

    python3 lessons/13-react/test_crushed_index_v3_360.py
"""
import hashlib, json, math, shutil, sys, tempfile, time, traceback
from pathlib import Path
import numpy as np
from PIL import Image

L = Path(__file__).resolve().parent
sys.path.insert(0, str(L))
sys.dont_write_bytecode = True
import crushed_index_v3_360 as CI          # noqa: E402
import make_gripper_mask_360 as MK         # noqa: E402
import orbit_convert_360 as OC             # noqa: E402

SRC = CI.REPO / 'artifacts/orbit_multi_v1'
LAPS = [('run_1209_1814', 'coke250_crushed1_lying_multi_20261209-180953'),
        ('run_1209_1826', 'chocoemong190_choco_crushed1_lying_multi_20261209-182200'),
        ('run_1209_1838', 'chocoemong190_choco_crushed1_standing_multi_20261209-183545')]
FIXED = {'crushed_index_v2.py': '02b992ff', 'orbit_box_v2.py': '6a98178a', 'make_gripper_mask_1209.py': None,
         'crushed_box_review_v2.py': None, 'orbit_box_review.py': None, 'camera_scale.py': '230a8bdd', 'orbit_auto_roi.py': '1d2875a6'}
N_FRAMES = 36


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def snapshot():
    return {n: sha(L / n) for n in FIXED}


def make_lap(dst_root, run, lap, started=None, full=False, grip=None):
    """N_FRAMES (or all, full=True) orbit frames spread over the whole lap, converted to 640x360. summary/started optionally changed."""
    s, d = SRC / run / lap, dst_root / run / lap
    F = [json.loads(x) for x in (s / 'frames.jsonl').read_text().splitlines() if x.strip()]
    orb = [f for f in F if f['phase'] == 'orbit']
    pick = orb if full else orb[::max(1, len(orb) // N_FRAMES)][:N_FRAMES]
    (d / 'rgb').mkdir(parents=True)
    (d / 'depth').mkdir()
    out = []
    for f in pick:
        OC.conv_rgb(s / f"rgb/{f['i']:06d}.png", d / f"rgb/{f['i']:06d}.png")
        OC.conv_depth(s / f"depth/{f['i']:06d}.png", d / f"depth/{f['i']:06d}.png")
        g = dict(f)
        if 'target_uv' in g and g['target_uv'] is not None:
            g['target_uv'] = OC.uv(g['target_uv'])
        if grip is not None:
            g['joints'] = list(g['joints'][:4]) + [grip]
        out.append(g)
    (d / 'frames.jsonl').write_text(''.join(json.dumps(g) + '\n' for g in out))
    OC.conv_info(s / 'camera_info.json', d / 'camera_info.json')
    S = json.loads((s / 'summary.json').read_text())
    if started:
        S['started'] = started
    (d / 'summary.json').write_text(json.dumps(S))
    return d


class Env:
    def __init__(self):
        self.tmp = Path(tempfile.mkdtemp(prefix='ci360_'))
        self.saved = {k: getattr(CI, k) for k in ('REPO', 'MULTI', 'OUT', 'MASK', 'MASK_META', 'RULE_FILES')}
        repo = self.tmp / 'repo'                       # same layout as the repo: lessons -> the real lessons (read only)
        (repo / 'artifacts').mkdir(parents=True)
        (repo / 'lessons').symlink_to(CI.REPO / 'lessons')
        CI.REPO = repo
        CI.MULTI, CI.OUT = repo / 'artifacts/orbit_multi_360', repo / 'artifacts/crushed_index_v3_360'
        CI.MASK, CI.MASK_META = CI.OUT / 'gripper_mask_360.png', CI.OUT / 'gripper_mask_360.json'
        CI.RULE_FILES = [repo / q.relative_to(self.saved['REPO']) for q in self.saved['RULE_FILES'][:-2]] + [CI.MASK, CI.MASK_META]
        MK.CI = CI
        CI._M.clear()
        CI._GMD.clear()

    def close(self):
        for k, v in self.saved.items():
            setattr(CI, k, v)
        CI._M.clear()
        CI._GMD.clear()
        shutil.rmtree(self.tmp, ignore_errors=True)


def stops(fn, *a, match='', **k):
    try:
        fn(*a, **k)
    except SystemExit as e:
        assert match in str(e), f'stopped with {e!r}, expected {match!r}'
        return str(e)
    raise AssertionError(f'did not stop ({match})')


# ------------------------------------------------------------------ tests
def t01_originals_and_constants():
    for n, h in FIXED.items():
        if h:
            assert sha(L / n)[:8] == h, n
    assert CI.SIZE == (640, 360) and CI.MASK_COVER == .95 and CI.MASK_IOU == .70 and CI.MASK_STEP == 12 and CI.STEP_DEG == 3.0
    assert CI.MULTI.name == 'orbit_multi_360' and CI.OUT.name == 'crushed_index_v3_360'


def t02_check_folder_360_and_480():
    E = Env()
    try:
        d = make_lap(CI.MULTI, *LAPS[0])
        info, why = CI.check_folder(d)
        assert not why, why
        info, why = CI.check_folder(SRC / LAPS[0][0] / LAPS[0][1])          # a real 480 lap
        assert any('not 640x360' in w for w in why) and any('camera_info' in w for w in why), why
        K = json.loads((d / 'camera_info.json').read_text())
        K['k'][2] += .6
        (d / 'camera_info.json').write_text(json.dumps(K))
        info, why = CI.check_folder(d)
        assert any('factory' in w for w in why), why
    finally:
        E.close()


def t03_mask_source_rule_and_refusals():
    E = Env()
    try:
        make_lap(CI.MULTI, *LAPS[1], started='2026-12-10 10:05:00')
        stops(MK.main, match='M2')                                            # only one usable lap
        make_lap(CI.MULTI, *LAPS[0], started='2026-12-10 10:00:00')
        MK.main()
        m = json.loads(CI.MASK_META.read_text())
        assert (m['source_run'], m['source_lap']) == LAPS[0], m['source_lap']   # earliest started, not the first copied
        g = np.asarray(Image.open(CI.MASK)) > 0
        assert g.shape == (360, 640) and g.sum() > 0
        assert not g[:, :60].any(), 'left grey band must not become gripper'   # converted band is grey 128 (V>70)
        stops(MK.main, match='no overwrite')
    finally:
        E.close()


def t04_m3_gripper_moved_stops():
    E = Env()
    try:
        make_lap(CI.MULTI, *LAPS[0], started='2026-12-10 10:00:00')
        make_lap(CI.MULTI, *LAPS[1], started='2026-12-10 10:05:00', grip=.0145 + .0025)
        stops(MK.main, match='M3')
        assert not CI.MASK.exists()
    finally:
        E.close()


def notes(shapes):
    return dict(shapes={s: dict(description=f'test shape {s}', floor_same_as_1207=True) for s in shapes})


def t05_draft_final_end_to_end():
    E = Env()
    before = snapshot()
    try:
        for k, (run, lap) in enumerate(LAPS):
            make_lap(CI.MULTI, run, lap, started=f'2026-12-10 10:0{k}:00', full=True)
        MK.main()
        CI.rules()
        CI.draft(procs=8)
        D = json.loads((CI.OUT / 'DRAFT_crushed_v3_360.json').read_text())
        assert D['mask_source'] == list(LAPS[0]) and not D['rejected'], D['rejected']
        assert all(v['cover'] >= .95 and v['iou'] >= .70 for k, v in D['masks'].items() if not v['self_source']), D['masks']
        rows = CI.jsonl(CI.OUT / 'draft_crushed_v3_360.jsonl')
        todo = [r for r in rows if r['split'] == CI.SPLIT]
        assert todo and all(r['camera'] == 'real_640x360' for r in rows)
        for r in todo:
            x, y, w, h = r['box_auto']
            assert 0 <= x < 640 and 0 <= y < 360 and w > 0 and h > 0, r['box_auto']
        # review: every frame ok with the automatic box; notes for every shape
        (CI.OUT / 'review').mkdir()
        (CI.OUT / 'review/events.jsonl').write_text(''.join(json.dumps(dict(key=f"{r['lap']}/{r['i']}", status='ok', box=r['box_auto'],
                                                                              auto=r['box_auto'])) + '\n' for r in todo))
        (CI.OUT / 'capture_notes.json').write_text(json.dumps(notes({r['shape_id'] for r in rows})))
        CI.final()
        I = json.loads((CI.OUT / 'INDEX_crushed_v3_360.json').read_text())
        assert I['camera'] == 'real_640x360' and all(v['frac'] is not None and v['frac'] <= CI.M4_MAX for v in I['m4'].values()), I['m4']
        stops(CI.final, match='no overwrite')
        return dict(todo=len(todo), per_folder={k: (v['selected'], v['auto_none']) for k, v in D['per_folder'].items()}, m4=I['m4'])
    finally:
        assert snapshot() == before
        E.close()


def t06_final_refuses_box_outside_360():
    E = Env()
    try:
        for k, (run, lap) in enumerate(LAPS[:2]):
            make_lap(CI.MULTI, run, lap, started=f'2026-12-10 10:0{k}:00', full=True)
        MK.main()
        CI.rules()
        CI.draft(procs=8)
        rows = CI.jsonl(CI.OUT / 'draft_crushed_v3_360.jsonl')
        todo = [r for r in rows if r['split'] == CI.SPLIT]
        ev = [dict(key=f"{r['lap']}/{r['i']}", status='ok', box=r['box_auto'], auto=r['box_auto']) for r in todo]
        ev[0]['box'] = [10, 365, 20, 20]                                       # y beyond 360
        (CI.OUT / 'review').mkdir()
        (CI.OUT / 'review/events.jsonl').write_text(''.join(json.dumps(e) + '\n' for e in ev))
        (CI.OUT / 'capture_notes.json').write_text(json.dumps(notes({r['shape_id'] for r in rows})))
        stops(CI.final, match='is not a box')
    finally:
        E.close()


def t07_rules_freeze():
    E = Env()
    try:
        for k, (run, lap) in enumerate(LAPS[:2]):
            make_lap(CI.MULTI, run, lap, started=f'2026-12-10 10:0{k}:00')
        MK.main()
        CI.rules()
        CI.MASK_META.write_text(CI.MASK_META.read_text() + ' ')
        stops(CI.draft, match='changed after RULES_v3_360.json')
    finally:
        E.close()


def t08_box_v2_360_vs_480():
    """Automatic first guess on converted frames vs the 480 box_v2 moved to 360 (sanity, not a rule)."""
    import orbit_box_v2 as BV
    import orbit_auto_roi as AR
    E = Env()
    try:
        for k, (run, lap) in enumerate(LAPS[:2]):
            make_lap(CI.MULTI, run, lap, started=f'2026-12-10 10:0{k}:00')
        MK.main()
        ious = []
        run, lap = LAPS[0]
        s, d = SRC / run / lap, CI.MULTI / run / lap
        K4 = json.loads((s / 'camera_info.json').read_text())['k']
        K3 = json.loads((d / 'camera_info.json').read_text())['k']
        for f in CI.jsonl(d / 'frames.jsonl')[:N_FRAMES]:
            r4 = AR.find_roi(np.asarray(Image.open(s / f"depth/{f['i']:06d}.png")), K4, f['cam_to_odom'], f['odom'][:2])
            b4, _ = BV.box_v2(Image.open(s / f"rgb/{f['i']:06d}.png"), r4['roi'] if r4['ok'] else None,
                              json.loads([x for x in (s / 'frames.jsonl').read_text().splitlines() if f'"i": {f["i"]},' in x][0]).get('target_uv'))
            b3 = CI.boxes((d, f, K3))['box_auto']
            if b4 is None or b3 is None:
                continue
            a = OC.box(b4)
            x0, y0 = max(a[0], b3[0]), max(a[1], b3[1])
            x1, y1 = min(a[0] + a[2], b3[0] + b3[2]), min(a[1] + a[3], b3[1] + b3[3])
            inter = max(0, x1 - x0) * max(0, y1 - y0)
            ious.append(inter / (a[2] * a[3] + b3[2] * b3[3] - inter))
        assert len(ious) >= N_FRAMES // 2 and np.median(ious) >= .7, (len(ious), np.median(ious) if ious else None)
        return dict(frames=len(ious), median_iou=round(float(np.median(ious)), 3), p10=round(float(np.percentile(ious, 10)), 3))
    finally:
        E.close()


def t09_review_page_360():
    import crushed_box_review_v3_360 as RV
    import orbit_box_review as T
    p = RV.page_360(T.PAGE)
    assert 'height="540"' in p and '640*S,360*S' in p and 'height="720"' not in p and '480*S' not in p
    stops(RV.page_360, p, match='page changed')          # already edited -> refused, never edited twice


REAL_C3 = CI.REPO / 'artifacts/orbit_multi_360/run_1210_1105/coke250_crushed3_standing_multi_20261210-110256'


def _fake_sensor(n=130, dt=.3, lap_end=489.0, ended_after=.49, tool=None, arm_dev=0.0, gap_at=None, gap=.6):
    """Synthetic summary/frames for sensor_stop_check (Lv3 12-10 I2 exception)."""
    t0 = 1796868176.0
    ts = [t0 + i * dt for i in range(n)]
    if gap_at is not None:
        ts = ts[:gap_at] + [x + gap - dt for x in ts[gap_at:]]
    a0 = [2.09, -.2378, 1.7426, -.7731, .00444]
    F = [dict(i=i, t_color=t, phase='orbit', lap_rad=math.radians(lap_end * i / (n - 1)),
              joints=[a0[0] + (arm_dev if i == n // 2 else 0)] + a0[1:]) for i, t in enumerate(ts)]
    end = time.localtime(int(ts[-1] + ended_after))
    S = dict(reason='sensor_stale(odom 0.55 s, scan 0.02 s, joint_states 0.55 s)', version='multi_v1', arm_start=a0,
             max_gap_s=dict(odom=.547, js=.547, scan=.16), ended=time.strftime('%Y-%m-%d %H:%M:%S', end), lap_deg=lap_end)
    if tool is not None:
        S['tool_sha256'] = tool
    return S, F


def t10_sensor_stop_exception_rule():
    """Lv3 12-10 I2 (b) C1·C2·D1~D3: pass only when (0) tool SHA (a) gaps (c) ended > last (d) lap (e) arm all hold."""
    ok, ev = CI.sensor_stop_check(*_fake_sensor())
    assert ok and not ev['fail'], ev
    assert ev['reference_max_gap_is_stop_event'] == {'odom': True, 'js': True}            # D2: recorded only
    cases = dict(
        gap_05=_fake_sensor(gap_at=60, gap=.5),            # one gap >= .5 -> out
        gap_06=_fake_sensor(gap_at=60, gap=.6),
        ended_same_second=_fake_sensor(ended_after=-.4),   # ended (floored) <= last frame -> not proven -> out
        lap_359=_fake_sensor(lap_end=359.9),
        arm_moved=_fake_sensor(arm_dev=.06),
        tool_other=_fake_sensor(tool='0' * 64))
    out = {}
    for k, (S, F) in cases.items():
        ok, ev = CI.sensor_stop_check(S, F)
        assert not ok and ev['fail'], (k, ev)
        out[k] = ev['fail'][0][:40]
    S, F = _fake_sensor()                                  # tool SHA not recorded and the install manifest differs -> out
    saved = CI.CAPTURE_SUMS_SHA
    try:
        CI.CAPTURE_SUMS_SHA = '1' * 64
        ok, ev = CI.sensor_stop_check(S, F)
        assert not ok and '도구 SHA' in ev['fail'][0], ev
        S2 = dict(S, version='multi_v0')
        CI.CAPTURE_SUMS_SHA = saved
        ok, ev = CI.sensor_stop_check(S2, F)
        assert not ok and 'version' in ev['fail'][0], ev
    finally:
        CI.CAPTURE_SUMS_SHA = saved
    ok, ev = CI.sensor_stop_check(*_fake_sensor(tool=CI.CAPTURE_TOOL_SHA))   # recorded SHA equal -> in
    assert ok, ev
    S, F = _fake_sensor()                                  # max_gap differing from the stop is reference only (D2)
    S['max_gap_s'] = dict(odom=.9, js=.9, scan=.1)
    ok, ev = CI.sensor_stop_check(S, F)
    assert ok and ev['reference_max_gap_is_stop_event'] == {'odom': False, 'js': False}, ev
    return out


def t11_real_crushed3_passes_as_partial():
    """crushed3 standing 12-10 (sensor_stale at 489 deg): real numbers pass the exception, folder usable, partial."""
    if not REAL_C3.exists():
        return 'skip: real crushed3 folder not on this PC'
    info, why = CI.check_folder(REAL_C3)
    ev = info['sensor_stop_exception']
    assert not why and info['partial'] is True, (why, ev)
    assert ev['t_color_gap_max_s'] == .434 and ev['lap_saved_deg'] == 489.0 and ev['arm_dev_max_rad'] <= .005, ev
    assert ev['ended_minus_last_frame_s'] > 0 and ev['grip_min_max'] == [.00444, .00444], ev
    assert ev['tool_sha256']['value'] == CI.CAPTURE_TOOL_SHA and ev['tool_sha256']['sums_ok'], ev
    return dict(gap=ev['t_color_gap_max_s'], lap=ev['lap_saved_deg'], ended_minus_last=ev['ended_minus_last_frame_s'],
                arm=ev['arm_dev_max_rad'], grip=ev['grip_min_max'])


if __name__ == '__main__':
    tests = sorted((n, f) for n, f in globals().items() if n[:1] == 't' and n[1:3].isdigit())
    bad = 0
    for n, f in tests:
        try:
            out = f()
            print('PASS', n, '' if out is None else json.dumps(out, ensure_ascii=False))
        except BaseException:   # noqa: BLE001  (the tool refuses with SystemExit)
            bad += 1
            print('FAIL', n)
            traceback.print_exc()
    print(f'{len(tests) - bad}/{len(tests)} passed')
    sys.exit(1 if bad else 0)
