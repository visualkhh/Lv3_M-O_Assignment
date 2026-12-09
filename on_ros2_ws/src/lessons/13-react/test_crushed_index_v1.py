#!/usr/bin/env python3
"""Tests of CRUSHED-INDEX-01 (CPU, no VLM, no real crushed photos). Fake crushed folders are copies of 12-07 laps in a temporary
folder, never in artifacts/orbit_multi_v1.

    PYTHONPATH=/usr/lib/python3/dist-packages ~/IsaacLab/.venv/bin/python -m pytest -q -p no:cacheprovider \
        lessons/13-react/test_crushed_index_v1.py
"""
import contextlib, json, math, shutil, sys, threading, types, urllib.error, urllib.request
from multiprocessing import Pool
from pathlib import Path
import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).parent))
sys.dont_write_bytecode = True
import capture_split
import crushed_box_review as CR
import crushed_eval_v1 as E
import crushed_index_v1 as CI
import orbit_box_v2 as BV

REAL, T1 = CI.REPO / 'artifacts/orbit_real_v1', CI.REPO / 'artifacts/orbit_train_v1'
EVAL = CI.REPO / 'artifacts/crushed_eval_v1'
IDX = CI.jsonl(T1 / 'index_v1c.jsonl')
LAPDIR = {r['lap']: REAL / Path(r['rgb']).parent.parent for r in IDX}
FAKE = {'coke250_standing_20261207-172741': ('coke250_crushed1', 'standing'),
        'coke250_lying_20261207-173430': ('coke250_crushed1', 'lying'),
        'chocoemong190_choco_standing_20261207-155702': ('chocoemong190_choco_crushed1', 'standing'),
        'chocoemong190_choco_lying_20261207-160712': ('chocoemong190_choco_crushed1', 'lying')}
SHARED = ('box', 'box_quality', 'box_fail', 'gripper_frac', 'box_auto', 'box_auto_src', 'angle_deg', 'target_uv', 'phase', 'i')


# ---------------------------------------------------------------- originals never change (C7, C8, test 4)
def snapshot():
    with Pool(12) as p:
        laps = dict(zip(map(str, LAPDIR.values()), p.map(CI.tree_sha, LAPDIR.values())))
    fixed = [p for p in T1.rglob('*') if p.is_file() and p.stat().st_size < 50e6]
    fixed += [p for p in EVAL.rglob('*') if p.is_file()] + CI.RULE_FILES + [CI.L / 'crushed_eval_v1.py']
    return dict(laps=laps, files={str(p): CI.sha(p) for p in sorted(fixed)}, eval_list=sorted(map(str, EVAL.rglob('*'))),
                multi=CI.REPO.joinpath('artifacts/orbit_multi_v1').exists(),
                out=sorted(map(str, (CI.REPO / 'artifacts/crushed_index_v1').rglob('*'))))


@pytest.fixture(scope='session', autouse=True)
def originals_unchanged():
    a = snapshot()
    yield
    b = snapshot()
    assert a == b, [k for k in a if a[k] != b[k]]


# ---------------------------------------------------------------- test 1: full 12-07 regression
def test_1207_regression_all_frames():
    jobs, want = [], []
    for lap, d in LAPDIR.items():
        F = {f['i']: f for f in CI.jsonl(d / 'frames.jsonl')}
        K, bl = json.loads((d / 'camera_info.json').read_text())['k'], capture_split.blocks(lap)
        for r in (r for r in IDX if r['lap'] == lap):
            f = F[r['i']]
            jobs.append((d, f, K))
            want.append(r)
            deg = math.degrees(f['lap_rad'])
            assert round(deg, 2) == r['angle_deg']
            assert r['split'] == ('excluded' if f['phase'] != 'orbit' else capture_split.label(deg % 360., bl))
    with Pool(20) as p:
        got = p.map(CI.boxes, jobs, chunksize=8)
    assert len(got) == 3497
    bad = [(w['lap'], w['i'], k, g[k], w[k]) for g, w in zip(got, want) for k in g if g[k] != w[k]]
    assert bad == []


# ---------------------------------------------------------------- fake capture folders
def fake_lap(dst, src, item, orient, step=2):
    d = dst / f'{item}_{orient}_multi_{src.name[-15:]}'
    for k in ('rgb', 'depth'):
        (d / k).mkdir(parents=True)
    F = CI.jsonl(src / 'frames.jsonl')[::step]
    for f in F:
        for k in ('rgb', 'depth'):
            shutil.copyfile(src / k / f"{f['i']:06d}.png", d / k / f"{f['i']:06d}.png")
    (d / 'frames.jsonl').write_text(''.join(json.dumps(f) + '\n' for f in F))
    S = json.loads((src / 'summary.json').read_text())
    (d / 'summary.json').write_text(json.dumps(dict(S, item=item, orientation=orient, started='2026-12-10 11:00:00')))
    shutil.copyfile(src / 'camera_info.json', d / 'camera_info.json')
    return d


@pytest.fixture(scope='module')
def base(tmp_path_factory):
    """rules -> four fake crushed laps -> draft, once. Tests copy the small output folder."""
    root = tmp_path_factory.mktemp('crushed')
    old = CI.MULTI, CI.OUT
    CI.MULTI, CI.OUT = root / 'multi', root / 'out'
    try:
        CI.rules()
        for src, (item, orient) in FAKE.items():
            fake_lap(CI.MULTI / 'run_1210_1100', LAPDIR[src], item, orient)
        shutil.copytree(CI.MULTI / 'run_1210_1100' / [x.name for x in (CI.MULTI / 'run_1210_1100').iterdir()][0],
                        CI.MULTI / 'run_1210_1130' / [x.name for x in (CI.MULTI / 'run_1210_1100').iterdir()][0])  # copied twice
        CI.draft()
    finally:
        CI.MULTI, CI.OUT = old
    return root


@pytest.fixture
def env(base, tmp_path, monkeypatch):
    shutil.copytree(base / 'out', tmp_path / 'out')
    monkeypatch.setattr(CI, 'MULTI', base / 'multi')
    monkeypatch.setattr(CI, 'OUT', tmp_path / 'out')
    monkeypatch.delenv('ORBIT_REVIEW_DIR', raising=False)
    return tmp_path / 'out'


def todo(out):
    return [r for r in CI.jsonl(out / 'draft_crushed_v1.jsonl') if r['split'] == CI.SPLIT]


def write_review(out, edit=None, skip=()):
    (out / 'review').mkdir()
    with open(out / 'review/events.jsonl', 'w') as f:
        for n, r in enumerate(todo(out)):
            if n in skip:
                continue
            e = dict(key=f"{r['lap']}/{r['i']}", status='ok', box=r['box_auto'], occluded=False, auto=r['box_auto'], edited=False)
            f.write(json.dumps((edit or (lambda n, e: e))(n, e)) + '\n')


def write_notes(out, **kw):
    s = dict(description='옆면 가운데 눌림', phone_photo=None, floor='파란 카펫', floor_same_as_1207=True, lighting=None)
    (out / 'capture_notes.json').write_text(json.dumps(
        dict(shapes={k: dict(s, **kw) for k in ('coke250_crushed1', 'chocoemong190_choco_crushed1')}), ensure_ascii=False))


def stops(fn, *a, match, **k):
    with pytest.raises(SystemExit, match=match):
        fn(*a, **k)


# ---------------------------------------------------------------- draft
def test_draft_rows(env):
    rows, D = CI.jsonl(env / 'draft_crushed_v1.jsonl'), json.loads((env / 'DRAFT_crushed_v1.json').read_text())
    assert len(D['used']) == 4 and not D['rejected'] and len(D['duplicates']) == 1
    ref = {(r['lap'], r['i']): r for r in IDX}
    back = {f'{it}_{o}_multi_{s[-15:]}': s for s, (it, o) in FAKE.items()}
    for r in rows:
        w = ref[(back[r['lap']], r['i'])]
        assert set(w) <= set(r) and r['crushed'] is True and r['view'] is None
        assert r['split'] in (CI.SPLIT, 'excluded') and (r['split'] == 'excluded') == (r['exclude_reason'] is not None)
        if r['split'] == CI.SPLIT:
            assert {k: r[k] for k in SHARED} == {k: w[k] for k in SHARED}
        assert (CI.MULTI / r['rgb']).exists() and (CI.MULTI / r['depth']).exists()
    for lap in back:
        a = [r['angle_deg'] for r in rows if r['lap'] == lap and r['split'] == CI.SPLIT]
        assert 60 < len(a) <= 121 and min(np.diff(a)) >= CI.STEP_DEG - .02


def test_pick_angle_only():
    F = [dict(i=0, phase='align', lap_rad=0.)] + [dict(i=k + 1, phase='orbit', lap_rad=-math.radians(v))
                                                 for k, v in enumerate((0, 1.1, 2.9, 3.0, 5.9, 6.2, 9.1, 9.3))]
    assert sorted(CI.pick(F)) == [1, 4, 6, 8]
    full = [dict(i=k, phase='orbit', lap_rad=math.radians(.5 * k)) for k in range(1441)]
    assert len(CI.pick(full)) == 241


# ---------------------------------------------------------------- rejected folders (I2, I3, C3)
def one(tmp_path):
    src = next(iter(FAKE))
    return fake_lap(tmp_path / 'run_1', LAPDIR[src], *FAKE[src], step=40)


def edit_json(p, **kw):
    p.write_text(json.dumps(dict(json.loads(p.read_text()), **kw)))


@pytest.mark.parametrize('name,change,copy', [
    ('lap', lambda d: edit_json(d / 'summary.json', lap_deg=359.9, reason='ctrl_c'), False),
    ('arm_moved', lambda d: edit_json(d / 'summary.json', reason='arm_moved(0.1 rad)'), False),
    ('sensor_stale', lambda d: edit_json(d / 'summary.json', reason='sensor_stale(odom 1.0 s)'), False),
    ('depth 7 files|depth 8 files', lambda d: sorted((d / 'depth').glob('*.png'))[3].unlink(), True),
    ('640x360', lambda d: edit_json(d / 'camera_info.json', width=640, height=360), False),
    ('broken', lambda d: sorted((d / 'rgb').glob('*.png'))[2].write_bytes(sorted((d / 'rgb').glob('*.png'))[2].read_bytes()[:9000]), True),
    ('unreadable', lambda d: (d / 'summary.json').unlink(), True),
    ('does not match', lambda d: edit_json(d / 'summary.json', orientation='lying'), False)])
def test_folder_rejected(tmp_path, name, change, copy):
    import re
    d = one(tmp_path)
    assert CI.check_folder(d)[1] == []
    change(d)
    info, why = CI.check_folder(d)
    assert why and re.search(name, ' '.join(why)), why
    assert info['copy_suspect'] == copy


def test_partial_lap_is_used_and_marked(tmp_path):
    d = one(tmp_path)
    edit_json(d / 'summary.json', lap_deg=512.3, reason='target_lost(3 s)')
    info, why = CI.check_folder(d)
    assert why == [] and info['partial'] is True


def test_same_name_other_content_stops(tmp_path, monkeypatch):
    d = one(tmp_path / 'm')
    monkeypatch.setattr(CI, 'MULTI', tmp_path / 'm')
    shutil.copytree(d, tmp_path / 'm/run_2' / d.name)
    assert len(CI.collect()[0]) == 1
    edit_json(tmp_path / 'm/run_2' / d.name / 'summary.json', frames_saved=1)
    stops(CI.collect, match='different content')


def test_unknown_item_stops(tmp_path, monkeypatch):
    src = next(iter(FAKE))
    fake_lap(tmp_path / 'run_1', LAPDIR[src], 'sprite_crushed1', 'standing', step=60)
    monkeypatch.setattr(CI, 'MULTI', tmp_path)
    stops(CI.collect, match='not <known item>')


# ---------------------------------------------------------------- mask (I5, C9) and boxes (I6, C4)
def test_mask_moved_stops_without_output(base, tmp_path, monkeypatch):
    monkeypatch.setattr(CI, 'OUT', tmp_path / 'out')
    monkeypatch.setattr(CI, 'MULTI', tmp_path / 'm')
    CI.rules()
    src = next(iter(FAKE))
    d = fake_lap(tmp_path / 'm/run_1', LAPDIR[src], *FAKE[src], step=2)
    for p in (d / 'rgb').glob('*.png'):
        Image.fromarray(np.roll(np.asarray(Image.open(p)), 40, 1)).save(p)
    stops(CI.draft, match='gripper mask moved')
    assert sorted(p.name for p in (tmp_path / 'out').iterdir()) == ['RULES_v1.json']


def render(h, half=.026, colour=(200, 30, 30), size=(480, 640)):
    """Depth (mm) and colour of a flat floor and one box of height h in front of the 12-07 camera. -> frame, K, depth, rgb"""
    d = LAPDIR['coke250_standing_20261207-172741']
    f = CI.jsonl(d / 'frames.jsonl')[20]
    K = json.loads((d / 'camera_info.json').read_text())['k']
    T = np.array(f['cam_to_odom'], float)
    v, u = np.mgrid[0:size[0], 0:size[1]]
    r = np.stack([(u - K[2]) / K[0], (v - K[5]) / K[4], np.ones(u.shape)], -1) @ T[:3, :3].T
    o = T[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        floor = np.where(r[..., 2] < 0, -o[2] / r[..., 2], np.inf)
        c = np.array([*f['target_odom'], 0.])
        lo, hi = (c - [half, half, 0] - o) / r, (c + [half, half, h] - o) / r
    near, far = np.minimum(lo, hi).max(-1), np.maximum(lo, hi).min(-1)
    hit = (near < far) & (near > 0)
    z = np.where(hit, np.minimum(near, floor), floor)
    rgb = np.full((*size, 3), 90, np.uint8)
    rgb[hit] = colour
    return f, K, np.where(np.isfinite(z) & (z < 3), z * 1000, 0).astype(np.uint16), rgb


def run_box(tmp_path, h, colour, uv):
    f, K, dep, rgb = render(h, colour=colour)
    for k in ('rgb', 'depth'):
        (tmp_path / k).mkdir(exist_ok=True)
    Image.fromarray(dep).save(tmp_path / f"depth/{f['i']:06d}.png")
    Image.fromarray(rgb).save(tmp_path / f"rgb/{f['i']:06d}.png")
    return CI.boxes((tmp_path, dict(f, target_uv=f['target_uv'] if uv else None), K))


def test_flattened_item_below_height_limit(tmp_path):
    tall = run_box(tmp_path, .06, (200, 30, 30), True)
    assert tall['box'] and tall['box_auto_src'] == 'depth+colour'
    low = run_box(tmp_path, .025, (200, 30, 30), True)           # crushed flat: top < 3 cm -> no depth box, colour still finds it
    assert low['box'] is None and '덩어리 없음' in low['box_fail'] and low['box_auto_src'] == 'colour_at_target_uv'
    for uv in (True, False):                                     # flat and grey like the floor -> auto_none, no crash
        none = run_box(tmp_path, .025, (90, 90, 90), uv)
        assert none['box_auto'] is None and none['box_auto_src'] == 'none'


def test_auto_none_excluded_counted_and_over_limit(base, tmp_path, monkeypatch):
    monkeypatch.setattr(CI, 'MULTI', base / 'multi')
    d, info = CI.collect()[0][0]
    n = len(CI.pick(CI.jsonl(d / 'frames.jsonl')))
    fake = lambda jobs: [dict(box=None, box_fail='x', gripper_frac=None, box_auto=None if k % 10 == 0 else [1, 2, 30, 40],
                              box_auto_src='none' if k % 10 == 0 else 'depth') for k in range(len(jobs))]
    rows = CI.rows_of(d, info, fake)
    c = CI.per_folder(rows)[d.name]
    assert c['selected'] == n and c['auto_none'] == math.ceil(n / 10) and c['auto_none_frac'] > CI.AUTO_NONE_MAX
    assert all(r['split'] == 'excluded' for r in rows if r['exclude_reason'] == 'auto_none')
    assert sum(r['split'] == CI.SPLIT for r in rows) == n - c['auto_none']      # no neighbour takes the place (C2)


def test_final_stops_over_auto_none_limit(env):
    write_review(env)
    write_notes(env)
    edit_json(env / 'DRAFT_crushed_v1.json', auto_none_over_limit=['coke'])
    stops(CI.final, match='report to Lv3')
    CI.final('Lv3 ruling text')
    assert json.loads((env / 'INDEX_crushed_v1.json').read_text())['auto_none_ruling'] == 'Lv3 ruling text'


# ---------------------------------------------------------------- rules (C1)
def test_rules_refused_after_photos_and_on_change(base, env, tmp_path, monkeypatch):
    stops(CI.rules, match='already exist')
    for k, v in (('files', {}), ('rules', {})):
        p = env / 'RULES_v1.json'
        keep = p.read_text()
        edit_json(p, **{k: v})
        for fn in (CI.draft, CI.final, CI.report, CR.setup):
            stops(fn, match='report to Lv3 first')
        p.write_text(keep)
    CI.check_rules()
    r = json.loads((env / 'RULES_v1.json').read_text())
    assert len(r['files']) == 8 and r['files']['lessons/13-react/orbit_box_review.py'].startswith('ed8216b9')


# ---------------------------------------------------------------- final (I9)
def test_final_and_refusals(env, base):
    stops(CI.final, match='missing events')
    write_review(env, skip=(5,))
    write_notes(env)
    stops(CI.final, match='1 frames not reviewed')
    shutil.rmtree(env / 'review')
    write_review(env, edit=lambda n, e: dict(e, auto=[0, 0, 1, 1]) if n == 3 else e)
    stops(CI.final, match='another automatic box')
    shutil.rmtree(env / 'review')
    write_review(env, edit=lambda n, e: dict(e, box=None) if n == 3 else e)
    stops(CI.final, match='is not a box')
    shutil.rmtree(env / 'review')
    write_review(env, edit=lambda n, e: dict(e, status='unusable', box=None) if n == 0 else
                 dict(e, box=[10, 20, 50, 60], occluded=True) if n == 1 else e)
    write_notes(env, description='')
    stops(CI.final, match='no description')
    write_notes(env)
    assert not (env / 'index_crushed_v1.jsonl').exists()
    CI.final()
    rows, I = CI.jsonl(env / 'index_crushed_v1.jsonl'), json.loads((env / 'INDEX_crushed_v1.json').read_text())
    sel = [r for r in rows if r['split'] == CI.SPLIT]
    assert sel[0]['review'] == 'unusable' and sel[0]['box_rev'] is None
    assert sel[1]['box_rev'] == [10, 20, 50, 60] and sel[1]['box_edited'] and sel[1]['occluded'] and not sel[2]['box_edited']
    c = list(I['per_folder'].values())
    assert sum(x['user_x'] for x in c) == 1 and sum(x['used'] for x in c) == len(sel) - 1
    assert all(v['statement'] == '다른 날, 같은 바닥' and v['use'] == '환경 독립 아님(추가 학습용)' for v in I['environment'].values())
    stops(CI.final, match='no overwrite')
    stops(CI.draft, match='no overwrite')
    stops(CR.setup, match='review is closed')


def test_photo_or_folder_change_after_draft_stops(env, base, tmp_path, monkeypatch):
    write_review(env)
    write_notes(env)
    shutil.copytree(base / 'multi', tmp_path / 'm')
    monkeypatch.setattr(CI, 'MULTI', tmp_path / 'm')
    x = json.loads((env / 'DRAFT_crushed_v1.json').read_text())['used'][0]
    p = sorted((tmp_path / 'm' / x['run'] / x['lap'] / 'rgb').glob('*.png'))[0]
    keep = p.read_bytes()
    p.write_bytes(keep + b'x')
    stops(CI.final, match='changed after the draft')
    p.write_bytes(keep)
    (tmp_path / 'm/run_9/coke250_crushed2_standing_multi_x').mkdir(parents=True)
    stops(CI.final, match='set of crushed folders changed')


def test_env_label():
    assert CI.env_label('2026-12-07 18:00:00', None)['statement'] == '같은 날, 바닥 정보 없음'
    assert CI.env_label('2026-12-10 18:00:00', None)['use'] == '환경 독립 아님(추가 학습용)'
    assert CI.env_label('2026-12-10 18:00:00', False)['use'] == '독립 검증용'


# ---------------------------------------------------------------- review launcher (C7)
def test_review_server_writes_only_new_folder(env):
    ev0 = {p: CI.sha(T1 / 'review' / p) for p in ('events.jsonl', 'lap_ref.json')}
    T, s = CR.server(0)
    threading.Thread(target=s.serve_forever, daemon=True).start()
    url = f'http://127.0.0.1:{s.server_address[1]}'
    try:
        rows = json.load(urllib.request.urlopen(url + '/data'))['rows']
        assert len(rows) == len(todo(env)) and T.RV == env / 'review' and T.SRC == CI.MULTI
        q = urllib.parse.quote
        assert urllib.request.urlopen(url + '/img?p=' + q(rows[0]['rgb'])).read()[:4] == b'\x89PNG'
        with pytest.raises(urllib.error.HTTPError):
            urllib.request.urlopen(url + '/img?p=' + q(IDX[0]['rgb']))          # 12-07 photo is not served
        post = lambda path, o: urllib.request.urlopen(urllib.request.Request(url + path, json.dumps(o).encode())).status
        for r in rows:
            assert post('/save', dict(key=r['key'], status='ok', box=r['auto'], occluded=False, auto=r['auto'], edited=False)) == 200
        with pytest.raises(urllib.error.HTTPError):
            post('/save', dict(key=f"{IDX[0]['lap']}/0", status='ok', box=[1, 1, 2, 2]))
        assert post('/ref', dict(lap=rows[0]['lap'], i=0, angle=0.)) == 200
    finally:
        s.shutdown()
    assert ev0 == {p: CI.sha(T1 / 'review' / p) for p in ev0}
    write_notes(env)
    CI.final()                                                                  # the saved events are accepted as they are


def test_review_refuses_outside_path(env, tmp_path, monkeypatch):
    (tmp_path / 'elsewhere').mkdir()
    (env / 'review').symlink_to(tmp_path / 'elsewhere')
    stops(CR.setup, match='outside')
    (env / 'review').unlink()
    monkeypatch.setenv('ORBIT_REVIEW_DIR', str(tmp_path))
    stops(CR.setup, match='ORBIT_REVIEW_DIR')


# ---------------------------------------------------------------- rehearsal: extract_crushed input with a fake VLM (C8)
class FakeT:
    def __init__(self, a): self.a = a
    def to(self, *a, **k): return self
    def reshape(self, *s): return FakeT(np.zeros(s, np.float32))
    def cpu(self): return self
    def numpy(self): return self.a


def test_rehearsal_extract_then_report(env, tmp_path, monkeypatch):
    before = sorted(map(str, EVAL.rglob('*')))
    assert E.check_prereg()['version'] == 1                      # the real frozen code and prereg still agree
    write_review(env, edit=lambda n, e: dict(e, status='unusable', box=None) if n == 0 else e)
    write_notes(env)
    CI.final()
    ev = tmp_path / 'eval'
    ev.mkdir()
    seen = []
    torch = types.SimpleNamespace(from_numpy=FakeT, float16=None, inference_mode=contextlib.nullcontext,
                                  cuda=types.SimpleNamespace(max_memory_allocated=lambda: 0))
    model = types.SimpleNamespace(vision_model=lambda pixel_values: types.SimpleNamespace(last_hidden_state=FakeT(None)))
    monkeypatch.setattr(E, 'OUT', ev)
    monkeypatch.setattr(E, 'check_prereg', lambda *a: {})
    monkeypatch.setattr(E, 'gpu_check', lambda: [])
    monkeypatch.setattr(E, '_load_vlm', lambda: (torch, model, lambda im: (seen.append(im.size), np.zeros(960, np.float32))[1]))
    E.extract_crushed(env / 'index_crushed_v1.jsonl', CI.MULTI)
    I = json.loads((env / 'INDEX_crushed_v1.json').read_text())
    n = sum(c['used'] for c in I['per_folder'].values())
    assert len(np.load(ev / 'crushed_features.npz')['keys']) == n == len(todo(env)) - 1
    assert seen == [(512, 512)] * (4 * n)
    assert before == sorted(map(str, EVAL.rglob('*'))) and not (EVAL / 'crushed_features.npz').exists()
    # report step on a made-up results.json: 10 auto_none frames added to one lap
    Rc = [r for r in CI.jsonl(env / 'index_crushed_v1.jsonl') if r['split'] != 'excluded' and r['review'] == 'ok']
    lap = np.array([r['lap'] for r in Rc])
    cls = np.array([E.TYPE_OF_ITEM[E.base_item(r['item'])] for r in Rc])
    hit = np.arange(len(Rc)) % 4 != 0
    s = E.c4(lap, cls, hit)
    dec = E.decide(s, s, s, s, s)
    assert dec['verdict'].endswith('(참고)') and s['missing'] == ['pet']
    L0 = lap[0]
    e1 = dict(acc=round(float(hit.mean()), 3), per_lap={l: round(float(hit[lap == l].mean()), 3) for l in sorted(set(lap))})
    res = dict(e1={'auto_type_main': e1, 'rev_type_main': e1, 'box': {}},
               e2={c: dict(crushed={'a': dict(alpha=1., main=s)}, decision=dict(main=dec)) for c in ('rev', 'auto')})
    (tmp_path / 'results.json').write_text(json.dumps(res, default=float))
    monkeypatch.setattr(CI, 'RESULTS', tmp_path / 'results.json')
    I['per_folder'][L0]['auto_none'] = 10
    (env / 'INDEX_crushed_v1.json').write_text(json.dumps(I))
    CI.report()
    P = json.loads((env / 'REPORT_crushed_v1.json').read_text())
    assert P['conclusions']['rev']['main'] == dec['verdict'] + ' (pet 없음) (참고: 모양 1개)'
    assert P['e1_auto']['auto_type_main']['acc_auto_none_wrong'] == round(hit.sum() / (len(hit) + 10), 3)
    assert P['e1_auto']['auto_type_main']['per_lap'][L0] == round(hit[lap == L0].sum() / ((lap == L0).sum() + 10), 3)
    assert P['e2_auto']['a_main']['score_auto_none_wrong'] < P['e2_auto']['a_main']['score'] and 'rev_type_main' not in P['e1_auto']
    assert json.loads((tmp_path / 'results.json').read_text()) == json.loads(json.dumps(res, default=float))


def test_caveats():
    assert CI.caveats({'can': ['a', 'b'], 'pack': ['c', 'd'], 'pet': ['e', 'f']}) == []
    assert CI.caveats({'can': ['a', 'b'], 'pack': ['c']}) == ['pet 없음', '참고: 모양 1개']


def test_same_item_rules_as_frozen_code():
    assert CI.TYPE_OF_ITEM == E.TYPE_OF_ITEM
    assert all(CI.base_item(k + '_crushed2') == E.base_item(k + '_crushed2') == k for k in E.TYPE_OF_ITEM)
    assert np.array_equal(BV.ndi.binary_dilation(CI.mask_1207(), iterations=12), BV.GMD)
