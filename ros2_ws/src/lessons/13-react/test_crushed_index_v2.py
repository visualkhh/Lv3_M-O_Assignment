#!/usr/bin/env python3
"""Tests of the v2 changes only (Lv3 CRUSHED C9 (a) M1-M4). CPU, temporary folders, real photos only read.
The unchanged v1 logic (folders, pick, boxes) is covered by test_crushed_index_v1.py.

    PYTHONPATH=/usr/lib/python3/dist-packages ~/IsaacLab/.venv/bin/python -m pytest -q -p no:cacheprovider \
        lessons/13-react/test_crushed_index_v2.py
"""
import hashlib, json, sys
from pathlib import Path
import numpy as np
import pytest
from PIL import Image

sys.path.insert(0, str(Path(__file__).parent))
sys.dont_write_bytecode = True
import crushed_index_v2 as CI

L = Path(__file__).parent
V1 = {'crushed_index_v1.py': '2ddfd31e', 'crushed_box_review.py': '1b4ce781'}


def test_m1_v1_byte_identical():
    for n, h in V1.items():
        assert hashlib.sha256((L / n).read_bytes()).hexdigest()[:8] == h
    assert (CI.REPO / 'artifacts/crushed_index_v1_draft.log').exists()
    assert CI.MASK_COVER == .95 and CI.MASK_IOU == .70 and CI.MASK_STEP == 12      # v1 limits kept


def lap(tmp, run, grip, n=30):
    d = tmp / run / f'coke250_crushed1_lying_multi_{run[-4:]}'
    d.mkdir(parents=True)
    (d / 'frames.jsonl').write_text(''.join(json.dumps(dict(i=i, phase='orbit', joints=[0, 0, 0, 0, grip])) + '\n' for i in range(n)))
    return d, dict(lap=d.name, run=run, item='coke250_crushed1', orientation='lying', partial=False, started='2026-12-09 18:00:00')


@pytest.fixture
def env(tmp_path, monkeypatch):
    monkeypatch.setattr(CI, 'OUT', tmp_path / 'out')
    monkeypatch.setattr(CI, 'check_rules', lambda: 'rules')
    monkeypatch.setattr(CI, 'rows_of', lambda d, info, run: [])
    return tmp_path


def run_draft(monkeypatch, good, match):
    monkeypatch.setattr(CI, 'collect', lambda: (good, [], []))
    monkeypatch.setattr(CI, 'mask_match', lambda d, F: dict(match[d.parent.name]))
    CI.draft(procs=1)
    return json.loads((CI.OUT / 'DRAFT_crushed_v2.json').read_text())


OK, BAD = dict(n=10, cover=.99, iou=.9), dict(n=10, cover=.2, iou=.1)


def test_m3_gripper_outside_stops(env, monkeypatch):
    good = [lap(env, 'run_1209_1814', .0145), lap(env, 'run_1209_1826', -.0048)]
    with pytest.raises(CI.Stop, match='M3'):
        run_draft(monkeypatch, good, {'run_1209_1814': OK, 'run_1209_1826': OK})
    assert not CI.OUT.exists()


def test_m3_tolerance_edge(env, monkeypatch):
    good = [lap(env, 'run_1209_1814', .0145), lap(env, 'run_1209_1826', .0145 + .0021)]
    with pytest.raises(CI.Stop, match='M3'):
        run_draft(monkeypatch, good, {'run_1209_1814': OK, 'run_1209_1826': OK})


def test_m2_source_only_is_not_evidence(env, monkeypatch):
    with pytest.raises(CI.Stop, match='M2'):
        run_draft(monkeypatch, [lap(env, 'run_1209_1814', .0145)], {'run_1209_1814': OK})


def test_m2_source_missing_stops(env, monkeypatch):
    with pytest.raises(CI.Stop, match='M2'):
        run_draft(monkeypatch, [lap(env, 'run_1209_1826', .0145)], {'run_1209_1826': OK})


def test_m2_other_lap_fails_c9(env, monkeypatch):
    good = [lap(env, 'run_1209_1814', .0145), lap(env, 'run_1209_1826', .0145), lap(env, 'run_1209_1838', .0145)]
    with pytest.raises(CI.Stop, match='gripper mask moved'):
        run_draft(monkeypatch, good, {'run_1209_1814': OK, 'run_1209_1826': OK, 'run_1209_1838': BAD})
    assert not CI.OUT.exists()


def test_m2_pass_records_source(env, monkeypatch):
    good = [lap(env, 'run_1209_1814', .0145), lap(env, 'run_1209_1826', .0146)]
    D = run_draft(monkeypatch, good, {'run_1209_1814': BAD, 'run_1209_1826': OK})   # source result is not judged
    assert D['masks'][good[0][0].name]['self_source'] and not D['masks'][good[1][0].name]['self_source']
    assert D['gripper_joint'][good[1][0].name]['ok']


def test_m4_overlap_and_overlay(tmp_path, monkeypatch):
    monkeypatch.setattr(CI, 'OUT', tmp_path / 'out')
    monkeypatch.setattr(CI, 'MULTI', tmp_path)
    CI.OUT.mkdir()
    G = np.zeros((480, 640), bool)
    G[400:480, 0:100] = True
    monkeypatch.setattr(CI, '_M', [G])
    (tmp_path / 'r/a/rgb').mkdir(parents=True)
    Image.new('RGB', (640, 480)).save(tmp_path / 'r/a/rgb/000000.png')
    row = dict(lap='a', review='ok', rgb='r/a/rgb/000000.png', i=0)
    rows = [dict(row, box_rev=[300, 100, 100, 100]), dict(row, box_rev=[50, 450, 100, 100], i=1), dict(row, review='unusable', box_rev=None)]
    m = CI.m4_check(rows)['a']
    # box 2 clipped to 640x480: 100 x 30 = 3000 px, mask inside 50 x 30 = 1500; box 1 10000 px, 0 inside
    assert m['frames'] == 2 and m['frac'] == round(1500 / 13000, 5) and m['worst_frame'] == 1
    assert (CI.OUT / 'm4_overlay_a.png').exists()
    with pytest.raises(CI.Stop, match='no overwrite'):
        CI.m4_check(rows)


def test_real_mask_meta():
    M = json.loads(CI.MASK_META.read_text())
    assert M['source_run'] == CI.MASK_SRC_RUN and M['mask_sha256'] == hashlib.sha256(CI.MASK.read_bytes()).hexdigest()
    assert M['script_sha256'] == hashlib.sha256((L / 'make_gripper_mask_1209.py').read_bytes()).hexdigest()
    assert all(v['ok'] for v in M['gripper_joint'].values()) and M['method'] == dict(step=25, v_dark=70, frac=.95,
                                                                                       same_as='orbit_train_index_v1.gripper_mask')


if __name__ == '__main__':          # python3 test_crushed_index_v2.py -> pytest summary line ("9 passed") and its exit code
    rc = pytest.main(['-q', '-p', 'no:cacheprovider', __file__])
    print('exit', int(rc))
    sys.exit(int(rc))
