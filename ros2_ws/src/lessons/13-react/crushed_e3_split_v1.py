#!/usr/bin/env python3
"""CRUSHED-EVAL E3 split (CRUSHED_E3_REQUEST.md 8266e9fe, Lv3 conditional approval E1-E6, 12-09). Fixed BEFORE E1/E2 run (E2).

Rule (decided before freezing, the same for every crushed lap):
- 2 validation blocks of 18 deg azimuth per lap (az = |lap angle| mod 360). Block 2 is about opposite block 1 (180 +- 30 deg).
- Lv3 E1: a block is validation in EVERY pass of the lap (near and far ring of the 720 deg spiral, and the 0-46 deg overlap of
  the 406 deg lap), so no training frame shares a validation azimuth. +-6 deg around each block = gap (neither train nor val).
  Why 2 x 18 deg in every pass instead of "36 deg near + 36 deg far at different azimuths": with E1 the latter removes 16.7 %
  of the lap from training (val 10 % + gaps), 2 x 18 deg removes 6.7 % gaps for the same 10 % validation.
- Block starts come from sha256('CRUSHED_E3_SPLIT_v1|<lap folder name>') (no tuning, no look at results).
Writes artifacts/crushed_e3_v1/CRUSHED_E3_SPLIT_v1.json once. Refuses if E1/E2 results already exist.
    python3 lessons/13-react/crushed_e3_split_v1.py            # write (once)
    python3 lessons/13-react/crushed_e3_split_v1.py check      # recompute and compare with the frozen file
Use: label(angle_deg, blocks) -> 'train' | 'val' | 'gap'. Val is reported once; never used for alpha, early stop or re-runs (E3).
"""
import hashlib, json, math, random, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crushed_index_v2 as CI      # noqa: E402  (folders, pick rule)

REPO = CI.REPO
OUT = REPO / 'artifacts/crushed_e3_v1'
SPLIT = OUT / 'CRUSHED_E3_SPLIT_v1.json'
RESULTS = REPO / 'artifacts/crushed_eval_v1/results.json'           # E1/E2 output: must not exist yet
LAPS = ('run_1209_1814', 'run_1209_1826', 'run_1209_1838')
BLOCK_DEG, GAP_DEG, N_BLOCKS, OPP_JITTER = 18, 6, 2, 30
SEED_TAG = 'CRUSHED_E3_SPLIT_v1|'


def blocks(lap_name):
    rnd = random.Random(int(hashlib.sha256((SEED_TAG + lap_name).encode()).hexdigest()[:16], 16))
    a1 = rnd.randrange(360)
    a2 = (a1 + 180 + rnd.randrange(-OPP_JITTER, OPP_JITTER + 1)) % 360
    return [[a1, (a1 + BLOCK_DEG) % 360], [a2, (a2 + BLOCK_DEG) % 360]]


def label(angle_deg, bl):
    az = abs(angle_deg) % 360.
    d = [(az - a) % 360. for a, _ in bl]
    if any(x < BLOCK_DEG for x in d):
        return 'val'
    if any(x < BLOCK_DEG + GAP_DEG or x >= 360. - GAP_DEG for x in d):
        return 'gap'
    return 'train'


def lap_dir(run):
    ds = [d for d in (CI.MULTI / run).iterdir() if d.is_dir()]
    assert len(ds) == 1, run
    return ds[0]


def compute():
    out = {}
    for run in LAPS:
        d = lap_dir(run)
        F = [f for f in CI.jsonl(d / 'frames.jsonl') if f['phase'] == 'orbit']
        sel = CI.pick(F)
        bl = blocks(d.name)
        cnt = {}
        for name, rows in (('orbit_frames', F), ('picked_3deg', [f for f in F if f['i'] in sel])):
            c = {'train': 0, 'val': 0, 'gap': 0}
            for f in rows:
                c[label(math.degrees(f['lap_rad']), bl)] += 1
            n = sum(c.values())
            cnt[name] = dict(c, n=n, val_frac=round(c['val'] / n, 4), gap_frac=round(c['gap'] / n, 4), train_frac=round(c['train'] / n, 4))
        lap_deg = max(abs(math.degrees(f['lap_rad'])) for f in F)
        out[d.name] = dict(run=run, blocks_az_deg=bl, lap_deg=round(lap_deg, 1), counts=cnt,
                           frames_sha256=CI.sha(d / 'frames.jsonl'))
    return out


def main(mode='write'):
    laps = compute()
    body = dict(rule=dict(block_deg=BLOCK_DEG, gap_deg=GAP_DEG, blocks_per_lap=N_BLOCKS, block2='block1 + 180 +- %d deg' % OPP_JITTER,
                          az='|degrees(lap_rad)| mod 360', every_pass=True, seed='sha256(%r + lap folder name)[:16]' % SEED_TAG,
                          pick='crushed_index_v2.pick (3 deg, orbit phase)'),
                laps=laps)
    if mode == 'check':
        F = json.loads(SPLIT.read_text())
        same = {k: F[k] == json.loads(json.dumps(v)) for k, v in body.items()}
        print('same as frozen' if all(same.values()) else f'DIFFERENT {same}', CI.sha(SPLIT)[:8])
        sys.exit(0 if all(same.values()) else 1)
    if SPLIT.exists():
        sys.exit('stop: split exists (frozen, no overwrite)')
    if RESULTS.exists():
        sys.exit('stop: E1/E2 results exist: the split must be fixed before them (Lv3 E2)')
    OUT.mkdir(parents=True, exist_ok=True)
    SPLIT.write_text(json.dumps(dict(
        schema='crushed_e3_split_v1', lv3='CRUSHED E3 conditional approval 12-09 (E1 every-pass exclusion, E2 frozen before E1/E2)',
        request='lessons/13-react/CRUSHED_E3_REQUEST.md', script_sha256=CI.sha(__file__), label_meaning=
        '같은 모양 검증(추가 학습용, 새 모양 성능 아님); crushed2 is not trained (new-shape test only, E5)', **body),
        indent=1, ensure_ascii=False))
    for k, v in laps.items():
        print(k, v['blocks_az_deg'], v['counts']['picked_3deg'])
    print('split', SPLIT, CI.sha(SPLIT)[:8])


if __name__ == '__main__':
    main(sys.argv[1] if len(sys.argv) > 1 else 'write')
