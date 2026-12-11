#!/usr/bin/env python3
"""Fake tests for crushed_e3_360 pure parts (no GPU, no artifacts written)."""
import sys
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import numpy as np
import crushed_e3_360 as T

FAILS = []
def ok(c, m):
    print(('PASS ' if c else 'FAIL ') + m)
    if not c: FAILS.append(m)

def main():
    ok(T.shape_of('coke250_crushed2') == ('coke250', 'crushed2'), 'shape_of crushed')
    ok(T.shape_of('chocoemong190_choco_crushed3') == ('chocoemong190_choco', 'crushed3'), 'shape_of choco')
    ok(T.shape_of('coke250') == ('coke250', None), 'shape_of intact')
    ok(T.type_of('coke250_crushed3') == 'can' and T.type_of('chocoemong190_choco_crushed2') == 'pack', 'type_of')
    rows = [{'item': 'coke250_crushed2'}, {'item': 'coke250_crushed3'}, {'item': 'coke250_crushed2'}, {'item': 'chocoemong190_choco_crushed2'}]
    hs = T.heldout_shapes(rows)
    ok(hs == [('chocoemong190_choco', 'crushed2'), ('coke250', 'crushed2'), ('coke250', 'crushed3')], 'heldout shapes')
    m = T.train_mask_m2([T.shape_of(r['item']) for r in rows], ('coke250', 'crushed2'))
    ok(list(m) == [False, True, False, True], 'M2 mask drops only held shape')
    c, _ = T.recommend({'a': .96, 'b': .97}, {'a': .97, 'b': .99}); ok(c == 'enough', 'enough when M2 min >= ceil')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .50, 'b': .60}); ok(c == 'more_shapes', 'more_shapes on gain')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .32, 'b': .41}); ok(c == 'no_gain', 'no_gain small gain')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .3449, 'b': .4449}); ok(c == 'no_gain', 'gain just under .05')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .35, 'b': .45}); ok(c == 'more_shapes', 'gain exactly .05')
    c, _ = T.recommend({'a': .96}, {'a': None}); ok(c == 'enough', 'single shape high')
    c, _ = T.recommend({'a': .50}, {'a': None}); ok(c == 'unmeasurable', 'single shape low -> unmeasurable')
    c, _ = T.recommend({}, {}); ok(c == 'no_data', 'no data')
    c, _ = T.recommend({'a': .2, 'b': .99}, {'a': .96, 'b': .95}); ok(c == 'enough', 'enough at exactly ceil')
    m = T.train_mask_m2c([T.shape_of(r['item']) for r in rows], ('coke250', 'crushed2'))
    ok(list(m) == [False, False, False, True], 'M2c keeps only other-type 12-10 rows')
    m = T.train_mask_m2c([T.shape_of(r['item']) for r in rows], ('chocoemong190_choco', 'crushed2'))
    ok(list(m) == [True, True, True, False], 'M2c for pack keeps can rows')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .70, 'b': .80}, {'a': .69, 'b': .78}); ok(c == 'domain', 'gain from domain/label mix only (control high) -> domain')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .70, 'b': .80}, {'a': .60, 'b': .74}); ok(c == 'more_shapes', 'shape effect beyond label-shuffle control')
    c, _ = T.recommend({'a': .30, 'b': .40}, {'a': .33, 'b': .41}, {'a': .32, 'b': .40}); ok(c == 'no_gain', 'neither effect')
    c, _ = T.recommend({'a': .30}, {'a': .96}, {'a': .40}); ok(c == 'enough', 'enough wins over effects')
    y = np.array([0] * 7 + [2] * 3); ys = T.shuffled(y, 0)
    ok(sorted(ys) == sorted(y) and (T.shuffled(y, 0) == ys).all() and len(T.PERM_SEEDS) == 5, 'label shuffle keeps mix, fixed seeds')
    ok(T.CEIL == .95 and T.GAIN == .05 and T.DROP == .02, 'thresholds imported from crushed_eval_v1')
    print('FAILS', len(FAILS))
    return len(FAILS)

if __name__ == '__main__':
    sys.exit(main())
