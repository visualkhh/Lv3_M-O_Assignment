"""Offline checks for the shared-start v9 evaluation, without Isaac or a checkpoint."""
from collections import defaultdict
import math

import numpy as np

import floor_grasp as F
import paired_targets as P


def test_layout_reuses_fixed_grasp_slots_and_swaps_all_pairs():
    items = ('can_slim', 'pet_bottle', 'paper_pack')
    records = {name: dict(pose='lying', roll_deg=0., x_m=0., y_m=0.) for name in items}
    sides = defaultdict(set)
    for seed in range(280, 286):
        pair, placed = P.layout(seed, items, records)
        sides[frozenset(pair)].add(pair)
        for name, slot in zip(pair, P.SLOTS, strict=True):
            rec = placed[name]
            yaw = math.radians(rec['yaw_deg'])
            along = F.plan(name, 'lying')['along']
            grasp = np.array([rec['x_m'], rec['y_m']]) + along*np.array([math.cos(yaw), math.sin(yaw)])
            np.testing.assert_allclose(grasp, np.array(P.START[:2]) + slot)
    assert len(sides) == 3 and all(len(orders) == 2 for orders in sides.values())
    assert all(record['x_m'] == 0. for record in records.values())


def test_same_start_detects_a_moved_object_and_accepts_equivalent_quaternions():
    p = np.zeros(3)
    q = np.array([1., 0., 0., 0.])
    assert P.same_start([(p, q)], [(p, -q)])
    assert not P.same_start([(p, q)], [(p + [.01, 0., 0.], q)])


def test_approach_choice_reports_wrong_item_and_ambiguous_arrivals():
    plans = {name: F.plan(name, 'upright') for name in ('can_slim', 'pet_bottle')}
    points = {'can_slim': np.array([.35, -.10]), 'pet_bottle': np.array([.35, .10])}
    assert P.approach_choice([.13, .10], 0., points, plans)[0] == 'pet_bottle'
    assert P.approach_choice([.13, 0.], 0., points, plans)[0] is None
    assert P.approach_choice([.13, .10], math.pi, points, plans)[0] is None


def test_summary_counts_complete_pairs_and_wrong_lifts_separately():
    def trial(seed, item, lift, success, scored=True):
        return dict(seed=seed, item=item, success=success, pair=dict(items=['can_slim', 'pet_bottle'], scored=scored,
                    start_rgb=f'{seed}.jpg', approached_item=lift, lifted_items=[lift]))
    results = [trial(1, 'can_slim', 'can_slim', True), trial(1, 'pet_bottle', 'pet_bottle', True),
               trial(2, 'can_slim', 'pet_bottle', False), trial(2, 'pet_bottle', 'pet_bottle', True),
               trial(3, 'can_slim', 'can_slim', True), trial(3, 'pet_bottle', 'pet_bottle', False, scored=False)]
    assert P.summarize(results) == dict(pairs=3, scored_pairs=2, both_approached=1,
                                        both_grasps_succeeded=1, wrong_item_lifts=1)
