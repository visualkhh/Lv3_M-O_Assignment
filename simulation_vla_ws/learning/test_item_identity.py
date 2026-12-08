"""Offline checks for item_identity.py.  python3 -m pytest -q learning/test_item_identity.py"""
import unittest

import numpy as np

import item_identity as I
from instructions_v9 import Target, parse_target


def patch(colours, n=400, seed=0):
    """Pixels drawn from (rgb, weight) pairs with a little noise."""
    rng = np.random.default_rng(seed)
    rgb, w = zip(*colours)
    k = rng.choice(len(rgb), n, p=np.array(w)/sum(w))
    return np.clip(np.array(rgb)[k] + rng.normal(0, 6, (n, 3)), 0, 255).astype(np.uint8)


RED, YELLOW, BROWN, GREEN, WHITE, BLUE, CLEAR = (200, 20, 25), (240, 200, 30), (110, 55, 25), (30, 150, 70), \
    (235, 235, 230), (40, 95, 200), (150, 155, 160)


class ItemIdentityTests(unittest.TestCase):
    def test_pick_target_uses_item_pose_and_optional_colour(self):
        cases = {'누운 캔을 집어': Target('can_slim', 'lying'),
                 '눕혀있는 캔을 집어': Target('can_slim', 'lying'),
                 '코카콜라캔이 쓰러져 있네': Target('can_slim', 'lying'),
                 '세워진 물병을 집어 줘': Target('pet_bottle', 'upright'),
                 'Can you pick up the fallen blue-label bottle?': Target('pet_bottle', 'lying', 'blue'),
                 '노란 우유팩을 들어': Target('paper_pack', colour='yellow'),
                 'paper_pack': Target('paper_pack')}
        for text, expected in cases.items():
            with self.subTest(text=text):
                self.assertEqual(parse_target(text), expected)

    def test_pick_target_rejects_an_ambiguous_or_unsupported_request(self):
        for text in ('집어 줘', '캔과 페트병 집어', 'pick up the can and bottles', '누운 캔이랑 세워진 캔을 집어',
                     '캔 말고 종이팩', '캔을 집지 마', '오른쪽 캔', '투명한 페트병', '빨간 우유팩'):
            with self.subTest(text=text), self.assertRaises(ValueError):
                parse_target(text)

    def test_real_carton_upright(self):
        """2026-12-04 real carton: 123-125 mm standing; size alone barely prefers the carton, colour settles it."""
        est = dict(pose='upright', height=.124, length=.047, width=.026)
        self.assertEqual(max(I.size_scores(est), key=I.size_scores(est).get), 'paper_pack')
        printed = patch([(YELLOW, 6), (BROWN, 2), (RED, 1), (BLUE, 1)])     # yellow carton, red logo, blue cartoon
        d = I.decide(est, printed)
        self.assertEqual(d['item'], 'paper_pack'); self.assertTrue(d['sure'])
        self.assertEqual(d['instruction'], '세워진 종이팩을 집어 들어 올려')

    def test_colours(self):
        cases = [('can_slim', [(RED, 8), (WHITE, 1)]), ('pet_bottle', [(BLUE, 6), (CLEAR, 3), (RED, 1)]),
                 ('pet_bottle', [(CLEAR, 9), (RED, 1)]), ('paper_pack', [(GREEN, 5), (WHITE, 5)]),
                 ('paper_pack', [(YELLOW, 7), (BROWN, 3)])]
        for item, colours in cases:
            scores, _ = I.colour_scores(patch(colours))
            self.assertEqual(max(scores, key=scores.get), item, colours)

    def test_sizes(self):
        for item, est in [('pet_bottle', dict(pose='upright', height=.168)), ('can_slim', dict(pose='upright', height=.054)),
                          ('pet_bottle', dict(pose='lying', length=.165, height=.05)),
                          ('paper_pack', dict(pose='lying', length=.115, height=.038)),
                          ('can_slim', dict(pose='lying', length=.132, height=.053))]:
            s = I.size_scores(est)
            self.assertEqual(max(s, key=s.get), item, est)

    def test_disagreement_is_not_sure(self):
        est = dict(pose='upright', height=.168, length=.05, width=.05)        # PET-sized but all red
        d = I.decide(est, patch([(RED, 1)]))
        self.assertFalse(d['sure'])

    def test_cropped_red_cap_resolves_upright_pet_with_can_sized_depth(self):
        est = dict(pose='upright', height=.144, length=.050, width=.036)
        rgb = np.vstack([np.tile(CLEAR, (410, 1)), np.tile(WHITE, (40, 1)), np.tile(RED, (50, 1))])
        z = np.r_[np.linspace(.020, .125, 450), np.linspace(.132, .149, 50)]
        rows = np.r_[np.linspace(40, 170, 450), np.tile(np.arange(0, 20, 2), 5)]
        original = I.decide(est, rgb)
        self.assertEqual(original['item'], 'can_slim')
        self.assertFalse(original['sure'])
        corrected = I.decide(est, rgb, sample_z=z, image_rows=rows)
        self.assertEqual(corrected['item'], 'pet_bottle')
        self.assertTrue(corrected['sure'])
        self.assertTrue(corrected['clipped_pet_cap'])

        # The same red pixels away from the image boundary, or spread down the body, are not a clipped cap.
        self.assertFalse(I.decide(est, rgb, sample_z=z, image_rows=rows + 30)['clipped_pet_cap'])
        z[-50:] = np.linspace(.020, .148, 50)
        self.assertFalse(I.decide(est, rgb, sample_z=z, image_rows=rows)['clipped_pet_cap'])

    def test_item_pixels(self):
        pts = np.array([[.40, 0, .05], [.40, .02, .10], [.40, .2, .05], [.40, 0, .002]])
        pix = np.array([[1, 1], [2, 2], [3, 3], [4, 4]])
        est = dict(pose='upright', origin=[.40, .0], axis=[1, 0], length=.05, width=.05)
        np.testing.assert_array_equal(I.item_pixels(pts, pix, est), [[1, 1], [2, 2]])

    def test_pale_green_carton_and_tinted_bottle(self):
        """Real colours (2026-12-04): green-white carton hue ~80 / sat ~.2; bare PET on carpet hue ~158 / sat ~.09."""
        carton = patch([((112, 128, 98), 4), ((130, 150, 105), 2), (WHITE, 2), ((105, 105, 110), 2)])
        bottle = patch([((120, 140, 132), 3), ((140, 142, 148), 6), (RED, 1)])
        self.assertGreater(I.colour_fractions(carton)['pale_green'], .3)
        self.assertLess(I.colour_fractions(bottle)['pale_green'], .05)
        lying = dict(pose='lying', height=.040, length=.115, width=.045)
        self.assertEqual(I.decide(lying, carton)['item'], 'paper_pack')
        self.assertEqual(max(I.colour_scores(bottle)[0], key=I.colour_scores(bottle)[0].get), 'pet_bottle')

    def test_fragment_is_partial(self):
        """dock-20261204-215453: a lying carton in the fingers' depth shadow left a 32 x 18 x 39 mm piece."""
        piece = dict(pose='lying', height=.039, length=.032, width=.018)
        d = I.decide(piece)
        self.assertTrue(d['partial']); self.assertFalse(d['sure'])
        for whole in (dict(pose='lying', height=.053, length=.169, width=.039),
                      dict(pose='upright', height=.123, length=.044, width=.030),
                      dict(pose='upright', height=.134, length=.049, width=.046)):
            self.assertFalse(I.decide(whole)['partial'], whole)
            self.assertTrue(I.whole_item(whole), whole)
        for stranger in (dict(pose='upright', height=.134, length=.074, width=.031),    # wall edge
                         dict(pose='upright', height=.060, length=.086, width=.073)):   # round, not ours
            self.assertFalse(I.whole_item(stranger), stranger)


if __name__ == '__main__':
    unittest.main()
