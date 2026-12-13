"""v10 instruction wording (2026-12-07): instructions_v9 plus the words the user uses for the real items ("주스팩",
"깡통", "흰색 종이팩", colloquial forms without spaces) and a few more sentence shapes. Scenes now hold two items
side by side, so the item word decides the motion: every sentence names exactly one item kind, colour words only
when they are true for the trial (episode.json domain), and the pose word stays optional (about a third have none).
The same wording is used for "target absent" demos (the named item is not in view: the robot stays).
"""
import re
import unicodedata

import numpy as np

import instructions_v9 as V9
from instructions_v9 import Target   # noqa: F401

ITEM_KO = {k: list(v) for k, v in V9.ITEM_KO.items()}
ITEM_KO['can_slim'] += ['콜라캔', '캔음료', '코카콜라', '음료수 캔']
ITEM_KO['pet_bottle'] += ['패트병', '페트 병', '음료수병', '플라스틱병', '포켓몬 음료', '음료 병']
ITEM_KO['paper_pack'] += ['주스팩', '우유 팩', '음료팩', '종이곽', '팩 음료', '종이 우유팩']
ITEM_KO_LOOK = {k: list(v) for k, v in V9.ITEM_KO_LOOK.items()}
ITEM_KO_LOOK[('pet_bottle', True)] += ['하늘색 라벨 페트병', '포켓몬 라벨 병']
ITEM_KO_LOOK[('paper_pack', 'white-green')] += ['흰색 우유팩', '하얀색 종이팩', '흰 주스팩']
ITEM_KO_LOOK[('paper_pack', 'yellow-brown')] += ['노란색 우유팩', '노란 주스팩']
ITEM_KO_LOOK[('paper_pack', 'green-white')] += ['초록색 우유팩', '초록 주스팩']
TEMPLATES_KO = V9.TEMPLATES_KO + ['{obj}{을} 집어서 들어', '{obj} 들어 올려 줘', '{obj}{을} 잡아 줘', '{obj}만 집어 줘',
                                  '{obj} 하나만 주워', '바닥의 {obj}{을} 집어 올려', '{obj} 좀 들어 볼래?']
ITEM_EN = {k: list(v) for k, v in V9.ITEM_EN.items()}
ITEM_EN['paper_pack'] += ['juice carton', 'juice pack']
ITEM_EN['can_slim'] += ['cola can', 'tin can']


# True descriptions of the PET bottle that instructions_v9.parse_target refuses (it reads them as selectors between
# bottles: "투명한" = the clear one, "뚜껑" = the cap). A v10 scene has at most one bottle, and paraphrase_v9 itself
# uses them, so here they only name the bottle.
PET_WORDS = ('빨간 뚜껑 달린', '빨간 뚜껑', '라벨 없는', '라벨 있는', '투명한', 'with the red cap', 'red cap',
             'clear plastic', 'clear', 'unlabeled')


def _swapped(fn, *a):
    saved = V9.ITEM_KO, V9.ITEM_KO_LOOK, V9.TEMPLATES_KO, V9.ITEM_EN
    V9.ITEM_KO, V9.ITEM_KO_LOOK, V9.TEMPLATES_KO, V9.ITEM_EN = ITEM_KO, ITEM_KO_LOOK, TEMPLATES_KO, ITEM_EN
    try:
        return fn(*a)
    finally:
        V9.ITEM_KO, V9.ITEM_KO_LOOK, V9.TEMPLATES_KO, V9.ITEM_EN = saved


def parse_target(instruction):
    """instructions_v9.parse_target with the v10 words; PET descriptions are allowed when the item is the bottle."""
    text = unicodedata.normalize('NFKC', instruction)
    stripped = text
    for w in PET_WORDS:
        stripped = re.sub(rf'(?<![\w]){re.escape(w)}(?![\w])', ' ', stripped, flags=re.IGNORECASE)
    target = _swapped(V9.parse_target, stripped)
    if stripped != text and target.item != 'pet_bottle':
        raise ValueError('뚜껑·투명·라벨 표현은 페트병에만 씁니다.')
    return target


def paraphrase_v10(item, pose, rng, domain=None):
    """A random instruction naming `item` (and maybe its true pose / colour)."""
    return _swapped(V9.paraphrase_v9, item, pose, rng, domain)


if __name__ == '__main__':
    rng = np.random.default_rng(0)
    bad = 0
    for _ in range(3000):
        item = ['can_slim', 'pet_bottle', 'paper_pack'][int(rng.integers(3))]
        pose = ['upright', 'lying'][int(rng.integers(2))]
        domain = {'pet_label': bool(rng.random() < .6), 'carton_colors': ['yellow-brown', 'white-green', 'green-white'][int(rng.integers(3))]}
        text = paraphrase_v10(item, pose, rng, domain)
        try:
            t = parse_target(text)
            ok = t.item == item and t.pose in (None, pose)
        except ValueError as e:
            ok, t = False, str(e)
        if not ok:
            bad += 1
            if bad <= 15:
                print('parse mismatch:', item, pose, '|', text, '->', t)
    print('parse mismatches', bad, 'of 3000')
    for text, want in (('투명한 캔 집어', None), ('빨간 뚜껑 병 집어', 'pet_bottle'), ('캔 말고 병 집어', None),
                       ('왼쪽 캔 집어', None), ('흰색 종이팩 집어', 'paper_pack'), ('pick up the juice pack', 'paper_pack')):
        try:
            got = parse_target(text).item
        except ValueError:
            got = None
        print('   ', 'ok ' if got == want else 'BAD', text, '->', got)
        bad += got != want
    for _ in range(12):
        print('   ', paraphrase_v10('paper_pack', 'upright', rng, {'carton_colors': 'white-green'}))
