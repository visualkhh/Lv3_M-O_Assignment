"""Wider instruction wording for the v9 student (2026-12-06, user: "늘려줘").

train_chunk.paraphrase knows one sentence shape ("(pose) (item)을 집어 들어 올려" and 7 close variants); the v8 student
keeps it. v9 trains on these instead (variant 0 is still the teacher's recorded sentence, which precise_dock
--from-dock sends on the real robot):
  - colour / brand words that are TRUE for the trial: the can is always Coca-Cola red, the PET bottle always has a red
    cap and either a blue label or none (clear), the carton is yellow-brown, white-green or green-white
    (episode.json domain.pet_label / domain.carton_colors). A wrong colour word would teach the student to ignore
    words, so an attribute is only used when the episode says it holds;
  - no pose word in about a third of them (each scene has one item of each kind, so the item word is enough; the
    grasp mode then has to come from the image);
  - short, polite, question and clean-up forms ("주워 줘", "치워 줄래?", "캔 하나 집어"), with correct 을/를, 이/가;
  - English in about one in six.
Only "pick it up" verbs: the student has one motion (grasp and lift), so no "throw away" / "bring it to me".
"""
import re
from typing import NamedTuple
import unicodedata

import numpy as np

ITEM_KO = {'can_slim': ['캔', '음료 캔', '알루미늄 캔', '깡통', '콜라 캔', '코카콜라 캔', '콜라', '빨간 캔', '빨간색 캔'],
           'pet_bottle': ['페트병', '플라스틱 병', '물병', '음료수 병', '병', '빨간 뚜껑 병', '빨간 뚜껑 달린 페트병'],
           'paper_pack': ['종이팩', '우유팩', '음료 팩', '종이 팩', '팩', '주스 팩']}
ITEM_KO_LOOK = {('pet_bottle', True): ['파란 라벨 페트병', '파란 라벨 붙은 병', '라벨 있는 페트병'],
                ('pet_bottle', False): ['투명한 페트병', '투명한 병', '라벨 없는 페트병'],
                ('paper_pack', 'yellow-brown'): ['노란 우유팩', '노란색 종이팩', '노란 팩'],
                ('paper_pack', 'white-green'): ['하얀 우유팩', '흰색 종이팩', '흰 팩'],
                ('paper_pack', 'green-white'): ['초록 우유팩', '초록색 종이팩', '초록 팩']}
POSE_KO = {'upright': ['세워진', '서 있는', '서있는', '똑바로 선', '세워져 있는', '바로 선', '똑바로 세워진'],
           'lying': ['누워 있는', '누워있는', '쓰러진', '넘어진', '옆으로 누운', '눕혀진', '넘어져 있는']}
POSE_STATE_KO = {'upright': ['세워져', '서'], 'lying': ['누워', '쓰러져', '넘어져']}
# {obj}: noun phrase (pose word optional); {을}/{이}: particle that fits it.
TEMPLATES_KO = ['{obj}{을} 집어 들어 올려', '{obj}{을} 집어 줘', '{obj} 하나 집어', '{obj} 좀 집어 줘', '{obj} 주워 줘',
                '{obj} 좀 주워', '{obj}{을} 주워서 들어 올려', '바닥에 있는 {obj}{을} 집어', '바닥에 떨어진 {obj} 좀 주워 줘',
                '앞에 있는 {obj}{을} 들어 줘', '저기 {obj} 좀 들어 줄래?', '{obj}{을} 잡아서 올려', '{obj} 치워 줘',
                '{obj} 좀 치워 줄래?', '{obj}{을} 집어 올려 주세요', '{obj}{을} 주워 주세요', '{obj}{이} 보이지? 그거 집어',
                '{obj}{을} 들어 올려 봐', '{obj} 집어 올릴래?', '{obj}부터 주워', '{obj}{을} 잡아']
TEMPLATES_STATE_KO = ['{item}{이} {state} 있어. 집어 들어 올려', '{item}{이} {state} 있네. 주워 줘',
                      '저기 {item}{이} {state} 있어, 좀 집어 줘']

ITEM_EN = {'can_slim': ['can', 'soda can', 'Coke can', 'red can', 'aluminium can', 'coke'],
           'pet_bottle': ['bottle', 'plastic bottle', 'PET bottle', 'water bottle', 'bottle with the red cap'],
           'paper_pack': ['carton', 'milk carton', 'juice box', 'paper carton']}
ITEM_EN_LOOK = {('pet_bottle', True): ['blue-label bottle', 'bottle with the blue label'],
                ('pet_bottle', False): ['clear bottle', 'clear plastic bottle'],
                ('paper_pack', 'yellow-brown'): ['yellow carton', 'yellow milk carton'],
                ('paper_pack', 'white-green'): ['white carton', 'white milk carton'],
                ('paper_pack', 'green-white'): ['green carton', 'green milk carton']}
POSE_EN = {'upright': ['standing', 'upright'], 'lying': ['lying', 'fallen', 'tipped-over', 'knocked-over']}
TEMPLATES_EN = ['pick up the {obj}', 'grab the {obj}', 'please pick up the {obj}', 'lift the {obj} off the floor',
                'can you pick up the {obj}?', 'get the {obj}', 'pick the {obj} up from the floor', 'clean up the {obj}']


class Target(NamedTuple):
    item: str
    pose: str | None = None
    colour: str | None = None


def parse_target(instruction):
    """Read one item name and optional pose and visible colour from a pick instruction."""
    text = unicodedata.normalize('NFKC', instruction).casefold()
    text = re.sub(r'[^\w]+', ' ', text).strip()
    text = re.sub(r'\bcan you\b', '', text)   # English question template: 'can' is a verb here

    def has(words):
        for word in words:
            word = word.casefold().replace('-', ' ')
            particle = (r'(?:을|를|이|가|은|는|도|만|부터|까지|에|에서|으로|로|과|와|이나|나|이랑|랑|하고)?'
                        if re.search('[가-힣]$', word) else '')
            if re.search(rf'(?<!\w){re.escape(word)}{particle}(?!\w)', text):
                return True
        return False

    if has(('말고', '빼고', '제외', '대신', '아닌', '않은', '금지', '집지', '줍지', '잡지', '말아', 'not', 'don t',
            'except', 'instead', 'without', '둘 다', '두 개', 'both', 'two',
            '왼쪽', '오른쪽', '가운데', '맨 앞', '맨 뒤', '가장 가까운', '가장 먼', 'left', 'right', 'nearest', 'closest',
            '투명한', '라벨 없는', '라벨 있는', 'clear', 'unlabeled', '뚜껑', 'cap')):
        raise ValueError('물품 이름과 세움/눕힘으로 하나를 지정하세요. 위치·제외·개수·투명도·뚜껑 조건은 지원하지 않습니다.')

    extra_items = {'can_slim': ('콜라캔', '코카콜라캔', 'cans'),
                   'pet_bottle': ('페트 병', '패트병', '음료수병', 'bottles'),
                   'paper_pack': ('우유 팩', '음료팩', '주스팩', 'cartons', 'juice boxes')}
    items = [item for item in ITEM_KO if has([item, *ITEM_KO[item], *ITEM_EN[item], *extra_items[item]])]
    if len(items) != 1:
        raise ValueError('캔, 페트병, 종이팩 중 한 종류를 지정하세요. 예) 누운 캔을 집어')
    extra_poses = {'upright': ('세운', '선', '서 있어', '서있어', '서 있네', '세워져', '세워져있는',
                               '세워 있는', '세워있는', '세워놓은', '세워 놓은'),
                   'lying': ('누운', '눕힌', '누워', '누워있어', '눕혀 있는', '눕혀있는', '쓰러져', '쓰러져있는',
                             '넘어져', '넘어져있는', 'on its side')}
    poses = [pose for pose in POSE_KO if has([pose, *POSE_KO[pose], *POSE_EN[pose], *extra_poses[pose]])]
    if len(poses) > 1:
        raise ValueError('세워진 물품과 누운 물품 중 한 자세를 지정하세요.')

    colours = {'red': ('빨간', '빨간색', '붉은', 'red'), 'blue': ('파란', '파란색', 'blue'),
               'yellow': ('노란', '노란색', 'yellow'), 'white': ('흰', '흰색', '하얀', 'white'),
               'green': ('초록', '초록색', '녹색', 'green')}
    requested = [colour for colour, words in colours.items() if has(words)]
    supported = {'can_slim': ('red',), 'pet_bottle': ('blue',), 'paper_pack': ('yellow', 'white', 'green')}
    if len(requested) > 1 or (requested and requested[0] not in supported[items[0]]):
        raise ValueError('지원하는 색 조건은 빨간 캔, 파란 라벨 페트병, 노란색·흰색·초록색 종이팩입니다.')
    return Target(items[0], next(iter(poses), None), next(iter(requested), None))


def _final_consonant(word):
    c = word.rstrip(' ?.!')[-1]
    return 0xAC00 <= ord(c) <= 0xD7A3 and (ord(c) - 0xAC00) % 28 != 0


def _particles(word):
    batchim = _final_consonant(word)
    return {'을': '을' if batchim else '를', '이': '이' if batchim else '가'}


def _pick(rng, options):
    return options[int(rng.integers(len(options)))]


def paraphrase_v9(item, pose, rng, domain=None):
    """A random instruction for the item and pose; domain is episode.json's 'domain' (for true colour words)."""
    domain = domain or {}
    look = {'pet_bottle': domain.get('pet_label'), 'paper_pack': domain.get('carton_colors')}.get(item)
    english = rng.random() < 1/6
    words = list((ITEM_EN if english else ITEM_KO)[item])
    extra = (ITEM_EN_LOOK if english else ITEM_KO_LOOK).get((item, look), [])
    if extra and rng.random() < .35:
        words = extra
    noun = _pick(rng, words)
    with_pose = rng.random() < .65
    if english:
        if with_pose:
            noun = f'{_pick(rng, POSE_EN[pose])} {noun}' if not noun.endswith(('cap', 'label')) else f'{noun}, {_pick(rng, POSE_EN[pose])}'
        return _pick(rng, TEMPLATES_EN).format(obj=noun)
    if with_pose and rng.random() < .15:
        return _pick(rng, TEMPLATES_STATE_KO).format(item=noun, state=_pick(rng, POSE_STATE_KO[pose]), **_particles(noun))
    template = _pick(rng, TEMPLATES_KO)
    if template.startswith('바닥에 떨어진'):   # "떨어진 세워진 ..." reads wrong: noun only
        with_pose = False
    obj = f'{_pick(rng, POSE_KO[pose])} {noun}' if with_pose else noun
    return template.format(obj=obj, **_particles(obj))


if __name__ == '__main__':
    rng = np.random.default_rng(0)
    for item, pose, domain in [('can_slim', 'upright', {}), ('can_slim', 'lying', {}),
                               ('pet_bottle', 'lying', {'pet_label': True}), ('pet_bottle', 'upright', {'pet_label': False}),
                               ('paper_pack', 'upright', {'carton_colors': 'yellow-brown'}),
                               ('paper_pack', 'lying', {'carton_colors': 'green-white'})]:
        print(item, pose, domain)
        for _ in range(8):
            print('   ', paraphrase_v9(item, pose, rng, domain))
    sentences = {paraphrase_v9(i, p, rng, {'pet_label': bool(rng.random() < .6), 'carton_colors': 'white-green'})
                 for _ in range(20000) for i in ITEM_KO for p in POSE_KO}
    print('distinct sentences in 120000 draws:', len(sentences))
