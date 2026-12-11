#!/usr/bin/env python3
"""YOLO-ITEM-01 자료 도구 시험 (python3로 실행, pytest 아님)."""
import json, random, sys, tempfile
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent))
import yolo_item_data as D  # noqa: E402

FAIL = []


def check(name, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + name + ((' — ' + str(info)) if info and not ok else ''))
    if not ok:
        FAIL.append(name)


def raises(f):
    try:
        f()
    except ValueError:
        return True
    return False


# T1 EB 라벨 글
lab = D.parse_eb_text('0:w C4 1:t D1 E1\n2:a 3:u 4:s A3', 5)
check('T1a 라벨 해석', [r['label'] for r in lab] == ['whole', 'top_cut', 'absent', 'unsure', 'side_cut'] and lab[1]['cells'] == ['D1', 'E1'])
check('T1b present인데 칸 없음 거부', raises(lambda: D.parse_eb_text('0:w 1:a', 2)))
check('T1c absent인데 칸 있음 거부', raises(lambda: D.parse_eb_text('0:a C3 1:a', 2)))
check('T1d id 중복 거부', raises(lambda: D.parse_eb_text('0:a 0:a', 2)))
check('T1e 빠진 id 거부', raises(lambda: D.parse_eb_text('0:a', 2)))
check('T1f 칸 이름 범위(I7) 거부', raises(lambda: D.parse_eb_text('0:w I7', 1)))

# T2 Y1 겹침 판정
eb = [dict(key='auto_teach_data/run_1210/ep_190911#000003')]
bad = D.overlap(eb, [dict(key='auto_teach_data/run_1210/ep_190911/approach/frames/000003.jpg', ok=True),
                     dict(key='auto_teach_data/20261210T191729/ep_001/photos/cokestart_2612101917.jpg', ok=True),
                     dict(key='demo_photos/launch_261210190814/cokefound_2612101912.jpg', ok=True),
                     dict(key='demo_photos/launch_261210152229/cokefound_2612101530.jpg', ok=True),
                     dict(key='demo_photos/launch_261210120626/binend_2612101850.jpg', ok=True),
                     dict(key='demo_photos/launch_261210190814/x.jpg', ok=False)])
check('T2a EB 회차·auto_teach·EB 시각대 launch·EB 시각 사진은 겹침', len(bad) == 4 and not any('152229' in b for b in bad), bad)
check('T2b 안 쓰는(ok=False) 배경은 겹침 검사 밖', not any(b.endswith('x.jpg') for b in bad))

# T3 실제 목록: 배경 후보가 EB 시각대 launch·auto_teach_data를 포함하지 않음
bgc, ex = D.bg_candidates()
ebl = D.eb_list()
check('T3a 실제 배경 후보와 EB 겹침 0', D.overlap(ebl, [dict(key=e['key'], ok=True) for e in bgc]) == [])
check('T3b 제외 launch가 배경에 없음', not any(any(e['key'].startswith(x) for x in ex) for e in bgc), ex)
check('T3c 배경 후보에 깊이 그림 없음', not any('depth' in e['key'] for e in bgc))
check('T3d EB는 회차별 3장마다 1장', all(int(e['key'].split('#')[1]) % 3 == 0 for e in ebl) and len(ebl) > 100)

# T4 띠 옮기기
img = np.full((360, 640, 3), 114, np.uint8)
img[:, 80:560] = 7
img[100:150, 300:320] = 200
im2, b2 = D.band_shift(img, [300, 100, 20, 50], 10)
check('T4a 상자가 내용과 같이 이동', b2 == [230, 100, 20, 50] and (im2[100:150, 230:250] == 200).all())
check('T4b 띠 밖은 회색', (im2[:, :10] == 114).all() and (im2[:, 490:] == 114).all())

# T5 붙이기·위 잘림 라벨
rng = random.Random(1)
rgba = np.zeros((100, 40, 4), np.uint8)
rgba[..., :3] = 200
rgba[..., 3] = 255
bg = np.full((360, 640, 3), 50, np.uint8)
b = D.paste(bg, rgba, 100, -40, rng)
check('T5a 위 잘림 보이는 상자', b is not None and b[1] == 0 and 58 <= b[3] <= 61 and 99 <= b[0] <= 101, b)
line = D.yolo_line(0, *b).split()
check('T5b YOLO 줄(정규화·화면 안)', line[0] == '0' and all(0 <= float(v) <= 1 for v in line[1:]))
check('T5c 너무 많이 잘리면 안 붙임(보이는 부분 < 25%)', D.paste(bg.copy(), rgba, 100, -90, rng) is None)

# T6 합성 한 장: 결정적·상자 화면 안·위 잘림 비율
pool = {c: [rgba] for c in range(5)}
r1 = D.synth_one(random.Random(5), bg, pool)
r2 = D.synth_one(random.Random(5), bg, pool)
check('T6a 같은 seed 같은 결과', r1[1] == r2[1] and (r1[0] == r2[0]).all())
tops = total = 0
rs = random.Random(7)
for _ in range(400):
    _, bx = D.synth_one(rs, bg, pool)
    for c, x0, y0, x1, y1 in bx:
        total += 1
        tops += y0 == 0
        assert 0 <= x0 < x1 <= 640 and 0 <= y0 < y1 <= 360
check('T6b 위 잘림 비율 대략 0.2~0.5', total > 300 and 0.2 <= tops / total <= 0.5, (tops, total))

# T7 조각: 회색 바닥 위 색 상자 + 깊이
im = np.full((360, 640, 3), 120, np.uint8)
im += np.random.RandomState(0).randint(0, 8, im.shape).astype(np.uint8)
im[100:200, 300:350] = (30, 30, 200)
dep = np.full((360, 640), 1500, np.uint16)
dep[100:200, 300:350] = 500
c = D.cutout(im, dep, [298, 98, 54, 104])
check('T7a 조각 떼기', c is not None and c.shape[2] == 4 and 0.8 < (c[..., 3] > 0).mean() <= 1.0 and abs(c.shape[0] - 100) <= 4,
      None if c is None else c.shape)
check('T7b 깊이 없어도 GrabCut', D.cutout(im, None, [298, 98, 54, 104]) is not None)

# T8 각도 묶음 규칙이 crushed_e3_split_v1과 같음
import crushed_e3_split_v1 as SP  # noqa: E402
rr = random.Random(3)
ok = all(D.block_label(a, bl) == SP.label(a, bl) for bl in ([[10, 28], [200, 218]], [[350, 8], [170, 188]])
         for a in [rr.uniform(-720, 720) for _ in range(500)])
check('T8 각도 묶음 판정 E3 규칙과 같음', ok)

# T9 클래스
check('T9 클래스 대응(찌그러짐 포함)', D.cls_of('coke250_crushed3') == 0 and D.cls_of('chocoemong190_choco_crushed2') == 3
      and D.cls_of('pokeball_soda220_nolabel') == 2 and raises(lambda: D.cls_of('unknown')))

# T10 덮어쓰기 금지
with tempfile.TemporaryDirectory() as td:
    D.OUT = Path(td)
    (D.OUT / 'FROZEN.json').write_text('{}')
    try:
        D.cmd_freeze(None)
        check('T10 FROZEN 덮어쓰기 금지', False)
    except SystemExit as e:
        check('T10 FROZEN 덮어쓰기 금지', '이미' in str(e))

print('결과:', 'ALL PASS' if not FAIL else 'FAIL %s' % FAIL)
sys.exit(1 if FAIL else 0)
