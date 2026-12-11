#!/usr/bin/env python3
"""crushed_convert_360 시험(Lv3 CRUSHED-360-01 S2·S3) — 가짜 640×480 자료, 실제 자료·출력 폴더는 안 건드림. python3로 실행.
1) 상자·target_uv·마스크·컬러·depth가 같은 변환(.75 + 80 px)을 거침(표시 화소 위치로 확인)
2) camera_info 변환값과 공장값 640×360 차이 기록
3) 원본(그림·depth·camera_info·색인·마스크) byte 불변(SHA), 두 번째 실행 거부
4) M4(360)·회색 띠 crop 수
"""
import hashlib, json, sys, tempfile
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve()
sys.path.insert(0, str(HERE.parents[1]))
import crushed_convert_360 as C        # noqa: E402

FAILS = []


def check(name, cond, info=''):
    print(('PASS ' if cond else 'FAIL ') + name, info)
    if not cond:
        FAILS.append(name)


sha = lambda p: hashlib.sha256(Path(p).read_bytes()).hexdigest()
T = Path(tempfile.mkdtemp(prefix='p3-cc360-'))
SRC, IDX = T / 'orbit_multi_v1', T / 'crushed_index_v2'
lap = 'run_x/coke250_crushed1_lying_multi_x'
(SRC / lap / 'rgb').mkdir(parents=True); (SRC / lap / 'depth').mkdir(parents=True); IDX.mkdir()
K = [605.8507690429688, 0.0, 324.3658142089844, 0.0, 605.6798706054688, 245.13917541503906, 0.0, 0.0, 1.0]
(SRC / lap / 'camera_info.json').write_text(json.dumps(dict(frame_id='camera_color_optical_frame', width=640, height=480, k=K)))
rows = []
boxes = [[200, 100, 80, 120], [10, 200, 60, 60]]          # 두 번째는 왼쪽 끝 → crop이 회색 띠에 닿음
for i, b in enumerate(boxes):
    im = np.zeros((480, 640, 3), np.uint8)
    x, y, w, h = b
    im[y:y + 4, x:x + 4] = (255, 0, 0)                     # 상자 왼쪽 위 모서리 표시
    Image.fromarray(im).save(SRC / lap / 'rgb' / f'{i:06d}.png')
    d = np.zeros((480, 640), np.uint16); d[y:y + 4, x:x + 4] = 500
    Image.fromarray(d).save(SRC / lap / 'depth' / f'{i:06d}.png')
    rows.append(dict(lap='coke250_crushed1_lying_multi_x', i=i, split='crushed_eval', review='ok', box=b, box_auto=b, box_rev=b,
                     target_uv=[x + 2.0, y + 2.0], rgb=f'{lap}/rgb/{i:06d}.png', depth=f'{lap}/depth/{i:06d}.png'))
rows.append(dict(rows[0], i=9, split='excluded'))
(IDX / 'index_crushed_v2.jsonl').write_text(''.join(json.dumps(r) + '\n' for r in rows))
m = np.zeros((480, 640), np.uint8); m[400:480, 300:340] = 255; m[100:104, 200:204] = 255   # 두 번째 덩어리는 상자 0 모서리 안
Image.fromarray(m).save(IDX / 'gripper_mask_1209_open.png')

C.SRC, C.INDEX, C.MASK = SRC, IDX / 'index_crushed_v2.jsonl', IDX / 'gripper_mask_1209_open.png'
C.OUT_IMG, C.OUT_IDX = T / 'orbit_multi_v1_360', T / 'crushed_index_v2_360'
C.EXPECT = dict(C.EXPECT, index=sha(C.INDEX)[:8], mask=sha(C.MASK)[:8])
src_before = {p: sha(p) for p in sorted(T.rglob('*')) if p.is_file()}

pre = C.check()
check('점검: 문제 없음·640x480만·crushed_eval 2장', pre['problems'] == [] and pre['image_sizes'] == {'640x480': 4} and pre['rows'] == 2, pre)
info = C.run()
out = [json.loads(x) for x in (C.OUT_IDX / 'index_crushed_v2_360.jsonl').read_text().splitlines()]
check('색인: crushed_eval만 2행', [r['i'] for r in out] == [0, 1])
b0 = out[0]['box_rev']
check('상자: x .75+80, y .75, w·h .75', b0 == [230, 75, 60, 90] and out[0]['box'] == b0 and out[0]['box_auto'] == b0, b0)
check('target_uv: 같은 변환', out[0]['target_uv'] == [round(.75 * 202 + 80, 2), round(.75 * 102, 2)], out[0]['target_uv'])
rgb = np.asarray(Image.open(C.OUT_IMG / rows[0]['rgb']).convert('RGB'))
check('컬러: 640x360·띠 회색 114·표시 화소가 변환 상자 모서리', rgb.shape == (360, 640, 3) and tuple(rgb[180, 10]) == (114, 114, 114)
      and tuple(rgb[180, 630]) == (114, 114, 114) and rgb[b0[1] + 1, b0[0] + 1, 0] > 200, (rgb.shape, tuple(rgb[b0[1] + 1, b0[0] + 1])))
dep = np.asarray(Image.open(C.OUT_IMG / rows[0]['depth']))
hdr = (C.OUT_IMG / rows[0]['depth']).read_bytes()[24:26]          # PNG IHDR: 비트 깊이, 색 형식(PIL은 16비트 회색을 int32로 읽음)
check('depth: PNG 16비트 회색·띠 0·표시 화소가 변환 상자 모서리', dep.shape == (360, 640) and hdr == bytes([16, 0]) and dep[180, 10] == 0
      and dep[b0[1] + 1, b0[0] + 1] == 500, (list(hdr), int(dep[b0[1] + 1, b0[0] + 1])))
mk = np.asarray(Image.open(C.OUT_IDX / 'gripper_mask_1209_open_360.png')) > 0
check('마스크: 같은 변환(상자 0 모서리 덩어리가 변환 상자 모서리에)', mk.shape == (360, 640) and mk[b0[1] + 1, b0[0] + 1] and not mk[180, 10]
      and mk[int(.75 * 440), int(.75 * 320 + 80)], mk.shape)
cam = info['camera'][lap]
check('camera_info: 공장값 640×360과 차이 ≤ .001', max(abs(v) for v in cam['diff_factory_360'].values()) <= .001, cam)
ci = json.loads((C.OUT_IMG / lap / 'camera_info.json').read_text())
check('camera_info: 640x360·변환 표시', (ci['width'], ci['height']) == (640, 360) and ci['converted_from_640x480'] is True)
check('M4(360): 상자 0 모서리 덩어리만 잡힘(> 0)', info['m4_360']['coke250_crushed1_lying_multi_x']['frac'] > 0, info['m4_360'])
check('회색 띠 crop: 왼쪽 끝 상자 1장', info['crop_band_hits'] == 1, info['crop_band_hits'])
src_after = {p: sha(p) for p in sorted(T.rglob('*')) if p.is_file() and C.OUT_IMG not in p.parents and C.OUT_IDX not in p.parents}
check('원본 byte 불변(SHA)', src_before == src_after and info['sources_unchanged'] is True)
man = [json.loads(x) for x in (C.OUT_IMG / 'manifest.jsonl').read_text().splitlines()]
check('manifest: 그림 4·camera_info 1, 원본 SHA 기록', len(man) == 5 and all(x['source_sha256'] == sha(SRC / x['rel']) for x in man))
try:
    C.run(); again = False
except SystemExit:
    again = True
check('두 번째 실행 거부(1회만)', again)
C.EXPECT = dict(C.EXPECT, index='00000000')
check('점검: 색인 SHA 다르면 문제로 표시', any('index SHA' in p for p in C.check()['problems']))

print('결과:', 'ALL PASS' if not FAILS else f'FAIL {FAILS}')
sys.exit(1 if FAILS else 0)
