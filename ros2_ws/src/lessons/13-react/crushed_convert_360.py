#!/usr/bin/env python3
"""Lv3 CRUSHED-360-01 (S2·S3·S5a): index_crushed_v2(ff56d779)의 crushed_eval 521장을 640×480 → 640×360 기하로 변환한다.
원본(artifacts/orbit_multi_v1, artifacts/crushed_index_v2)은 읽기만 한다.
변환식은 orbit_convert_360.py(47af17a5)의 함수를 import해서 그대로 쓴다(복사·수정 없음):
  컬러 BOX .75 축소 → 회색(114) 640×360의 x 80에 붙임, depth NEAREST·0 채움, 상자·target_uv x' = .75x + 80, y' = .75y,
  camera_info fx·fy ×.75, cx ×.75 + 80, cy ×.75.

    python3 lessons/13-react/crushed_convert_360.py --check   # 쓰기 없이 점검: 원본 SHA·크기·camera_info 예측값·공장값 차이
    python3 lessons/13-react/crushed_convert_360.py           # 1회 실행(prereg v2 고정 뒤). 출력 폴더가 있으면 거부

출력(새 폴더만):
  artifacts/orbit_multi_v1_360/<run>/<lap>/{rgb,depth}/*.png, camera_info.json, manifest.jsonl(원본·출력 SHA)
  artifacts/crushed_index_v2_360/index_crushed_v2_360.jsonl, gripper_mask_1209_open_360.png, CONVERT.json
CONVERT.json 기록(S2·S3·S5a):
  - camera_info 변환값 − D435 공장값 640×360 컬러(fx 454.388 fy 454.260 cx 323.274 cy 183.854, 12-09 rs-enumerate-devices)
  - 원본 521장·camera_info·색인·마스크 SHA: 변환 전과 후가 같음(byte 불변)
  - M4(360): 변환 마스크가 사용자 상자 안에 든 비율(회차별)
  - crop(정사각형 max(w,h)×1.8 ≥ 160 px, 360 화소 그대로 — Lv3 판단 3)이 회색 띠(x < 80 또는 x ≥ 560)에 닿는 장 수·비율
한계: 회색 띠 자리는 실제 640×360에는 장면이 있다. 실제 640×360 촬영 검증 0장(480 변환본만).
"""
import argparse, json, sys
from pathlib import Path

import numpy as np
from PIL import Image

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import orbit_convert_360 as OC                    # noqa: E402  (47af17a5 — 함수만 사용)

REPO = OC.REPO
SRC = REPO / 'artifacts/orbit_multi_v1'
IDX_DIR = REPO / 'artifacts/crushed_index_v2'
INDEX = IDX_DIR / 'index_crushed_v2.jsonl'
MASK = IDX_DIR / 'gripper_mask_1209_open.png'
OUT_IMG = REPO / 'artifacts/orbit_multi_v1_360'
OUT_IDX = REPO / 'artifacts/crushed_index_v2_360'
EXPECT = dict(index='ff56d779', mask='cfd88932', orbit_convert_360='47af17a5')
FACTORY_360 = dict(fx=454.388061523438, fy=454.259918212891, cx=323.274353027344, cy=183.854370117188)   # meas_20261209 Color 640x360
BOX_KEYS = ('box', 'box_auto', 'box_rev')
BAND = (OC.OX, OC.OX + 480)                       # 실제 480 영역 x 80..560


def eval_rows(index=None):
    R = [json.loads(x) for x in Path(index or INDEX).read_text().splitlines()]
    return [r for r in R if r['split'] == 'crushed_eval']


def conv_row(r):
    q = dict(r)
    for k in BOX_KEYS:
        if q.get(k) is not None:
            q[k] = OC.box(q[k])
    if 'target_uv' in q:
        q['target_uv'] = OC.uv(q['target_uv'])
    q['converted_from_640x480'] = True
    return q


def k_of(info):
    k = info['k']
    return dict(fx=k[0], fy=k[4], cx=k[2], cy=k[5])


def k360_pred(info480):
    k = k_of(info480)
    return dict(fx=k['fx'] * OC.S, fy=k['fy'] * OC.S, cx=k['cx'] * OC.S + OC.OX, cy=k['cy'] * OC.S)


def k_diff(k):
    return {a: round(k[a] - FACTORY_360[a], 4) for a in FACTORY_360}


def square(box):
    """orbit_ridge_v2_360.square와 같은 식(crop 바닥 160 px 화소 그대로)."""
    x, y, w, h = box
    s = max(int(max(w, h) * 1.8), 160)
    return int(x + w / 2 - s / 2), int(y + h / 2 - s / 2), s


def band_hit(box360):
    x0, _, s = square(box360)
    return x0 < BAND[0] or x0 + s > BAND[1]


def mask360(m):
    c = Image.new(m.mode, (OC.W2, OC.H2), 0)
    c.paste(m.resize((480, 360), Image.NEAREST), (OC.OX, 0))
    return c


def m4(rows360, g):
    """crushed_index_v2.m4_check와 같은 식, 640×360 경계."""
    out = {}
    for lap in sorted({r['lap'] for r in rows360}):
        ok = [r for r in rows360 if r['lap'] == lap and r['review'] == 'ok' and r['box_rev']]
        inside = area = 0
        for r in ok:
            x, y, w, h = r['box_rev']
            x0, y0, x1, y1 = max(x, 0), max(y, 0), min(x + w, OC.W2), min(y + h, OC.H2)
            a = max(0, x1 - x0) * max(0, y1 - y0)
            inside += int(g[y0:y1, x0:x1].sum()) if a else 0
            area += a
        out[lap] = dict(frames=len(ok), frac=round(inside / area, 5) if area else None)
    return out


def source_shas(rows):
    s = {}
    for r in rows:
        for kind in ('rgb', 'depth'):
            s[r[kind]] = OC.sha(SRC / r[kind])
    for lap_dir in sorted({str(Path(r['rgb']).parent.parent) for r in rows}):
        s[f'{lap_dir}/camera_info.json'] = OC.sha(SRC / lap_dir / 'camera_info.json')
    s['INDEX'] = OC.sha(INDEX); s['MASK'] = OC.sha(MASK)
    return s


def check():
    rows = eval_rows()
    probs = []
    for k, f in (('index', INDEX), ('mask', MASK), ('orbit_convert_360', Path(OC.__file__))):
        if not OC.sha(f).startswith(EXPECT[k]):
            probs.append(f'{k} SHA {OC.sha(f)[:8]} != {EXPECT[k]}')
    sizes = {}
    for r in rows:
        for kind in ('rgb', 'depth'):
            sz = Image.open(SRC / r[kind]).size
            sizes[sz] = sizes.get(sz, 0) + 1
    laps = sorted({str(Path(r['rgb']).parent.parent) for r in rows})
    K = {}
    for lap in laps:
        info = json.loads((SRC / lap / 'camera_info.json').read_text())
        if (info['width'], info['height']) != (640, 480):
            probs.append(f'{lap} camera_info {info["width"]}x{info["height"]}')
        p = k360_pred(info); K[lap] = dict(pred=p, diff_factory_360=k_diff(p))
    q = [conv_row(r) for r in rows]
    hits = sum(band_hit(r['box_rev']) for r in q if r.get('box_rev'))
    rep = dict(rows=len(rows), laps=laps, image_sizes={f'{a}x{b}': n for (a, b), n in sizes.items()}, camera=K,
               crop_band_hits=hits, crop_band_frac=round(hits / max(1, len(q)), 4), problems=probs)
    return rep


def run():
    if OUT_IMG.exists() or OUT_IDX.exists():
        raise SystemExit(f'출력 폴더가 이미 있음(1회만): {OUT_IMG} / {OUT_IDX}')
    pre = check()
    if pre['problems'] or list(pre['image_sizes']) != ['640x480']:
        raise SystemExit(f'점검 실패: {pre["problems"]} {pre["image_sizes"]}')
    rows = eval_rows()
    before = source_shas(rows)
    OUT_IMG.mkdir(parents=True); OUT_IDX.mkdir(parents=True)
    man = open(OUT_IMG / 'manifest.jsonl', 'w')
    out_rows = []
    for r in rows:
        for kind, fn in (('rgb', OC.conv_rgb), ('depth', OC.conv_depth)):
            s, d = SRC / r[kind], OUT_IMG / r[kind]
            d.parent.mkdir(parents=True, exist_ok=True)
            fn(s, d)
            man.write(json.dumps(dict(kind=kind, rel=r[kind], source_sha256=before[r[kind]], output_sha256=OC.sha(d),
                                      converted_from_640x480=True)) + '\n')
        out_rows.append(conv_row(r))
    cam = {}
    for lap in sorted({str(Path(r['rgb']).parent.parent) for r in rows}):
        s, d = SRC / lap / 'camera_info.json', OUT_IMG / lap / 'camera_info.json'
        OC.conv_info(s, d)
        k = k_of(json.loads(d.read_text())); cam[lap] = dict(converted=k, diff_factory_360=k_diff(k))
        man.write(json.dumps(dict(kind='camera_info', rel=f'{lap}/camera_info.json', source_sha256=before[f'{lap}/camera_info.json'],
                                  output_sha256=OC.sha(d), converted_from_640x480=True)) + '\n')
    man.close()
    (OUT_IDX / 'index_crushed_v2_360.jsonl').write_text(''.join(json.dumps(q, ensure_ascii=False) + '\n' for q in out_rows))
    mk = mask360(Image.open(MASK)); mk.save(OUT_IDX / 'gripper_mask_1209_open_360.png')
    g = np.asarray(mk) > 0
    after = source_shas(rows)
    hits = [r['i'] for r in out_rows if r.get('box_rev') and band_hit(r['box_rev'])]
    info = dict(schema='crushed_convert_360_v1', request='Lv3 CRUSHED-360-01 S2·S3·S5a', rows=len(out_rows),
                script_sha256=OC.sha(__file__), orbit_convert_360_sha256=OC.sha(OC.__file__),
                index_source_sha256=before['INDEX'], mask_source_sha256=before['MASK'],
                index_out_sha256=OC.sha(OUT_IDX / 'index_crushed_v2_360.jsonl'), mask_out_sha256=OC.sha(OUT_IDX / 'gripper_mask_1209_open_360.png'),
                manifest_sha256=OC.sha(OUT_IMG / 'manifest.jsonl'), sources_unchanged=before == after, n_sources=len(before),
                camera=cam, factory_640x360=FACTORY_360, m4_360=m4(out_rows, g),
                crop_band_hits=len(hits), crop_band_frac=round(len(hits) / max(1, len(out_rows)), 4),
                crop_rule='square max(w,h)*1.8 >= 160 px (360 pixels, as C4), band = x < 80 or x >= 560',
                limits=['grey bands hold real scene in a real 640x360 frame; real 640x360 validation frames = 0 (480 converted only)'])
    (OUT_IDX / 'CONVERT.json').write_text(json.dumps(info, indent=1, ensure_ascii=False))
    if not info['sources_unchanged']:
        raise SystemExit('원본 SHA가 바뀜 — 중단·보고')
    return info


def main():
    ap = argparse.ArgumentParser(); ap.add_argument('--check', action='store_true')
    a = ap.parse_args()
    r = check() if a.check else run()
    print(json.dumps({k: v for k, v in r.items() if k not in ('camera',)}, indent=1, ensure_ascii=False))
    print(json.dumps(r['camera'], indent=1))
    return 0


if __name__ == '__main__':
    sys.exit(main())
