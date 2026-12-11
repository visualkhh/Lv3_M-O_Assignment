#!/usr/bin/env python3
"""Share package of the 12-07 real orbit photos with the user-reviewed boxes (originals are only read).

    python3 lessons/13-react/orbit_share_export.py            # -> artifacts/orbit_share_v1/ + orbit_share_v1_rgb.zip

Rows: index_v1c.jsonl, every reviewed frame (3,479; 'align' frames have no review and are left out).
Images: rgb PNG re-saved losslessly with compression (the capture saved them uncompressed); pixels are identical.
Labels (same boxes, three formats):
  annotations.jsonl  one row per image: box [x, y, w, h] px, label, item, orientation, view, split, flags
  coco.json          COCO detection, 12 categories = item|orientation
  yolo/<lap>/<i>.txt YOLO "class cx cy w h" (normalised), classes.txt
Depth is not included (16-bit PNG, ask if needed). Same room/carpet/gripper/day, no crushed items.
"""
import hashlib, json, sys, zipfile
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from PIL import Image

REPO = Path(__file__).resolve().parents[2]
SRC, D = REPO / 'artifacts/orbit_real_v1', REPO / 'artifacts/orbit_train_v1'
OUT = REPO / 'artifacts/orbit_share_v1'
W, H = 640, 480


def resave(args):
    src, dst = args
    dst.parent.mkdir(parents=True, exist_ok=True)
    Image.open(src).save(dst, optimize=True)
    return dst


def main():
    OUT.mkdir(parents=True, exist_ok=False)
    rows = [json.loads(x) for x in (D / 'index_v1c.jsonl').read_text().splitlines()]
    rows = [r for r in rows if r['split'] != 'excluded' and r['review'] == 'ok']
    labels = sorted({r['label'] for r in rows})
    jobs, ann, coco_img, coco_ann = [], [], [], []
    for k, r in enumerate(rows):
        rel = f"images/{r['lap']}/{r['i']:06d}.png"
        jobs.append((SRC / r['rgb'], OUT / rel))
        x, y, w, h = r['box_rev']
        x0, y0, x1, y1 = max(0, x), max(0, y), min(W, x + w), min(H, y + h)
        box = [x0, y0, x1 - x0, y1 - y0]
        ann.append(dict(image=rel, lap=r['lap'], i=r['i'], label=r['label'], item=r['item'], orientation=r['orientation'],
                        orientation_folder=r['orientation_original'], box=box, box_auto=r['box_auto'],
                        box_edited_by_user=r['box_edited'], view=r['view'], view_deg=r['view_deg'],
                        angle_deg=r['angle_deg'], split=r['split'], crushed=False))
        coco_img.append(dict(id=k, file_name=rel, width=W, height=H))
        coco_ann.append(dict(id=k, image_id=k, category_id=labels.index(r['label']), bbox=box, area=box[2] * box[3],
                             iscrowd=0))
        yp = OUT / 'yolo' / r['lap'] / f"{r['i']:06d}.txt"
        yp.parent.mkdir(parents=True, exist_ok=True)
        yp.write_text(f"{labels.index(r['label'])} {(x0 + x1) / 2 / W:.6f} {(y0 + y1) / 2 / H:.6f} "
                      f"{(x1 - x0) / W:.6f} {(y1 - y0) / H:.6f}\n")
    with ProcessPoolExecutor() as ex:
        for n, _ in enumerate(ex.map(resave, jobs, chunksize=32)):
            if n % 500 == 0:
                print(f'{n}/{len(jobs)}', flush=True)
    (OUT / 'annotations.jsonl').write_text(''.join(json.dumps(a, ensure_ascii=False) + '\n' for a in ann))
    (OUT / 'coco.json').write_text(json.dumps(dict(
        images=coco_img, annotations=coco_ann,
        categories=[dict(id=i, name=n) for i, n in enumerate(labels)]), ensure_ascii=False))
    (OUT / 'yolo' / 'classes.txt').write_text('\n'.join(labels) + '\n')
    (OUT / 'README.md').write_text(README.format(n=len(rows), k=len(labels), labels='\n'.join(f'{i}: {n}' for i, n in enumerate(labels))))
    sums = []
    for p in sorted(OUT.rglob('*')):
        if p.is_file():
            sums.append(f"{hashlib.sha256(p.read_bytes()).hexdigest()}  {p.relative_to(OUT)}")
    (OUT / 'SHA256SUMS').write_text('\n'.join(sums) + '\n')
    z = OUT.parent / 'orbit_share_v1_rgb.zip'
    with zipfile.ZipFile(z, 'w', zipfile.ZIP_STORED) as f:        # PNG is already compressed
        for p in sorted(OUT.rglob('*')):
            if p.is_file():
                f.write(p, Path('orbit_share_v1') / p.relative_to(OUT))
    print('done', len(rows), z, round(z.stat().st_size / 2 ** 20), 'MiB', hashlib.sha256(z.read_bytes()).hexdigest()[:8])


README = '''# 실물 원주 사진 + 사용자 검토 상자 (orbit_share_v1, 12-07 촬영)

- 손목 D435 컬러 640×480. 물품 하나를 바닥에 두고 로봇이 한 바퀴 돌며 찍음. 장 수 {n}, 라벨 {k}개(품목|자세), 바퀴는 라벨마다 1개.
- 상자: 자동 상자(깊이+색)를 사용자가 모든 장에서 직접 확인·수정함. 수정 304장, 쓸 수 없음 0.
- 형식: `annotations.jsonl`(장마다 상자·라벨·보는 각도·분할), `coco.json`, `yolo/`(classes.txt 순서).
- `split`: 바퀴마다 6° 묶음 6개 = val, 그 앞뒤 5° = gap(쓰지 않음), 나머지 train. **이웃 장이 매우 비슷하므로 무작위로 다시 나누지 말 것.**
- `view`: 정면·비스듬·모서리(눕힌 병·캔은 옆면·비스듬·끝면). 사용자가 바퀴마다 정한 정면 장 기준, odom 각도라 수 ° 오차 — 대략적 구분.
- `orientation`: 초코 16:07 바퀴는 폴더 이름이 lying이지만 사진상 좁은 면이 바닥이라 lying_narrow로 고침(`orientation_folder`에 원래 이름).

## 주의
- 같은 방·같은 회색 카펫·같은 그리퍼·같은 날. 이 자료 안에서 나눈 검증 점수는 실제 성능이 아님.
- 찌그러진 물품 없음. 깊이 영상은 들어 있지 않음(필요하면 요청).
- 투명 페트(pokeball_soda220_nolabel)는 깊이가 거의 없어 촬영 중 거리가 일정하지 않음.

## 라벨 번호
{labels}
'''

if __name__ == '__main__':
    sys.exit(main())
