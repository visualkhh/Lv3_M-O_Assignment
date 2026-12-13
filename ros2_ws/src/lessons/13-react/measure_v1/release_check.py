#!/usr/bin/env python3
"""MEASURE-1212: 넣은 뒤 사진(binafter)으로 그리퍼 분리·수거함 안 판정 기록(PC만, 로봇 0).

PC로 옮긴 사진 폴더(artifacts/demo_photos/launch_<시각>/, pull_photos.sh)의 *binafter_*.jpg를 하나씩 열어 사람이 답한다.
PR #7 docs/01 §5 v1: 사진에서 물품·그리퍼 분리를 확인할 수 없으면 '미확인'(성공에 안 넣음).
배치 오차(줄자, 수거함 바닥 중심 ↔ 물품 중심 mm)는 잰 경우만 적고, 안 쟀으면 엔터(빈칸).
쓰는 법: python3 release_check.py            # 아직 판정 안 한 사진만
         python3 release_check.py --all      # 다시 전부
기록: artifacts/measure_20261212/release_check.csv
"""
import argparse, csv, glob, json, os, subprocess, sys

R = os.path.expanduser('~/waffle-mpx-lyrical')
OUT = os.path.join(R, 'artifacts', 'measure_20261212')
FIELDS = ['photo', 'run', 'item', 'in_bin', 'released', 'verdict', 'place_err_mm', 'note']


def ask(q, opts):
    while True:
        a = input(q).strip().lower()
        if a in opts:
            return opts[a]
        print('  ' + ' / '.join(opts) + ' 중 하나')


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--all', action='store_true')
    ap.add_argument('--root', default=os.path.join(R, 'artifacts', 'demo_photos'))
    a = ap.parse_args(argv)
    os.makedirs(OUT, exist_ok=True)
    path = os.path.join(OUT, 'release_check.csv')
    done = set()
    if os.path.exists(path) and not a.all:
        done = {r['photo'] for r in csv.DictReader(open(path))}
    photos = sorted(p for p in glob.glob(os.path.join(a.root, '*', '*binafter_*.jpg')) if not p.endswith('_depth_color.jpg'))
    todo = [p for p in photos if os.path.relpath(p, R) not in done]
    print(f'넣은 뒤 사진 {len(photos)}장, 판정할 것 {len(todo)}장')
    new = not os.path.exists(path) or a.all
    with open(path, 'w' if a.all else 'a', newline='') as fh:
        w = csv.DictWriter(fh, fieldnames=FIELDS)
        if new:
            w.writeheader()
        for p in todo:
            meta = {}
            try:
                meta = json.load(open(p[:-4] + '.json'))
            except (OSError, ValueError):
                pass
            print(f'\n{os.path.relpath(p, R)}  run {meta.get("run", "?")}  물품 {meta.get("item", "?")}')
            v = subprocess.Popen(['xdg-open', p], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            yn = {'y': 'yes', 'n': 'no', '?': 'unknown'}
            inb = ask('  물품이 수거함 안에 있나? [y/n/?] ', yn)
            rel = ask('  그리퍼가 물품에서 떨어졌나? [y/n/?] ', yn)
            err = input('  배치 오차 mm(줄자, 안 쟀으면 엔터): ').strip()
            note = input('  메모(엔터=없음): ').strip()
            verdict = ('미확인' if 'unknown' in (inb, rel) else
                       '성공 후보' if inb == 'yes' and rel == 'yes' else '실패')
            w.writerow(dict(photo=os.path.relpath(p, R), run=meta.get('run', ''), item=meta.get('item', ''),
                            in_bin=inb, released=rel, verdict=verdict, place_err_mm=err, note=note))
            fh.flush()
            print(f'  → {verdict}')
            v.poll()
    print(f'기록: {path}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
