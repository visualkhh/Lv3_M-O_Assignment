#!/usr/bin/env python3
"""YOLO-NEAR-01 N0 사용자 상자 검토: orbit_box_review.py(파일 그대로)를 가까운 장면 초안으로 띄움. 해상도별로 따로 띄운다.

    python3 lessons/13-react/yolo_near/yolo_near_review.py --res 360 [--port 8771]   ->  http://127.0.0.1:8771
    python3 lessons/13-react/yolo_near/yolo_near_review.py --res 480 [--port 8772]

읽음: artifacts/yolo_near_v1/draft_near_v1.jsonl 과 그 사진(artifacts/ 아래). 씀: artifacts/yolo_near_v1/review/ 만(events.jsonl 덧붙임).
Enter = 상자 맞음, 끌기 = 새 상자, X = 물품 못 씀(가림·화면 밖·빈손), O = 일부 가림, A = 자동 상자로.
띄우기 전에 EB 막기(eb_list SHA = FROZEN, 초안 사진 SHA가 EB 사진과 겹치지 않음)를 다시 확인한다.
"""
import argparse, json, os, sys
from http.server import ThreadingHTTPServer
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(HERE.parent))
import yolo_near_extract as YN   # noqa: E402

OUT = YN.ART / 'yolo_near_v1'
PAGE_EDITS_360 = (('<canvas id="c" width="960" height="720">', '<canvas id="c" width="960" height="540">'),
                  ('g.drawImage(img,0,0,640*S,480*S);', 'g.drawImage(img,0,0,640*S,360*S);'))


def setup(res, out=OUT):
    if res not in (360, 480):
        raise YN.Stop(f'해상도 {res} 모름(360·480만)')
    draft, rv = out / 'draft_near_v1.jsonl', out / 'review'
    if not draft.exists():
        raise YN.Stop('초안 없음 — yolo_near_extract.py 먼저')
    if os.environ.get('ORBIT_REVIEW_DIR'):
        raise YN.Stop('ORBIT_REVIEW_DIR가 설정됨(검토 폴더를 옮김)')
    if rv.is_symlink() or not rv.resolve().is_relative_to(out.resolve()):
        raise YN.Stop(f'{rv}가 {out} 밖')
    _, eb_pics = YN.eb_guard()
    rows = []
    for r in map(json.loads, draft.read_text().splitlines()):
        if r['res'] != res:
            continue
        p = (YN.ART / r['rgb']).resolve()
        if not p.is_relative_to(YN.ART.resolve()) or not p.exists():
            raise YN.Stop(f'사진 경로 이상: {r["rgb"]}')
        if YN.sha(p) in eb_pics or r['rgb_sha256'] in eb_pics:
            raise YN.Stop(f'EB 사진이 초안에 있음: {r["rgb"]}')
        if YN.sha(p) != r['rgb_sha256']:
            raise YN.Stop(f'초안 뒤 사진이 바뀜: {r["rgb"]}')
        rows.append(dict(key=r['key'], lap=r['ep'], label=f"{r['item']} {r['orientation']} {r['res']}p", item=r['item'],
                         orientation=r['orientation'], i=r['i'], rgb=r['rgb'], angle=0.0, split='pending_N2',
                         auto=r['box_auto'], auto_src=f"{r['box_auto_src']} · {r['phase']} · {r['stage']}"))
    if not rows:
        raise YN.Stop(f'{res}p 장 없음')
    import orbit_box_review as T
    if res == 360:
        page = T.PAGE
        for old, new in PAGE_EDITS_360:
            if page.count(old) != 1:
                raise YN.Stop(f'orbit_box_review 화면이 바뀜: {old!r} {page.count(old)}번')
            page = page.replace(old, new)
        T.PAGE = page
    T.SRC, T.D, T.RV, T.ROWS, T.ALLOWED = YN.ART, out, rv, rows, {r['rgb'] for r in rows}
    return T


if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--res', type=int, required=True); ap.add_argument('--port', type=int)
    a = ap.parse_args()
    try:
        T = setup(a.res)
    except YN.Stop as e:
        print('멈춤:', e); sys.exit(2)
    port = a.port or (8771 if a.res == 360 else 8772)
    print(f'http://127.0.0.1:{port}  장 {len(T.ROWS)}  -> {T.RV}', flush=True)
    ThreadingHTTPServer(('127.0.0.1', port), T.H).serve_forever()
