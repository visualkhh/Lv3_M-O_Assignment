#!/usr/bin/env python3
"""Review the boxes of the REAL 640x360 crushed frames: orbit_box_review.py (unchanged file) with the v3_360 draft as its data.
Only two strings of its page are changed in memory for the 640x360 photo (canvas 960x540, image drawn 640*S x 360*S);
the clicks are already mapped through the canvas size, so the saved boxes are 640x360 pixels.

    python3 lessons/13-react/crushed_box_review_v3_360.py [port=8767]   ->  http://127.0.0.1:8767

Reads artifacts/crushed_index_v3_360/draft_crushed_v3_360.jsonl and the photos under artifacts/orbit_multi_360.
Writes only artifacts/crushed_index_v3_360/review/. Enter = box right, drag = new box, X = object not usable.
"""
import os, sys
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crushed_index_v3_360 as CI      # noqa: E402

PAGE_EDITS = (('<canvas id="c" width="960" height="720">', '<canvas id="c" width="960" height="540">'),
              ('g.drawImage(img,0,0,640*S,480*S);', 'g.drawImage(img,0,0,640*S,360*S);'))


def page_360(page):
    for old, new in PAGE_EDITS:
        if page.count(old) != 1:
            raise CI.Stop(f'orbit_box_review page changed: {old!r} found {page.count(old)} times')
        page = page.replace(old, new)
    return page


def setup():
    """orbit_box_review with SRC, D, RV, ROWS, ALLOWED, PAGE replaced. Nothing is served before every check passed."""
    CI.check_rules()
    draft, rv = CI.OUT / 'draft_crushed_v3_360.jsonl', (CI.OUT / 'review')
    if not draft.exists():
        raise CI.Stop('no draft')
    if (CI.OUT / 'index_crushed_v3_360.jsonl').exists():
        raise CI.Stop('the index is final, the review is closed')
    if os.environ.get('ORBIT_REVIEW_DIR'):
        raise CI.Stop('ORBIT_REVIEW_DIR is set (it moves the review folder)')
    if not rv.resolve().is_relative_to(CI.OUT.resolve()) or rv.is_symlink():
        raise CI.Stop(f'{rv} is outside {CI.OUT}')
    import orbit_box_review as T
    rows = [dict(key=f"{r['lap']}/{r['i']}", lap=r['lap'], label=r['label'], item=r['base_item'], orientation=r['orientation'],
                 i=r['i'], rgb=r['rgb'], angle=r['angle_deg'], split=r['split'], auto=r['box_auto'], auto_src=r['box_auto_src'])
            for r in CI.jsonl(draft) if r['split'] == CI.SPLIT]
    if not rows:
        raise CI.Stop('no frame to review')
    T.PAGE = page_360(T.PAGE)
    T.SRC, T.D, T.RV, T.ROWS, T.ALLOWED = CI.MULTI, CI.OUT, rv, rows, {r['rgb'] for r in rows}
    return T


def server(port):
    T = setup()
    return T, ThreadingHTTPServer(('127.0.0.1', port), T.H)


if __name__ == '__main__':
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8767
    T, s = server(port)
    print(f'http://127.0.0.1:{port}  rows {len(T.ROWS)}  -> {T.RV}', flush=True)
    s.serve_forever()
