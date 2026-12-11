#!/usr/bin/env python3
"""Review the boxes of the crushed-item frames: orbit_box_review.py (unchanged) with the crushed v2 draft as its data (C7, Lv3 C9 a).

    python3 lessons/13-react/crushed_box_review_v2.py [port=8766]   ->  http://127.0.0.1:8766

Reads artifacts/crushed_index_v2/draft_crushed_v2.jsonl and the photos under artifacts/orbit_multi_v1.
Writes only artifacts/crushed_index_v2/review/. Enter = box right, drag = new box, X = object not usable. F is not needed.
"""
import os, sys
from http.server import ThreadingHTTPServer
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import crushed_index_v2 as CI      # noqa: E402


def setup():
    """orbit_box_review with SRC, D, RV, ROWS, ALLOWED all replaced. Nothing is served before every check passed."""
    CI.check_rules()
    draft, rv = CI.OUT / 'draft_crushed_v2.jsonl', (CI.OUT / 'review')
    if not draft.exists():
        raise CI.Stop('no draft')
    if (CI.OUT / 'index_crushed_v2.jsonl').exists():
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
    T.SRC, T.D, T.RV, T.ROWS, T.ALLOWED = CI.MULTI, CI.OUT, rv, rows, {r['rgb'] for r in rows}
    return T


def server(port):
    T = setup()
    return T, ThreadingHTTPServer(('127.0.0.1', port), T.H)


if __name__ == '__main__':
    port = int(sys.argv[1]) if len(sys.argv) > 1 else 8766
    T, s = server(port)
    print(f'http://127.0.0.1:{port}  rows {len(T.ROWS)}  -> {T.RV}', flush=True)
    s.serve_forever()
