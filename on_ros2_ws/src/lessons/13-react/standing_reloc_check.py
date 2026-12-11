#!/usr/bin/env python3
"""H(잡는 면 바꾸기) 근거 계산 — 세운 물품에서 잰 옆 잡기 폭 W_A가 .060을 넘을 때, 물품 둘레로 ±45°·±90° 옮겨 다시 재면
.060 안으로 들어오는지 원주 자료(TRASH-GRASP O1 v2 per_frame.jsonl, 읽기만)로 본다. 로봇 0·GPU 0.

(12-10 밤 늦게, 「VLA 261210 4」) 사전등록 없이 먼저 본 탐색 계산이다. 결과를 본 뒤 기준을 바꾸지 않았고, 바꾸면 따로 적는다.
- 넓은 장: W_A > W_MAX(.060, O1 Q2 그대로).
- 옮긴 자리: 같은 회차에서 보는 방향(view)이 그 장 + d°(±7.5° 안, 가장 가까운 장)인 장의 W_A ≤ .060이면 성공.
- 같은 자리 다시 재기(비교): 같은 회차·보는 방향 ±5° 안의 다른 장들의 최솟값과 중앙값이 모두 ≤ .060.
- 한계: 원주 거리 .40~.60 m(다시 재기 자리와 거리 다름), odom yaw 어긋남이 view에 섞임, 한 회차 = 물품 한 개·한 자세.
    python3 lessons/13-react/standing_reloc_check.py   # → artifacts/standing_reloc_check_v1/result.json
"""
import collections, hashlib, json, math, sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[2]
SRC = REPO / 'artifacts/trash_shape_o1_v2/per_frame.jsonl'
OUT = REPO / 'artifacts/standing_reloc_check_v1/result.json'
W_MAX = .060
TOL = math.radians(7.5)
SAME = math.radians(5.)
MOVES = (45, -45, 90, -90)


def adiff(a, b):
    return abs(math.remainder(a - b, 2 * math.pi))


def near(fr, v):
    best = None
    for f in fr:
        d = adiff(f['view'], v)
        if d <= TOL and (best is None or d < best[0]):
            best = (d, f)
    return None if best is None else best[1]


def main():
    raw = SRC.read_bytes()
    rows = [json.loads(l) for l in raw.decode().splitlines() if l.strip()]
    laps = collections.defaultdict(list)
    for r in rows:
        if 'standing' in r['lap'] and r.get('W_A') is not None:
            laps[r['lap']].append(r)
    out = dict(src=str(SRC.relative_to(REPO)), src_sha256=hashlib.sha256(raw).hexdigest(),
               code_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
               W_MAX=W_MAX, tol_deg=7.5, same_deg=5., laps={})
    for lap, fr in sorted(laps.items()):
        wide = [f for f in fr if f['W_A'] > W_MAX]
        c = collections.Counter()
        for f in wide:
            ok = {}
            for d in MOVES:
                g = near(fr, f['view'] + math.radians(d))
                ok[d] = None if g is None else bool(g['W_A'] <= W_MAX)
            a45 = ok[45] is True or ok[-45] is True
            a90 = a45 or ok[90] is True or ok[-90] is True
            c['p45'] += ok[45] is True
            c['m45'] += ok[-45] is True
            c['a45'] += a45
            c['a90'] += a90
            c['nodata'] += all(v is None for v in ok.values())
            same = [g for g in fr if g is not f and adiff(g['view'], f['view']) <= SAME]
            if same:
                ws = sorted(g['W_A'] for g in same)
                c['same_n'] += 1
                c['same_ok'] += ws[0] <= W_MAX and ws[len(ws) // 2] <= W_MAX
        n = len(wide)
        ws = sorted(f['W_A'] for f in wide)
        rate = (lambda k, m=n: None if not m else round(c[k] / m, 3))
        out['laps'][lap] = dict(n_frames=len(fr), n_wide=n, wide_frac=round(n / len(fr), 3),
                                wide_W_med=None if not ws else ws[len(ws) // 2], wide_W_max=None if not ws else ws[-1],
                                ok_plus45=rate('p45'), ok_minus45=rate('m45'), ok_either45=rate('a45'), ok_upto90=rate('a90'),
                                no_neighbour=c['nodata'], same_spot_ok=rate('same_ok', c['same_n']), same_spot_n=c['same_n'])
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(out, ensure_ascii=False, indent=1) + '\n')
    print('%-52s %5s %5s | %5s %5s %5s %5s | %s' % ('회차', '장', '넓음', '+45', '-45', '±45', '≤±90', '같은 자리'))
    for lap, r in out['laps'].items():
        f = lambda v: '  -  ' if v is None else '%5.2f' % v
        print('%-52s %5d %5d | %s %s %s %s | %s (n=%d)' % (lap.split('/')[1][:52], r['n_frames'], r['n_wide'], f(r['ok_plus45']),
              f(r['ok_minus45']), f(r['ok_either45']), f(r['ok_upto90']), f(r['same_spot_ok']), r['same_spot_n']))
    print('→', OUT.relative_to(REPO))


if __name__ == '__main__':
    sys.exit(main())
