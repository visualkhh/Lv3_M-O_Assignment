"""실물 회차 표 생성: search_spin(Pi)이 남긴 사진 메타 JSON에서 회차(run)별 요약 CSV를 만든다.

입력: ros2_ws/src/artifacts/demo_photos/launch_*/*.json  (사진 자체는 git 제외, 메타만 있음)
출력: CSV (stdout) — run, launch, item, orientation, mode, start, end, exit_code, bindrop_inside_m, bindrop_lateral_m, tags
사용: python3 docs/tools/real_runs.py ros2_ws/src/artifacts/demo_photos > docs/results/real_runs.csv
"""
import collections, csv, glob, json, os, sys


def summarize(root):
    runs = collections.defaultdict(lambda: {'tags': set(), 't': [], 'items': set(), 'ori': set(),
                                            'kinds': set(), 'exit': None, 'launch': None, 'drop': {}})
    for f in glob.glob(os.path.join(root, 'launch_*', '*.json')):
        try:
            m = json.load(open(f))
        except (OSError, ValueError):
            continue
        if not isinstance(m, dict) or 'run' not in m:
            continue
        r = runs[m['run']]
        r['launch'] = os.path.basename(os.path.dirname(f))
        if m.get('tag'):
            r['tags'].add(m['tag'])
        if m.get('t'):
            r['t'].append(m['t'])
        if m.get('item'):
            r['items'].add(m['item'])
        if m.get('orientation'):
            r['ori'].add(m['orientation'])
        r['kinds'].add(m.get('kind'))
        ex = m.get('extra') or {}
        if m.get('tag') == 'end' and 'exit_code' in ex:
            r['exit'] = ex['exit_code']
        if m.get('tag') == 'bindrop':
            r['drop'] = ex
    rows = []
    for run in sorted(runs):
        r = runs[run]
        t = sorted(r['t'])
        rows.append({
            'run': run, 'launch': r['launch'],
            'item': '/'.join(sorted(r['items'])), 'orientation': '/'.join(sorted(r['ori'])),
            'mode': 'bin' if 'bin' in r['kinds'] else 'move_or_pick',
            'start': t[0] if t else '', 'end': t[-1] if t else '',
            'exit_code': '' if r['exit'] is None else r['exit'],
            'bindrop_inside_m': r['drop'].get('inside', ''), 'bindrop_lateral_m': r['drop'].get('lateral', ''),
            'tags': ' '.join(sorted(r['tags'])),
        })
    return rows


if __name__ == '__main__':
    rows = summarize(sys.argv[1])
    assert rows, '회차가 없음: 경로 확인'
    w = csv.DictWriter(sys.stdout, fieldnames=list(rows[0]))
    w.writeheader()
    w.writerows(rows)
