"""PC 미션 회차 표 생성: mission_run_v2가 남긴 mission.jsonl에서 물품 회차별 CSV를 만든다(연습 기록 — 평가 지표 아님).

입력: <dir>/<YYYYmmddTHHMMSS>/mission.jsonl  (PC lessons/13-react/../artifacts/mission_run_v2/)
출력: CSV (stdout) — mission_dir, item, orientation, exit_code, status, seconds, report
사용: python3 docs/tools/mission_runs.py ~/waffle-mpx-lyrical/artifacts/mission_run_v2 > docs/results/practice_missions.csv
"""
import csv, glob, json, os, sys


def rows(root):
    for f in sorted(glob.glob(os.path.join(root, '2026*', 'mission.jsonl'))):
        for line in open(f, encoding='utf-8'):
            if not line.strip():
                continue
            try:
                e = json.loads(line)
            except ValueError:
                continue
            if e.get('event') == 'end':
                yield [os.path.basename(os.path.dirname(f)), e.get('item'), e.get('orientation'), e.get('rc'),
                       e.get('status'), e.get('seconds'), e.get('report')]


def main():
    w = csv.writer(sys.stdout)
    w.writerow(['mission_dir', 'item', 'orientation', 'exit_code', 'status', 'seconds', 'report'])
    for r in rows(sys.argv[1]):
        w.writerow(r)


if __name__ == '__main__':
    main()
