#!/usr/bin/env python3
"""MISSION-BAG-01 Lv3 Q2 조건(12-12): bag 회차 앞뒤 Pi CPU·overrun을 D2 pi_health(ea6252b8)로 읽기만 한다.

  python3 mission_bag_health.py before <pi> <out.json>
  python3 mission_bag_health.py after  <pi> <before.json> <out.json>   → 한 줄 요약 출력
Pi에는 아무것도 쓰지 않는다(ssh 읽기만). 못 읽으면 ok=false·이유만 남기고 녹화를 막지 않는다.
"""
import json
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.environ.get('P3_ROOT', os.path.expanduser('~/waffle-mpx-lyrical'))
sys.path.insert(0, os.path.join(ROOT, 'lessons/13-react/dataset_rec_v1'))
import pi_health  # noqa: E402


def main(argv):
    if len(argv) >= 3 and argv[0] == 'before':
        b = pi_health.before(pi_health.ssh_runner(argv[1]))
        json.dump(b, open(argv[2], 'w'), ensure_ascii=False)
        print('Pi 상태(녹화 전):', 'ok' if b.get('ok') else b.get('why'))
        return 0
    if len(argv) >= 4 and argv[0] == 'after':
        try:
            b = json.load(open(argv[2]))
        except (OSError, ValueError) as e:
            b = dict(ok=False, why=f'녹화 전 값 파일 없음: {e}')
        h = pi_health.after(pi_health.ssh_runner(argv[1]), b)
        json.dump(h, open(argv[3], 'w'), ensure_ascii=False, indent=1)
        print(pi_health.one_line(h))
        return 0
    print(__doc__)
    return 2


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
