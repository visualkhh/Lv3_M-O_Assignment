#!/usr/bin/env python3
"""MISSION-BAG-01 (12-12, 이슈 #5 "테스트 중 나온 bag 저장"): 미션 사건을 bag에 넣기 위한 PC 발행기.

- 하는 일: 이 프로그램이 시작된 뒤 새로 생기거나 늘어난
  artifacts/llm_mission/*/talk.jsonl(지시 원문·LLM 출력·행동) 과
  artifacts/mission_run_v2/*/mission.jsonl(명령·종료 코드·결과) 의 줄을 그대로
  std_msgs/String 토픽 /mission/event 로 낸다(JSON 한 줄 = 메시지 하나).
- 로봇 명령은 내지 않는다(/cmd_vel·/robot_task·팔 토픽 발행 0). 미션 코드(llm_mission·mission_run)는 바꾸지 않는다.
- QoS: reliable + transient_local(깊이 1000) — 녹화기가 늦게 붙어도 앞 줄을 받는다.
- 메시지 형식: {"src": "talk"|"mission", "dir": "<회차 폴더 이름>", "pc_t": <PC 시각>, "line": <원래 JSON 줄>}
"""
import argparse
import json
import os
import sys
import time
from pathlib import Path

ROOT = Path(os.environ.get('P3_ROOT', str(Path.home() / 'waffle-mpx-lyrical')))
SOURCES = (('talk', 'artifacts/llm_mission', 'talk.jsonl'),
           ('mission', 'artifacts/mission_run_v2', 'mission.jsonl'))


class Tail:
    """시작 시각 t0 뒤에 바뀐 jsonl만 따라 읽는다(완성된 줄만)."""

    def __init__(self, root, t0):
        self.root, self.t0, self.pos, self.buf = Path(root), t0, {}, {}

    def poll(self):
        out = []
        for src, sub, name in SOURCES:
            base = self.root / sub
            if not base.is_dir():
                continue
            for f in sorted(base.glob('*/' + name)):
                try:
                    st = f.stat()
                except OSError:
                    continue
                if f not in self.pos:
                    if st.st_mtime < self.t0:
                        continue           # 시작 전 회차는 넣지 않음
                    self.pos[f], self.buf[f] = 0, ''
                if st.st_size <= self.pos[f]:
                    continue
                with open(f, 'r', encoding='utf-8', errors='replace') as fh:
                    fh.seek(self.pos[f])
                    data = fh.read()
                    self.pos[f] = fh.tell()
                text = self.buf[f] + data
                lines = text.split('\n')
                self.buf[f] = lines.pop()  # 끝이 줄바꿈이 아니면 다음에
                for ln in lines:
                    if not ln.strip():
                        continue
                    try:
                        obj = json.loads(ln)
                    except ValueError:
                        obj = {'raw': ln}
                    out.append({'src': src, 'dir': f.parent.name, 'pc_t': round(time.time(), 3), 'line': obj})
        return out

    def files(self):
        return sorted(str(f) for f in self.pos)


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--root', default=str(ROOT))
    ap.add_argument('--t0', type=float, default=None, help='이 시각 뒤에 바뀐 기록만(기본: 지금)')
    ap.add_argument('--list-out', default=None, help='끝날 때 따라 읽은 파일 목록을 쓸 경로')
    ap.add_argument('--period', type=float, default=0.5)
    a = ap.parse_args(argv)

    import rclpy
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node('mission_event_pub')
    qos = QoSProfile(depth=1000, history=HistoryPolicy.KEEP_LAST,
                     reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    pub = node.create_publisher(String, '/mission/event', qos)
    import signal
    def _term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)
    from rclpy.executors import ExternalShutdownException
    tail = Tail(a.root, time.time() if a.t0 is None else a.t0)
    n = 0
    hello = {'src': 'bag', 'dir': '', 'pc_t': round(time.time(), 3), 'line': {'event': 'bag_start', 't0': tail.t0}}
    pub.publish(String(data=json.dumps(hello, ensure_ascii=False)))
    print('mission_event_pub: /mission/event 발행 시작(로봇 명령 0)', flush=True)
    try:
        while rclpy.ok():
            for ev in tail.poll():
                pub.publish(String(data=json.dumps(ev, ensure_ascii=False)))
                n += 1
            rclpy.spin_once(node, timeout_sec=a.period)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for ev in tail.poll():              # 끝나기 직전 남은 줄(컨텍스트가 이미 닫혔으면 파일 목록만 남김)
            try:
                pub.publish(String(data=json.dumps(ev, ensure_ascii=False))); n += 1
            except Exception:
                break
        if a.list_out:
            Path(a.list_out).write_text('\n'.join(tail.files()) + '\n')
        print(f'mission_event_pub: 끝(보낸 줄 {n})', flush=True)
        try:
            node.destroy_node(); rclpy.try_shutdown()
        except Exception:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
