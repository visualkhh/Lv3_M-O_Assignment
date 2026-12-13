"""SNAP-KEEP-01(Lv3 Q2 A안, 사용자 "A은으로 지금 구현해서 넣어"): Pi 카메라 사진 받기를 빠르게.

지금 방식(V1.SNAP_CMD)은 말할 때마다 ssh로 Pi에서 python+rclpy를 새로 띄워 1장을 받는다(3회차 7.4~9.0 s).
이 파일은 vla_skill_v2를 시작할 때 Pi에 ssh 프로세스 하나를 띄워 두고, 요청할 때만 구독을 만들어 1장을 받은 뒤
바로 구독을 없앤다.
  ① 발행 0, 평소 구독 0. 요청 때만 구독 1개를 만들고, 받으면 바로 없앤다.
  ② 정리는 이 프로세스가 띄운 ssh의 프로세스 그룹만 한다(이름으로 죽이지 않음). Pi 쪽은 stdin이 끝나면(EOF) 스스로 끝난다.
  ④ 시작 실패·응답 시간 초과·프로세스 죽음이 생기면 지금 방식(한 번 띄우기)으로 돌아간다.
  ⑤ Pi에 파일을 남기지 않는다(python3 -c로 실행).
출력 형식은 SNAP_PY와 같다(AGE/SIZE/JPEG 또는 NO_IMAGE/STALE_IMAGE) → V1.parse_snap을 그대로 쓴다.
ORI-GEOM-01(12-13): 사진 뒤 /joint_states 1개를 'JOINTS 이름=값 …' 줄로 더 냄(구독만, 1 s 안 오면 줄 없음 → 자세 판정은 예전 비율 방식).
"""
import os
import queue
import shlex
import signal
import subprocess
import threading
import time

SERVER_PY = r"""import base64, os, sys, time, rclpy, numpy as np, cv2
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, JointState
rclpy.init(); n = Node('vla_skill_photo_keep')
print('READY %d' % os.getpid(), flush=True)
for cmd in sys.stdin:
    if cmd.strip() != 'SNAP':
        continue
    r = []
    sub = n.create_subscription(Image, '/camera/color/image_raw', r.append, qos_profile_sensor_data)
    t = time.time()
    while not r and time.time() - t < 5.0:
        rclpy.spin_once(n, timeout_sec=0.2)
    n.destroy_subscription(sub)
    if not r:
        print('NO_IMAGE'); print('END', flush=True); continue
    m = r[-1]
    age = time.time() - (m.header.stamp.sec + m.header.stamp.nanosec * 1e-9)
    if not -0.5 <= age <= 1.0:
        print('STALE_IMAGE %.3f' % age); print('END', flush=True); continue
    a = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.step)[:, :m.width * 3].reshape(m.height, m.width, 3)
    if m.encoding == 'rgb8':
        a = a[:, :, ::-1]
    ok, b = cv2.imencode('.jpg', a, [cv2.IMWRITE_JPEG_QUALITY, 85])
    js = []   # ORI-GEOM-01: 팔이 정면 자세인지(자세 기하 판정을 쓸지) 보려고 사진 뒤 /joint_states 1개(구독만, 1 s)
    sj = n.create_subscription(JointState, '/joint_states', js.append, qos_profile_sensor_data)
    t = time.time()
    while not js and time.time() - t < 1.0:
        rclpy.spin_once(n, timeout_sec=0.1)
    n.destroy_subscription(sj)
    print('AGE %.3f' % age)
    print('SIZE %d %d' % (m.width, m.height))
    if js:
        print('JOINTS ' + ' '.join('%s=%.4f' % (k, v) for k, v in zip(js[-1].name, js[-1].position)))
    print('JPEG ' + base64.b64encode(b.tobytes()).decode())
    print('END', flush=True)
n.destroy_node(); rclpy.shutdown()
"""


def server_cmd(env):
    return 'bash -lc ' + shlex.quote(env + ' && exec python3 -u -c ' + shlex.quote(SERVER_PY))


class KeepSnap:
    """call() → SNAP_PY와 같은 형식의 출력 문자열. 실패하면 fallback()(한 번 띄우기)로 바꾼다."""

    def __init__(self, argv, fallback, start_timeout=25.0, snap_timeout=10.0, log=print):
        self.argv, self.fallback, self.snap_timeout, self.log = argv, fallback, snap_timeout, log
        self.p, self.q, self.remote_pid, self.mode = None, queue.Queue(), None, 'once'
        try:
            self.p = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                      text=True, bufsize=1, start_new_session=True)   # 자기 프로세스 그룹(정리용)
            threading.Thread(target=self._pump, daemon=True).start()
            first = self.q.get(timeout=start_timeout)
            if first and first.startswith('READY'):
                self.remote_pid = int(first.split()[1]) if len(first.split()) > 1 else None
                self.mode = 'keep'
            else:
                self._give_up(f'시작 응답 이상({first!r})')
        except queue.Empty:
            self._give_up(f'{start_timeout:.0f} s 안에 시작 안 됨')
        except Exception as e:  # noqa: BLE001
            self._give_up(f'시작 실패({e})')

    def _pump(self):
        for line in self.p.stdout:
            self.q.put(line.rstrip('\n'))
        self.q.put(None)   # 끝남

    def _give_up(self, why):
        self.log(f'[사진] 상주 받기 못 씀: {why} → 말할 때마다 띄우는 방식으로 받음')
        self.close()
        self.mode = 'once'

    def __call__(self):
        if self.mode != 'keep':
            return self.fallback()
        try:
            self.p.stdin.write('SNAP\n'); self.p.stdin.flush()
            out, deadline = [], time.time() + self.snap_timeout
            while True:
                line = self.q.get(timeout=max(.01, deadline - time.time()))
                if line is None:
                    raise RuntimeError('Pi 프로세스 끝남')
                if line == 'END':
                    return '\n'.join(out) + '\n'
                out.append(line)
        except queue.Empty:
            self._give_up(f'{self.snap_timeout:.0f} s 안에 사진 없음')
        except Exception as e:  # noqa: BLE001
            self._give_up(str(e))
        return self.fallback()

    def close(self):
        p, self.p = self.p, None
        if p is None:
            return
        try:
            p.stdin.close()   # Pi 쪽 for 문이 EOF로 끝남
        except Exception:  # noqa: BLE001
            pass
        try:
            p.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(p.pid, signal.SIGTERM)   # 이 프로세스가 띄운 그룹만
                p.wait(timeout=5)
            except Exception:  # noqa: BLE001
                pass
