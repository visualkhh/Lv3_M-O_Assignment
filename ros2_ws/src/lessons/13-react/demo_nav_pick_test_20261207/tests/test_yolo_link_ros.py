#!/usr/bin/env python3
"""YOLO-LINK-01 시험 3(모의 ROS 도메인 78, python3): Pi YoloClient ↔ 실제 PC 노드(run_node.sh) / 가짜 응답기.
정상(맞음·없음·시작 확인), 노드 꺼짐(응답 없음), stamp·모델·τ 다름, 2.0 s 넘김 → 모두 fail-closed인지. 그동안 /robot_task·/cmd_vel·팔 명령 0.
실행: ROS_DOMAIN_ID=78 python3 tests/test_yolo_link_ros.py (스스로 78로 맞춤, 자기가 띄운 노드만 자기 PGID로 정리)."""
import os, sys, json, time, signal, subprocess
os.environ['ROS_DOMAIN_ID'] = '78'
os.environ.setdefault('RMW_IMPLEMENTATION', 'rmw_cyclonedds_cpp')
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'pi'))
import numpy as np  # noqa: E402
import cv2  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from sensor_msgs.msg import Image, CompressedImage  # noqa: E402
from std_msgs.msg import String  # noqa: E402
from geometry_msgs.msg import Twist  # noqa: E402
from trajectory_msgs.msg import JointTrajectory  # noqa: E402
import yolo_check as Y  # noqa: E402
FAIL = []
A = os.path.expanduser('~/waffle-mpx-lyrical/artifacts')
NODE_SH = os.path.expanduser('~/waffle-mpx-lyrical/lessons/13-react/yolo_item/run_node.sh')


def check(n, ok, info=''):
    print(('PASS ' if ok else 'FAIL ') + n + (f'  {info}' if info else ''), flush=True)
    if not ok:
        FAIL.append(n)


fx = json.load(open(f'{A}/yolo_link_v1/sameframe_fixture_v1.json'))['rows']
it = [r for r in fx if r['res'][0] == 360 and r['truth'] == 'item'][0]
fl = [r for r in fx if r['res'][0] == 360 and r['truth'] == 'false'][0]
STAMP = [1000]


def img_msg(row, enc='rgb8'):
    bgr = cv2.imread(f'{A}/{row["f"][:-5]}.jpg')
    arr = bgr[:, :, ::-1] if enc == 'rgb8' else bgr
    m = Image(); m.height, m.width = arr.shape[:2]; m.encoding = enc; m.step = m.width * 3
    m.data = np.ascontiguousarray(arr).tobytes(); STAMP[0] += 1
    m.header.stamp.sec = STAMP[0]; m.header.stamp.nanosec = 123; m.header.frame_id = 'camera_color_optical_frame'
    return m


rclpy.init()
node = Node('test_yolo_link')
moves = []
node.create_subscription(String, '/robot_task', lambda m: moves.append('robot_task'), 10)
node.create_subscription(Twist, '/cmd_vel', lambda m: moves.append('cmd_vel'), 10)
node.create_subscription(JointTrajectory, '/arm_controller/joint_trajectory', lambda m: moves.append('arm'), 10)


def spin(sec):
    t0 = time.monotonic()
    while True:
        rclpy.spin_once(node, timeout_sec=min(0.02, max(0.0, sec - (time.monotonic() - t0))))
        if time.monotonic() - t0 >= sec:
            return


cli = Y.YoloClient(node, spin, 'T')
log = open(os.path.join(A, 'yolo_link_v1', 'test_ros_node.log'), 'w')
proc = subprocess.Popen(['bash', NODE_SH], stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                        env=dict(os.environ, ROS_DOMAIN_ID='78', YOLO_DOMAIN='78'))   # YOLO-DOMAIN-FIX: run_node.sh는 YOLO_DOMAIN만 봄
try:
    t0 = time.monotonic()
    while time.monotonic() - t0 < 120 and '준비' not in open(log.name).read():
        time.sleep(0.5)
    check('N0 PC 노드(도메인 78) 준비', '준비' in open(log.name).read(), f'{time.monotonic() - t0:.1f} s')
    spin(2.0)   # 발견(discovery)
    ok, why = cli.ping(img_msg(it))
    check('N1 시작 확인(ping) 응답 맞음', ok, why)
    rec = cli.check([(img_msg(it), it['roi']) for _ in range(3)], 'coke250')
    check('N2 진짜 콜라 후보 3장 → 통과(match)', rec['ok'] and rec['verdict'] == 'match', (rec['why'], rec['wait_ms']))
    check('N3 3장 모두 2.0 s 안에 응답, stamp가 보낸 것과 같음', rec['wait_ms'] < 2000 and len({tuple(p['stamp']) for p in rec['per_frame']}) == 3, rec['wait_ms'])
    rec2 = cli.check([(img_msg(fl), fl['roi']) for _ in range(3)], 'coke250')
    check('N4 전선·어댑터 후보 → 뺌(none)', not rec2['ok'] and rec2['verdict'] == 'none', rec2['why'])
    rec3 = cli.check([(img_msg(it, 'bgr8'), it['roi']) for _ in range(3)], 'coke250')
    check('N5 bgr8 카메라여도 같은 판정', rec3['ok'], rec3['why'])
    rec4 = cli.check([(img_msg(it), it['roi']) for _ in range(3)], 'chocoemong190_choco')
    check('N6 --item이 다른 물품이면 콜라 후보는 다른 물품으로 뺌', not rec4['ok'] and rec4['verdict'] == 'other' and 'coke250' in rec4['why'], rec4['why'])
finally:
    try:
        os.killpg(proc.pid, signal.SIGINT); proc.wait(timeout=15)
    except Exception:   # noqa: BLE001
        os.killpg(proc.pid, signal.SIGKILL)
spin(1.0)
t1 = time.monotonic()
rec = cli.check([(img_msg(it), it['roi']) for _ in range(3)], 'coke250')
check('D1 노드 꺼짐 → 2.0 s 기다린 뒤 뺌(fail-closed)', not rec['ok'] and rec['verdict'] == 'fail' and '응답 없음' in rec['why'] and 1900 <= rec['wait_ms'] <= 2600, (rec['why'], rec['wait_ms']))
ok, why = cli.ping(img_msg(it))
check('D2 노드 꺼짐 → 시작 확인 실패(5 s)', not ok and '응답 없음' in why, (why, round(time.monotonic() - t1, 1)))

# 가짜 응답기: 같은 도메인에서 요청을 받아 일부러 틀린 결과를 보냄
fake = rclpy.create_node('fake_yolo')
fpub = fake.create_publisher(String, '/yolo_item/result', 10)
MODE, LATER = ['ok'], []


def on_req(m):
    r = dict(req=m.header.frame_id, stamp=[m.header.stamp.sec, m.header.stamp.nanosec], model8=Y.MODEL8, tau=Y.TAU, res=[360, 640],
             dets=[['coke250', .9, it['roi'][0], it['roi'][1], it['roi'][0] + it['roi'][2], it['roi'][1] + it['roi'][3]]], err='', ms=1)
    if MODE[0] == 'stamp': r['stamp'][1] += 1
    if MODE[0] == 'model': r['model8'] = '00000000'
    if MODE[0] == 'tau': r['tau'] = 0.5
    if MODE[0] == 'json':
        fpub.publish(String(data='{깨짐')); return
    if MODE[0] == 'slow':
        LATER.append((time.monotonic() + 2.5, r)); return
    if MODE[0] == 'one_missing' and m.header.frame_id.endswith(('3', '6', '9')):
        return
    fpub.publish(String(data=json.dumps(r)))


fake.create_subscription(CompressedImage, '/yolo_item/request', on_req, 10)
fake.create_timer(0.02, lambda: [fpub.publish(String(data=json.dumps(r))) for t, r in list(LATER) if time.monotonic() >= t and not LATER.remove((t, r))])


def spin2(sec):
    t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        rclpy.spin_once(node, timeout_sec=0.01); rclpy.spin_once(fake, timeout_sec=0.01)


cli.spin = spin2
spin2(2.0)
MODE[0] = 'ok'
rec = cli.check([(img_msg(it), it['roi']) for _ in range(3)], 'coke250')
check('G0 가짜 응답기 정상 → 통과(시험 틀 확인)', rec['ok'], rec['why'])
for mode, word in [('stamp', 'stamp 다름'), ('model', '모델 다름'), ('tau', 'τ 다름'), ('json', '응답 없음'), ('slow', '응답 없음'), ('one_missing', '응답 없음')]:
    MODE[0] = mode
    rec = cli.check([(img_msg(it), it['roi']) for _ in range(3)], 'coke250')
    check(f'G-{mode} → 뺌(fail-closed)', not rec['ok'] and rec['verdict'] == 'fail' and word in rec['why'], (rec['why'], rec['wait_ms']))
spin2(3.0)   # 늦게 온 결과가 다음 판정에 섞이지 않는지
MODE[0] = 'ok'
rec = cli.check([(img_msg(it), it['roi']) for _ in range(3)], 'coke250')
check('G7 늦게 온 결과는 다음 요청과 섞이지 않음(req 다름)', rec['ok'] and all(p['req'].startswith('T:') for p in rec['per_frame']), rec['why'])
check('W1 시험 내내 /robot_task·/cmd_vel·팔 명령 0', moves == [], moves)
fake.destroy_node(); node.destroy_node(); rclpy.shutdown()
print('ALL PASS' if not FAIL else f'실패 {len(FAIL)}: {FAIL}')
sys.exit(1 if FAIL else 0)
