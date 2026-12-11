# 읽기 전용 기록: /scan·/odom을 /dev/shm/lo_rec_<시각>.npz로(명령 발행 없음). 인자: 초
import sys, time, math, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 1200
rclpy.init(); n = Node('lo_rec_probe'); SC, OD = [], []
def on_scan(m):
    SC.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.angle_min, m.angle_increment, np.asarray(m.ranges, np.float32)))
def on_odom(m):
    q = m.pose.pose.orientation; y = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
    OD.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, m.pose.pose.position.x, m.pose.pose.position.y, y))
n.create_subscription(LaserScan, '/scan', on_scan, qos_profile_sensor_data)
n.create_subscription(Odometry, '/odom', on_odom, qos_profile_sensor_data)
t0 = time.time(); out = time.strftime('/dev/shm/lo_rec_%H%M%S.npz'); last = t0
def save():
    if SC:
        np.savez_compressed(out, scan_t=np.array([s[0] for s in SC]), amin=np.array([s[1] for s in SC]), ainc=np.array([s[2] for s in SC]),
                            ranges=pad([s[3] for s in SC]), nbeam=np.array([len(s[3]) for s in SC]), odom=np.array(OD))
def pad(rs):
    L = max(len(r) for r in rs); out = np.full((len(rs), L), np.nan, np.float32)
    for i, r in enumerate(rs): out[i, :len(r)] = r
    return out
try:
    while time.time() - t0 < dur:
        rclpy.spin_once(n, timeout_sec=0.1)
        if time.time() - last > 30: save(); last = time.time()
finally:
    save(); print(out, len(SC), len(OD))
