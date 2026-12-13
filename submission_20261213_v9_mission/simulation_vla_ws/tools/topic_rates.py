"""실물 토픽 10 s 점검: /scan, /odom, /joint_states, 손목 컬러·정렬 깊이, Pi 카메라의 Hz, 지연(받은 시각 - 헤더 시각), 크기.
와이파이 지연과 Pi 카메라 fps를 시험 전에 재는 데 썼다(12-10). ROS 환경을 맞춘 셸에서 python3 tools/topic_rates.py."""
import time, rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, CompressedImage, JointState
from nav_msgs.msg import Odometry
T = {'/scan': LaserScan, '/odom': Odometry, '/joint_states': JointState,
     '/camera/color/image_raw/compressed': CompressedImage,
     '/camera/aligned_depth_to_color/image_raw/compressed': CompressedImage,
     '/pi_camera/image_raw/compressed': CompressedImage}
rclpy.init(); n = rclpy.create_node('rate_probe'); st = {k: [] for k in T}
def cb(k):
    def f(m):
        now = n.get_clock().now().nanoseconds*1e-9
        stamp = m.header.stamp.sec + m.header.stamp.nanosec*1e-9
        size = len(m.data) if hasattr(m, 'data') and isinstance(m.data, (bytes, bytearray, list)) else 0
        st[k].append((time.monotonic(), now - stamp, size))
    return f
for k, t in T.items(): n.create_subscription(t, k, cb(k), qos_profile_sensor_data)
end = time.monotonic() + 10
while time.monotonic() < end: rclpy.spin_once(n, timeout_sec=.05)
for k, v in st.items():
    if len(v) < 2: print(f'{k:55s} {len(v)} msgs'); continue
    hz = (len(v)-1)/(v[-1][0]-v[0][0]); ages = sorted(a for _, a, _ in v)
    print(f'{k:55s} {hz:5.1f} Hz  age med {ages[len(ages)//2]*1000:6.0f} ms  max {ages[-1]*1000:6.0f} ms  size {v[-1][2]/1000:.0f} kB')
