import math, time, numpy as np, rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from rclpy.qos import qos_profile_sensor_data
import tf2_ros
rclpy.init(); n = Node('scan_corr_probe'); S = {}
n.create_subscription(LaserScan, '/scan', lambda m: S.__setitem__('s', m), qos_profile_sensor_data)
buf = tf2_ros.Buffer(); tf2_ros.TransformListener(buf, n)
t0 = time.time()
while time.time() - t0 < 6 and 's' not in S: rclpy.spin_once(n, timeout_sec=0.1)
for _ in range(20): rclpy.spin_once(n, timeout_sec=0.05)
m = S['s']
def tf(a, b):
    t = buf.lookup_transform(a, b, rclpy.time.Time(), timeout=rclpy.duration.Duration(seconds=2.0)).transform
    q = t.rotation; yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
    return t.translation.x, t.translation.y, t.translation.z, yaw
lx, ly, lz, lyaw = tf('base_footprint', m.header.frame_id)
ex, ey, ez, _ = tf('base_footprint', 'end_effector_link')
print('lidar', round(lx,3), round(ly,3), round(lz,3), 'ee', round(ex,3), round(ey,3), round(ez,3))
r = np.array(m.ranges); a = m.angle_min + np.arange(len(r)) * m.angle_increment
ok = np.isfinite(r) & (r > m.range_min)
X = lx + r*np.cos(a+lyaw); Y = ly + r*np.sin(a+lyaw)
sel = ok & (X > 0.0) & (X < 0.7) & (np.abs(Y) < 0.30)
for i in np.where(sel)[0]:
    dee = math.hypot(X[i]-ex, Y[i]-ey)
    inc = (X[i] > 0.077) & (X[i] < 0.427) & (abs(Y[i]) < 0.185) & (dee >= 0.026 + 0.03)
    print(f'{math.degrees(a[i]):7.1f}° r {r[i]:.3f}  X {X[i]:.3f} Y {Y[i]:+.3f}  ee거리 {dee:.3f}' + ('  <== 통로 점' if inc else ''))
