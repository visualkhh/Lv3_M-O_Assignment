#!/usr/bin/env python3
"""MISSION-BAG-01 (12-12 사용자 "bag 주기는 15fps … 더 낮게 해도 돼"): bag용 카메라 줄이기(PC).

- Pi 카메라 launch는 30 fps 그대로 둔다. 미션(search_spin) 입력은 바뀌지 않는다.
- PC에서 압축 영상을 받아 header 시각 기준 --fps 간격으로 골라 /mission_bag/... 로 다시 낸다.
  bag은 이 줄인 토픽을 녹화한다. 이미지 내용은 그대로이고 바이트도 건드리지 않는다.
- 로봇 명령은 발행하지 않는다(/cmd_vel·/robot_task·팔 0). 발행하는 토픽은 /mission_bag/ 아래뿐이다.
- topic_tools가 이 PC에 없어서 직접 만들었다(다운로드 0).
"""
import argparse
import sys

PAIRS = {
    'color': ('/camera/color/image_raw/compressed', '/mission_bag/color/image_raw/compressed'),
    'depth': ('/camera/aligned_depth_to_color/image_raw/compressed',
              '/mission_bag/aligned_depth_to_color/image_raw/compressed'),
}


class Gate:
    """header 시각 간격이 period×0.9 이상일 때만 통과(30→15면 한 장 걸러 한 장)."""

    def __init__(self, fps):
        self.period = 1.0 / fps
        self.last = None

    def keep(self, t):
        if self.last is not None and t - self.last < 0.9 * self.period and t >= self.last:
            return False
        self.last = t
        return True


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--fps', type=float, default=15.0)
    ap.add_argument('--depth', action='store_true')
    a = ap.parse_args(argv)
    if not (0.5 <= a.fps <= 30.0):
        print('mission_bag_throttle: --fps는 0.5~30'); return 2

    import signal
    import rclpy
    from rclpy.executors import ExternalShutdownException
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage

    def _term(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, _term)

    rclpy.init()
    node = rclpy.create_node('mission_bag_throttle')
    out_qos = QoSProfile(depth=10, history=HistoryPolicy.KEEP_LAST, reliability=ReliabilityPolicy.RELIABLE)
    count = {}
    keys = ['color'] + (['depth'] if a.depth else [])
    subs = []
    for k in keys:
        src, dst = PAIRS[k]
        pub = node.create_publisher(CompressedImage, dst, out_qos)
        gate = Gate(a.fps)
        count[k] = [0, 0]

        def cb(msg, pub=pub, gate=gate, c=count[k]):
            c[0] += 1
            t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            if gate.keep(t):
                pub.publish(msg); c[1] += 1
        subs.append(node.create_subscription(CompressedImage, src, cb, qos_profile_sensor_data))
    print(f'mission_bag_throttle: {", ".join(keys)} → {a.fps:g} fps (/mission_bag/…, 로봇 명령 0)', flush=True)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print('mission_bag_throttle: 받음/낸 수 ' + ', '.join(f'{k} {v[0]}/{v[1]}' for k, v in count.items()), flush=True)
        try:
            node.destroy_node(); rclpy.try_shutdown()
        except Exception:
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
