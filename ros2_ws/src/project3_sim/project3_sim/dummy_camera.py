"""더미 손목 RealSense 카메라.

실제 프로젝트 구성:
    - 그리퍼 위쪽에 장착한 RealSense 1대만 사용
    - Color: 640×360
    - Depth: 424×240
    - Depth 단위: m (32FC1)

실제 렌더링이 아니라, 인터페이스와 해상도를 검증하기 위한 합성 영상이다.
빨강(캔), 파랑(페트병), 초록(종이팩) 사각형을 고정 위치에 그린다.

발행:
    /camera/color/image_raw          sensor_msgs/Image
    /camera/color/camera_info        sensor_msgs/CameraInfo
    /camera/depth/image_rect_raw     sensor_msgs/Image (32FC1)
    /camera/depth/camera_info        sensor_msgs/CameraInfo
"""

from __future__ import annotations

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image


COLOR_WIDTH = 640
COLOR_HEIGHT = 360
DEPTH_WIDTH = 424
DEPTH_HEIGHT = 240


class DummyCamera(Node):
    def __init__(self) -> None:
        super().__init__("dummy_camera")

        self.declare_parameter("color_width", COLOR_WIDTH)
        self.declare_parameter("color_height", COLOR_HEIGHT)
        self.declare_parameter("depth_width", DEPTH_WIDTH)
        self.declare_parameter("depth_height", DEPTH_HEIGHT)
        self.declare_parameter("fps", 5.0)
        self.declare_parameter("color_frame_id", "camera_color_optical_frame")
        self.declare_parameter("depth_frame_id", "camera_depth_optical_frame")

        self._color_width = int(self.get_parameter("color_width").value)
        self._color_height = int(self.get_parameter("color_height").value)
        self._depth_width = int(self.get_parameter("depth_width").value)
        self._depth_height = int(self.get_parameter("depth_height").value)
        self._fps = max(0.5, float(self.get_parameter("fps").value))
        self._color_frame = str(self.get_parameter("color_frame_id").value)
        self._depth_frame = str(self.get_parameter("depth_frame_id").value)

        self._color_pub = self.create_publisher(
            Image, "/camera/color/image_raw", 10
        )
        self._color_info_pub = self.create_publisher(
            CameraInfo, "/camera/color/camera_info", 10
        )
        self._depth_pub = self.create_publisher(
            Image, "/camera/depth/image_rect_raw", 10
        )
        self._depth_info_pub = self.create_publisher(
            CameraInfo, "/camera/depth/camera_info", 10
        )

        # 합성 장면: 왼쪽부터 캔(빨강), 페트병(파랑), 종이팩(초록)
        self._objects = [
            # (x0, y0, x1, y1 fraction, RGB, depth_m)
            (0.15, 0.35, 0.28, 0.75, (220, 40, 40), 0.45),
            (0.42, 0.30, 0.55, 0.78, (40, 80, 220), 0.55),
            (0.68, 0.38, 0.82, 0.72, (40, 180, 80), 0.65),
        ]

        self.create_timer(1.0 / self._fps, self._publish)
        self.get_logger().info(
            "dummy_camera ready "
            f"(color={self._color_width}x{self._color_height}, "
            f"depth={self._depth_width}x{self._depth_height}, "
            "wrist-mounted; no real rendering)"
        )

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self._publish_color(stamp)
        self._publish_depth(stamp)

    def _publish_color(self, stamp) -> None:
        image = np.full(
            (self._color_height, self._color_width, 3), 35, dtype=np.uint8
        )
        # 바닥 느낌의 그라데이션
        image[self._color_height // 2 :, :, :] = 55
        for x0, y0, x1, y1, color, _depth in self._objects:
            left = int(x0 * self._color_width)
            right = int(x1 * self._color_width)
            top = int(y0 * self._color_height)
            bottom = int(y1 * self._color_height)
            image[top:bottom, left:right] = color

        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = self._color_frame
        message.height = self._color_height
        message.width = self._color_width
        message.encoding = "rgb8"
        message.is_bigendian = 0
        message.step = self._color_width * 3
        message.data = image.tobytes()
        self._color_pub.publish(message)
        self._color_info_pub.publish(
            self._camera_info(stamp, self._color_frame, self._color_width, self._color_height)
        )

    def _publish_depth(self, stamp) -> None:
        depth = np.full(
            (self._depth_height, self._depth_width), 0.80, dtype=np.float32
        )
        for x0, y0, x1, y1, _color, value in self._objects:
            left = int(x0 * self._depth_width)
            right = int(x1 * self._depth_width)
            top = int(y0 * self._depth_height)
            bottom = int(y1 * self._depth_height)
            depth[top:bottom, left:right] = value

        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = self._depth_frame
        message.height = self._depth_height
        message.width = self._depth_width
        message.encoding = "32FC1"
        message.is_bigendian = 0
        message.step = self._depth_width * 4
        message.data = depth.tobytes()
        self._depth_pub.publish(message)
        self._depth_info_pub.publish(
            self._camera_info(stamp, self._depth_frame, self._depth_width, self._depth_height)
        )

    def _camera_info(self, stamp, frame_id: str, width: int, height: int) -> CameraInfo:
        info = CameraInfo()
        info.header.stamp = stamp
        info.header.frame_id = frame_id
        info.width = width
        info.height = height
        info.distortion_model = "plumb_bob"
        info.d = [0.0, 0.0, 0.0, 0.0, 0.0]
        fx = width * 0.8
        fy = height * 0.9
        cx = width / 2.0
        cy = height / 2.0
        info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
        info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
        return info


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DummyCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
