"""r4 검출기용 카메라 리플레이.

실제 손목 카메라 대신, r4 test에서 고른 pet 프레임을 color로 내보내고
깊이는 시뮬레이터의 로봇-대상 거리로 합성한다. r4 검출기는 color에서 대상을
찾고, 우리 detector_client는 bbox 중심 + depth로 거리를 계산한다.

발행:
    /camera/color/image_raw       sensor_msgs/Image (rgb8)
    /camera/color/camera_info     sensor_msgs/CameraInfo
    /camera/depth/image_rect_raw  sensor_msgs/Image (16UC1, mm)
    /camera/depth/camera_info     sensor_msgs/CameraInfo

구독:
    /odom, /project3/approach_goal
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import rclpy
from PIL import Image as PilImage
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from nav_msgs.msg import Odometry
from project3_interfaces.msg import ApproachGoal

from .world import get_item


class CameraReplay(Node):
    def __init__(self) -> None:
        super().__init__("camera_replay")

        default_image = str(
            Path(__file__).resolve().parents[1] / "images" / "approach_pet.png"
        )
        self.declare_parameter("image_path", default_image)
        self.declare_parameter("fps", 5.0)
        self.declare_parameter("depth_width", 424)
        self.declare_parameter("depth_height", 240)
        self.declare_parameter("default_distance_m", 0.8)
        self.declare_parameter("min_distance_m", 0.12)

        image_path = Path(str(self.get_parameter("image_path").value))
        if not image_path.exists():
            raise RuntimeError(f"camera replay image not found: {image_path}")
        image = PilImage.open(image_path).convert("RGB")
        self._color_width, self._color_height = image.size
        self._color = np.asarray(image, dtype=np.uint8)
        self._depth_width = int(self.get_parameter("depth_width").value)
        self._depth_height = int(self.get_parameter("depth_height").value)
        self._default_distance = float(
            self.get_parameter("default_distance_m").value
        )
        self._min_distance = float(self.get_parameter("min_distance_m").value)
        self._fps = max(0.5, float(self.get_parameter("fps").value))

        self._robot_x = 0.0
        self._robot_y = 0.0
        self._item_id = ""
        self._distance = self._default_distance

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
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )
        self.create_timer(1.0 / self._fps, self._publish)
        self.get_logger().info(
            f"camera_replay ready ({image_path.name}, "
            f"{self._color_width}x{self._color_height} -> "
            f"{self._depth_width}x{self._depth_height})"
        )

    def _on_odom(self, message: Odometry) -> None:
        self._robot_x = message.pose.pose.position.x
        self._robot_y = message.pose.pose.position.y

    def _on_goal(self, message: ApproachGoal) -> None:
        self._item_id = message.item_id
        self.get_logger().info(
            f"camera_replay target={self._item_id} phase={message.phase}"
        )

    def _publish(self) -> None:
        if self._item_id:
            item = get_item(self._item_id)
            x, y = item.pickup_xy
            self._distance = max(
                self._min_distance,
                float(np.hypot(x - self._robot_x, y - self._robot_y)),
            )
        else:
            self._distance = self._default_distance

        stamp = self.get_clock().now().to_msg()
        color = Image()
        color.header.stamp = stamp
        color.header.frame_id = "camera_color_optical_frame"
        color.height = self._color_height
        color.width = self._color_width
        color.encoding = "rgb8"
        color.is_bigendian = 0
        color.step = self._color_width * 3
        color.data = self._color.tobytes()
        self._color_pub.publish(color)
        self._color_info_pub.publish(
            self._camera_info(
                stamp,
                "camera_color_optical_frame",
                self._color_width,
                self._color_height,
            )
        )

        depth_mm = int(round(self._distance * 1000.0))
        depth = np.full(
            (self._depth_height, self._depth_width), depth_mm, dtype=np.uint16
        )
        depth_msg = Image()
        depth_msg.header.stamp = stamp
        depth_msg.header.frame_id = "camera_depth_optical_frame"
        depth_msg.height = self._depth_height
        depth_msg.width = self._depth_width
        depth_msg.encoding = "16UC1"
        depth_msg.is_bigendian = 0
        depth_msg.step = self._depth_width * 2
        depth_msg.data = depth.tobytes()
        self._depth_pub.publish(depth_msg)
        self._depth_info_pub.publish(
            self._camera_info(
                stamp,
                "camera_depth_optical_frame",
                self._depth_width,
                self._depth_height,
            )
        )

    @staticmethod
    def _camera_info(
        stamp, frame_id: str, width: int, height: int
    ) -> CameraInfo:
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
    node = CameraReplay()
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
