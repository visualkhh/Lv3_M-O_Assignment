"""r4 검출기용 카메라 리플레이 (품목별 이미지).

실제 손목 카메라 대신, r4 test에서 고른 품목별 프레임을 color로 내보내고
깊이는 시뮬레이터의 로봇-대상 거리로 합성한다.

- `image_dir/approach_<item>.png` 가 있으면 그 품목 이미지를 쓴다.
- `image_path`가 있으면 모든 품목에 그 이미지를 쓴다(단일 테스트용).

발행:
    /camera/color/image_raw, /camera/color/camera_info
    /camera/depth/image_rect_raw, /camera/depth/camera_info
구독:
    /odom, /project3/approach_goal
"""

from __future__ import annotations

import math
from pathlib import Path

import numpy as np
import rclpy
from PIL import Image as PilImage
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from nav_msgs.msg import Odometry
from project3_interfaces.msg import ApproachGoal

from .world import ITEMS, get_item


class CameraReplay(Node):
    def __init__(self) -> None:
        super().__init__("camera_replay")

        default_dir = str(Path(__file__).resolve().parents[1] / "images")
        self.declare_parameter("image_path", "")
        self.declare_parameter("image_dir", default_dir)
        self.declare_parameter("fps", 5.0)
        self.declare_parameter("depth_width", 424)
        self.declare_parameter("depth_height", 240)
        self.declare_parameter("default_distance_m", 0.8)
        self.declare_parameter("min_distance_m", 0.12)
        self.declare_parameter("fov_deg", 60.0)

        fixed_path = str(self.get_parameter("image_path").value)
        image_dir = Path(str(self.get_parameter("image_dir").value))
        self._images: dict[str, tuple[np.ndarray, int, int]] = {}
        if fixed_path:
            self._images["*"] = self._load(Path(fixed_path))
        else:
            for item_id in ITEMS:
                path = image_dir / f"approach_{item_id}.png"
                if path.exists():
                    self._images[item_id] = self._load(path)
            if not self._images:
                raise RuntimeError(
                    f"camera replay images not found in {image_dir}"
                )
        self._fallback = next(iter(self._images.values()))

        self._depth_width = int(self.get_parameter("depth_width").value)
        self._depth_height = int(self.get_parameter("depth_height").value)
        self._default_distance = float(
            self.get_parameter("default_distance_m").value
        )
        self._min_distance = float(self.get_parameter("min_distance_m").value)
        self._fov = math.radians(float(self.get_parameter("fov_deg").value))
        self._fps = max(0.5, float(self.get_parameter("fps").value))
        # r4 샘플에서 해당 품목 bbox 중심(0~1000). 이미지 시프트 기준점.
        self._target_centers = {
            "can": 578.5,
            "paper": 501.5,
            "pet": 484.0,
        }

        self._robot_x = 0.0
        self._robot_y = 0.0
        self._robot_yaw = 0.0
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
            "camera_replay ready "
            f"(images={sorted(self._images)}, "
            f"depth={self._depth_width}x{self._depth_height})"
        )

    @staticmethod
    def _load(path: Path) -> tuple[np.ndarray, int, int]:
        image = PilImage.open(path).convert("RGB")
        width, height = image.size
        return np.asarray(image, dtype=np.uint8), width, height

    def _on_odom(self, message: Odometry) -> None:
        self._robot_x = message.pose.pose.position.x
        self._robot_y = message.pose.pose.position.y
        q = message.pose.pose.orientation
        self._robot_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _on_goal(self, message: ApproachGoal) -> None:
        self._item_id = message.item_id
        self.get_logger().info(
            f"camera_replay target={self._item_id or '-'} "
            f"phase={message.phase}"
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

        entry = self._images.get(
            self._item_id, self._images.get("*", self._fallback)
        )
        array, width, height = entry[0], entry[1], entry[2]
        if self._item_id and self._item_id in self._images:
            # 로봇-대상 방위를 화면 좌표로 바꿔 이미지를 수평 시프트한다.
            item = get_item(self._item_id)
            dx = item.pickup_xy[0] - self._robot_x
            dy = item.pickup_xy[1] - self._robot_y
            bearing = math.atan2(dy, dx) - self._robot_yaw
            while bearing > math.pi:
                bearing -= 2.0 * math.pi
            while bearing < -math.pi:
                bearing += 2.0 * math.pi
            desired_norm = -bearing / (self._fov / 2.0)
            desired_norm = max(-1.0, min(1.0, desired_norm))
            target_px = width * (0.5 + 0.5 * desired_norm)
            center_px = (
                self._target_centers.get(self._item_id, 500.0) / 1000.0 * width
            )
            shift = int(round(target_px - center_px))
            shift = max(-width, min(width, shift))
            if shift != 0:
                canvas = PilImage.new("RGB", (width, height), (40, 40, 40))
                if shift >= width:
                    pass
                elif shift >= 0:
                    canvas.paste(PilImage.fromarray(array), (shift, 0))
                else:
                    copy = -shift
                    src = PilImage.fromarray(array)
                    if copy < width:
                        canvas.paste(src.crop((copy, 0, width, height)), (0, 0))
                array = np.asarray(canvas, dtype=np.uint8)
        stamp = self.get_clock().now().to_msg()
        color = Image()
        color.header.stamp = stamp
        color.header.frame_id = "camera_color_optical_frame"
        color.height = height
        color.width = width
        color.encoding = "rgb8"
        color.is_bigendian = 0
        color.step = width * 3
        color.data = array.tobytes()
        self._color_pub.publish(color)
        self._color_info_pub.publish(
            self._camera_info(
                stamp, "camera_color_optical_frame", width, height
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
