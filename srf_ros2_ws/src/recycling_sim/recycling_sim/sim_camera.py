"""시뮬레이션 손목 카메라.

실제 프로젝트 구성:
    - 그리퍼 위쪽에 장착한 RealSense 1대만 사용
    - Color: 640×360
    - Depth: 424×240
    - Depth 단위: m (32FC1)

물리 엔진은 아니다. /odom과 /joint_states로 손목 카메라 자세를 계산하고,
맵의 벽·물품·수거함을 원근 투영하는 **운동학 렌더러**다. 로봇이 움직이면
시야도 같이 움직인다. 충돌·질량·마찰은 계산하지 않는다.

발행:
    /camera/color/image_raw          sensor_msgs/Image
    /camera/color/camera_info        sensor_msgs/CameraInfo
    /camera/depth/image_rect_raw     sensor_msgs/Image (32FC1)
    /camera/depth/camera_info        sensor_msgs/CameraInfo
"""

from __future__ import annotations

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image, JointState
from std_msgs.msg import String

from .kinematic_view import project_item_box, render_scene
from .world import ITEMS, START_POSE


COLOR_WIDTH = 640
COLOR_HEIGHT = 360
DEPTH_WIDTH = 424
DEPTH_HEIGHT = 240


class DummyCamera(Node):
    def __init__(self) -> None:
        super().__init__("sim_camera")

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
        self._x, self._y, self._yaw = START_POSE
        self._joints: dict[str, float] = {}
        self._placed: set[str] = set()
        self._last_placed = 0
        self._kind = ""
        self._holding = ""
        self._sim_held = ""

        self._color_pub = self.create_publisher(
            Image, "/camera/color/image_raw", 10
        )
        self._color_info_pub = self.create_publisher(
            CameraInfo, "/camera/color/camera_info", 10
        )
        self._depth_pub = self.create_publisher(
            Image, "/camera/depth/image_rect_raw", 10
        )
        self._pi_pub = self.create_publisher(
            Image, "/pi_camera/image_raw", 10
        )
        self._pi_info_pub = self.create_publisher(
            CameraInfo, "/pi_camera/camera_info", 10
        )
        self._depth_info_pub = self.create_publisher(
            CameraInfo, "/camera/depth/camera_info", 10
        )

        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(String, "sim/held", self._on_sim_held, 10)
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 10
        )
        self.create_subscription(
            String, "/recycle/status", self._on_status, 10
        )
        self.create_timer(1.0 / self._fps, self._publish)
        self.get_logger().info(
            "sim_camera ready "
            f"(color={self._color_width}x{self._color_height}, "
            f"depth={self._depth_width}x{self._depth_height}, "
            "kinematic wrist render; no physics)"
        )

    def _on_odom(self, message: Odometry) -> None:
        self._x = float(message.pose.pose.position.x)
        self._y = float(message.pose.pose.position.y)
        q = message.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _on_status(self, message: String) -> None:
        import json
        try:
            status = json.loads(message.data)
        except json.JSONDecodeError:
            return
        self._kind = str(status.get("kind", "") or "")
        self._holding = str(status.get("holding", "") or "")
        placed = int(status.get("placed", 0) or 0)
        if placed > self._last_placed and self._kind:
            self._placed.add(self._kind)
        self._last_placed = placed

    def _on_sim_held(self, message: String) -> None:
        self._sim_held = message.data

    def _available_items(self):
        held = self._holding.split("/", 1)[0] if self._holding else ""
        return [
            item
            for kind, item in ITEMS.items()
            if kind not in self._placed
            and kind != held
            and kind != self._sim_held
        ]

    def _on_joints(self, message: JointState) -> None:
        self._joints = {
            name: float(position)
            for name, position in zip(message.name, message.position)
        }

    def _publish(self) -> None:
        stamp = self.get_clock().now().to_msg()
        self._publish_color(stamp)
        self._publish_depth(stamp)
        self._publish_pi(stamp)

    def _publish_color(self, stamp) -> None:
        image = render_scene(
            self._x,
            self._y,
            self._yaw,
            self._joints,
            self._color_width,
            self._color_height,
        )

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
        # The mission reads 16UC1 (as the RealSense driver publishes). Put each
        # visible item's own range in its projected bbox; the rest is far floor.
        depth = np.full(
            (self._depth_height, self._depth_width), 4000, dtype=np.uint16
        )
        cw, ch = float(self._color_width), float(self._color_height)
        dw, dh = float(self._depth_width), float(self._depth_height)
        c_fx = (cw / 2.0) / math.tan(math.radians(69.0) / 2.0)
        d_fx = (dw / 2.0) / math.tan(math.radians(87.0) / 2.0)
        d_fy = (dh / 2.0) / math.tan(math.radians(58.0) / 2.0)
        items = []
        for item in self._available_items():
            projected = project_item_box(
                self._x,
                self._y,
                self._yaw,
                self._joints,
                item,
                self._color_width,
                self._color_height,
                69.0,
            )
            if projected is not None:
                items.append((projected[1], projected[0]))
        for distance, (x0, y0, x1, y1) in sorted(items, reverse=True):
            u0 = int(round(dw / 2.0 + d_fx * (x0 - cw / 2.0) / c_fx))
            u1 = int(round(dw / 2.0 + d_fx * (x1 - cw / 2.0) / c_fx))
            v0 = int(round(dh / 2.0 + d_fy * (y0 - ch / 2.0) / c_fx))
            v1 = int(round(dh / 2.0 + d_fy * (y1 - ch / 2.0) / c_fx))
            u0, u1 = max(0, min(self._depth_width, u0)), max(0, min(self._depth_width, u1))
            v0, v1 = max(0, min(self._depth_height, v0)), max(0, min(self._depth_height, v1))
            if u1 <= u0 or v1 <= v0:
                continue
            depth[v0:v1, u0:u1] = int(max(0.15, distance) * 1000.0)

        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = self._depth_frame
        message.height = self._depth_height
        message.width = self._depth_width
        message.encoding = "16UC1"
        message.is_bigendian = 0
        message.step = self._depth_width * 2
        message.data = depth.tobytes()
        self._depth_pub.publish(message)
        self._depth_info_pub.publish(
            self._camera_info(stamp, self._depth_frame, self._depth_width, self._depth_height)
        )

    def _publish_pi(self, stamp) -> None:
        from .kinematic_view import render_scene
        image = render_scene(
            self._x,
            self._y,
            self._yaw,
            self._joints,
            640,
            480,
            62.2,
            camera="pi",
        )
        message = Image()
        message.header.stamp = stamp
        message.header.frame_id = "pi_camera_optical_frame"
        message.height = 480
        message.width = 640
        message.encoding = "rgb8"
        message.is_bigendian = 0
        message.step = 640 * 3
        message.data = image.tobytes()
        self._pi_pub.publish(message)
        self._pi_info_pub.publish(
            self._camera_info(
                stamp, "pi_camera_optical_frame", 640, 480
            )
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
