"""손목 카메라 대상 트래킹 테스트 더블.

실제 이미지 추론 대신, 예시 맵의 물품 위치와 로봇 오도메트리를 이용해
손목 카메라 화면에 대상이 어디쯤 보이는지 기하학적으로 계산한다.

발행:
    /project3/target_detection   project3_interfaces/TargetDetection

구독:
    /project3/approach_goal      project3_interfaces/ApproachGoal
    /odom                        nav_msgs/Odometry

실제 로봇에서는 이 노드를 VLM/검출기 + 카메라 투영으로 교체한다.
"""

from __future__ import annotations

import math

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node

from project3_interfaces.msg import ApproachGoal, TargetDetection

from .world import get_item


class DummyDetector(Node):
    def __init__(self) -> None:
        super().__init__("dummy_detector")

        self.declare_parameter("camera_forward_m", 0.18)
        self.declare_parameter("camera_height_m", 0.25)
        self.declare_parameter("fov_deg", 60.0)
        self.declare_parameter("object_height_m", 0.18)
        self.declare_parameter("publish_rate_hz", 10.0)

        self._camera_forward = float(
            self.get_parameter("camera_forward_m").value
        )
        self._camera_height = float(
            self.get_parameter("camera_height_m").value
        )
        self._fov = math.radians(float(self.get_parameter("fov_deg").value))
        self._object_height = float(
            self.get_parameter("object_height_m").value
        )
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._phase = ""
        self._item_id = ""
        self._round_id = ""

        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self._publisher = self.create_publisher(
            TargetDetection, "/project3/target_detection", 10
        )
        self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info(
            "dummy_detector ready (geometric wrist-camera proxy)"
        )

    def _on_odom(self, message: Odometry) -> None:
        self._x = message.pose.pose.position.x
        self._y = message.pose.pose.position.y
        q = message.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _on_goal(self, message: ApproachGoal) -> None:
        self._phase = message.phase
        self._item_id = message.item_id
        self._round_id = message.round_id
        self.get_logger().info(
            f"approach goal: phase={self._phase} item={self._item_id}"
        )

    def _publish(self) -> None:
        message = TargetDetection()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "camera_color_optical_frame"
        message.round_id = self._round_id
        message.item_id = self._item_id
        message.visible = False
        message.confidence = 0.0
        message.grasp_part = "top_neck"
        message.grasp_z_m = self._object_height

        if self._phase == "pick" and self._item_id:
            item = get_item(self._item_id)
            item_x, item_y = item.pickup_xy
            cam_x = self._x + self._camera_forward * math.cos(self._yaw)
            cam_y = self._y + self._camera_forward * math.sin(self._yaw)
            dx = item_x - cam_x
            dy = item_y - cam_y
            dz = self._object_height * 0.5 - self._camera_height
            distance = math.sqrt(dx * dx + dy * dy + dz * dz)
            bearing = math.atan2(dy, dx) - self._yaw
            while bearing > math.pi:
                bearing -= 2.0 * math.pi
            while bearing < -math.pi:
                bearing += 2.0 * math.pi

            if abs(bearing) <= self._fov / 2.0 and distance > 0.15:
                message.visible = True
                # 영상 좌표: 대상이 로봇 왼쪽이면 화면 왼쪽(음수)
                message.center_x_norm = max(
                    -1.0, min(1.0, -bearing / (self._fov / 2.0))
                )
                message.bbox_width_norm = max(
                    0.05, min(0.9, 0.12 / max(distance, 0.1))
                )
                message.distance_m = float(distance)
                message.confidence = 0.9

        self._publisher.publish(message)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DummyDetector()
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
