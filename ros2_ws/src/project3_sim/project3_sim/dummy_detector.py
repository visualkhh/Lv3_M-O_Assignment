"""손목 카메라 대상 트래킹 테스트 더블.

실제 이미지 추론 대신, URDF 관절 길이와 /joint_states로 손목 카메라 자세를
계산하고 물품 위치를 광학 프레임에 투영한다. dummy_camera의 운동학 렌더러와
같은 FK를 쓰므로, 화면에 보이는 위치와 검출 중심이 일치한다.

발행:
    /project3/target_detection   project3_interfaces/TargetDetection

구독:
    /project3/approach_goal      project3_interfaces/ApproachGoal
    /odom                        nav_msgs/Odometry
    /joint_states                sensor_msgs/JointState

실제 로봇에서는 이 노드를 VLM/검출기 + 카메라 투영으로 교체한다.
"""

from __future__ import annotations

import math

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from project3_interfaces.msg import ApproachGoal, TargetDetection

from .kinematic_view import (
    BIN_HEIGHT_M,
    BIN_SIZE_M,
    ITEM_GEOMETRY,
    camera_transform,
)
from .world import get_bin, get_item


class DummyDetector(Node):
    def __init__(self) -> None:
        super().__init__("dummy_detector")

        self.declare_parameter("fov_deg", 60.0)
        self.declare_parameter("color_width", 640)
        self.declare_parameter("color_height", 360)
        self.declare_parameter("publish_rate_hz", 10.0)

        self._fov = math.radians(float(self.get_parameter("fov_deg").value))
        self._width = int(self.get_parameter("color_width").value)
        self._height = int(self.get_parameter("color_height").value)
        # 수평 FOV 기준 수직 반각
        self._vfov = math.atan(
            math.tan(self._fov / 2.0) * self._height / self._width
        )
        rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._joints: dict[str, float] = {}
        self._phase = ""
        self._item_id = ""
        self._round_id = ""

        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 10
        )
        self._publisher = self.create_publisher(
            TargetDetection, "/project3/target_detection", 10
        )
        self.create_timer(1.0 / rate, self._publish)

        self.get_logger().info(
            "dummy_detector ready (URDF FK wrist-camera proxy)"
        )

    def _on_odom(self, message: Odometry) -> None:
        self._x = float(message.pose.pose.position.x)
        self._y = float(message.pose.pose.position.y)
        q = message.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _on_joints(self, message: JointState) -> None:
        self._joints = {
            name: float(position)
            for name, position in zip(message.name, message.position)
        }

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

        if self._phase == "pick" and self._item_id:
            item = get_item(self._item_id)
            height = ITEM_GEOMETRY.get(item.item_id, (0.0, 0.18, 0))[1]
            self._fill_detection(
                message,
                item_id=item.item_id,
                kind="item",
                xy=item.pickup_xy,
                height=height,
                object_width=0.12,
            )
        elif self._phase == "place" and self._item_id:
            item = get_item(self._item_id)
            bin_info = get_bin(item.bin_id)
            self._fill_detection(
                message,
                item_id=bin_info.bin_id,
                kind="bin",
                xy=bin_info.pose_xy,
                height=BIN_HEIGHT_M,
                object_width=BIN_SIZE_M,
            )

        self._publisher.publish(message)

    def _fill_detection(
        self,
        message: TargetDetection,
        item_id: str,
        kind: str,
        xy: tuple[float, float],
        height: float,
        object_width: float,
    ) -> None:
        message.item_id = item_id
        message.target_kind = kind
        message.grasp_z_m = height
        transform = camera_transform(
            self._x, self._y, self._yaw, self._joints
        )
        rotation = transform[:3, :3]
        position = transform[:3, 3]
        target = np.array([xy[0], xy[1], height / 2.0])
        camera_point = rotation.T @ (target - position)
        distance = float(np.linalg.norm(target - position))
        if camera_point[2] <= 0.05 or distance <= 0.15:
            return
        horizontal = math.atan2(camera_point[0], camera_point[2])
        vertical = math.atan2(camera_point[1], camera_point[2])

        if (
            abs(horizontal) > self._fov / 2.0
            or abs(vertical) > self._vfov * 1.1
        ):
            return
        message.visible = True
        message.center_x_norm = max(
            -1.0, min(1.0, horizontal / (self._fov / 2.0))
        )
        message.center_y_norm = max(-1.0, min(1.0, vertical / self._vfov))
        message.bbox_width_norm = max(
            0.05, min(0.9, object_width / max(distance, 0.1))
        )
        message.distance_m = distance
        message.confidence = 0.9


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
