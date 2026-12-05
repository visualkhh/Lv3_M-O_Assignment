"""RGB-D 3D 위치 추정 노드 골격.

현재는 3D 검출기가 연결되지 않았으므로 **location_failed만 발행**한다.
다운스트림 주행/조작이 실수로 시작되지 않도록 하는 안전 기본값이다.

구독:
    /project3/selection   project3_interfaces/Selection

발행:
    /project3/target_pose       geometry_msgs/PoseStamped (구현 후)
    /project3/location_failed   std_msgs/String
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from project3_interfaces.msg import Selection


class ObjectLocalizerNode(Node):
    def __init__(self) -> None:
        super().__init__("object_localizer")

        self.declare_parameter("target_frame", "base_link")
        self.declare_parameter("failure_reason", "3d_localizer_not_configured")

        self._target_frame = str(self.get_parameter("target_frame").value)
        self._failure_reason = str(self.get_parameter("failure_reason").value)

        self.create_subscription(
            Selection, "/project3/selection", self._on_selection, 10
        )
        self._failure_pub = self.create_publisher(
            String, "/project3/location_failed", 10
        )

        self.get_logger().warning(
            "object_localizer is a SAFE STUB: every SELECTED target will fail "
            f"with {self._failure_reason!r}"
        )

    def _on_selection(self, message: Selection) -> None:
        if message.decision != "SELECTED":
            self.get_logger().info(
                f"skip localization: decision={message.decision} reason={message.reason}"
            )
            return

        # TODO: RGB-D 역투영 → camera 기준 3D → 촬영 시각 TF → target_frame
        failure = String()
        failure.data = self._failure_reason
        self._failure_pub.publish(failure)
        self.get_logger().warning(
            f"selected target {message.target_label!r} but 3D localization is not configured"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ObjectLocalizerNode()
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
