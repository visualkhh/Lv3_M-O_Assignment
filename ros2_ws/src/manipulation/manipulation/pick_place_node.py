"""접근·집기·놓기 노드 골격.

현재는 팔 제어기가 연결되지 않았으므로 **manipulation_done=false만 발행**한다.
실수로 팔이 움직이지 않도록 하는 안전 기본값이다.

구독:
    /project3/target_pose     geometry_msgs/PoseStamped
    /project3/vla_command     project3_interfaces/VlaCommand (검사 통과 명령만)

발행:
    /project3/manipulation_done   std_msgs/Bool
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from geometry_msgs.msg import PoseStamped
from project3_interfaces.msg import VlaCommand


class PickPlaceNode(Node):
    def __init__(self) -> None:
        super().__init__("pick_place")

        self.declare_parameter("arm_model", "TODO")
        self.declare_parameter("failure_reason", "manipulation_not_configured")

        self._failure_reason = str(self.get_parameter("failure_reason").value)
        self._last_target: PoseStamped | None = None

        self.create_subscription(
            PoseStamped, "/project3/target_pose", self._on_target, 10
        )
        self.create_subscription(
            VlaCommand, "/project3/vla_command", self._on_vla_command, 10
        )
        self._done_pub = self.create_publisher(
            Bool, "/project3/manipulation_done", 10
        )

        self.get_logger().warning(
            "pick_place is a SAFE STUB: no arm command will be sent "
            f"(arm={self.get_parameter('arm_model').value})"
        )

    def _on_target(self, message: PoseStamped) -> None:
        self._last_target = message
        self.get_logger().warning(
            "target received but arm control is not configured; publishing failure"
        )
        done = Bool()
        done.data = False
        self._done_pub.publish(done)

    def _on_vla_command(self, message: VlaCommand) -> None:
        if not message.accepted:
            self.get_logger().warning(
                f"VLA command rejected upstream; not executing ({message.reject_reason})"
            )
            return
        # TODO: message.command_values를 하드웨어 명령으로 변환해 실행하고,
        # 실행 결과를 새 관측으로 확인한 뒤 manipulation_done을 발행한다.
        self.get_logger().warning(
            "VLA command accepted but hardware execution is not implemented yet"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = PickPlaceNode()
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
