"""검수 테스트 더블.

PICK 후 INSPECT 상태에서 잠시 기다린 뒤 `/project3/inspection_done`을 발행한다.
실제 로봇에서는 집은 물품을 손목 카메라로 다시 관측해 라벨·자세·파지 상태를
확인하는 노드로 교체한다.
"""

from __future__ import annotations

import time

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool

from project3_interfaces.msg import MissionStatus


class SimInspection(Node):
    def __init__(self) -> None:
        super().__init__("sim_inspection")

        self.declare_parameter("inspection_result", True)
        self.declare_parameter("delay_s", 0.5)
        self._result = bool(self.get_parameter("inspection_result").value)
        self._delay = max(0.0, float(self.get_parameter("delay_s").value))

        self._pending_until: float | None = None
        self._last_state = ""

        self.create_subscription(
            MissionStatus, "/project3/mission_status", self._on_status, 10
        )
        self._publisher = self.create_publisher(
            Bool, "/project3/inspection_done", 10
        )
        self.create_timer(0.1, self._tick)
        self.get_logger().info(
            f"sim_inspection ready (result={self._result}, delay={self._delay}s)"
        )

    def _on_status(self, message: MissionStatus) -> None:
        if message.state == self._last_state:
            return
        self._last_state = message.state
        if message.state == "INSPECT":
            self._pending_until = time.monotonic() + self._delay
            self.get_logger().info(
                f"inspection scheduled (round={message.round_id})"
            )

    def _tick(self) -> None:
        if self._pending_until is None:
            return
        if time.monotonic() < self._pending_until:
            return
        self._pending_until = None
        message = Bool()
        message.data = self._result
        self._publisher.publish(message)
        self.get_logger().info(f"inspection_done <- {self._result}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimInspection()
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
