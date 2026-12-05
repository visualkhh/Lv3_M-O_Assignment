"""VLM 대상 선택 노드 골격.

현재는 모델이 연결되지 않았으므로 **항상 DEFERRED**를 낸다. 이는 안전 기본값이다.
모델을 붙일 때 `_select_target`만 교체한다.

구독:
    /project3/instruction   std_msgs/String
    /project3/image         sensor_msgs/Image

발행:
    /project3/selection     project3_interfaces/Selection
"""

from __future__ import annotations

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String

from project3_interfaces.msg import Selection


class VlmSelectorNode(Node):
    def __init__(self) -> None:
        super().__init__("vlm_selector")

        self.declare_parameter("model_name", "TODO")
        self.declare_parameter("defer_reason", "vlm_model_not_configured")

        self._model_name = str(self.get_parameter("model_name").value)
        self._defer_reason = str(self.get_parameter("defer_reason").value)
        self._last_image: Image | None = None

        self._publisher = self.create_publisher(
            Selection, "/project3/selection", 10
        )
        self.create_subscription(String, "/project3/instruction", self._on_instruction, 10)
        self.create_subscription(Image, "/project3/image", self._on_image, 10)

        self.get_logger().warning(
            "vlm_selector is a SAFE STUB: every instruction will be DEFERRED "
            f"(model={self._model_name})"
        )

    def _on_image(self, message: Image) -> None:
        self._last_image = message

    def _on_instruction(self, message: String) -> None:
        selection = self._select_target(message.data)
        self._publisher.publish(selection)

    def _select_target(self, instruction: str) -> Selection:
        # TODO: VLM 호출 → 후보 목록 → 정상/모호/부재 판정.
        # 계약: 모호·부재면 decision=DEFERRED, reason에 사유를 남긴다.
        selection = Selection()
        selection.header.stamp = self.get_clock().now().to_msg()
        selection.header.frame_id = (
            self._last_image.header.frame_id if self._last_image else ""
        )
        selection.instruction = instruction
        selection.decision = "DEFERRED"
        selection.reason = self._defer_reason
        selection.confidence = 0.0
        selection.target_label = ""
        selection.candidate_labels = []
        self.get_logger().warning(
            f"instruction received but VLM is not configured; DEFERRED ({instruction!r})"
        )
        return selection


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VlmSelectorNode()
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
