"""VLA 원출력 → 검사 → VlaCommand 발행 노드.

두 가지 입력 계약을 지원한다.
    1. waffle-twist-joint-position-v1 (실제 로봇 7축)
    2. cartesian-position-v1 (3D 위치, 보조)

구독:
    /project3/vla_raw   std_msgs/String (JSON)

발행:
    /project3/vla_command   project3_interfaces/VlaCommand

실제 로봇 전송은 이 노드가 하지 않는다. `sent`는 소비자(manipulation)가
전송한 뒤 갱신하거나, 이 노드에 전송 계층을 붙일 때 설정한다.
"""

from __future__ import annotations

import json

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from project3_interfaces.msg import VlaCommand

from .validator import (
    CARTESIAN_SCHEMA,
    WAFFLE_SCHEMA,
    VlaLimits,
    WaffleActionLimits,
    validate,
    validate_waffle_action,
)


class VlaCommandFilterNode(Node):
    def __init__(self) -> None:
        super().__init__("vla_command_filter")

        self.declare_parameter("frame_id", "base_link")
        self.declare_parameter("unit", "m")
        self.declare_parameter("x_min", -0.10)
        self.declare_parameter("x_max", 0.80)
        self.declare_parameter("y_min", -0.50)
        self.declare_parameter("y_max", 0.50)
        self.declare_parameter("z_min", 0.00)
        self.declare_parameter("z_max", 1.20)
        self.declare_parameter("max_step_m", 0.15)
        self.declare_parameter("allow_mm_conversion", True)
        self.declare_parameter("require_base_stop", False)

        self._limits = VlaLimits(
            frame_id=str(self.get_parameter("frame_id").value),
            unit=str(self.get_parameter("unit").value),
            x_min=float(self.get_parameter("x_min").value),
            x_max=float(self.get_parameter("x_max").value),
            y_min=float(self.get_parameter("y_min").value),
            y_max=float(self.get_parameter("y_max").value),
            z_min=float(self.get_parameter("z_min").value),
            z_max=float(self.get_parameter("z_max").value),
            max_step_m=float(self.get_parameter("max_step_m").value),
            allowed_units=("m", "mm"),
            allow_mm_conversion=bool(
                self.get_parameter("allow_mm_conversion").value
            ),
        )
        self._waffle_limits = WaffleActionLimits(
            require_base_stop=bool(
                self.get_parameter("require_base_stop").value
            )
        )

        self._publisher = self.create_publisher(
            VlaCommand, "/project3/vla_command", 10
        )
        self.create_subscription(String, "/project3/vla_raw", self._on_raw, 10)

        self.get_logger().info(
            "vla_command_filter ready "
            f"(schemas={WAFFLE_SCHEMA}, {CARTESIAN_SCHEMA}; "
            f"frame={self._limits.frame_id})"
        )

    def _on_raw(self, message: String) -> None:
        raw_text = message.data
        try:
            raw = json.loads(raw_text)
        except json.JSONDecodeError as error:
            self._publish_rejected(
                raw_text, "", "", f"invalid_json:{error.msg}", "unknown"
            )
            return

        if not isinstance(raw, dict):
            self._publish_rejected(
                raw_text, "", "", "invalid_json:not_object", "unknown"
            )
            return

        schema = str(raw.get("schema", "") or "")
        if schema == WAFFLE_SCHEMA:
            self._publish_waffle(raw_text, raw)
        elif schema in ("", CARTESIAN_SCHEMA):
            self._publish_cartesian(raw_text, raw)
        else:
            self._publish_rejected(
                raw_text,
                str(raw.get("round_id", "") or ""),
                str(raw.get("model_name", "") or ""),
                f"schema_mismatch:{schema}",
                schema,
            )

    def _publish_waffle(self, raw_text: str, raw: dict) -> None:
        result = validate_waffle_action(raw, self._waffle_limits)

        command = VlaCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.round_id = str(raw.get("round_id", "") or "")
        command.model_name = str(raw.get("model_name", "") or "")
        command.phase = "raw"
        command.schema = result.schema
        command.axis_names = list(result.axis_names)
        command.axis_units = list(result.axis_units)
        command.raw_output_json = raw_text
        command.frame_id = "base_link"
        command.unit = "mixed"
        if result.raw_values is not None:
            command.raw_values = list(result.raw_values)
        if result.command_values is not None:
            command.command_values = list(result.command_values)
        command.accepted = result.accepted
        command.reject_reason = "" if result.accepted else result.reason
        command.sent = False
        self._publisher.publish(command)
        self._log_result(command)

    def _publish_cartesian(self, raw_text: str, raw: dict) -> None:
        # TODO: 현재 로봇 위치를 TF/토픽에서 받아 max_step 검사를 활성화한다.
        result = validate(raw, self._limits, current_position=None)

        command = VlaCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = result.frame_id or self._limits.frame_id
        command.round_id = str(raw.get("round_id", "") or "")
        command.model_name = str(raw.get("model_name", "") or "")
        command.phase = "raw"
        command.schema = CARTESIAN_SCHEMA
        command.axis_names = ["x", "y", "z"]
        command.axis_units = ["m", "m", "m"]
        command.raw_output_json = raw_text
        command.frame_id = str(raw.get("frame_id", "") or "")
        command.unit = str(raw.get("unit", "") or "")
        if result.raw_values is not None:
            command.raw_values = list(result.raw_values)
        if result.command_values is not None:
            command.command_values = list(result.command_values)
        command.accepted = result.accepted
        command.reject_reason = "" if result.accepted else result.reason
        command.sent = False
        self._publisher.publish(command)
        self._log_result(command)

    def _publish_rejected(
        self,
        raw_text: str,
        round_id: str,
        model_name: str,
        reason: str,
        schema: str,
    ) -> None:
        command = VlaCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = self._limits.frame_id
        command.round_id = round_id
        command.model_name = model_name
        command.phase = "raw"
        command.schema = schema
        command.raw_output_json = raw_text
        command.accepted = False
        command.reject_reason = reason
        command.sent = False
        self._publisher.publish(command)
        self.get_logger().warning(f"VLA rejected: {reason}")

    def _log_result(self, command: VlaCommand) -> None:
        if command.accepted:
            self.get_logger().info(
                f"[{command.round_id}] VLA accepted "
                f"({command.schema}): {list(command.command_values)}"
            )
        else:
            self.get_logger().warning(
                f"[{command.round_id}] VLA rejected "
                f"({command.schema}): {command.reject_reason}"
            )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VlaCommandFilterNode()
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
