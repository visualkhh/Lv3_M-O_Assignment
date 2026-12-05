"""mission_manager ROS 2 노드.

구독:
    /project3/selection          project3_interfaces/Selection
    /project3/location_failed    std_msgs/String
    /project3/nav_arrived        std_msgs/Bool
    /project3/manipulation_done  std_msgs/Bool
    /project3/verification_ok    std_msgs/Bool

발행:
    /project3/mission_status     project3_interfaces/MissionStatus

서비스:
    ~/start  std_srvs/Trigger   새 회차 시작
    ~/abort  std_srvs/Trigger   안전 중단
"""

from __future__ import annotations

from datetime import datetime

import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from project3_interfaces.msg import MissionStatus, Selection

from .state_machine import (
    InvalidTransition,
    MissionEvent,
    MissionState,
    MissionStateMachine,
)


class MissionManagerNode(Node):
    def __init__(self) -> None:
        super().__init__("mission_manager")

        self.declare_parameter("round_id_prefix", "R")
        self.declare_parameter("status_period_s", 1.0)

        self._round_id_prefix = str(
            self.get_parameter("round_id_prefix").value
        )
        self._round_sequence = 0
        self._round_id = ""
        self._last_detail = "waiting for start"

        self._state_machine = MissionStateMachine()

        self._status_pub = self.create_publisher(
            MissionStatus, "/project3/mission_status", 10
        )
        self.create_subscription(
            Selection, "/project3/selection", self._on_selection, 10
        )
        self.create_subscription(
            String, "/project3/location_failed", self._on_location_failed, 10
        )
        self.create_subscription(
            Bool, "/project3/nav_arrived", self._on_nav_arrived, 10
        )
        self.create_subscription(
            Bool, "/project3/manipulation_done", self._on_manipulation_done, 10
        )
        self.create_subscription(
            Bool, "/project3/verification_ok", self._on_verification_ok, 10
        )

        self.create_service(Trigger, "~/start", self._on_start_service)
        self.create_service(Trigger, "~/abort", self._on_abort_service)

        period = float(self.get_parameter("status_period_s").value)
        self.create_timer(max(period, 0.1), self._publish_status)

        self.get_logger().info("mission_manager ready (state=IDLE)")

    # ------------------------------------------------------------------ helpers

    def _new_round_id(self) -> str:
        self._round_sequence += 1
        stamp = datetime.now().strftime("%Y%m%d")
        return f"{self._round_id_prefix}{stamp}-{self._round_sequence:02d}"

    def _apply(self, event: MissionEvent, reason: str = "") -> None:
        previous = self._state_machine.state
        try:
            current = self._state_machine.handle(event, reason)
        except InvalidTransition as error:
            self.get_logger().warn(f"ignored event {event.value}: {error}")
            return

        self._last_detail = reason or event.value
        self.get_logger().info(
            f"[{self._round_id}] {previous.value} --{event.value}--> {current.value}"
            + (f" ({reason})" if reason else "")
        )
        self._publish_status()

    def _publish_status(self) -> None:
        message = MissionStatus()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.round_id = self._round_id
        message.state = self._state_machine.state.value
        message.detail = self._last_detail
        message.manual_intervention = self._state_machine.manual_intervention
        message.manual_intervention_reason = (
            self._state_machine.manual_intervention_reason
        )
        self._status_pub.publish(message)

    # ----------------------------------------------------------------- callbacks

    def _on_start_service(self, request, response):
        del request
        self._state_machine.reset()
        self._round_id = self._new_round_id()
        self._last_detail = ""
        self._apply(MissionEvent.START)
        response.success = True
        response.message = f"started {self._round_id} ({self._state_machine.state.value})"
        return response

    def _on_abort_service(self, request, response):
        del request
        if self._state_machine.is_terminal:
            response.success = False
            response.message = f"already {self._state_machine.state.value}"
            return response
        self._apply(MissionEvent.ABORT, "operator_abort")
        response.success = True
        response.message = f"aborted {self._round_id}"
        return response

    def _on_selection(self, message: Selection) -> None:
        if not self._round_id:
            self.get_logger().warn("selection ignored: no active round")
            return
        if message.round_id and message.round_id != self._round_id:
            self.get_logger().warn(
                f"selection ignored: round_id {message.round_id} != {self._round_id}"
            )
            return

        if message.decision == "SELECTED":
            self._apply(MissionEvent.SELECTED, message.reason)
        else:
            self._apply(
                MissionEvent.DEFERRED,
                message.reason or "vlm_deferred",
            )

    def _on_location_failed(self, message: String) -> None:
        self._apply(
            MissionEvent.LOCATION_FAILED,
            message.data or "location_failed",
        )

    def _on_nav_arrived(self, message: Bool) -> None:
        if message.data:
            self._apply(MissionEvent.NAV_ARRIVED)
        else:
            self._apply(MissionEvent.NAV_FAILED, "navigation_failed")

    def _on_manipulation_done(self, message: Bool) -> None:
        if message.data:
            self._apply(MissionEvent.MANIPULATED)
        else:
            self._apply(MissionEvent.MANIPULATION_FAILED, "manipulation_failed")

    def _on_verification_ok(self, message: Bool) -> None:
        if message.data:
            self._apply(MissionEvent.VERIFIED)
        else:
            self._apply(MissionEvent.VERIFY_FAILED, "verification_failed")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = MissionManagerNode()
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
