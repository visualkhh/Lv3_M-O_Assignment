"""분리수거 공정 mission_manager ROS 2 노드 (Nav2 미사용).

흐름:
    IDLE → SELECT → LOCATE
         → APPROACH_PICK → PICK
         → INSPECT
         → APPROACH_PLACE → PLACE
         → VERIFY → DONE

- 접근은 LiDAR + 손목 카메라 제어 노드가 담당한다.
- mission_manager는 접근 목표(ApproachGoal)만 발행하고,
  접근 완료/실패 신호를 받아 상태를 전이한다.

구독:
    /project3/selection          project3_interfaces/Selection
    /project3/target_pose        geometry_msgs/PoseStamped (3D 검출)
    /project3/location_failed    std_msgs/String
    /project3/approach_ready     std_msgs/Bool
    /project3/manipulation_done  std_msgs/Bool
    /project3/inspection_done    std_msgs/Bool
    /project3/verification_ok    std_msgs/Bool

발행:
    /project3/mission_status     project3_interfaces/MissionStatus
    /project3/approach_goal      project3_interfaces/ApproachGoal

서비스:
    ~/start  std_srvs/Trigger
    ~/abort  std_srvs/Trigger
"""

from __future__ import annotations

from datetime import datetime

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from project3_interfaces.msg import ApproachGoal, MissionStatus, Selection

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
        self._target_pose: PoseStamped | None = None
        self._pickup_pose_map: PoseStamped | None = None
        self._place_pose_map: PoseStamped | None = None
        self._target_item_id = ""

        self._state_machine = MissionStateMachine()

        self._status_pub = self.create_publisher(
            MissionStatus, "/project3/mission_status", 10
        )
        self._approach_goal_pub = self.create_publisher(
            ApproachGoal, "/project3/approach_goal", 10
        )
        self.create_subscription(
            Selection, "/project3/selection", self._on_selection, 10
        )
        self.create_subscription(
            PoseStamped, "/project3/target_pose", self._on_target_pose, 10
        )
        self.create_subscription(
            String, "/project3/location_failed", self._on_location_failed, 10
        )
        self.create_subscription(
            Bool, "/project3/approach_ready", self._on_approach_ready, 10
        )
        self.create_subscription(
            Bool, "/project3/manipulation_done", self._on_manipulation_done, 10
        )
        self.create_subscription(
            Bool, "/project3/inspection_done", self._on_inspection_done, 10
        )
        self.create_subscription(
            Bool, "/project3/verification_ok", self._on_verification_ok, 10
        )

        self.create_service(Trigger, "~/start", self._on_start_service)
        self.create_service(Trigger, "~/abort", self._on_abort_service)

        period = float(self.get_parameter("status_period_s").value)
        self.create_timer(max(period, 0.1), self._publish_status)

        self.get_logger().info("mission_manager ready (state=IDLE, no Nav2)")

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
            self.get_logger().warning(f"ignored event {event.value}: {error}")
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

    def _publish_approach_goal(
        self, phase: str, pose: PoseStamped | None
    ) -> bool:
        if pose is None or not pose.header.frame_id:
            self._apply(MissionEvent.ABORT, f"{phase}_pose_missing")
            return False
        message = ApproachGoal()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.round_id = self._round_id
        message.phase = phase
        message.item_id = self._target_item_id
        message.target_pose = pose
        message.target_pose.header.stamp = message.header.stamp
        self._approach_goal_pub.publish(message)
        self.get_logger().info(
            f"[{self._round_id}] approach_goal({phase}) "
            f"item={self._target_item_id} -> "
            f"({pose.pose.position.x:.3f}, {pose.pose.position.y:.3f})"
        )
        return True

    # ----------------------------------------------------------------- callbacks

    def _on_start_service(self, request, response):
        del request
        self._state_machine.reset()
        self._round_id = self._new_round_id()
        self._last_detail = ""
        self._target_pose = None
        self._pickup_pose_map = None
        self._place_pose_map = None
        self._target_item_id = ""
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
            self.get_logger().warning("selection ignored: no active round")
            return
        if message.round_id and message.round_id != self._round_id:
            self.get_logger().warning(
                f"selection ignored: round_id {message.round_id} != {self._round_id}"
            )
            return

        if message.decision == "SELECTED":
            self._target_item_id = message.target_item_id or message.target_label
            self._pickup_pose_map = (
                message.pickup_pose_map
                if message.pickup_pose_map.header.frame_id
                else None
            )
            self._place_pose_map = (
                message.place_pose_map
                if message.place_pose_map.header.frame_id
                else None
            )
            self._apply(MissionEvent.SELECTED, message.reason)
        else:
            self._apply(
                MissionEvent.DEFERRED,
                message.reason or "vlm_deferred",
            )

    def _on_target_pose(self, message: PoseStamped) -> None:
        if self._state_machine.state is not MissionState.LOCATE:
            return
        self._target_pose = message
        self._apply(MissionEvent.LOCATED, "target_pose_received")
        self._publish_approach_goal("pick", self._pickup_pose_map)

    def _on_location_failed(self, message: String) -> None:
        self._apply(
            MissionEvent.LOCATION_FAILED,
            message.data or "location_failed",
        )

    def _on_approach_ready(self, message: Bool) -> None:
        state = self._state_machine.state
        if state not in (MissionState.APPROACH_PICK, MissionState.APPROACH_PLACE):
            self.get_logger().warning(
                f"approach_ready ignored in {state.value}"
            )
            return
        if message.data:
            self._apply(MissionEvent.APPROACH_READY)
        else:
            self._apply(MissionEvent.APPROACH_FAILED, "approach_failed")

    def _on_manipulation_done(self, message: Bool) -> None:
        state = self._state_machine.state
        if state not in (MissionState.PICK, MissionState.PLACE):
            self.get_logger().warning(
                f"manipulation_done ignored in {state.value}"
            )
            return
        if not message.data:
            self._apply(MissionEvent.MANIPULATION_FAILED, "manipulation_failed")
            return
        self._apply(MissionEvent.MANIPULATED)

    def _on_inspection_done(self, message: Bool) -> None:
        if self._state_machine.state is not MissionState.INSPECT:
            self.get_logger().warning(
                f"inspection ignored in {self._state_machine.state.value}"
            )
            return
        if not message.data:
            self._apply(MissionEvent.INSPECTION_FAILED, "inspection_failed")
            return
        self._apply(MissionEvent.INSPECTED)
        self._publish_approach_goal("place", self._place_pose_map)

    def _on_verification_ok(self, message: Bool) -> None:
        if self._state_machine.state is not MissionState.VERIFY:
            self.get_logger().warning(
                f"verification ignored in {self._state_machine.state.value}"
            )
            return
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
