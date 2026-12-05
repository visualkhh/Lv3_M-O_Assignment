"""분리수거 시나리오 드라이버.

실제 VLM·3D·Nav2·팔·검증 노드 대신, 정해진 순서로 같은 인터페이스에
메시지를 발행해 mission_manager의 전체 상태 전이를 시험한다.

정상(scene=normal):
    SELECTED -> 3D target -> NAV_PICK -> PICK
             -> NAV_PLACE -> PLACE -> VERIFY -> DONE

모호/부재(scene=ambiguous|absent):
    DEFERRED -> ABORTED

내비게이션 대신 approach_controller가 LiDAR + 손목 카메라로 접근하고,
조작은 sim_manipulation이 담당한다. 이 노드는 선택·3D 트리거·검증 결과만 발행한다.
"""

from __future__ import annotations

import json

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from project3_interfaces.msg import MissionStatus, Selection

from .world import get_bin, get_item, instruction_for


class SimScenario(Node):
    def __init__(self) -> None:
        super().__init__("sim_scenario")

        self.declare_parameter("scene", "normal")  # normal | ambiguous | absent
        self.declare_parameter("item", "can")  # can | paper | pet
        self.declare_parameter("auto_start", True)
        self.declare_parameter("instruction", "")
        self.declare_parameter("publish_vla", True)

        self._scene = str(self.get_parameter("scene").value)
        self._item_id = str(self.get_parameter("item").value)
        self._auto_start = bool(self.get_parameter("auto_start").value)
        self._instruction_override = str(
            self.get_parameter("instruction").value
        )
        self._publish_vla_enabled = bool(
            self.get_parameter("publish_vla").value
        )
        if self._scene not in ("normal", "ambiguous", "absent"):
            self.get_logger().warning(
                f"unknown scene {self._scene!r}; falling back to normal"
            )
            self._scene = "normal"
        if self._item_id not in ("can", "paper", "pet"):
            self.get_logger().warning(
                f"unknown item {self._item_id!r}; falling back to can"
            )
            self._item_id = "can"

        self._item = get_item(self._item_id)
        self._bin = get_bin(self._item.bin_id)
        self._instruction = (
            self._instruction_override or instruction_for(self._item_id)
        )

        self._round_id = ""
        self._last_state = ""
        self._terminal = False
        self._result = False
        self._detail = ""
        self._start_requested = False

        self._instruction_pub = self.create_publisher(
            String, "/project3/instruction", 10
        )
        self._selection_pub = self.create_publisher(
            Selection, "/project3/selection", 10
        )
        self._target_pose_pub = self.create_publisher(
            PoseStamped, "/project3/target_pose", 10
        )
        self._verification_pub = self.create_publisher(
            Bool, "/project3/verification_ok", 10
        )
        self._vla_raw_pub = self.create_publisher(
            String, "/project3/vla_raw", 10
        )
        self._result_pub = self.create_publisher(Bool, "/project3/sim_result", 10)
        self._detail_pub = self.create_publisher(
            String, "/project3/sim_result_detail", 10
        )

        self.create_subscription(
            MissionStatus, "/project3/mission_status", self._on_status, 10
        )
        self._start_client = self.create_client(
            Trigger, "/mission_manager/start"
        )

        self.create_timer(1.0, self._try_start)
        self.create_timer(1.0, self._publish_result_if_terminal)
        self.get_logger().info(
            "sim_scenario ready "
            f"(scene={self._scene}, item={self._item_id}, "
            f"auto_start={self._auto_start})"
        )

    # ------------------------------------------------------------------ start

    def _try_start(self) -> None:
        if not self._auto_start or self._start_requested:
            return
        if not self._start_client.service_is_ready():
            return
        self._start_requested = True
        future = self._start_client.call_async(Trigger.Request())
        future.add_done_callback(self._on_start_response)

    def _on_start_response(self, future) -> None:
        try:
            response = future.result()
        except Exception as error:  # noqa: BLE001 - log and retry
            self.get_logger().warning(f"start service failed: {error}")
            self._start_requested = False
            return
        if response.success:
            self.get_logger().info(f"started: {response.message}")
        else:
            self.get_logger().warning(f"start rejected: {response.message}")
            self._start_requested = False

    # ----------------------------------------------------------------- status

    def _on_status(self, message: MissionStatus) -> None:
        if message.state == self._last_state:
            return
        self._last_state = message.state
        self._round_id = message.round_id or self._round_id
        self.get_logger().info(
            f"[SIM] state={message.state} detail={message.detail!r} "
            f"round={self._round_id}"
        )

        if message.state == "SELECT":
            self._publish_instruction()
            self._publish_selection()
        elif message.state == "LOCATE":
            self._publish_target_pose()
        elif message.state == "VERIFY":
            self._publish_bool(self._verification_pub, True, "verification_ok")
        elif message.state in ("DONE", "ABORTED"):
            self._terminal = True
            self._result = message.state == "DONE"
            self._detail = (
                f"scene={self._scene} item={self._item_id} "
                f"state={message.state} reason={message.detail or 'none'} "
                f"round={self._round_id}"
            )
            self.get_logger().info(
                f"[SIM] RESULT {'success' if self._result else 'failure'}: "
                f"{self._detail}"
            )
            self._publish_result_if_terminal()

    # ---------------------------------------------------------------- publish

    def _publish_instruction(self) -> None:
        message = String()
        message.data = self._instruction
        self._instruction_pub.publish(message)
        self.get_logger().info(f"[SIM] instruction: {self._instruction!r}")

    def _publish_selection(self) -> None:
        message = Selection()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "camera_color_optical_frame"
        message.round_id = self._round_id
        message.instruction = self._instruction
        message.target_label = self._item.label
        message.target_item_id = self._item_id
        message.confidence = 0.9

        if self._scene == "normal":
            message.decision = "SELECTED"
            message.reason = "selected"
            message.target_bin = self._item.bin_id
            message.candidate_labels = [self._item.label]
            message.target_pose_camera = self._pose(
                "camera_color_optical_frame", 0.0, 0.0, 0.45
            )
            message.target_pose_robot = self._pose(
                "base_link", 0.30, 0.0, 0.15
            )
            px, py = self._item.pickup_xy
            message.pickup_pose_map = self._pose("map", px, py, 0.0)
            bx, by = self._bin.approach_xy
            message.place_pose_map = self._pose("map", bx, by, 0.0)
        elif self._scene == "ambiguous":
            message.decision = "DEFERRED"
            message.reason = "ambiguous_candidates"
            message.confidence = 0.4
            message.candidate_labels = ["빨간 캔", "페트병", "종이팩"]
        else:
            message.decision = "DEFERRED"
            message.reason = "target_absent"
            message.confidence = 0.0
            message.candidate_labels = []

        self._selection_pub.publish(message)
        self.get_logger().info(
            f"[SIM] selection: {message.decision} ({message.reason}) "
            f"pickup={self._item.pickup_xy} bin={self._item.bin_id}"
        )

        if message.decision == "SELECTED" and self._publish_vla_enabled:
            self._publish_vla()

    def _publish_target_pose(self) -> None:
        # 3D 검출 트리거. 실제 내비게이션 목표는 Selection.pickup_pose_map을 쓴다.
        message = self._pose("base_link", 0.30, 0.0, 0.15)
        self._target_pose_pub.publish(message)
        self.get_logger().info("[SIM] target_pose published")

    def _publish_vla(self) -> None:
        payload = {
            "schema": "waffle-twist-joint-position-v1",
            "model_name": "dummy-vla",
            "round_id": self._round_id,
            "grasp_part": "top_neck",
            # [linear, yaw, joint1, joint2, joint3, joint4, gripper]
            # 세로 정렬 후 상단/목을 잡는 IK 목표를 흉내 내는 값
            "values": [0.0, 0.0, 0.0, 0.6, -0.2, 0.4, 0.019],
        }
        message = String()
        message.data = json.dumps(payload, ensure_ascii=False)
        self._vla_raw_pub.publish(message)
        self.get_logger().info("[SIM] vla_raw published")

    def _publish_bool(self, publisher, value: bool, name: str) -> None:
        message = Bool()
        message.data = value
        publisher.publish(message)
        self.get_logger().info(f"[SIM] {name} <- {value}")

    def _publish_result_if_terminal(self) -> None:
        if not self._terminal:
            return
        result = Bool()
        result.data = self._result
        self._result_pub.publish(result)
        detail = String()
        detail.data = self._detail
        self._detail_pub.publish(detail)

    def _pose(
        self, frame_id: str, x: float, y: float, z: float
    ) -> PoseStamped:
        message = PoseStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = frame_id
        message.pose.position.x = x
        message.pose.position.y = y
        message.pose.position.z = z
        message.pose.orientation.w = 1.0
        return message


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimScenario()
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
