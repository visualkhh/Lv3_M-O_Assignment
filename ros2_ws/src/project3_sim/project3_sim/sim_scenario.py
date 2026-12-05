"""분리수거 전체 미션 시나리오.

- `items`가 "all"이면 can → paper → pet 순서로 라운드를 반복한다.
- 각 라운드: SELECTED → LOCATE → APPROACH_PICK → PICK → INSPECT
  → APPROACH_PLACE → PLACE → VERIFY → DONE
- 라운드가 DONE이면:
    - 남은 품목이 있으면 `/mission_manager/start`로 다음 라운드 시작
    - 없으면 phase="home" approach_goal로 시작 위치 복귀
- home 도착(approach_ready=true) 후 최종 sim_result=true

실제 AI 경로에서는 VLA 서버가 pick/place 명령을 만들고,
이 노드는 선택·3D 트리거·검증·라운드 관리만 한다.
"""

from __future__ import annotations

import json
import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from project3_interfaces.msg import ApproachGoal, MissionStatus, Selection

from .world import ITEMS, START_POSE, get_bin, get_item, instruction_for


class SimScenario(Node):
    def __init__(self) -> None:
        super().__init__("sim_scenario")

        self.declare_parameter("scene", "normal")  # normal | ambiguous | absent
        self.declare_parameter("item", "can")
        self.declare_parameter("items", "")  # "all" 또는 "can,paper,pet"
        self.declare_parameter("auto_start", True)
        self.declare_parameter("instruction", "")
        self.declare_parameter("publish_vla", True)
        self.declare_parameter("start_delay_s", 0.0)

        self._scene = str(self.get_parameter("scene").value)
        legacy_item = str(self.get_parameter("item").value)
        items_param = str(self.get_parameter("items").value).strip()
        if items_param == "all":
            self._items = [item for item in ITEMS]
        elif items_param:
            self._items = [
                item for item in items_param.split(",") if item in ITEMS
            ]
        else:
            self._items = [legacy_item if legacy_item in ITEMS else "can"]
        if not self._items:
            self._items = ["can"]

        self._auto_start = bool(self.get_parameter("auto_start").value)
        self._instruction_override = str(
            self.get_parameter("instruction").value
        )
        self._publish_vla_enabled = bool(
            self.get_parameter("publish_vla").value
        )
        self._start_delay = max(
            0.0, float(self.get_parameter("start_delay_s").value)
        )
        self._start_at = time.monotonic() + self._start_delay
        if self._scene not in ("normal", "ambiguous", "absent"):
            self.get_logger().warning(
                f"unknown scene {self._scene!r}; falling back to normal"
            )
            self._scene = "normal"

        self._item_index = 0
        self._item_id = ""
        self._item = None
        self._bin = None
        self._instruction = ""
        self._set_item(0)

        self._round_id = ""
        self._last_state = ""
        self._terminal = False
        self._result = False
        self._detail = ""
        self._start_requested = False
        self._waiting_home = False
        self._completed_rounds = 0
        self._place_confirmed = False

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
        self._approach_goal_pub = self.create_publisher(
            ApproachGoal, "/project3/approach_goal", 10
        )
        self._result_pub = self.create_publisher(Bool, "/project3/sim_result", 10)
        self._detail_pub = self.create_publisher(
            String, "/project3/sim_result_detail", 10
        )

        self.create_subscription(
            MissionStatus, "/project3/mission_status", self._on_status, 10
        )
        self.create_subscription(
            Bool, "/project3/approach_ready", self._on_approach_ready, 10
        )
        self.create_subscription(
            Bool, "/project3/place_confirmed", self._on_place_confirmed, 10
        )
        self._start_client = self.create_client(
            Trigger, "/mission_manager/start"
        )

        self.create_timer(1.0, self._try_start)
        self.create_timer(1.0, self._publish_result_if_terminal)
        self.get_logger().info(
            "sim_scenario ready "
            f"(scene={self._scene}, items={self._items}, "
            f"auto_start={self._auto_start}, "
            f"start_delay={self._start_delay:.1f}s)"
        )

    def _set_item(self, index: int) -> None:
        self._item_index = index
        self._item_id = self._items[index]
        self._item = get_item(self._item_id)
        self._bin = get_bin(self._item.bin_id)
        self._instruction = (
            self._instruction_override or instruction_for(self._item_id)
        )

    # ------------------------------------------------------------------ start

    def _try_start(self) -> None:
        if not self._auto_start or self._start_requested or self._terminal:
            return
        if time.monotonic() < self._start_at:
            return
        if not self._start_client.service_is_ready():
            return
        self._start_requested = True
        self._call_start()

    def _call_start(self) -> None:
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
            self.get_logger().info(
                f"started item={self._item_id}: {response.message}"
            )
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
            f"[SIM] item={self._item_id} state={message.state} "
            f"detail={message.detail!r} round={self._round_id}"
        )

        if message.state == "APPROACH_PICK":
            self._place_confirmed = False
        if message.state == "SELECT":
            self._publish_instruction()
            self._publish_selection()
        elif message.state == "LOCATE":
            self._publish_target_pose()
        elif message.state == "VERIFY":
            self._publish_bool(
                self._verification_pub,
                self._place_confirmed,
                "verification_ok",
            )
        elif message.state == "DONE":
            self._completed_rounds += 1
            self._on_round_done()
        elif message.state == "ABORTED":
            self._terminal = True
            self._result = False
            self._detail = (
                f"scene={self._scene} items={','.join(self._items)} "
                f"item={self._item_id} state=ABORTED "
                f"reason={message.detail or 'none'} round={self._round_id}"
            )
            self.get_logger().info(f"[SIM] RESULT failure: {self._detail}")
            self._publish_result_if_terminal()

    def _on_round_done(self) -> None:
        if self._item_index + 1 < len(self._items):
            self._set_item(self._item_index + 1)
            self._start_requested = True
            self.get_logger().info(
                f"[SIM] next item={self._item_id} "
                f"({self._item_index + 1}/{len(self._items)})"
            )
            self._call_start()
            return
        self._start_home()

    def _start_home(self) -> None:
        self._waiting_home = True
        x, y, yaw = START_POSE
        pose = self._pose("map", x, y, 0.0)
        pose.pose.orientation.z = math.sin(yaw / 2.0)
        pose.pose.orientation.w = math.cos(yaw / 2.0)
        goal = ApproachGoal()
        goal.header.stamp = self.get_clock().now().to_msg()
        goal.header.frame_id = "map"
        goal.round_id = self._round_id
        goal.phase = "home"
        goal.item_id = ""
        goal.target_pose = pose
        self._approach_goal_pub.publish(goal)
        self.get_logger().info(
            f"[SIM] all {len(self._items)} items done; returning home "
            f"({x:.2f},{y:.2f})"
        )

    def _on_place_confirmed(self, message: Bool) -> None:
        self._place_confirmed = bool(message.data)
        self.get_logger().info(f"[SIM] place_confirmed <- {message.data}")

    def _on_approach_ready(self, message: Bool) -> None:
        if not self._waiting_home:
            return
        self._waiting_home = False
        self._terminal = True
        self._result = bool(message.data)
        status = "returned_home" if self._result else "return_home_failed"
        self._detail = (
            f"scene={self._scene} items={','.join(self._items)} "
            f"rounds={self._completed_rounds} state=DONE {status}"
        )
        self.get_logger().info(
            f"[SIM] RESULT {'success' if self._result else 'failure'}: "
            f"{self._detail}"
        )
        self._publish_result_if_terminal()

    # ---------------------------------------------------------------- publish

    def _publish_instruction(self) -> None:
        # VLA용 영어 지시. VLM용 한국어 지시는 Selection.instruction에 넣는다.
        message = String()
        message.data = f"pick the {self._item_id}"
        self._instruction_pub.publish(message)
        self.get_logger().info(
            f"[SIM] VLA instruction: {message.data!r} / "
            f"mission instruction: {self._instruction!r}"
        )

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
            f"item={self._item_id} pickup={self._item.pickup_xy} "
            f"bin={self._item.bin_id}"
        )
        if message.decision == "SELECTED" and self._publish_vla_enabled:
            self._publish_vla()

    def _publish_target_pose(self) -> None:
        message = self._pose("base_link", 0.30, 0.0, 0.15)
        self._target_pose_pub.publish(message)
        self.get_logger().info("[SIM] target_pose published")

    def _publish_vla(self) -> None:
        payload = {
            "schema": "waffle-twist-joint-position-v1",
            "model_name": "dummy-vla",
            "round_id": self._round_id,
            "grasp_part": "top_neck",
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

    def _pose(self, frame_id: str, x: float, y: float, z: float) -> PoseStamped:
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
