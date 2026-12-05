"""VLA HTTP 클라이언트 (srf VLA 서버 /act → 우리 7축 명령).

- srf VLA 서버는 29차원 상태 dict + RGB + 16UC1 depth + instruction을 받고
  8스텝 × 9축 행동을 돌려준다.
- 이 노드는 PICK 상태에서 한 번 호출해 **첫 스텝**을 7축
  (v, w, j1, j2, j3, j4, gripper)으로 변환·검증하고
  /project3/vla_command 로 발행한다.

구독:
    /project3/mission_status, /project3/approach_goal, /project3/instruction,
    /joint_states, /odom, /scan, /camera/color/image_raw, /camera/depth/image_rect_raw
발행:
    /project3/vla_command
"""

from __future__ import annotations

import base64
import json
import threading
import urllib.error
import urllib.request

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import Image, JointState, LaserScan
from std_msgs.msg import String

from project3_interfaces.msg import ApproachGoal, MissionStatus, VlaCommand

from .validator import (
    WAFFLE_AXIS_NAMES,
    WAFFLE_AXIS_UNITS,
    WAFFLE_SCHEMA,
    WaffleActionLimits,
    validate_waffle_action,
)

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4", "gripper_left_joint"]


class VlaClient(Node):
    def __init__(self) -> None:
        super().__init__("vla_client")

        self.declare_parameter("vla_url", "http://127.0.0.1:8765/act")
        self.declare_parameter("timeout_s", 60.0)
        self.declare_parameter("instruction", "")

        self._url = str(self.get_parameter("vla_url").value)
        self._timeout = float(self.get_parameter("timeout_s").value)
        self._instruction = str(self.get_parameter("instruction").value)

        self._round_id = ""
        self._state = ""
        self._item_id = ""
        self._last_state = ""
        self._sent: set[tuple[str, str]] = set()
        self._busy = False
        self._lock = threading.Lock()

        self._target_pose = None
        self._color: Image | None = None
        self._depth: Image | None = None
        self._joints: JointState | None = None
        self._odom: Odometry | None = None
        self._scan: LaserScan | None = None

        self._publisher = self.create_publisher(
            VlaCommand, "/project3/vla_command", 10
        )
        self.create_subscription(
            MissionStatus, "/project3/mission_status", self._on_status, 10
        )
        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )
        self.create_subscription(
            String, "/project3/instruction", self._on_instruction, 10
        )
        self.create_subscription(JointState, "/joint_states", self._on_joints, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(
            Image, "/camera/color/image_raw", self._on_color, 10
        )
        self.create_subscription(
            Image, "/camera/depth/image_rect_raw", self._on_depth, 10
        )
        self._limits = WaffleActionLimits()
        self.get_logger().info(f"vla_client ready ({self._url})")

    def _on_status(self, message: MissionStatus) -> None:
        self._round_id = message.round_id or self._round_id
        if message.state == self._last_state:
            return
        self._last_state = message.state
        self._state = message.state
        if message.state not in ("PICK", "PLACE"):
            return
        phase = message.state.lower()
        key = (self._round_id, phase)
        if key in self._sent:
            return
        with self._lock:
            if self._busy:
                return
            self._busy = True
        self._sent.add(key)
        threading.Thread(
            target=self._request, args=(phase,), daemon=True
        ).start()

    def _on_goal(self, message: ApproachGoal) -> None:
        self._item_id = message.item_id
        self._target_pose = message.target_pose

    def _on_instruction(self, message: String) -> None:
        # 명시한 파라미터가 있으면 그 문장을 우선한다 (실제 VLA 학습 문장과 맞추기 위해).
        if message.data and not self.get_parameter("instruction").value:
            self._instruction = message.data

    def _on_joints(self, message: JointState) -> None:
        self._joints = message

    def _on_odom(self, message: Odometry) -> None:
        self._odom = message

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = message

    def _on_color(self, message: Image) -> None:
        self._color = message

    def _on_depth(self, message: Image) -> None:
        self._depth = message

    # --------------------------------------------------------------- request

    def _request(self, phase: str) -> None:
        try:
            if self._color is None or self._depth is None:
                self._publish_rejected("missing_camera")
                return
            payload = {
                "instruction": (
                    self._instruction
                    if phase == "pick" and self._instruction
                    else f"{phase} the {self._item_id or 'object'}"
                ),
                "rgb": self._image_payload(self._color),
                "depth": self._depth_payload(self._depth),
                "state": self._state_dict(),
            }
            body = self._post(payload)
            actions = body.get("actions") if body else None
            if not actions:
                self._publish_rejected("vla_no_actions")
                return
            first = [float(value) for value in actions[0]]
            values7 = first[:7]
            raw = {
                "schema": WAFFLE_SCHEMA,
                "values": values7,
            }
            result = validate_waffle_action(raw, self._limits)
            command = VlaCommand()
            command.header.stamp = self.get_clock().now().to_msg()
            command.header.frame_id = "base_link"
            command.round_id = self._round_id
            command.model_name = "srf-vla-v2"
            command.phase = phase
            command.schema = WAFFLE_SCHEMA
            command.axis_names = list(WAFFLE_AXIS_NAMES)
            command.axis_units = list(WAFFLE_AXIS_UNITS)
            command.raw_output_json = json.dumps(
                {"instruction": payload["instruction"], "actions": actions},
                ensure_ascii=False,
            )
            command.raw_values = first
            command.accepted = result.accepted
            command.reject_reason = "" if result.accepted else result.reason
            command.sent = False
            if result.accepted and result.command_values is not None:
                command.command_values = list(result.command_values)
            self._publisher.publish(command)
            if result.accepted:
                self.get_logger().info(
                    f"[{self._round_id}] VLA accepted "
                    f"{[round(v, 3) for v in command.command_values]}"
                )
            else:
                self.get_logger().warning(
                    f"[{self._round_id}] VLA rejected: {result.reason}"
                )
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning(f"VLA request failed: {error}")
            self._publish_rejected(f"vla_error:{error}")
        finally:
            with self._lock:
                self._busy = False

    def _post(self, payload: dict) -> dict | None:
        request = urllib.request.Request(
            self._url,
            data=json.dumps(payload).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(request, timeout=self._timeout) as response:
                body = json.loads(response.read().decode("utf-8"))
        except (urllib.error.URLError, TimeoutError) as error:
            self.get_logger().warning(f"VLA server unavailable: {error}")
            return None
        if not body.get("ok"):
            self.get_logger().warning(f"VLA server error: {body.get('error')}")
            return None
        return body

    def _publish_rejected(self, reason: str) -> None:
        command = VlaCommand()
        command.header.stamp = self.get_clock().now().to_msg()
        command.header.frame_id = "base_link"
        command.round_id = self._round_id
        command.model_name = "srf-vla-v2"
        command.phase = "unknown"
        command.schema = WAFFLE_SCHEMA
        command.axis_names = list(WAFFLE_AXIS_NAMES)
        command.axis_units = list(WAFFLE_AXIS_UNITS)
        command.accepted = False
        command.reject_reason = reason
        command.sent = False
        self._publisher.publish(command)
        self.get_logger().warning(f"VLA rejected: {reason}")

    @staticmethod
    def _image_payload(image: Image) -> dict:
        return {
            "b64": base64.b64encode(bytes(image.data)).decode("ascii"),
            "encoding": image.encoding,
            "width": int(image.width),
            "height": int(image.height),
        }

    @staticmethod
    def _depth_payload(image: Image) -> dict:
        encoding = image.encoding.lower()
        if encoding in ("32fc1", "32fc"):
            data = np.frombuffer(image.data, dtype=np.float32).reshape(
                image.height, image.step // 4
            )[:, : image.width]
            data = np.nan_to_num(data, nan=0.0, posinf=0.0, neginf=0.0)
            data = np.clip(data * 1000.0, 0, 65535).astype(np.uint16)
            payload = data.tobytes()
            step = image.width * 2
        else:
            payload = bytes(image.data)
            step = image.step
        return {
            "b64": base64.b64encode(payload).decode("ascii"),
            "encoding": "16UC1",
            "width": int(image.width),
            "height": int(image.height),
            "step": int(step),
        }

    def _state_dict(self) -> dict:
        positions = {name: 0.0 for name in ARM_JOINTS}
        velocities = {name: 0.0 for name in ARM_JOINTS}
        if self._joints is not None:
            for index, name in enumerate(self._joints.name):
                if name in positions:
                    if index < len(self._joints.position):
                        positions[name] = float(self._joints.position[index])
                    if index < len(self._joints.velocity):
                        velocities[name] = float(self._joints.velocity[index])
        target = [0.0, 0.0, 0.0]
        if self._target_pose is not None:
            target = [
                float(self._target_pose.pose.position.x),
                float(self._target_pose.pose.position.y),
                float(self._target_pose.pose.position.z),
            ]
        scan_min = 3.5
        if self._scan is not None:
            values = [
                value
                for value in self._scan.ranges
                if np.isfinite(value) and value > self._scan.range_min
            ]
            if values:
                scan_min = min(min(values), 3.5)
        odom_v = 0.0
        odom_w = 0.0
        if self._odom is not None:
            odom_v = float(self._odom.twist.twist.linear.x)
            odom_w = float(self._odom.twist.twist.angular.z)
        return {
            "odom": {"v": odom_v, "w": odom_w},
            "arm": {
                "position": [positions[name] for name in ARM_JOINTS],
                "velocity": [velocities[name] for name in ARM_JOINTS],
                "current": [0.0] * len(ARM_JOINTS),
            },
            "ee": [0.0] * 5,
            "scan_front_min": scan_min,
            "target_xyz": target,
            "bin_xyz": [0.0, 0.0, 0.0],
        }


def main(args=None) -> None:
    rclpy.init(args=args)
    node = VlaClient()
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
