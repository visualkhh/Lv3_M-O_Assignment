"""분리수거 조작 테스트 더블.

mission_manager가 PICK/PLACE 상태일 때 팔·그리퍼 FollowJointTrajectory 액션을
더미 로봇에 보내고, 완료 후 `/project3/manipulation_done`을 발행한다.

PICK은 **VLA가 채택한 7축 명령**의 팔 관절·그리퍼 값을 사용한다.
PLACE는 고정 자세로 놓기만 흉내 낸다.

구독:
    /project3/mission_status   project3_interfaces/MissionStatus
    /project3/vla_command      project3_interfaces/VlaCommand

액션 클라이언트:
    /arm_controller/follow_joint_trajectory
    /gripper_controller/follow_joint_trajectory
"""

from __future__ import annotations

import threading
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectoryPoint

from project3_interfaces.msg import MissionStatus, VlaCommand


ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_left_joint"
WAFFLE_SCHEMA = "waffle-twist-joint-position-v1"
PLACE_ARM = [0.0, 0.6, -0.4, 0.3]
HOME_ARM = [0.0, 0.0, 0.0, 0.0]
GRIPPER_OPEN = -0.010


class SimManipulation(Node):
    def __init__(self) -> None:
        super().__init__("sim_manipulation")

        self.declare_parameter("action_wait_timeout_s", 5.0)
        self.declare_parameter("pick_duration_s", 1.0)
        self.declare_parameter("place_duration_s", 1.0)
        self.declare_parameter("place_from_vla", False)
        self._action_wait = float(
            self.get_parameter("action_wait_timeout_s").value
        )
        self._pick_duration = float(
            self.get_parameter("pick_duration_s").value
        )
        self._place_duration = float(
            self.get_parameter("place_duration_s").value
        )
        self._place_from_vla = bool(
            self.get_parameter("place_from_vla").value
        )

        self._arm_client = ActionClient(
            self, FollowJointTrajectory, "/arm_controller/follow_joint_trajectory"
        )
        self._gripper_client = ActionClient(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
        )
        self._done_pub = self.create_publisher(
            Bool, "/project3/manipulation_done", 10
        )
        self.create_subscription(
            MissionStatus, "/project3/mission_status", self._on_status, 10
        )
        self.create_subscription(
            VlaCommand, "/project3/vla_command", self._on_vla, 10
        )

        self._round_id = ""
        self._last_state = ""
        self._executing = False
        # phase -> (round_id, 7축 values)
        self._accepted: dict[str, tuple[str, list[float]]] = {}

        self.get_logger().info("sim_manipulation ready (test double)")

    def _on_vla(self, message: VlaCommand) -> None:
        if (
            message.accepted
            and message.schema == WAFFLE_SCHEMA
            and len(message.command_values) == 7
        ):
            phase = message.phase if message.phase in ("pick", "place") else "pick"
            self._accepted[phase] = (
                message.round_id,
                list(message.command_values),
            )
            self.get_logger().info(
                f"accepted VLA {phase} for round={message.round_id}: "
                f"{list(message.command_values)}"
            )

    def _on_status(self, message: MissionStatus) -> None:
        self._round_id = message.round_id or self._round_id
        if message.state == self._last_state:
            return
        self._last_state = message.state

        if message.state == "PICK":
            self._start(self._run_pick)
        elif message.state == "PLACE":
            self._start(self._run_place)

    def _start(self, target) -> None:
        if self._executing:
            self.get_logger().warning(
                f"manipulation already executing; ignoring {target.__name__}"
            )
            return
        self._executing = True
        threading.Thread(
            target=self._run_guarded, args=(target,), daemon=True
        ).start()

    def _run_guarded(self, target) -> None:
        try:
            target()
        except Exception as error:  # noqa: BLE001
            self.get_logger().error(f"manipulation failed: {error}")
            self._publish_done(False)
        finally:
            self._executing = False

    def _wait_accepted(self, phase: str, timeout_s: float = 10.0) -> list[float] | None:
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            entry = self._accepted.get(phase)
            if entry is not None and entry[0] == self._round_id:
                return entry[1]
            time.sleep(0.1)
        return None

    def _run_pick(self) -> None:
        # VLA HTTP 응답이 PICK 상태 전이보다 늦게 올 수 있다 → 잠깐 기다린다.
        values = self._wait_accepted("pick", timeout_s=10.0)
        if values is None:
            self.get_logger().error(
                "no accepted VLA command for this round; pick blocked"
            )
            self._publish_done(False)
            return

        arm_positions = values[2:6]
        gripper_position = values[6]
        self.get_logger().info(
            f"PICK from VLA: arm={arm_positions}, gripper={gripper_position}; "
            "grasp=top_neck (vertical alignment, camera clear)"
        )

        if not self._wait_for_servers():
            self._publish_done(False)
            return
        if not self._send_trajectory(
            self._arm_client,
            ARM_JOINTS,
            arm_positions,
            self._pick_duration,
        ):
            self._publish_done(False)
            return
        if not self._send_trajectory(
            self._gripper_client,
            [GRIPPER_JOINT],
            [gripper_position],
            self._pick_duration,
        ):
            self._publish_done(False)
            return
        # 물품을 든 채 팔을 세워 place 접근 때 손목 카메라가 앞/수거함을 보게 한다.
        if not self._send_trajectory(
            self._arm_client,
            ARM_JOINTS,
            HOME_ARM,
            self._pick_duration,
        ):
            self.get_logger().warning("arm carry home reset failed")
        else:
            self.get_logger().info(f"arm carry reset to {HOME_ARM}")
        self.get_logger().info("PICK complete")
        self._publish_done(True)

    def _run_place(self) -> None:
        if self._place_from_vla:
            values = self._wait_accepted("place", timeout_s=10.0)
            if values is None:
                self.get_logger().error(
                    "no accepted VLA place command; place blocked"
                )
                self._publish_done(False)
                return
            arm_positions = values[2:6]
            gripper_position = values[6]
            self.get_logger().info(
                f"PLACE from VLA: arm={arm_positions}, gripper={gripper_position}"
            )
        else:
            arm_positions = PLACE_ARM
            gripper_position = -0.010
            self.get_logger().info(f"PLACE to fixed arm={arm_positions}")
        if not self._wait_for_servers():
            self._publish_done(False)
            return
        if not self._send_trajectory(
            self._arm_client,
            ARM_JOINTS,
            arm_positions,
            self._place_duration,
        ):
            self._publish_done(False)
            return
        if not self._send_trajectory(
            self._gripper_client,
            [GRIPPER_JOINT],
            [gripper_position],
            self._place_duration,
        ):
            self._publish_done(False)
            return
        # 다음 품목 접근 전에 팔을 세워 손목 카메라가 앞을 보게 한다.
        if not self._send_trajectory(
            self._arm_client,
            ARM_JOINTS,
            HOME_ARM,
            self._place_duration,
        ):
            self.get_logger().warning("arm home reset failed")
        else:
            self.get_logger().info(f"arm home reset to {HOME_ARM}")
        self.get_logger().info("PLACE complete")
        self._publish_done(True)

    def _wait_for_servers(self) -> bool:
        if not self._arm_client.wait_for_server(
            timeout_sec=self._action_wait
        ):
            self.get_logger().error("arm action server not available")
            return False
        if not self._gripper_client.wait_for_server(
            timeout_sec=self._action_wait
        ):
            self.get_logger().error("gripper action server not available")
            return False
        return True

    def _wait_future(self, future, timeout_s: float = 10.0):
        """rclpy Future는 result()가 기다리지 않으므로 done callback으로 대기한다."""
        event = threading.Event()
        future.add_done_callback(lambda _future: event.set())
        if not event.wait(timeout=timeout_s):
            self.get_logger().error("future timed out")
            return None
        exception = future.exception()
        if exception is not None:
            self.get_logger().error(f"future exception: {exception}")
            return None
        return future.result()

    def _send_trajectory(
        self,
        client: ActionClient,
        joint_names: list[str],
        positions: list[float],
        duration_s: float,
    ) -> bool:
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = list(joint_names)
        point = JointTrajectoryPoint()
        point.positions = [float(value) for value in positions]
        point.velocities = [0.0] * len(joint_names)
        seconds = int(duration_s)
        point.time_from_start = Duration(
            sec=seconds, nanosec=int((duration_s - seconds) * 1e9)
        )
        goal.trajectory.points = [point]

        send_future = client.send_goal_async(goal)
        goal_handle = self._wait_future(send_future, timeout_s=10.0)
        if goal_handle is None:
            self.get_logger().error(
                f"trajectory send returned no goal handle: {joint_names}"
            )
            return False
        if not goal_handle.accepted:
            self.get_logger().error(
                f"trajectory rejected: {joint_names}"
            )
            return False

        result = self._wait_future(
            goal_handle.get_result_async(), timeout_s=15.0
        )
        if result is None or result.status != GoalStatus.STATUS_SUCCEEDED:
            status = None if result is None else result.status
            self.get_logger().error(f"trajectory failed: status={status}")
            return False
        return True

    def _publish_done(self, value: bool) -> None:
        message = Bool()
        message.data = value
        self._done_pub.publish(message)
        self.get_logger().info(f"manipulation_done <- {value}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimManipulation()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
