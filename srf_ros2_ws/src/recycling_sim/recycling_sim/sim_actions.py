"""Hardware-layer action/service doubles for the recycling mission.

- /navigate_to_pose: accepts and succeeds (the mission can still use cmd_vel for close motion)
- /move_action: forwards joint goals to the simulated OpenMANIPULATOR-X action server
- /gripper_controller/gripper_cmd: forwards to the simulated gripper
- /controller_manager/switch_controller: always ok
"""

from __future__ import annotations

import threading
import time

import rclpy
from rclpy.executors import MultiThreadedExecutor
from control_msgs.action import FollowJointTrajectory, GripperCommand
from controller_manager_msgs.srv import SwitchController
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient, ActionServer, GoalResponse
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

from recycling_interfaces.action import MoveGroup

ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_left_joint"


class SimActions(Node):
    def __init__(self) -> None:
        super().__init__("sim_actions")
        self._arm = ActionClient(
            self, FollowJointTrajectory,
            "/arm_controller/follow_joint_trajectory",
        )
        self._gripper = ActionClient(
            self, FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
        )
        ActionServer(
            self, NavigateToPose, "navigate_to_pose",
            self._execute_nav, goal_callback=self._accept,
        )
        ActionServer(
            self, MoveGroup, "move_action",
            self._execute_move, goal_callback=self._accept,
        )
        ActionServer(
            self, GripperCommand, "/gripper_controller/gripper_cmd",
            self._execute_gripper, goal_callback=self._accept,
        )
        self.create_service(
            SwitchController, "/controller_manager/switch_controller",
            self._switch_controller,
        )
        self.get_logger().info("sim_actions ready")

    @staticmethod
    def _accept(goal):
        del goal
        return GoalResponse.ACCEPT

    def _send_joints(self, positions: list[float]) -> bool:
        if not self._arm.wait_for_server(timeout_sec=5.0):
            return False
        goal = FollowJointTrajectory.Goal()
        trajectory = JointTrajectory()
        trajectory.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint()
        point.positions = positions
        point.time_from_start.sec = 1
        trajectory.points = [point]
        goal.trajectory = trajectory
        future = self._arm.send_goal_async(goal)
        # The simulated robot applies the trajectory immediately.
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.done() and future.result() is not None

    def _send_gripper(self, position: float) -> bool:
        if not self._gripper.wait_for_server(timeout_sec=5.0):
            return False
        goal = FollowJointTrajectory.Goal()
        trajectory = JointTrajectory()
        trajectory.joint_names = [GRIPPER_JOINT]
        point = JointTrajectoryPoint()
        point.positions = [position]
        point.time_from_start.sec = 1
        trajectory.points = [point]
        goal.trajectory = trajectory
        future = self._gripper.send_goal_async(goal)
        deadline = time.monotonic() + 2.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.01)
        return future.done() and future.result() is not None

    def _execute_nav(self, handle) -> NavigateToPose.Result:
        handle.succeed()
        return NavigateToPose.Result()

    def _execute_move(self, handle) -> MoveGroup.Result:
        goal = handle.request
        result = MoveGroup.Result()
        if goal.preset == "stow" or goal.preset == "home":
            positions = [0.0, 0.0, 0.0, 0.0]
        elif len(goal.joint_goal) == 4:
            positions = list(goal.joint_goal)
        else:
            # The simulator has no IK. Use the search pose for pose goals.
            positions = [0.0, -1.0, 0.3, 0.7]
        if not self._send_joints(positions):
            result.error_code = 1
            result.error_msg = "sim arm action unavailable"
            handle.abort()
            return result
        if goal.grip >= 0.0 and not self._send_gripper(goal.grip):
            result.error_code = 1
            result.error_msg = "sim gripper action unavailable"
            handle.abort()
            return result
        handle.succeed()
        return result

    def _execute_gripper(self, handle) -> GripperCommand.Result:
        goal = handle.request
        ok = self._send_gripper(goal.command.position)
        result = GripperCommand.Result()
        result.reached_goal = ok
        result.stalled = not ok
        handle.succeed()
        return result

    def _switch_controller(self, request, response):
        del request
        response.ok = True
        return response


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimActions()
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
