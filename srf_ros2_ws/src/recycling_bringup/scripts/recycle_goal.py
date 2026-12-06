#!/usr/bin/env python3
"""ROS 2에서 분리수거 미션을 시작한다.

  ros2 run recycling_bringup recycle_goal.py all
  ros2 run recycling_bringup recycle_goal.py can --namespace /
"""

from __future__ import annotations

import argparse
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node

from recycling_interfaces.action import Recycle


class RecycleClient(Node):
    def __init__(self, namespace: str) -> None:
        super().__init__("recycle_goal_client")
        prefix = namespace.rstrip("/")
        self._action = f"{prefix}/recycle" if prefix else "/recycle"
        self._client = ActionClient(self, Recycle, self._action)

    def run(self, command: str) -> int:
        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f"action server not found: {self._action}")
            return 1

        goal = Recycle.Goal()
        goal.command = command
        self.get_logger().info(f"send goal: {self._action} command={command!r}")
        future = self._client.send_goal_async(goal, feedback_callback=self._feedback)
        rclpy.spin_until_future_complete(self, future)
        handle = future.result()
        if handle is None or not handle.accepted:
            self.get_logger().error("goal rejected")
            return 1

        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(self, result_future)
        wrapped = result_future.result()
        if wrapped is None:
            self.get_logger().error("no result")
            return 1
        self.get_logger().info(f"result: {wrapped.result.result}")
        return 0 if '"ok":true' in wrapped.result.result.replace(" ", "") else 1

    def _feedback(self, message) -> None:
        self.get_logger().info(f"feedback: {message.feedback.status}")


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("command", nargs="?", default="all")
    parser.add_argument("--namespace", default="")
    args = parser.parse_args()

    rclpy.init()
    node = RecycleClient(args.namespace)
    try:
        return node.run(args.command)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
