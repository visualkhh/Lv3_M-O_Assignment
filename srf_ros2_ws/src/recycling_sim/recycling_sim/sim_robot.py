"""더미 Waffle MPX 로봇 (Nav2 없음).

실제 하드웨어(TurtleBot3 Waffle Pi + OpenMANIPULATOR-X)의 **인터페이스만**
흉내 내는 테스트 더블이다. 물리·충돌·카메라 렌더링은 하지 않는다.

발행:
    /odom            nav_msgs/Odometry
    /joint_states    sensor_msgs/JointState
    /scan            sensor_msgs/LaserScan (예시 맵 벽 raycast)
    TF odom -> base_footprint

구독:
    /cmd_vel         geometry_msgs/Twist

액션:
    /arm_controller/follow_joint_trajectory
    /gripper_controller/follow_joint_trajectory

Nav2/NavigateToPose 액션은 제공하지 않는다. 접근 제어는
project3_sim/approach_controller가 /cmd_vel로 수행한다.
"""

from __future__ import annotations

import math

import rclpy
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import MapMetaData, OccupancyGrid, Odometry
from rclpy.action import ActionServer, GoalResponse
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import JointState, LaserScan
from tf2_ros import TransformBroadcaster

from .world import raycast_distance


ARM_JOINTS = ["joint1", "joint2", "joint3", "joint4"]
GRIPPER_JOINT = "gripper_left_joint"
WHEEL_JOINTS = ["wheel_left_joint", "wheel_right_joint"]


class DummyRobot(Node):
    def __init__(self) -> None:
        super().__init__("sim_robot")

        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("wheel_separation_m", 0.288)
        self.declare_parameter("wheel_radius_m", 0.033)
        self.declare_parameter("scan_rate_hz", 5.0)
        self.declare_parameter("scan_beams", 360)
        self.declare_parameter("scan_range_max_m", 4.0)
        self.declare_parameter("cmd_vel_timeout_s", 0.5)
        self.declare_parameter("start_x", 0.45)
        self.declare_parameter("start_y", 0.45)
        self.declare_parameter("start_yaw", 0.0)

        self._rate = max(1.0, float(self.get_parameter("publish_rate_hz").value))
        self._wheel_separation = float(
            self.get_parameter("wheel_separation_m").value
        )
        self._wheel_radius = float(self.get_parameter("wheel_radius_m").value)
        self._scan_period = max(
            1,
            int(
                self._rate
                / max(0.1, float(self.get_parameter("scan_rate_hz").value))
            ),
        )
        self._scan_beams = int(self.get_parameter("scan_beams").value)
        self._scan_range_max = float(
            self.get_parameter("scan_range_max_m").value
        )
        self._cmd_vel_timeout_ns = int(
            float(self.get_parameter("cmd_vel_timeout_s").value) * 1e9
        )

        self._x = float(self.get_parameter("start_x").value)
        self._y = float(self.get_parameter("start_y").value)
        self._yaw = float(self.get_parameter("start_yaw").value)
        self._linear = 0.0
        self._angular = 0.0
        self._last_cmd_ns = 0
        self._tick = 0
        self._wheel_left_position = 0.0
        self._wheel_right_position = 0.0
        self._joint_positions = {name: 0.0 for name in ARM_JOINTS}
        self._joint_positions[GRIPPER_JOINT] = 0.0

        self._odom_pub = self.create_publisher(Odometry, "/odom", 10)
        self._joint_pub = self.create_publisher(JointState, "/joint_states", 10)
        self._scan_pub = self.create_publisher(LaserScan, "/scan", 10)
        self._tf_broadcaster = TransformBroadcaster(self)

        self.create_subscription(Twist, "/cmd_vel", self._on_cmd_vel, 10)
        self.create_subscription(
            Twist, "/cmd_vel_nav", self._on_cmd_vel, 10
        )
        self.create_subscription(
            Twist, "/cmd_vel_recycle", self._on_cmd_vel, 10
        )
        self._map_pub = self.create_publisher(
            OccupancyGrid,
            "/map",
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.create_timer(1.0, self._publish_map)

        ActionServer(
            self,
            FollowJointTrajectory,
            "/arm_controller/follow_joint_trajectory",
            self._execute_arm,
            goal_callback=self._goal_callback,
        )
        ActionServer(
            self,
            FollowJointTrajectory,
            "/gripper_controller/follow_joint_trajectory",
            self._execute_gripper,
            goal_callback=self._goal_callback,
        )

        self.create_timer(1.0 / self._rate, self._update)
        self.get_logger().info(
            "sim_robot ready (hardware simulator). "
            f"start=({self._x:.2f},{self._y:.2f},{self._yaw:.2f}), "
            f"scan={self._scan_beams} beams"
        )

    def _on_cmd_vel(self, message: Twist) -> None:
        self._linear = float(message.linear.x)
        self._angular = float(message.angular.z)
        self._last_cmd_ns = self.get_clock().now().nanoseconds

    def _goal_callback(self, goal_request) -> GoalResponse:
        self.get_logger().info(
            f"action goal request received: {type(goal_request).__name__}"
        )
        return GoalResponse.ACCEPT

    def _update(self) -> None:
        dt = 1.0 / self._rate
        now_ns = self.get_clock().now().nanoseconds
        if (
            self._last_cmd_ns == 0
            or now_ns - self._last_cmd_ns > self._cmd_vel_timeout_ns
        ):
            self._linear = 0.0
            self._angular = 0.0

        self._x += self._linear * math.cos(self._yaw) * dt
        self._y += self._linear * math.sin(self._yaw) * dt
        self._yaw += self._angular * dt

        half = self._wheel_separation / 2.0
        left = self._linear - self._angular * half
        right = self._linear + self._angular * half
        self._wheel_left_position += left / self._wheel_radius * dt
        self._wheel_right_position += right / self._wheel_radius * dt

        self._publish_odom()
        self._publish_tf()
        self._publish_joint_states()

        self._tick += 1
        if self._tick % self._scan_period == 0:
            self._publish_scan()

    def _publish_odom(self) -> None:
        message = Odometry()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "odom"
        message.child_frame_id = "base_footprint"
        message.pose.pose.position.x = self._x
        message.pose.pose.position.y = self._y
        message.pose.pose.orientation.z = math.sin(self._yaw / 2.0)
        message.pose.pose.orientation.w = math.cos(self._yaw / 2.0)
        message.twist.twist.linear.x = self._linear
        message.twist.twist.angular.z = self._angular
        self._odom_pub.publish(message)

    def _publish_tf(self) -> None:
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = "odom"
        transform.child_frame_id = "base_footprint"
        transform.transform.translation.x = self._x
        transform.transform.translation.y = self._y
        transform.transform.rotation.z = math.sin(self._yaw / 2.0)
        transform.transform.rotation.w = math.cos(self._yaw / 2.0)
        self._tf_broadcaster.sendTransform(transform)

    def _publish_joint_states(self) -> None:
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = [*WHEEL_JOINTS, *ARM_JOINTS, GRIPPER_JOINT]
        message.position = [
            self._wheel_left_position,
            self._wheel_right_position,
            *[self._joint_positions[name] for name in ARM_JOINTS],
            self._joint_positions[GRIPPER_JOINT],
        ]
        message.velocity = [0.0] * len(message.name)
        self._joint_pub.publish(message)

    def _publish_map(self) -> None:
        from .world import MAP_HEIGHT_M, MAP_WIDTH_M, WALL_SEGMENTS
        resolution = 0.05
        width = int(MAP_WIDTH_M / resolution)
        height = int(MAP_HEIGHT_M / resolution)
        message = OccupancyGrid()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "map"
        message.info = MapMetaData()
        message.info.resolution = resolution
        message.info.width = width
        message.info.height = height
        message.info.origin.orientation.w = 1.0
        message.data = [0] * (width * height)
        for (x1, y1), (x2, y2) in WALL_SEGMENTS:
            steps = max(2, int(max(abs(x2 - x1), abs(y2 - y1)) / resolution) + 1)
            for index in range(steps + 1):
                ratio = index / steps
                x = x1 + (x2 - x1) * ratio
                y = y1 + (y2 - y1) * ratio
                cell_x = min(width - 1, max(0, int(x / resolution)))
                cell_y = min(height - 1, max(0, int(y / resolution)))
                message.data[cell_y * width + cell_x] = 100
        self._map_pub.publish(message)

    def _publish_scan(self) -> None:
        message = LaserScan()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_scan"
        message.angle_min = -math.pi
        message.angle_max = math.pi
        message.angle_increment = 2.0 * math.pi / self._scan_beams
        message.range_min = 0.12
        message.range_max = self._scan_range_max
        ranges = []
        for index in range(self._scan_beams):
            angle = message.angle_min + index * message.angle_increment
            ranges.append(
                raycast_distance(
                    self._x,
                    self._y,
                    angle + self._yaw,
                    max_range=self._scan_range_max,
                )
            )
        message.ranges = ranges
        self._scan_pub.publish(message)

    def _apply_trajectory(self, goal_handle) -> FollowJointTrajectory.Result:
        trajectory = goal_handle.request.trajectory
        if trajectory.points:
            final = trajectory.points[-1]
            for name, position in zip(trajectory.joint_names, final.positions):
                if name in self._joint_positions:
                    self._joint_positions[name] = float(position)
        self._publish_joint_states()
        goal_handle.succeed()
        result = FollowJointTrajectory.Result()
        result.error_code = 0  # SUCCESSFUL
        return result

    def _execute_arm(self, goal_handle) -> FollowJointTrajectory.Result:
        return self._apply_trajectory(goal_handle)

    def _execute_gripper(self, goal_handle) -> FollowJointTrajectory.Result:
        return self._apply_trajectory(goal_handle)


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DummyRobot()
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
