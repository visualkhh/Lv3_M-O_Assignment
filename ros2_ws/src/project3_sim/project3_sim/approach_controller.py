"""LiDAR + 손목 카메라 접근 제어 (Nav2 미사용).

- pick 단계: 카메라 트래킹 오차로 조향하고, 대상 거리가 IK 가능 거리 이하가
  되면 정지 후 approach_ready=true를 발행한다.
- place 단계: 수거함 접근 pose까지 오도메트리로 주행한다.
- LiDAR 전방이 너무 가까우면 정지·회전해 벽을 피한다.

실제 로봇에서는 `distance <= ik_reach_m` 프록시를 MoveIt IK 조회로 교체한다.
그립은 세로 정렬 후 상단/목(top_neck)을 잡는 전략을 전제로 한다.
"""

from __future__ import annotations

import math
import time

import rclpy
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool

from project3_interfaces.msg import ApproachGoal, TargetDetection

from .world import get_bin, get_item


def _clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def _normalize(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class ApproachController(Node):
    def __init__(self) -> None:
        super().__init__("approach_controller")

        self.declare_parameter("ik_reach_m", 0.32)
        self.declare_parameter("pick_linear_speed", 0.10)
        self.declare_parameter("place_linear_speed", 0.12)
        self.declare_parameter("max_angular_speed", 0.8)
        self.declare_parameter("center_tolerance", 0.20)
        self.declare_parameter("place_tolerance_m", 0.10)
        self.declare_parameter("lidar_stop_m", 0.18)
        self.declare_parameter("lidar_front_half_angle_deg", 20.0)
        self.declare_parameter("timeout_s", 60.0)
        self.declare_parameter("control_rate_hz", 10.0)
        self.declare_parameter("camera_search_angular", 0.35)
        self.declare_parameter("coarse_stop_distance_m", 0.42)

        self._ik_reach = float(self.get_parameter("ik_reach_m").value)
        self._pick_speed = float(
            self.get_parameter("pick_linear_speed").value
        )
        self._place_speed = float(
            self.get_parameter("place_linear_speed").value
        )
        self._max_angular = float(
            self.get_parameter("max_angular_speed").value
        )
        self._center_tolerance = float(
            self.get_parameter("center_tolerance").value
        )
        self._place_tolerance = float(
            self.get_parameter("place_tolerance_m").value
        )
        self._lidar_stop = float(self.get_parameter("lidar_stop_m").value)
        self._front_half_angle = math.radians(
            float(self.get_parameter("lidar_front_half_angle_deg").value)
        )
        self._timeout = float(self.get_parameter("timeout_s").value)
        self._search_angular = float(
            self.get_parameter("camera_search_angular").value
        )
        self._coarse_stop = float(
            self.get_parameter("coarse_stop_distance_m").value
        )
        rate = max(1.0, float(self.get_parameter("control_rate_hz").value))

        self._phase = ""
        self._round_id = ""
        self._item_id = ""
        self._goal_pose: PoseStamped | None = None
        self._active = False
        self._ready_published = False
        self._started_at = 0.0

        self._x = 0.0
        self._y = 0.0
        self._yaw = 0.0
        self._scan: LaserScan | None = None
        self._detection: TargetDetection | None = None
        self._bin_detection_supported = False

        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )
        self.create_subscription(
            TargetDetection,
            "/project3/target_detection",
            self._on_detection,
            10,
        )
        self.create_subscription(LaserScan, "/scan", self._on_scan, 10)
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)

        self._cmd_pub = self.create_publisher(TwistStamped, "/cmd_vel", 10)
        self._ready_pub = self.create_publisher(
            Bool, "/project3/approach_ready", 10
        )
        self._place_confirmed_pub = self.create_publisher(
            Bool, "/project3/place_confirmed", 10
        )
        self.create_timer(1.0 / rate, self._control)
        self.get_logger().info(
            "approach_controller ready (no Nav2; LiDAR + wrist camera). "
            f"ik_reach={self._ik_reach} m"
        )

    # -------------------------------------------------------------- callbacks

    def _on_goal(self, message: ApproachGoal) -> None:
        self._phase = message.phase
        self._round_id = message.round_id
        self._item_id = message.item_id
        self._goal_pose = message.target_pose
        self._active = True
        self._ready_published = False
        self._started_at = time.monotonic()
        self.get_logger().info(
            f"approach goal: phase={self._phase} "
            f"round={self._round_id} item={message.item_id} "
            f"target=({message.target_pose.pose.position.x:.3f}, "
            f"{message.target_pose.pose.position.y:.3f})"
        )

    def _on_detection(self, message: TargetDetection) -> None:
        self._detection = message
        if message.target_kind == "bin":
            self._bin_detection_supported = True

    def _on_scan(self, message: LaserScan) -> None:
        self._scan = message

    def _on_odom(self, message: Odometry) -> None:
        self._x = message.pose.pose.position.x
        self._y = message.pose.pose.position.y
        q = message.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    # --------------------------------------------------------------- control

    def _control(self) -> None:
        if not self._active or self._ready_published:
            self._publish_cmd(0.0, 0.0)
            return

        if time.monotonic() - self._started_at > self._timeout:
            self.get_logger().error("approach timeout")
            self._finish(False)
            return

        front = self._front_range()
        if front < self._lidar_stop:
            # 벽이 가까우면 정지하고 열린 쪽으로 회전한다.
            left = self._sector_min(-self._front_half_angle, 0.0)
            right = self._sector_min(0.0, self._front_half_angle)
            direction = 1.0 if left >= right else -1.0
            self._publish_cmd(0.0, direction * self._max_angular)
            self.get_logger().warning(
                f"LiDAR stop: front={front:.2f} m; rotating away"
            )
            return

        if self._phase == "pick":
            self._control_pick()
        elif self._phase in ("place", "home"):
            self._control_place()
        else:
            self.get_logger().warning(f"unknown approach phase {self._phase!r}")
            self._finish(False)

    def _control_pick(self) -> None:
        detection = self._detection
        visible = (
            detection is not None
            and detection.visible
            and detection.round_id == self._round_id
        )
        if not visible:
            # 화면에 없으면 목표 좌표로 거칠게 접근한 뒤 visual servo로 넘긴다.
            if self._goal_pose is not None:
                dx = self._goal_pose.pose.position.x - self._x
                dy = self._goal_pose.pose.position.y - self._y
                distance = math.hypot(dx, dy)
                if distance > self._coarse_stop:
                    bearing = _normalize(math.atan2(dy, dx) - self._yaw)
                    angular = _clamp(
                        1.0 * bearing, -self._max_angular, self._max_angular
                    )
                    if abs(bearing) > 0.6:
                        self._publish_cmd(0.0, angular)
                    else:
                        self._publish_cmd(self._pick_speed, angular)
                    self.get_logger().info(
                        f"pick: coarse approach dist={distance:.2f} "
                        f"bearing={bearing:.2f}",
                        throttle_duration_sec=2.0,
                    )
                    return
            # 목표 근처인데도 안 보이면 제자리에서 천천히 찾는다.
            self._publish_cmd(0.0, self._search_angular)
            self.get_logger().info(
                "pick: target not visible; searching",
                throttle_duration_sec=2.0,
            )
            return

        error = float(detection.center_x_norm)
        angular = _clamp(-1.2 * error, -self._max_angular, self._max_angular)

        if abs(error) > self._center_tolerance:
            self._publish_cmd(0.0, angular)
            return

        if detection.distance_m <= self._ik_reach:
            self._publish_cmd(0.0, 0.0)
            self.get_logger().info(
                "IK reach proxy satisfied: "
                f"distance={detection.distance_m:.3f} m, "
                f"grasp_part={detection.grasp_part}"
            )
            self._finish(True)
            return

        self._publish_cmd(self._pick_speed, angular)
        self.get_logger().info(
            f"pick: center={error:.3f} dist={detection.distance_m:.3f} "
            f"cmd=({self._pick_speed:.2f},{angular:.2f})",
            throttle_duration_sec=5.0,
        )

    def _control_place(self) -> None:
        if self._goal_pose is None:
            self._finish(False)
            return
        dx = self._goal_pose.pose.position.x - self._x
        dy = self._goal_pose.pose.position.y - self._y
        distance = math.hypot(dx, dy)
        if distance <= self._place_tolerance:
            if self._phase == "home":
                self._publish_cmd(0.0, 0.0)
                self.get_logger().info(
                    f"home reached: distance={distance:.3f} m"
                )
                self._finish(True)
                return

            # place: 수거함을 실제로 보고 확인한 뒤 접근 완료로 넘긴다.
            if not self._bin_detection_supported:
                self._publish_cmd(0.0, 0.0)
                self.get_logger().warning(
                    "place: bin detector unavailable; map fallback"
                )
                self._finish(True)
                return

            bin_detection = self._bin_seen()
            if bin_detection is None:
                # 알려진 수거함 방향으로 돌려 시야에 넣는다.
                item = get_item(self._item_id)
                bin_info = get_bin(item.bin_id)
                bearing = _normalize(
                    math.atan2(
                        bin_info.pose_xy[1] - self._y,
                        bin_info.pose_xy[0] - self._x,
                    )
                    - self._yaw
                )
                angular = _clamp(
                    0.8 * bearing, -self._max_angular, self._max_angular
                )
                self._publish_cmd(0.0, angular)
                self.get_logger().info(
                    f"place: bin not visible; turning bearing={bearing:.2f} "
                    f"pos=({self._x:.2f},{self._y:.2f}) yaw={self._yaw:.2f}",
                    throttle_duration_sec=2.0,
                )
                return

            error = float(bin_detection.center_x_norm)
            if abs(error) > 0.25:
                angular = _clamp(
                    -1.2 * error, -self._max_angular, self._max_angular
                )
                self._publish_cmd(0.0, angular)
                self.get_logger().info(
                    f"place: centering bin={bin_detection.item_id} "
                    f"error={error:.2f}",
                    throttle_duration_sec=2.0,
                )
                return

            self._publish_cmd(0.0, 0.0)
            self.get_logger().info(
                f"place: bin visually confirmed={bin_detection.item_id} "
                f"distance={bin_detection.distance_m:.3f} m"
            )
            self._finish(True)
            return

        bearing = _normalize(math.atan2(dy, dx) - self._yaw)
        angular = _clamp(0.8 * bearing, -self._max_angular, self._max_angular)
        if abs(bearing) > 0.6:
            self._publish_cmd(0.0, angular)
        else:
            self._publish_cmd(self._place_speed, angular)

    def _bin_seen(self) -> TargetDetection | None:
        detection = self._detection
        if detection is None or not detection.visible:
            return None
        if detection.target_kind != "bin":
            return None
        if detection.round_id != self._round_id:
            return None
        if detection.item_id != get_item(self._item_id).bin_id:
            return None
        return detection

    def _finish(self, success: bool) -> None:
        self._publish_cmd(0.0, 0.0)
        if self._phase == "place":
            confirmed = Bool()
            confirmed.data = bool(success)
            self._place_confirmed_pub.publish(confirmed)
        message = Bool()
        message.data = success
        self._ready_pub.publish(message)
        self._ready_published = True
        self._active = False
        self.get_logger().info(f"approach_ready <- {success}")

    def _publish_cmd(self, linear: float, angular: float) -> None:
        message = TwistStamped()
        message.header.stamp = self.get_clock().now().to_msg()
        message.header.frame_id = "base_link"
        message.twist.linear.x = float(linear)
        message.twist.angular.z = float(angular)
        self._cmd_pub.publish(message)

    def _front_range(self) -> float:
        return self._sector_min(-self._front_half_angle, self._front_half_angle)

    def _sector_min(self, angle_min: float, angle_max: float) -> float:
        if self._scan is None or not self._scan.ranges:
            return self._scan_range_max()
        best = self._scan_range_max()
        for index, value in enumerate(self._scan.ranges):
            angle = self._scan.angle_min + index * self._scan.angle_increment
            if angle_min <= angle <= angle_max and math.isfinite(value):
                if value >= self._scan.range_min:
                    best = min(best, value)
        return best

    def _scan_range_max(self) -> float:
        return self._scan.range_max if self._scan is not None else 4.0


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ApproachController()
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
