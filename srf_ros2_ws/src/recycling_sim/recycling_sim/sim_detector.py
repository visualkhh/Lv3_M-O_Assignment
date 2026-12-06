"""Simulated detector HTTP server.

The real mission posts a multipart image to /detect and expects bounding boxes.
This server answers from the simulated world pose instead of running a model.
It is a test double, not a perception algorithm.
"""

from __future__ import annotations

import json
import math

import numpy as np
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState

from .kinematic_view import ITEM_GEOMETRY, camera_transform
from .world import ITEMS


def _info_from_body(body: bytes) -> dict:
    marker = b'name="info"'
    start = body.find(marker)
    if start < 0:
        return {}
    header_end = body.find(b"\r\n\r\n", start)
    if header_end < 0:
        return {}
    payload_start = header_end + 4
    payload_end = body.find(b"\r\n--", payload_start)
    if payload_end < 0:
        payload_end = len(body)
    try:
        value = json.loads(body[payload_start:payload_end].decode("utf-8"))
        return value if isinstance(value, dict) else {}
    except (UnicodeDecodeError, json.JSONDecodeError):
        return {}


class _Handler(BaseHTTPRequestHandler):
    server: "_Server"

    def log_message(self, format, *args):  # noqa: A002
        pass

    def _send(self, status: int, body: dict) -> None:
        data = json.dumps(body).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):  # noqa: N802
        if self.path.split("?", 1)[0] == "/health":
            self._send(200, {"ok": True})
        else:
            self._send(404, {"ok": False, "error": "not found"})

    def do_POST(self):  # noqa: N802
        if self.path.split("?", 1)[0] != "/detect":
            self._send(404, {"ok": False, "error": "not found"})
            return
        length = int(self.headers.get("Content-Length", "0"))
        body = self.rfile.read(length)
        info = _info_from_body(body)
        self._send(200, self.server.detector.detect(info))


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True

    def __init__(self, address, detector: "SimDetector") -> None:
        self.detector = detector
        super().__init__(address, _Handler)


class SimDetector(Node):
    def __init__(self) -> None:
        super().__init__("sim_detector")
        self.declare_parameter("port", 8768)
        self._x = 0.45
        self._y = 0.45
        self._yaw = 0.0
        self._joints: dict[str, float] = {}
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 10
        )
        self._server = _Server(
            ("0.0.0.0", int(self.get_parameter("port").value)), self
        )
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(
            f"sim_detector HTTP ready on :{self.get_parameter('port').value}"
        )

    def _on_odom(self, message: Odometry) -> None:
        self._x = message.pose.pose.position.x
        self._y = message.pose.pose.position.y
        q = message.pose.pose.orientation
        self._yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )

    def _on_joints(self, message: JointState) -> None:
        self._joints = {
            name: float(position)
            for name, position in zip(message.name, message.position)
        }

    def detect(self, info: dict) -> dict:
        height = int(info.get("height", 360))
        if height >= 480:
            # Pi camera: find a bin. The mission only needs a stable bbox.
            return {
                "ok": True,
                "objects": [
                    {
                        "category": "bin",
                        "label": "can",
                        "bbox": [380, 300, 620, 900],
                    }
                ],
                "tags": [],
            }

        item = ITEMS["can"]
        height_m = ITEM_GEOMETRY["can"][1]
        target = (
            item.pickup_xy[0],
            item.pickup_xy[1],
            height_m / 2.0,
        )
        transform = camera_transform(
            self._x, self._y, self._yaw, self._joints
        )
        rotation = transform[:3, :3]
        position = transform[:3, 3]
        delta = [
            target[0] - position[0],
            target[1] - position[1],
            target[2] - position[2],
        ]
        camera_point = rotation.T @ np.asarray(delta)
        distance = math.sqrt(sum(value * value for value in delta))
        center = 500.0
        width = 140.0
        if camera_point[2] > 0.05:
            horizontal = math.atan2(camera_point[0], camera_point[2])
            center = 500.0 + 500.0 * max(
                -1.0, min(1.0, horizontal / math.radians(30.0))
            )
            width = max(60.0, min(500.0, 180.0 / max(distance, 0.2)))
        x0 = max(0.0, center - width / 2.0)
        x1 = min(1000.0, center + width / 2.0)
        return {
            "ok": True,
            "objects": [
                {
                    "category": "can",
                    "label": "coca_cola_250ml",
                    "bbox": [x0, 220, x1, 780],
                }
            ],
            "tags": [],
        }


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimDetector()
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
