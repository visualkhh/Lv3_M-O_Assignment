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
from std_msgs.msg import String

from .kinematic_view import project_item_box
from .world import (
    BIN_DEPTH_M,
    BIN_HEIGHT_M,
    BIN_WIDTH_M,
    BINS,
    ITEMS,
)

ORDER = ("can", "pet", "paper")
PI_WIDTH = 640.0
PI_HEIGHT = 480.0
PI_HFOV_DEG = 62.2
PI_FOCAL = (PI_WIDTH / 2.0) / math.tan(math.radians(PI_HFOV_DEG) / 2.0)
# URDF pi_mount_joint + pi_optical_joint: base_link -> pi_camera_optical_frame.
PI_ORIGIN_BASE = np.array([0.076, 0.0, 0.0558])
PI_ROTATION_BASE = np.array(
    [[0.0, 0.0, 1.0], [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]]
)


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
        self._placed: set[str] = set()
        self._last_placed = 0
        self._kind = ""
        self._holding = ""
        self._sim_held = ""
        self.create_subscription(Odometry, "/odom", self._on_odom, 10)
        self.create_subscription(String, "sim/held", self._on_sim_held, 10)
        self.create_subscription(
            JointState, "/joint_states", self._on_joints, 10
        )
        self.create_subscription(
            String, "/recycle/status", self._on_status, 10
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

    def _on_status(self, message: String) -> None:
        try:
            status = json.loads(message.data)
        except json.JSONDecodeError:
            return
        self._kind = str(status.get("kind", "") or "")
        self._holding = str(status.get("holding", "") or "")
        placed = int(status.get("placed", 0) or 0)
        if placed > self._last_placed and self._kind:
            self._placed.add(self._kind)
        self._last_placed = placed

    def _on_sim_held(self, message: String) -> None:
        self._sim_held = message.data

    def _available(self) -> list[str]:
        held = self._holding.split("/", 1)[0] if self._holding else ""
        return [
            category
            for category in ORDER
            if category not in self._placed
            and category != held
            and category != self._sim_held
        ]

    def _pi_bin_bbox(self, bin_info) -> list[float] | None:
        """Project the real bin box into the Pi camera. None if out of view."""
        c, s = math.cos(self._yaw), math.sin(self._yaw)
        rotation = np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]]) @ PI_ROTATION_BASE
        origin = np.array(
            [
                self._x + c * PI_ORIGIN_BASE[0],
                self._y + s * PI_ORIGIN_BASE[0],
                PI_ORIGIN_BASE[2],
            ]
        )
        bx, by = bin_info.pose_xy
        centre = np.array([bx, by, BIN_HEIGHT_M / 2.0])
        ahead = rotation.T @ (centre - origin)
        if ahead[2] <= 0.10:
            return None
        half_w = BIN_WIDTH_M / 2.0
        half_d = BIN_DEPTH_M / 2.0
        corners = [
            np.array([bx + dx, by + dy, z])
            for dx in (-half_d, half_d)
            for dy in (-half_w, half_w)
            for z in (0.0, BIN_HEIGHT_M)
        ]
        us: list[float] = []
        vs: list[float] = []
        for corner in corners:
            optical = rotation.T @ (corner - origin)
            if optical[2] <= 0.04:
                continue
            us.append(PI_FOCAL * optical[0] / optical[2] + PI_WIDTH / 2.0)
            vs.append(PI_FOCAL * optical[1] / optical[2] + PI_HEIGHT / 2.0)
        if not us:
            return None
        x0, x1 = min(us), max(us)
        y0, y1 = min(vs), max(vs)
        if x1 < 0.0 or x0 > PI_WIDTH or y1 < 0.0 or y0 > PI_HEIGHT:
            return None
        x0, x1 = max(0.0, x0), min(PI_WIDTH, x1)
        y0, y1 = max(0.0, y0), min(PI_HEIGHT, y1)
        if x1 - x0 < 3.0 or y1 - y0 < 3.0:
            return None
        return [
            x0 / PI_WIDTH * 1000.0,
            y0 / PI_HEIGHT * 1000.0,
            x1 / PI_WIDTH * 1000.0,
            y1 / PI_HEIGHT * 1000.0,
        ]

    def detect(self, info: dict) -> dict:
        height = int(info.get("height", 360))
        if height >= 480:
            objects = []
            for bin_info in BINS.values():
                bbox = self._pi_bin_bbox(bin_info)
                if bbox is None:
                    continue
                label = bin_info.bin_id.removesuffix("_bin")
                objects.append(
                    {"category": "bin", "label": label, "bbox": bbox}
                )
            return {"ok": True, "objects": objects, "tags": []}

        available = self._available()
        if not available:
            return {"ok": True, "objects": [], "tags": []}
        return {
            "ok": True,
            "objects": self._wrist_visible_items(available),
            "tags": [],
        }

    def _wrist_visible_items(self, available: list[str]) -> list[dict]:
        objects = []
        for kind in ORDER:
            if kind not in available:
                continue
            item = ITEMS[kind]
            projected = project_item_box(
                self._x,
                self._y,
                self._yaw,
                self._joints,
                item,
                640,
                360,
                69.0,
            )
            if projected is None:
                continue
            (x0, y0, x1, y1), _ = projected
            if x1 < 0.0 or x0 > 640.0 or y1 < 0.0 or y0 > 360.0:
                continue
            x0, x1 = max(0.0, x0), min(640.0, x1)
            y0, y1 = max(0.0, y0), min(360.0, y1)
            if x1 - x0 < 2.0 or y1 - y0 < 2.0:
                continue
            objects.append(
                {
                    "category": kind,
                    "label": item.label,
                    "bbox": [
                        x0 / 640.0 * 1000.0,
                        y0 / 360.0 * 1000.0,
                        x1 / 640.0 * 1000.0,
                        y1 / 360.0 * 1000.0,
                    ],
                }
            )
        return objects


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
