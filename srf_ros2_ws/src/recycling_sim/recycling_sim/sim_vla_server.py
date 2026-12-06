"""Simulated VLA HTTP server.

The mission posts a 29-D state and camera payload to /act and expects an action
chunk. This server returns an OpenMANIPULATOR-X joint proposal whose forward
kinematics put the TCP near the requested target x/y. It is a test double.
"""

from __future__ import annotations

import json
import math
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node


def _tcp(q1: float, q2: float, q3: float, q4: float) -> tuple[float, float]:
    a = math.hypot(0.024, 0.128)
    e0 = math.atan2(0.128, 0.024)
    alpha = e0 - q2
    beta = -(q2 + q3)
    pitch = q2 + q3 + q4
    reach = (
        a * math.cos(alpha)
        + 0.124 * math.cos(beta)
        + 0.126 * math.cos(pitch)
    )
    height = (
        a * math.sin(alpha)
        + 0.124 * math.sin(beta)
        - 0.126 * math.sin(pitch)
    )
    return reach, height


def solve(target: list[float]) -> tuple[float, float, float, float]:
    x, y = float(target[0]), float(target[1])
    q1 = math.atan2(y, x + 0.080)
    want = math.hypot(x + 0.080, y)
    best = (0.0, -0.8, 0.2, 0.5)
    best_error = 1e9
    # Coarse search. The adapter only needs the TCP x/y to agree with the
    # mission's grasp point; z is allowed to differ.
    for q2 in [(-1.4 + 0.1 * i) for i in range(29)]:
        for q3 in [(-1.4 + 0.1 * i) for i in range(29)]:
            for q4 in [(-1.6 + 0.1 * i) for i in range(36)]:
                reach, height = _tcp(q1, q2, q3, q4)
                if height < 0.03 or height > 0.35:
                    continue
                error = abs(reach - want)
                if error < best_error:
                    best_error = error
                    best = (q1, q2, q3, q4)
    return best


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
        if self.path.split("?", 1)[0] != "/act":
            self._send(404, {"ok": False, "error": "not found"})
            return
        length = int(self.headers.get("Content-Length", "0"))
        try:
            request = json.loads(self.rfile.read(length).decode("utf-8"))
            target = request["state"]["target_xyz"]
            q1, q2, q3, q4 = solve(target)
            self._send(
                200,
                {
                    "ok": True,
                    "actions": [
                        [0.0, 0.0, q1, q2, q3, q4, 0.019, 0.0, 1.0]
                    ],
                },
            )
        except (KeyError, TypeError, ValueError, json.JSONDecodeError) as error:
            self._send(400, {"ok": False, "error": str(error)})


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class SimVla(Node):
    def __init__(self) -> None:
        super().__init__("sim_vla")
        self.declare_parameter("port", 8765)
        self._server = _Server(
            ("0.0.0.0", int(self.get_parameter("port").value)), _Handler
        )
        threading.Thread(target=self._server.serve_forever, daemon=True).start()
        self.get_logger().info(
            f"sim_vla HTTP ready on :{self.get_parameter('port').value}"
        )


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SimVla()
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
