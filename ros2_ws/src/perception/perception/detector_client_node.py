"""우리 AI 자산(ai/detector)의 HTTP 검출기를 ROS 2로 연결하는 노드.

- 입력: /camera/color/image_raw, /camera/depth/image_rect_raw,
        /camera/color/camera_info, /project3/approach_goal
- 검출: ai/detector/server.py의 POST /detect (r4 ONNX)
- 출력: /project3/target_detection (project3_interfaces/TargetDetection)

검출기 서버는 별도 프로세스로 둔다:
    ai/.venv/bin/python ai/detector/server.py --onnx ai/assets/detector/r4 --host 0.0.0.0 --port 8768

Docker에서 호스트 서버를 쓸 때:
    ros2 run perception detector_client --ros-args -p detector_url:=http://host.docker.internal:8768/detect
"""

from __future__ import annotations

import base64
import io
import json
import threading
import urllib.error
import urllib.request

import numpy as np
import rclpy
from PIL import Image as PilImage
from rclpy.node import Node
from sensor_msgs.msg import CameraInfo, Image

from project3_interfaces.msg import ApproachGoal, TargetDetection


class DetectorClient(Node):
    def __init__(self) -> None:
        super().__init__("detector_client")

        self.declare_parameter("detector_url", "http://127.0.0.1:8768/detect")
        self.declare_parameter("timeout_s", 5.0)
        self.declare_parameter("min_bbox_width", 0.005)
        self.declare_parameter("grasp_z_m", 0.18)
        self.declare_parameter("image_encoding", "jpeg")
        self.declare_parameter("jpeg_quality", 80)

        self._url = str(self.get_parameter("detector_url").value)
        self._timeout = float(self.get_parameter("timeout_s").value)
        self._min_bbox_width = float(
            self.get_parameter("min_bbox_width").value
        )
        self._grasp_z = float(self.get_parameter("grasp_z_m").value)
        self._image_encoding = str(self.get_parameter("image_encoding").value)
        self._jpeg_quality = int(self.get_parameter("jpeg_quality").value)

        self._round_id = ""
        self._target_item = ""
        self._phase = ""
        self._busy = False
        self._lock = threading.Lock()

        self._color: Image | None = None
        self._depth: Image | None = None
        self._camera_info: CameraInfo | None = None

        self._publisher = self.create_publisher(
            TargetDetection, "/project3/target_detection", 10
        )
        self.create_subscription(
            Image, "/camera/color/image_raw", self._on_color, 10
        )
        self.create_subscription(
            Image,
            "/camera/depth/image_rect_raw",
            self._on_depth,
            10,
        )
        self.create_subscription(
            CameraInfo, "/camera/color/camera_info", self._on_info, 10
        )
        self.create_subscription(
            ApproachGoal, "/project3/approach_goal", self._on_goal, 10
        )

        self.get_logger().info(
            f"detector_client ready (r4 HTTP: {self._url})"
        )

    # -------------------------------------------------------------- callbacks

    def _on_goal(self, message: ApproachGoal) -> None:
        self._round_id = message.round_id
        self._target_item = message.item_id
        self._phase = message.phase
        if message.phase != "pick":
            self._target_item = ""

    def _on_depth(self, message: Image) -> None:
        self._depth = message

    def _on_info(self, message: CameraInfo) -> None:
        self._camera_info = message

    def _on_color(self, message: Image) -> None:
        self._color = message
        if not self._target_item or self._phase != "pick":
            return
        with self._lock:
            if self._busy:
                return
            self._busy = True
        threading.Thread(
            target=self._detect, args=(message,), daemon=True
        ).start()

    # --------------------------------------------------------------- detector

    def _detect(self, color: Image) -> None:
        try:
            items = self._request(color)
            if items is None:
                return
            candidates = [
                item
                for item in items
                if item.get("category") == self._target_item
            ]
            candidates = [
                item
                for item in candidates
                if self._bbox_width(item) >= self._min_bbox_width
            ]
            if not candidates:
                self._publish_visible_false(color, "detector_no_target")
                return
            target = max(candidates, key=self._bbox_area)
            self._publish_detection(color, target)
        except Exception as error:  # noqa: BLE001
            self.get_logger().warning(f"detector request failed: {error}")
        finally:
            with self._lock:
                self._busy = False

    def _request(self, color: Image) -> list[dict] | None:
        image_bytes = bytes(color.data)
        encoding = color.encoding
        if self._image_encoding == "jpeg" and color.encoding in ("rgb8", "bgr8"):
            array = np.frombuffer(image_bytes, dtype=np.uint8).reshape(
                color.height, color.width, 3
            )
            if color.encoding == "bgr8":
                array = array[:, :, ::-1]
            buffer = io.BytesIO()
            PilImage.fromarray(array).save(
                buffer, format="JPEG", quality=self._jpeg_quality
            )
            image_bytes = buffer.getvalue()
            encoding = "jpeg"
        payload = {
            "image_b64": base64.b64encode(image_bytes).decode("ascii"),
            "encoding": encoding,
            "width": int(color.width),
            "height": int(color.height),
        }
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
            self.get_logger().warning(f"detector server unavailable: {error}")
            return None
        if not body.get("ok"):
            self.get_logger().warning(f"detector error: {body.get('error')}")
            return None
        return list(body.get("objects", []))

    @staticmethod
    def _bbox_width(item: dict) -> float:
        box = item.get("bbox") or [0, 0, 0, 0]
        return max(0.0, float(box[2]) - float(box[0])) / 1000.0

    @staticmethod
    def _bbox_area(item: dict) -> float:
        box = item.get("bbox") or [0, 0, 0, 0]
        return max(0.0, float(box[2]) - float(box[0])) * max(
            0.0, float(box[3]) - float(box[1])
        )

    # ---------------------------------------------------------------- publish

    def _publish_visible_false(self, color: Image, reason: str) -> None:
        message = TargetDetection()
        message.header.stamp = color.header.stamp
        message.header.frame_id = color.header.frame_id
        message.round_id = self._round_id
        message.item_id = self._target_item
        message.target_kind = "item"
        message.visible = False
        message.confidence = 0.0
        message.grasp_part = "top_neck"
        message.grasp_z_m = self._grasp_z
        self._publisher.publish(message)
        self.get_logger().info(
            f"no detection for item={self._target_item} ({reason})"
        )

    def _publish_detection(self, color: Image, item: dict) -> None:
        box = item.get("bbox") or [0, 0, 0, 0]
        x0, y0, x1, y1 = (float(value) for value in box)
        center_x = (x0 + x1) / 2.0
        center_y = (y0 + y1) / 2.0
        center_x_norm = max(-1.0, min(1.0, (center_x / 500.0) - 1.0))
        width_norm = max(0.0, (x1 - x0) / 1000.0)
        distance = self._depth_at(center_x / 1000.0, center_y / 1000.0)

        message = TargetDetection()
        message.header.stamp = color.header.stamp
        message.header.frame_id = color.header.frame_id
        message.round_id = self._round_id
        message.item_id = self._target_item
        message.target_kind = "item"
        message.visible = distance is not None
        message.center_x_norm = float(center_x_norm)
        message.bbox_width_norm = float(width_norm)
        message.distance_m = float(distance) if distance is not None else 0.0
        message.confidence = 1.0
        message.grasp_part = "top_neck"
        message.grasp_z_m = self._grasp_z
        self._publisher.publish(message)
        self.get_logger().info(
            f"detection item={message.item_id} center={center_x_norm:.3f} "
            f"width={width_norm:.3f} dist={distance} round={message.round_id}"
        )
        if distance is None:
            self.get_logger().warning("detected target but no valid depth")

    def _depth_at(self, u_norm: float, v_norm: float) -> float | None:
        depth = self._depth
        if depth is None or depth.width == 0 or depth.height == 0:
            return None
        u = min(depth.width - 1, max(0, int(u_norm * depth.width)))
        v = min(depth.height - 1, max(0, int(v_norm * depth.height)))
        encoding = depth.encoding.lower()
        try:
            if encoding in ("16uc1", "mono16"):
                row = np.frombuffer(
                    depth.data, dtype=np.uint16
                ).reshape(depth.height, depth.step // 2)
                value = float(row[v, u]) / 1000.0
            elif encoding in ("32fc1", "32fc"):
                row = np.frombuffer(
                    depth.data, dtype=np.float32
                ).reshape(depth.height, depth.step // 4)
                value = float(row[v, u])
            else:
                return None
        except (ValueError, IndexError):
            return None
        if value <= 0.0 or value > 10.0:
            return None
        return value


def main(args=None) -> None:
    rclpy.init(args=args)
    node = DetectorClient()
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
