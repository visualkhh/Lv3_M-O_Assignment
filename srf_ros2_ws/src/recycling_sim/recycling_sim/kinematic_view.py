"""OpenMANIPULATOR-X 운동학 + 손목 카메라 소프트웨어 렌더러.

물리 엔진이 아니다. URDF의 링크 길이와 /joint_states로 카메라 자세를 계산하고,
맵의 벽·물품·수거함을 원근 투영해 "카메라가 보는 화면"을 만든다.

- 로봇이 회전/이동하면 시야도 같이 움직인다.
- joint1~4가 움직이면 손목 카메라 자세도 같이 움직인다.
- 충돌·질량·마찰은 계산하지 않는다. 미션 판단은 여전히 기하학 검출기가 한다.
"""

from __future__ import annotations

import math

import numpy as np
from PIL import Image, ImageDraw

from .world import (
    BIN_DEPTH_M,
    BIN_HEIGHT_M,
    BIN_WIDTH_M,
    BINS,
    ITEMS,
    START_POSE,
    WALL_SEGMENTS,
)

CAMERA_PITCH_RAD = 0.78  # URDF wrist_camera_joint rpy와 같은 값 (~44.7도 아래)
WALL_HEIGHT_M = 0.55

# 바닥에 누운 물품: height = 바닥에서 윗면까지 (원기둥이면 지름). 미션은 윗면이 8 cm
# 보다 낮으면 누운 것으로 보고 3 cm 높이를 쥔다.
ITEM_GEOMETRY = {
    "can": (0.033, 0.066, (214, 64, 58)),
    "paper": (0.030, 0.050, (55, 184, 92)),
    "pet": (0.040, 0.080, (62, 108, 224)),
}
BIN_GEOMETRY = {
    "can_bin": (150, 58, 58),
    "paper_bin": (46, 132, 78),
    "pet_bin": (58, 88, 168),
}


def _translation(x: float, y: float, z: float) -> np.ndarray:
    matrix = np.eye(4)
    matrix[:3, 3] = [x, y, z]
    return matrix


def _rot_x(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]],
        dtype=float,
    )


def _rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]],
        dtype=float,
    )


def _rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array(
        [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]],
        dtype=float,
    )


def forward_kinematics(
    x: float,
    y: float,
    yaw: float,
    joints: dict[str, float],
) -> dict[str, np.ndarray]:
    """map 기준 link5 / camera / end-effector 변환."""
    q1 = float(joints.get("joint1", 0.0))
    q2 = float(joints.get("joint2", 0.0))
    q3 = float(joints.get("joint3", 0.0))
    q4 = float(joints.get("joint4", 0.0))

    transform = _translation(x, y, 0.01) @ _rot_z(yaw)
    transform = transform @ _translation(-0.092, 0.0, 0.091)
    transform = transform @ _translation(0.012, 0.0, 0.017) @ _rot_z(q1)
    transform = transform @ _translation(0.0, 0.0, 0.0595) @ _rot_y(q2)
    transform = transform @ _translation(0.024, 0.0, 0.128) @ _rot_y(q3)
    transform = transform @ _translation(0.124, 0.0, 0.0) @ _rot_y(q4)
    link5 = transform

    camera = (
        link5
        @ _translation(0.06, 0.0, 0.06)
        @ _rot_y(CAMERA_PITCH_RAD)
        @ _rot_z(-math.pi / 2.0)
        @ _rot_x(-math.pi / 2.0)
    )
    end_effector = link5 @ _translation(0.126, 0.0, 0.0)
    return {"link5": link5, "camera": camera, "end_effector": end_effector}


def camera_transform(
    x: float, y: float, yaw: float, joints: dict[str, float]
) -> np.ndarray:
    return forward_kinematics(x, y, yaw, joints)["camera"]


class _Projector:
    def __init__(self, transform: np.ndarray, width: int, height: int, fov_deg: float):
        self.rotation = transform[:3, :3]
        self.position = transform[:3, 3]
        self.width = width
        self.height = height
        self.focal = (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
        self.cx = width / 2.0
        self.cy = height / 2.0
        self.near = 0.04

    def to_camera(self, point) -> np.ndarray:
        return self.rotation.T @ (np.asarray(point, dtype=float) - self.position)

    def project_camera(self, point):
        if point[2] <= self.near:
            return None
        u = self.focal * point[0] / point[2] + self.cx
        v = self.focal * point[1] / point[2] + self.cy
        return (u, v, point[2])

    def project(self, point):
        return self.project_camera(self.to_camera(point))


def _shade(color, factor: float) -> tuple[int, int, int]:
    return tuple(
        max(0, min(255, int(channel * factor))) for channel in color
    )


def _background(projector: _Projector) -> np.ndarray:
    width, height = projector.width, projector.height
    forward = projector.rotation[:, 2]
    horizontal = np.array([forward[0], forward[1], 0.0])
    horizon = height * 0.45
    norm = float(np.linalg.norm(horizontal))
    if norm > 1e-6:
        far = projector.position + horizontal / norm * 1000.0
        far[2] = 0.0
        projected = projector.project(far)
        if projected is not None:
            horizon = max(0.0, min(float(height), projected[1]))

    image = np.zeros((height, width, 3), dtype=np.uint8)
    top_a = np.array([10, 16, 26], dtype=float)
    top_b = np.array([30, 38, 52], dtype=float)
    floor_a = np.array([58, 64, 74], dtype=float)
    floor_b = np.array([39, 43, 51], dtype=float)
    horizon_row = int(round(horizon))
    for row in range(height):
        if row < horizon_row:
            ratio = row / max(1, horizon_row)
            color = top_a + (top_b - top_a) * ratio
        else:
            ratio = (row - horizon_row) / max(1, height - horizon_row)
            color = floor_a + (floor_b - floor_a) * ratio
        image[row, :, :] = color.astype(np.uint8)
    return image


def _wall_polygons() -> list[tuple[list, tuple[int, int, int]]]:
    polygons = []
    for (x1, y1), (x2, y2) in WALL_SEGMENTS:
        polygons.append(
            (
                [
                    (x1, y1, 0.0),
                    (x2, y2, 0.0),
                    (x2, y2, WALL_HEIGHT_M),
                    (x1, y1, WALL_HEIGHT_M),
                ],
                (78, 90, 110),
            )
        )
    return polygons


def _box_polygons(
    transform: np.ndarray,
    low: tuple[float, float, float],
    high: tuple[float, float, float],
    color: tuple[int, int, int],
) -> list[tuple[list, tuple[int, int, int]]]:
    corners = []
    for x in (low[0], high[0]):
        for y in (low[1], high[1]):
            for z in (low[2], high[2]):
                point = transform @ np.array([x, y, z, 1.0])
                corners.append(tuple(point[:3]))
    # corners index: x*4 + y*2 + z
    faces = [
        ((0, 1, 3, 2), 0.72),  # x low
        ((4, 5, 7, 6), 1.0),  # x high
        ((0, 1, 5, 4), 0.82),  # y low
        ((2, 3, 7, 6), 0.9),  # y high
        ((0, 2, 6, 4), 1.12),  # z low
        ((1, 3, 7, 5), 0.68),  # z high
    ]
    return [
        ([corners[index] for index in indices], _shade(color, factor))
        for indices, factor in faces
    ]


def _world_box_polygons(
    center_xy: tuple[float, float],
    width: float,
    depth: float,
    height: float,
    color: tuple[int, int, int],
) -> list[tuple[list, tuple[int, int, int]]]:
    transform = _translation(center_xy[0], center_xy[1], 0.0)
    half_w = width / 2.0
    half_d = depth / 2.0
    return _box_polygons(
        transform, (-half_w, -half_d, 0.0), (half_w, half_d, height), color
    )


def _cylinder_polygons(
    center_xy: tuple[float, float],
    radius: float,
    height: float,
    color: tuple[int, int, int],
) -> list[tuple[list, tuple[int, int, int]]]:
    segments = 14
    ring_low = []
    ring_high = []
    for index in range(segments):
        angle = 2.0 * math.pi * index / segments
        x = center_xy[0] + radius * math.cos(angle)
        y = center_xy[1] + radius * math.sin(angle)
        ring_low.append((x, y, 0.0))
        ring_high.append((x, y, height))

    polygons = []
    for index in range(segments):
        next_index = (index + 1) % segments
        angle = 2.0 * math.pi * (index + 0.5) / segments
        factor = 0.58 + 0.42 * max(0.0, math.cos(angle - 2.4))
        polygons.append(
            (
                [
                    ring_low[index],
                    ring_low[next_index],
                    ring_high[next_index],
                    ring_high[index],
                ],
                _shade(color, factor),
            )
        )
    polygons.append((ring_high, _shade(color, 1.18)))
    return polygons


def _gripper_polygons(
    link5: np.ndarray, joints: dict[str, float]
) -> list[tuple[list, tuple[int, int, int]]]:
    grip = float(joints.get("gripper_left_joint", 0.0))
    polygons = []
    for side in (1.0, -1.0):
        center_y = side * (0.021 + max(0.0, grip))
        polygons.extend(
            _box_polygons(
                link5,
                (0.0617, center_y - 0.005, -0.015),
                (0.1017, center_y + 0.005, 0.015),
                (176, 188, 206),
            )
        )
    return polygons


def pi_transform(x: float, y: float, yaw: float) -> np.ndarray:
    """URDF pi_mount_joint + pi_optical_joint 그대로의 카메라 자세."""
    return (
        _translation(x, y, 0.0)
        @ _rot_z(yaw)
        @ _translation(0.073, -0.011, 0.0468)
        @ _translation(0.003, 0.011, 0.009)
        @ _rot_z(-math.pi / 2.0)
        @ _rot_x(-math.pi / 2.0)
    )


def project_item_box(
    x: float,
    y: float,
    yaw: float,
    joints: dict[str, float],
    item,
    width: int,
    height: int,
    fov_deg: float,
) -> tuple[tuple[float, float, float, float], float] | None:
    """손목 카메라 화면에 물품 원기둥을 투영한 bbox (화소) 와 카메라에서 가운데까지 거리 (m)."""
    transform = forward_kinematics(x, y, yaw, joints)["camera"]
    rotation = transform[:3, :3]
    position = transform[:3, 3]
    radius, item_height, _ = ITEM_GEOMETRY.get(
        item.item_id, (0.035, 0.18, (0, 0, 0))
    )
    focal = (width / 2.0) / math.tan(math.radians(fov_deg) / 2.0)
    us: list[float] = []
    vs: list[float] = []
    for step in range(10):
        angle = 2.0 * math.pi * step / 10.0
        for z in (0.0, item_height):
            point = np.array(
                [
                    item.pickup_xy[0] + radius * math.cos(angle),
                    item.pickup_xy[1] + radius * math.sin(angle),
                    z,
                ]
            )
            optical = rotation.T @ (point - position)
            if optical[2] <= 0.04:
                continue
            us.append(focal * optical[0] / optical[2] + width / 2.0)
            vs.append(focal * optical[1] / optical[2] + height / 2.0)
    if not us:
        return None
    centre = np.array(
        [item.pickup_xy[0], item.pickup_xy[1], item_height / 2.0]
    )
    distance = float((rotation.T @ (centre - position))[2])
    return (min(us), min(vs), max(us), max(vs)), distance


def render_scene(
    x: float,
    y: float,
    yaw: float,
    joints: dict[str, float],
    width: int = 640,
    height: int = 360,
    fov_deg: float = 60.0,
    camera: str = "wrist",
) -> np.ndarray:
    """현재 로봇/관절 상태에서 손목 카메라(또는 Pi) 시야를 그린다."""
    transforms = forward_kinematics(x, y, yaw, joints)
    if camera == "pi":
        projector = _Projector(pi_transform(x, y, yaw), width, height, fov_deg)
    else:
        projector = _Projector(transforms["camera"], width, height, fov_deg)
    image = Image.fromarray(_background(projector))
    draw = ImageDraw.Draw(image)

    # 바닥 그리드
    grid_color = (47, 57, 73)
    for grid_x in np.arange(0.0, 2.4001, 0.2):
        low = projector.project((float(grid_x), 0.0, 0.002))
        high = projector.project((float(grid_x), 2.0, 0.002))
        if low and high:
            draw.line([low[:2], high[:2]], fill=grid_color, width=1)
    for grid_y in np.arange(0.0, 2.0001, 0.2):
        low = projector.project((0.0, float(grid_y), 0.002))
        high = projector.project((2.4, float(grid_y), 0.002))
        if low and high:
            draw.line([low[:2], high[:2]], fill=grid_color, width=1)

    # 시작 위치 표시
    start_points = []
    for index in range(24):
        angle = 2.0 * math.pi * index / 24.0
        point = projector.project(
            (
                START_POSE[0] + 0.12 * math.cos(angle),
                START_POSE[1] + 0.12 * math.sin(angle),
                0.003,
            )
        )
        if point is None:
            start_points = []
            break
        start_points.append(point[:2])
    if len(start_points) > 2:
        draw.line(start_points + [start_points[0]], fill=(120, 132, 152), width=2)

    polygons: list[tuple[float, list, tuple[int, int, int]]] = []
    for points, color in _wall_polygons():
        projected = [projector.project(point) for point in points]
        if any(point is None for point in projected):
            continue
        depth = sum(point[2] for point in projected) / len(projected)
        polygons.append(
            (depth, [point[:2] for point in projected], color)
        )

    for bin_info in BINS.values():
        for points, color in _world_box_polygons(
            bin_info.pose_xy,
            BIN_WIDTH_M,
            BIN_DEPTH_M,
            BIN_HEIGHT_M,
            BIN_GEOMETRY.get(bin_info.bin_id, (110, 120, 138)),
        ):
            projected = [projector.project(point) for point in points]
            if any(point is None for point in projected):
                continue
            depth = sum(point[2] for point in projected) / len(projected)
            polygons.append(
                (depth, [point[:2] for point in projected], color)
            )

    for item in ITEMS.values():
        radius, item_height, color = ITEM_GEOMETRY.get(
            item.item_id, (0.035, 0.18, (180, 180, 180))
        )
        for points, face_color in _cylinder_polygons(
            item.pickup_xy, radius, item_height, color
        ):
            projected = [projector.project(point) for point in points]
            if any(point is None for point in projected):
                continue
            depth = sum(point[2] for point in projected) / len(projected)
            polygons.append(
                (depth, [point[:2] for point in projected], face_color)
            )

    for points, color in _gripper_polygons(transforms["link5"], joints):
        projected = [projector.project(point) for point in points]
        if any(point is None for point in projected):
            continue
        depth = sum(point[2] for point in projected) / len(projected)
        polygons.append((depth, [point[:2] for point in projected], color))

    polygons.sort(key=lambda entry: entry[0], reverse=True)
    for _depth, points, color in polygons:
        draw.polygon(points, fill=color)
        draw.line(points + [points[0]], fill=_shade(color, 0.72), width=1)

    draw.text((12, 10), "KINEMATIC SIM CAM", fill=(168, 182, 202))
    return np.asarray(image, dtype=np.uint8)
