"""프로젝트 3 분리수거 미로 — 예시 도면 좌표.

출처: 프로젝트 3 폐배형 분리수거 미로 설치도(예시).
- 원점: 테이프 외곽 왼쪽 아래
- 단위: m (도면은 mm)
- X: 오른쪽, Y: 위
- 전체: 2.4 m × 2.0 m

이 좌표는 **선정 전 참고 예시**다. 실제 추첨된 공통 맵이 다르면
[config/recycling_mission.yaml]과 이 파일을 함께 갱신한다.
"""

from __future__ import annotations

import math

from dataclasses import dataclass


@dataclass(frozen=True)
class PickItem:
    item_id: str
    label: str
    pickup_xy: tuple[float, float]
    bin_id: str


@dataclass(frozen=True)
class Bin:
    bin_id: str
    label: str
    pose_xy: tuple[float, float]
    approach_xy: tuple[float, float]


MAP_WIDTH_M = 2.4
MAP_HEIGHT_M = 2.0
START_POSE = (0.45, 0.45, 0.0)

BIN_WIDTH_M = 0.245
BIN_DEPTH_M = 0.195
BIN_HEIGHT_M = 0.195

ITEMS: dict[str, PickItem] = {
    "can": PickItem(
        item_id="can",
        label="빨간 캔",
        pickup_xy=(0.80, 1.00),  # 수거 1
        bin_id="can_bin",
    ),
    "paper": PickItem(
        item_id="paper",
        label="종이팩",
        pickup_xy=(1.20, 1.45),  # 수거 2
        bin_id="paper_bin",
    ),
    "pet": PickItem(
        item_id="pet",
        label="페트병",
        pickup_xy=(1.30, 0.80),  # 수거 3
        bin_id="pet_bin",
    ),
}

BINS: dict[str, Bin] = {
    "can_bin": Bin(
        bin_id="can_bin",
        label="캔 수거함",
        pose_xy=(2.10, 0.55),
        approach_xy=(1.75, 0.55),
    ),
    "pet_bin": Bin(
        bin_id="pet_bin",
        label="페트병 수거함",
        pose_xy=(2.10, 1.15),
        approach_xy=(1.75, 1.15),
    ),
    "paper_bin": Bin(
        bin_id="paper_bin",
        label="종이팩 수거함",
        pose_xy=(2.10, 1.55),
        approach_xy=(1.75, 1.55),
    ),
}


def get_item(item_id: str) -> PickItem:
    return ITEMS.get(item_id, ITEMS["can"])


def get_bin(bin_id: str) -> Bin:
    return BINS.get(bin_id, BINS["can_bin"])


def item_by_label(label: str) -> PickItem | None:
    for item in ITEMS.values():
        if item.label == label:
            return item
    return None


# 예시 도면의 벽 선분 (m). 외곽 4개 + 내부 칸막이 I1, I2.
WALL_SEGMENTS = [
    ((0.0, 0.0), (MAP_WIDTH_M, 0.0)),
    ((MAP_WIDTH_M, 0.0), (MAP_WIDTH_M, MAP_HEIGHT_M)),
    ((MAP_WIDTH_M, MAP_HEIGHT_M), (0.0, MAP_HEIGHT_M)),
    ((0.0, MAP_HEIGHT_M), (0.0, 0.0)),
    ((1.60, 0.0), (1.60, 0.40)),  # I1
    ((1.20, 1.60), (1.20, 2.00)),  # I2
]


def _bin_segments() -> list[tuple[tuple[float, float], tuple[float, float]]]:
    """수거함 벽. 앞면 턱은 라이다 높이보다 낮아 광선이 지나가고, 뒷벽·옆벽만 걸린다."""
    segments = []
    for bin_info in BINS.values():
        cx, cy = bin_info.pose_xy
        front = cx - BIN_DEPTH_M / 2.0
        back = cx + BIN_DEPTH_M / 2.0
        left = cy - BIN_WIDTH_M / 2.0
        right = cy + BIN_WIDTH_M / 2.0
        segments += [
            ((back, left), (back, right)),
            ((front, left), (back, left)),
            ((front, right), (back, right)),
        ]
    return segments


BIN_SEGMENTS = _bin_segments()


def _cross(ax: float, ay: float, bx: float, by: float) -> float:
    return ax * by - ay * bx


def raycast_distance(
    x: float, y: float, angle: float, max_range: float = 4.0
) -> float:
    """(x, y)에서 angle 방향으로 벽까지 거리. 없으면 max_range."""
    dx = math.cos(angle)
    dy = math.sin(angle)
    best = max_range
    for (x1, y1), (x2, y2) in WALL_SEGMENTS + BIN_SEGMENTS:
        sx = x2 - x1
        sy = y2 - y1
        denominator = _cross(dx, dy, sx, sy)
        if abs(denominator) < 1e-12:
            continue
        qx = x1 - x
        qy = y1 - y
        t = _cross(qx, qy, sx, sy) / denominator
        u = _cross(qx, qy, dx, dy) / denominator
        if t >= 0.0 and 0.0 <= u <= 1.0:
            best = min(best, t)
    return best


def instruction_for(item_id: str) -> str:
    item = get_item(item_id)
    target_bin = get_bin(item.bin_id)
    return f"{item.label}을 {target_bin.label}에 넣어"
