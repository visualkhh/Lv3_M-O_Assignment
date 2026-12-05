"""VLA 출력 검사기.

발제문 요구:
    원출력 → 어댑터 변환 → 좌표계·단위·허용 범위 검사 → 유효 후보만 실물 실행
    범위 밖 후보는 로봇에 전송하지 않고 사유를 기록

입력 raw 예:
    {
      "frame_id": "base_link",
      "unit": "m",
      "position": [0.35, 0.02, 0.18],
      "gripper": 1
    }

`position` 대신 `values`를 써도 된다. 모델 원출력은 이 모듈 밖에서 그대로 보존하고,
이 모듈은 검사·변환 결과만 돌려준다.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from enum import Enum
from typing import Any, Mapping, Sequence


class RejectReason(str, Enum):
    MISSING_FIELD = "missing_field"
    INVALID_LENGTH = "invalid_length"
    NON_FINITE_VALUE = "non_finite_value"
    UNSUPPORTED_UNIT = "unsupported_unit"
    FRAME_MISMATCH = "frame_mismatch"
    OUT_OF_BOUNDS = "out_of_bounds"
    STEP_TOO_LARGE = "step_too_large"
    SCHEMA_MISMATCH = "schema_mismatch"
    BASE_NOT_STOPPED = "base_not_stopped"


CARTESIAN_SCHEMA = "cartesian-position-v1"
WAFFLE_SCHEMA = "waffle-twist-joint-position-v1"
WAFFLE_AXIS_NAMES = (
    "linear_m_s",
    "yaw_rad_s",
    "joint1",
    "joint2",
    "joint3",
    "joint4",
    "gripper_left_joint",
)
WAFFLE_AXIS_UNITS = ("m/s", "rad/s", "rad", "rad", "rad", "rad", "m")
WAFFLE_LOW = (
    -0.12,
    -0.65,
    -math.pi * 0.9,
    -math.pi * 0.57,
    -math.pi * 0.3,
    -math.pi * 0.57,
    -0.010,
)
WAFFLE_HIGH = (
    0.12,
    0.65,
    math.pi * 0.9,
    math.pi * 0.5,
    math.pi * 0.44,
    math.pi * 0.65,
    0.019,
)


@dataclass(frozen=True)
class VlaLimits:
    """작업 공간과 단위·프레임 허용 범위 (m 기준)."""

    frame_id: str
    unit: str = "m"
    x_min: float = -0.10
    x_max: float = 0.80
    y_min: float = -0.50
    y_max: float = 0.50
    z_min: float = 0.00
    z_max: float = 1.20
    max_step_m: float | None = 0.15
    allowed_units: tuple[str, ...] = ("m",)
    allow_mm_conversion: bool = True
    require_finite: bool = True

    def __post_init__(self) -> None:
        if self.x_min > self.x_max:
            raise ValueError("x_min must be <= x_max")
        if self.y_min > self.y_max:
            raise ValueError("y_min must be <= y_max")
        if self.z_min > self.z_max:
            raise ValueError("z_min must be <= z_max")
        if self.max_step_m is not None and self.max_step_m <= 0:
            raise ValueError("max_step_m must be positive")


@dataclass(frozen=True)
class ValidationResult:
    accepted: bool
    reason: str
    frame_id: str
    unit: str
    raw_values: tuple[float, float, float] | None
    command_values: tuple[float, float, float] | None

    def as_dict(self) -> dict[str, Any]:
        return {
            "accepted": self.accepted,
            "reason": self.reason,
            "frame_id": self.frame_id,
            "unit": self.unit,
            "raw_values": list(self.raw_values) if self.raw_values else None,
            "command_values": (
                list(self.command_values) if self.command_values else None
            ),
        }


@dataclass(frozen=True)
class WaffleActionLimits:
    """Waffle 7축 행동 계약 (하드웨어 저장소 learning/actions.py 기준)."""

    schema: str = WAFFLE_SCHEMA
    axis_names: tuple[str, ...] = WAFFLE_AXIS_NAMES
    axis_units: tuple[str, ...] = WAFFLE_AXIS_UNITS
    low: tuple[float, ...] = WAFFLE_LOW
    high: tuple[float, ...] = WAFFLE_HIGH
    require_schema: bool = True
    require_base_stop: bool = False
    require_finite: bool = True

    def __post_init__(self) -> None:
        if len(self.axis_names) != 7:
            raise ValueError("axis_names must have 7 entries")
        if len(self.axis_units) != 7:
            raise ValueError("axis_units must have 7 entries")
        if len(self.low) != 7 or len(self.high) != 7:
            raise ValueError("low/high must have 7 entries")
        if any(lo > hi for lo, hi in zip(self.low, self.high)):
            raise ValueError("low must be <= high for every axis")


@dataclass(frozen=True)
class WaffleActionResult:
    accepted: bool
    reason: str
    schema: str
    axis_names: tuple[str, ...]
    axis_units: tuple[str, ...]
    raw_values: tuple[float, ...] | None
    command_values: tuple[float, ...] | None


def _reject_waffle(
    reason: RejectReason,
    limits: WaffleActionLimits,
    raw_values: tuple[float, ...] | None = None,
    detail: str = "",
) -> WaffleActionResult:
    text = reason.value if not detail else f"{reason.value}:{detail}"
    return WaffleActionResult(
        accepted=False,
        reason=text,
        schema=limits.schema,
        axis_names=limits.axis_names,
        axis_units=limits.axis_units,
        raw_values=raw_values,
        command_values=None,
    )


def validate_waffle_action(
    raw: Mapping[str, Any],
    limits: WaffleActionLimits | None = None,
) -> WaffleActionResult:
    """7축 Waffle 행동을 검사한다.

    raw 예:
        {"schema": "waffle-twist-joint-position-v1",
         "values": [0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.005]}
    """
    limits = limits or WaffleActionLimits()
    if not isinstance(raw, Mapping):
        return _reject_waffle(RejectReason.MISSING_FIELD, limits, detail="not_mapping")

    if limits.require_schema:
        schema = str(raw.get("schema", "") or "")
        if schema != limits.schema:
            return _reject_waffle(
                RejectReason.SCHEMA_MISMATCH, limits, detail=schema or "missing"
            )

    values = raw.get("values")
    if values is None:
        values = raw.get("action")
    if values is None:
        return _reject_waffle(RejectReason.MISSING_FIELD, limits, detail="values")

    if isinstance(values, (str, bytes)) or not isinstance(values, Sequence):
        return _reject_waffle(RejectReason.INVALID_LENGTH, limits)
    if len(values) != 7:
        return _reject_waffle(RejectReason.INVALID_LENGTH, limits)

    numbers: list[float] = []
    for value in values:
        if isinstance(value, bool):
            return _reject_waffle(RejectReason.NON_FINITE_VALUE, limits)
        try:
            number = float(value)
        except (TypeError, ValueError):
            return _reject_waffle(RejectReason.NON_FINITE_VALUE, limits)
        numbers.append(number)

    xyz = tuple(numbers)
    if limits.require_finite and not all(math.isfinite(v) for v in xyz):
        return _reject_waffle(RejectReason.NON_FINITE_VALUE, limits, xyz)

    for index, (value, low, high) in enumerate(zip(xyz, limits.low, limits.high)):
        if value < low - 1e-9 or value > high + 1e-9:
            return _reject_waffle(
                RejectReason.OUT_OF_BOUNDS,
                limits,
                xyz,
                detail=limits.axis_names[index],
            )

    if limits.require_base_stop and (
        abs(xyz[0]) > 1e-9 or abs(xyz[1]) > 1e-9
    ):
        return _reject_waffle(RejectReason.BASE_NOT_STOPPED, limits, xyz)

    return WaffleActionResult(
        accepted=True,
        reason="accepted",
        schema=limits.schema,
        axis_names=limits.axis_names,
        axis_units=limits.axis_units,
        raw_values=xyz,
        command_values=xyz,
    )


def _reject(
    reason: RejectReason,
    frame_id: str,
    unit: str,
    raw_values: tuple[float, float, float] | None,
    detail: str = "",
) -> ValidationResult:
    text = reason.value if not detail else f"{reason.value}:{detail}"
    return ValidationResult(
        accepted=False,
        reason=text,
        frame_id=frame_id,
        unit=unit,
        raw_values=raw_values,
        command_values=None,
    )


def _extract_values(raw: Mapping[str, Any]) -> Any:
    if raw.get("position") is not None:
        return raw["position"]
    if raw.get("values") is not None:
        return raw["values"]
    return None


def _to_floats(values: Any) -> tuple[float, float, float] | None:
    if isinstance(values, (str, bytes)) or not isinstance(values, Sequence):
        return None
    if len(values) != 3:
        return None
    numbers = []
    for value in values:
        if isinstance(value, bool):
            return None
        try:
            number = float(value)
        except (TypeError, ValueError):
            return None
        numbers.append(number)
    return numbers[0], numbers[1], numbers[2]


def _within_bounds(
    xyz: tuple[float, float, float], limits: VlaLimits
) -> bool:
    x, y, z = xyz
    return (
        limits.x_min <= x <= limits.x_max
        and limits.y_min <= y <= limits.y_max
        and limits.z_min <= z <= limits.z_max
    )


def _distance(
    a: Sequence[float], b: Sequence[float]
) -> float:
    return math.sqrt(sum((float(lhs) - float(rhs)) ** 2 for lhs, rhs in zip(a, b)))


def validate(
    raw: Mapping[str, Any],
    limits: VlaLimits,
    current_position: Sequence[float] | None = None,
) -> ValidationResult:
    """모델 원출력을 검사한다. 채택해도 실제 전송은 호출자 책임이다."""
    if not isinstance(raw, Mapping):
        return _reject(RejectReason.MISSING_FIELD, "", "", None, "not_mapping")

    frame_id = str(raw.get("frame_id", "") or "")
    unit = str(raw.get("unit", "") or "")

    values = _extract_values(raw)
    if values is None:
        return _reject(RejectReason.MISSING_FIELD, frame_id, unit, None, "position")

    xyz = _to_floats(values)
    if xyz is None:
        return _reject(RejectReason.INVALID_LENGTH, frame_id, unit, None)
    if limits.require_finite and not all(math.isfinite(v) for v in xyz):
        return _reject(RejectReason.NON_FINITE_VALUE, frame_id, unit, xyz)

    if not frame_id:
        return _reject(RejectReason.MISSING_FIELD, frame_id, unit, xyz, "frame_id")
    if not unit:
        return _reject(RejectReason.MISSING_FIELD, frame_id, unit, xyz, "unit")

    if frame_id != limits.frame_id:
        return _reject(RejectReason.FRAME_MISMATCH, frame_id, unit, xyz)

    if unit == limits.unit:
        factor = 1.0
    elif unit == "mm" and "mm" in limits.allowed_units and limits.allow_mm_conversion:
        factor = 0.001
    else:
        return _reject(RejectReason.UNSUPPORTED_UNIT, frame_id, unit, xyz)

    meters = (xyz[0] * factor, xyz[1] * factor, xyz[2] * factor)

    if not _within_bounds(meters, limits):
        return _reject(RejectReason.OUT_OF_BOUNDS, frame_id, unit, xyz)

    if current_position is not None and limits.max_step_m is not None:
        current = _to_floats(current_position)
        if current is None:
            return _reject(RejectReason.MISSING_FIELD, frame_id, unit, xyz, "current_position")
        target_m = meters
        current_m = current
        if _distance(target_m, current_m) > limits.max_step_m + 1e-9:
            return _reject(RejectReason.STEP_TOO_LARGE, frame_id, unit, xyz)

    return ValidationResult(
        accepted=True,
        reason="accepted",
        frame_id=limits.frame_id,
        unit=limits.unit,
        raw_values=xyz,
        command_values=meters,
    )
