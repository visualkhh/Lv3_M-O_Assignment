"""VLA 검사기 단위 시험 (ROS 불필요)."""

from __future__ import annotations

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from vla_bridge.validator import (  # noqa: E402
    RejectReason,
    VlaLimits,
    WaffleActionLimits,
    validate,
    validate_waffle_action,
)


@pytest.fixture()
def limits() -> VlaLimits:
    return VlaLimits(
        frame_id="base_link",
        unit="m",
        x_min=0.0,
        x_max=0.8,
        y_min=-0.5,
        y_max=0.5,
        z_min=0.0,
        z_max=1.2,
        max_step_m=0.2,
        allowed_units=("m", "mm"),
        allow_mm_conversion=True,
    )


def raw(**overrides):
    base = {
        "frame_id": "base_link",
        "unit": "m",
        "position": [0.3, 0.1, 0.2],
    }
    base.update(overrides)
    return base


def test_accepts_valid_meters(limits: VlaLimits) -> None:
    result = validate(raw(), limits)
    assert result.accepted
    assert result.command_values == (0.3, 0.1, 0.2)
    assert result.reason == "accepted"


def test_accepts_values_alias(limits: VlaLimits) -> None:
    result = validate(raw(position=None, values=[0.3, 0.1, 0.2]), limits)
    assert result.accepted


def test_converts_mm_to_m(limits: VlaLimits) -> None:
    result = validate(raw(unit="mm", position=[300, 100, 200]), limits)
    assert result.accepted
    assert result.raw_values == (300.0, 100.0, 200.0)
    assert result.command_values == pytest.approx((0.3, 0.1, 0.2))
    assert result.unit == "m"


def test_rejects_unsupported_unit(limits: VlaLimits) -> None:
    result = validate(raw(unit="cm", position=[30, 10, 20]), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.UNSUPPORTED_UNIT.value)


def test_rejects_mm_when_conversion_disabled(limits: VlaLimits) -> None:
    disabled = VlaLimits(
        frame_id=limits.frame_id,
        x_min=limits.x_min,
        x_max=limits.x_max,
        y_min=limits.y_min,
        y_max=limits.y_max,
        z_min=limits.z_min,
        z_max=limits.z_max,
        max_step_m=limits.max_step_m,
        allowed_units=("m",),
        allow_mm_conversion=False,
    )
    result = validate(raw(unit="mm", position=[300, 100, 200]), disabled)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.UNSUPPORTED_UNIT.value)


def test_rejects_frame_mismatch(limits: VlaLimits) -> None:
    result = validate(raw(frame_id="camera_link"), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.FRAME_MISMATCH.value)


def test_rejects_missing_frame(limits: VlaLimits) -> None:
    result = validate(raw(frame_id=""), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.MISSING_FIELD.value)


def test_rejects_missing_unit(limits: VlaLimits) -> None:
    result = validate(raw(unit=""), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.MISSING_FIELD.value)


def test_rejects_missing_position(limits: VlaLimits) -> None:
    payload = {"frame_id": "base_link", "unit": "m"}
    result = validate(payload, limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.MISSING_FIELD.value)


def test_rejects_wrong_length(limits: VlaLimits) -> None:
    result = validate(raw(position=[0.3, 0.1]), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.INVALID_LENGTH.value)


def test_rejects_non_finite(limits: VlaLimits) -> None:
    result = validate(raw(position=[0.3, float("nan"), 0.2]), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.NON_FINITE_VALUE.value)


def test_rejects_out_of_bounds(limits: VlaLimits) -> None:
    result = validate(raw(position=[0.9, 0.1, 0.2]), limits)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.OUT_OF_BOUNDS.value)


def test_rejects_step_too_large(limits: VlaLimits) -> None:
    result = validate(raw(position=[0.6, 0.1, 0.2]), limits, current_position=(0.0, 0.0, 0.0))
    assert not result.accepted
    assert result.reason.startswith(RejectReason.STEP_TOO_LARGE.value)


def test_accepts_step_within_limit(limits: VlaLimits) -> None:
    result = validate(raw(position=[0.15, 0.0, 0.0]), limits, current_position=(0.0, 0.0, 0.0))
    assert result.accepted


def test_rejects_non_mapping(limits: VlaLimits) -> None:
    result = validate([], limits)  # type: ignore[arg-type]
    assert not result.accepted
    assert result.reason.startswith(RejectReason.MISSING_FIELD.value)


def test_limits_reject_inverted_bounds() -> None:
    with pytest.raises(ValueError):
        VlaLimits(frame_id="base_link", x_min=1.0, x_max=0.0)


# ---------------------------------------------------------------- waffle action


def waffle_raw(**overrides):
    base = {
        "schema": "waffle-twist-joint-position-v1",
        "values": [0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.005],
    }
    base.update(overrides)
    return base


def test_waffle_action_accepts_valid_vector() -> None:
    result = validate_waffle_action(waffle_raw())
    assert result.accepted
    assert result.schema == "waffle-twist-joint-position-v1"
    assert result.command_values == (0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.005)
    assert result.axis_names[0] == "linear_m_s"
    assert result.axis_units[-1] == "m"


def test_waffle_action_rejects_schema_mismatch() -> None:
    result = validate_waffle_action(waffle_raw(schema="other-schema"))
    assert not result.accepted
    assert result.reason.startswith(RejectReason.SCHEMA_MISMATCH.value)


def test_waffle_action_rejects_missing_schema() -> None:
    payload = waffle_raw()
    payload.pop("schema")
    result = validate_waffle_action(payload)
    assert not result.accepted
    assert result.reason.startswith(RejectReason.SCHEMA_MISMATCH.value)


def test_waffle_action_rejects_wrong_length() -> None:
    result = validate_waffle_action(waffle_raw(values=[0.0] * 6))
    assert not result.accepted
    assert result.reason.startswith(RejectReason.INVALID_LENGTH.value)


def test_waffle_action_rejects_out_of_range_joint() -> None:
    result = validate_waffle_action(
        waffle_raw(values=[0.0, 0.0, 0.1, 0.1, 3.0, 0.1, 0.005])
    )
    assert not result.accepted
    assert result.reason.startswith(RejectReason.OUT_OF_BOUNDS.value)


def test_waffle_action_rejects_out_of_range_gripper() -> None:
    result = validate_waffle_action(
        waffle_raw(values=[0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.5])
    )
    assert not result.accepted
    assert result.reason.startswith(RejectReason.OUT_OF_BOUNDS.value)


def test_waffle_action_rejects_nan() -> None:
    result = validate_waffle_action(
        waffle_raw(values=[0.0, 0.0, float("nan"), 0.1, 0.1, 0.1, 0.005])
    )
    assert not result.accepted
    assert result.reason.startswith(RejectReason.NON_FINITE_VALUE.value)


def test_waffle_action_base_stop_requirement() -> None:
    limits = WaffleActionLimits(require_base_stop=True)
    moving = validate_waffle_action(
        waffle_raw(values=[0.1, 0.0, 0.1, 0.1, 0.1, 0.1, 0.005]), limits
    )
    assert not moving.accepted
    assert moving.reason.startswith(RejectReason.BASE_NOT_STOPPED.value)

    stopped = validate_waffle_action(
        waffle_raw(values=[0.0, 0.0, 0.1, 0.1, 0.1, 0.1, 0.005]), limits
    )
    assert stopped.accepted


def test_waffle_limits_reject_bad_lengths() -> None:
    with pytest.raises(ValueError):
        WaffleActionLimits(axis_names=("a", "b"))
