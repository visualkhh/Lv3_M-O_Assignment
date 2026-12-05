"""상태머신 단위 시험 (ROS 불필요)."""

from __future__ import annotations

import pathlib
import sys

import pytest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[1]))

from mission_manager.state_machine import (  # noqa: E402
    InvalidTransition,
    MissionEvent,
    MissionState,
    MissionStateMachine,
)


def test_starts_idle() -> None:
    machine = MissionStateMachine()
    assert machine.state is MissionState.IDLE
    assert machine.history == []


def test_happy_path() -> None:
    machine = MissionStateMachine()
    sequence = [
        (MissionEvent.START, MissionState.SELECT),
        (MissionEvent.SELECTED, MissionState.LOCATE),
        (MissionEvent.LOCATED, MissionState.NAVIGATE),
        (MissionEvent.NAV_ARRIVED, MissionState.MANIPULATE),
        (MissionEvent.MANIPULATED, MissionState.VERIFY),
        (MissionEvent.VERIFIED, MissionState.DONE),
    ]
    for event, expected in sequence:
        assert machine.handle(event) is expected
    assert len(machine.history) == len(sequence)


def test_deferred_aborts_and_blocks_followup() -> None:
    machine = MissionStateMachine()
    machine.handle(MissionEvent.START)
    assert machine.handle(MissionEvent.DEFERRED, "ambiguous") is MissionState.ABORTED
    assert machine.abort_reason == "ambiguous"
    with pytest.raises(InvalidTransition):
        machine.handle(MissionEvent.SELECTED)


@pytest.mark.parametrize(
    ("event", "expected_reason"),
    [
        (MissionEvent.LOCATION_FAILED, "location_failed"),
        (MissionEvent.NAV_FAILED, "navigation_failed"),
        (MissionEvent.MANIPULATION_FAILED, "manipulation_failed"),
        (MissionEvent.VERIFY_FAILED, "verification_failed"),
    ],
)
def test_failure_events_abort(event: MissionEvent, expected_reason: str) -> None:
    setup = {
        MissionEvent.LOCATION_FAILED: [MissionEvent.START, MissionEvent.SELECTED],
        MissionEvent.NAV_FAILED: [
            MissionEvent.START,
            MissionEvent.SELECTED,
            MissionEvent.LOCATED,
        ],
        MissionEvent.MANIPULATION_FAILED: [
            MissionEvent.START,
            MissionEvent.SELECTED,
            MissionEvent.LOCATED,
            MissionEvent.NAV_ARRIVED,
        ],
        MissionEvent.VERIFY_FAILED: [
            MissionEvent.START,
            MissionEvent.SELECTED,
            MissionEvent.LOCATED,
            MissionEvent.NAV_ARRIVED,
            MissionEvent.MANIPULATED,
        ],
    }
    machine = MissionStateMachine()
    for prior in setup[event]:
        machine.handle(prior)
    assert machine.handle(event) is MissionState.ABORTED
    assert machine.abort_reason == expected_reason


def test_abort_from_each_active_state() -> None:
    paths = {
        MissionState.IDLE: [],
        MissionState.SELECT: [MissionEvent.START],
        MissionState.LOCATE: [MissionEvent.START, MissionEvent.SELECTED],
        MissionState.NAVIGATE: [
            MissionEvent.START,
            MissionEvent.SELECTED,
            MissionEvent.LOCATED,
        ],
        MissionState.MANIPULATE: [
            MissionEvent.START,
            MissionEvent.SELECTED,
            MissionEvent.LOCATED,
            MissionEvent.NAV_ARRIVED,
        ],
        MissionState.VERIFY: [
            MissionEvent.START,
            MissionEvent.SELECTED,
            MissionEvent.LOCATED,
            MissionEvent.NAV_ARRIVED,
            MissionEvent.MANIPULATED,
        ],
    }
    for expected_state, events in paths.items():
        machine = MissionStateMachine()
        for event in events:
            machine.handle(event)
        assert machine.state is expected_state
        assert machine.handle(MissionEvent.ABORT, "operator_abort") is MissionState.ABORTED


def test_invalid_event_raises() -> None:
    machine = MissionStateMachine()
    with pytest.raises(InvalidTransition):
        machine.handle(MissionEvent.VERIFIED)
    machine.handle(MissionEvent.START)
    with pytest.raises(InvalidTransition):
        machine.handle(MissionEvent.NAV_ARRIVED)


def test_terminal_state_rejects_events() -> None:
    machine = MissionStateMachine()
    machine.handle(MissionEvent.ABORT)
    assert machine.is_terminal
    with pytest.raises(InvalidTransition):
        machine.handle(MissionEvent.START)


def test_manual_intervention_is_recorded_not_transitioned() -> None:
    machine = MissionStateMachine()
    machine.handle(MissionEvent.START)
    machine.mark_manual_intervention("operator picked target")
    assert machine.state is MissionState.SELECT
    assert machine.manual_intervention is True
    machine.handle(MissionEvent.SELECTED)
    assert machine.history[-1].manual_intervention is True


def test_reset_clears_history_and_flags() -> None:
    machine = MissionStateMachine()
    machine.handle(MissionEvent.START)
    machine.mark_manual_intervention("test")
    machine.reset()
    assert machine.state is MissionState.IDLE
    assert machine.history == []
    assert machine.manual_intervention is False
    assert machine.abort_reason == ""
