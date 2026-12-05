"""공정 상태머신.

ROS와 분리된 순수 Python 모듈이다. 모델·장비 없이 단위 시험할 수 있고,
ROS 노드는 이 클래스만 호출한다.

상태:
    IDLE → SELECT → LOCATE → NAVIGATE → MANIPULATE → VERIFY → DONE
    각 단계 실패/보류 → ABORTED
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class MissionState(str, Enum):
    IDLE = "IDLE"
    SELECT = "SELECT"
    LOCATE = "LOCATE"
    NAVIGATE = "NAVIGATE"
    MANIPULATE = "MANIPULATE"
    VERIFY = "VERIFY"
    DONE = "DONE"
    ABORTED = "ABORTED"


class MissionEvent(str, Enum):
    START = "START"
    SELECTED = "SELECTED"
    DEFERRED = "DEFERRED"
    LOCATED = "LOCATED"
    LOCATION_FAILED = "LOCATION_FAILED"
    NAV_ARRIVED = "NAV_ARRIVED"
    NAV_FAILED = "NAV_FAILED"
    MANIPULATED = "MANIPULATED"
    MANIPULATION_FAILED = "MANIPULATION_FAILED"
    VERIFIED = "VERIFIED"
    VERIFY_FAILED = "VERIFY_FAILED"
    ABORT = "ABORT"


TERMINAL_STATES = {MissionState.DONE, MissionState.ABORTED}

# (현재 상태, 이벤트) → 다음 상태
TRANSITIONS: dict[tuple[MissionState, MissionEvent], MissionState] = {
    (MissionState.IDLE, MissionEvent.START): MissionState.SELECT,
    (MissionState.SELECT, MissionEvent.SELECTED): MissionState.LOCATE,
    (MissionState.SELECT, MissionEvent.DEFERRED): MissionState.ABORTED,
    (MissionState.LOCATE, MissionEvent.LOCATED): MissionState.NAVIGATE,
    (MissionState.LOCATE, MissionEvent.LOCATION_FAILED): MissionState.ABORTED,
    (MissionState.NAVIGATE, MissionEvent.NAV_ARRIVED): MissionState.MANIPULATE,
    (MissionState.NAVIGATE, MissionEvent.NAV_FAILED): MissionState.ABORTED,
    (MissionState.MANIPULATE, MissionEvent.MANIPULATED): MissionState.VERIFY,
    (MissionState.MANIPULATE, MissionEvent.MANIPULATION_FAILED): MissionState.ABORTED,
    (MissionState.VERIFY, MissionEvent.VERIFIED): MissionState.DONE,
    (MissionState.VERIFY, MissionEvent.VERIFY_FAILED): MissionState.ABORTED,
}

ABORT_REASONS = {
    MissionEvent.DEFERRED: "vlm_deferred",
    MissionEvent.LOCATION_FAILED: "location_failed",
    MissionEvent.NAV_FAILED: "navigation_failed",
    MissionEvent.MANIPULATION_FAILED: "manipulation_failed",
    MissionEvent.VERIFY_FAILED: "verification_failed",
    MissionEvent.ABORT: "operator_abort",
}


class InvalidTransition(ValueError):
    """현재 상태에서 허용되지 않는 이벤트."""


@dataclass(frozen=True)
class Transition:
    previous: MissionState
    event: MissionEvent
    current: MissionState
    reason: str
    manual_intervention: bool


class MissionStateMachine:
    """상태 전이와 사유·수동 개입 플래그를 기록한다."""

    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.state = MissionState.IDLE
        self.history: list[Transition] = []
        self.abort_reason = ""
        self.manual_intervention = False
        self.manual_intervention_reason = ""

    @property
    def is_terminal(self) -> bool:
        return self.state in TERMINAL_STATES

    def handle(self, event: MissionEvent, reason: str = "") -> MissionState:
        """이벤트를 적용한다. 허용되지 않으면 InvalidTransition."""
        if self.is_terminal:
            raise InvalidTransition(
                f"terminal state {self.state.value} does not accept {event.value}"
            )

        if event is MissionEvent.ABORT:
            return self._transition(event, MissionState.ABORTED, reason)

        next_state = TRANSITIONS.get((self.state, event))
        if next_state is None:
            raise InvalidTransition(
                f"{self.state.value} does not accept {event.value}"
            )

        if next_state is MissionState.ABORTED:
            reason = reason or ABORT_REASONS.get(event, event.value.lower())
        return self._transition(event, next_state, reason)

    def _transition(
        self, event: MissionEvent, next_state: MissionState, reason: str
    ) -> MissionState:
        previous = self.state
        self.state = next_state
        if next_state is MissionState.ABORTED and not self.abort_reason:
            self.abort_reason = reason or "aborted"
        self.history.append(
            Transition(
                previous=previous,
                event=event,
                current=next_state,
                reason=reason,
                manual_intervention=self.manual_intervention,
            )
        )
        return self.state

    def mark_manual_intervention(self, reason: str) -> None:
        """수동 개입을 기록한다. 상태는 바꾸지 않는다."""
        self.manual_intervention = True
        self.manual_intervention_reason = reason
