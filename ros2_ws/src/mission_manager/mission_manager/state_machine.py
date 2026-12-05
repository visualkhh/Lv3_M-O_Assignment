"""분리수거 공정 상태머신.

ROS와 분리된 순수 Python 모듈이다. 모델·장비 없이 단위 시험할 수 있고,
ROS 노드는 이 클래스만 호출한다.

Nav2를 사용하지 않는 흐름:
    IDLE → SELECT → LOCATE
         → APPROACH_PICK → PICK
         → INSPECT
         → APPROACH_PLACE → PLACE
         → VERIFY → DONE

- APPROACH_PICK: LiDAR로 벽을 피하고 손목 카메라로 대상을 트래킹하며
  IK가 가능한 거리까지 접근한다.
- INSPECT: 집은 물품을 카메라로 검수한다.
- APPROACH_PLACE: 수거함 위치까지 LiDAR/오도메트리로 접근한다.
- 각 단계 실패/보류 → ABORTED
"""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum


class MissionState(str, Enum):
    IDLE = "IDLE"
    SELECT = "SELECT"
    LOCATE = "LOCATE"
    APPROACH_PICK = "APPROACH_PICK"
    PICK = "PICK"
    INSPECT = "INSPECT"
    APPROACH_PLACE = "APPROACH_PLACE"
    PLACE = "PLACE"
    VERIFY = "VERIFY"
    DONE = "DONE"
    ABORTED = "ABORTED"


class MissionEvent(str, Enum):
    START = "START"
    SELECTED = "SELECTED"
    DEFERRED = "DEFERRED"
    LOCATED = "LOCATED"
    LOCATION_FAILED = "LOCATION_FAILED"
    APPROACH_READY = "APPROACH_READY"
    APPROACH_FAILED = "APPROACH_FAILED"
    MANIPULATED = "MANIPULATED"
    MANIPULATION_FAILED = "MANIPULATION_FAILED"
    INSPECTED = "INSPECTED"
    INSPECTION_FAILED = "INSPECTION_FAILED"
    VERIFIED = "VERIFIED"
    VERIFY_FAILED = "VERIFY_FAILED"
    ABORT = "ABORT"


TERMINAL_STATES = {MissionState.DONE, MissionState.ABORTED}

ACTIVE_STATES = {
    MissionState.IDLE,
    MissionState.SELECT,
    MissionState.LOCATE,
    MissionState.APPROACH_PICK,
    MissionState.PICK,
    MissionState.INSPECT,
    MissionState.APPROACH_PLACE,
    MissionState.PLACE,
    MissionState.VERIFY,
}

# (현재 상태, 이벤트) → 다음 상태
TRANSITIONS: dict[tuple[MissionState, MissionEvent], MissionState] = {
    (MissionState.IDLE, MissionEvent.START): MissionState.SELECT,
    (MissionState.SELECT, MissionEvent.SELECTED): MissionState.LOCATE,
    (MissionState.SELECT, MissionEvent.DEFERRED): MissionState.ABORTED,
    (MissionState.LOCATE, MissionEvent.LOCATED): MissionState.APPROACH_PICK,
    (MissionState.LOCATE, MissionEvent.LOCATION_FAILED): MissionState.ABORTED,
    (MissionState.APPROACH_PICK, MissionEvent.APPROACH_READY): MissionState.PICK,
    (MissionState.APPROACH_PICK, MissionEvent.APPROACH_FAILED): MissionState.ABORTED,
    (MissionState.PICK, MissionEvent.MANIPULATED): MissionState.INSPECT,
    (MissionState.PICK, MissionEvent.MANIPULATION_FAILED): MissionState.ABORTED,
    (MissionState.INSPECT, MissionEvent.INSPECTED): MissionState.APPROACH_PLACE,
    (MissionState.INSPECT, MissionEvent.INSPECTION_FAILED): MissionState.ABORTED,
    (MissionState.APPROACH_PLACE, MissionEvent.APPROACH_READY): MissionState.PLACE,
    (MissionState.APPROACH_PLACE, MissionEvent.APPROACH_FAILED): MissionState.ABORTED,
    (MissionState.PLACE, MissionEvent.MANIPULATED): MissionState.VERIFY,
    (MissionState.PLACE, MissionEvent.MANIPULATION_FAILED): MissionState.ABORTED,
    (MissionState.VERIFY, MissionEvent.VERIFIED): MissionState.DONE,
    (MissionState.VERIFY, MissionEvent.VERIFY_FAILED): MissionState.ABORTED,
}

ABORT_REASONS = {
    MissionEvent.DEFERRED: "vlm_deferred",
    MissionEvent.LOCATION_FAILED: "location_failed",
    MissionEvent.APPROACH_FAILED: "approach_failed",
    MissionEvent.MANIPULATION_FAILED: "manipulation_failed",
    MissionEvent.INSPECTION_FAILED: "inspection_failed",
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
