"""Formal Deterministic Finite State Machine (FSM) & single-flight lease for physical aircraft."""

from __future__ import annotations

import threading
from collections import deque
from dataclasses import dataclass
from typing import Any

from drone_ops.models import utc_now_iso

AIRCRAFT_STATES: frozenset[str] = frozenset(
    {
        "DOCKED",
        "PREFLIGHT",
        "AWAITING_APPROVAL",
        "LAUNCHING",
        "TRANSIT",
        "INSPECTING",
        "REPOSITIONING",
        "RTH",
        "LANDED",
        "ABORTED",
        "ESTOP_HOLD",
    }
)

# Explicit transition table enforcing safety invariants.
# Notably: ESTOP_HOLD is reachable from ANY state; leaving ESTOP_HOLD is strictly controlled.
ALLOWED_TRANSITIONS: dict[str, frozenset[str]] = {
    "DOCKED": frozenset({"PREFLIGHT", "ESTOP_HOLD"}),
    "PREFLIGHT": frozenset({"AWAITING_APPROVAL", "LAUNCHING", "ABORTED", "DOCKED", "ESTOP_HOLD"}),
    "AWAITING_APPROVAL": frozenset({"PREFLIGHT", "LAUNCHING", "ABORTED", "DOCKED", "ESTOP_HOLD"}),
    "LAUNCHING": frozenset({"TRANSIT", "INSPECTING", "RTH", "ABORTED", "ESTOP_HOLD"}),
    "TRANSIT": frozenset({"TRANSIT", "INSPECTING", "RTH", "ABORTED", "ESTOP_HOLD"}),
    "INSPECTING": frozenset({"REPOSITIONING", "INSPECTING", "RTH", "LANDED", "ESTOP_HOLD"}),
    "REPOSITIONING": frozenset({"INSPECTING", "RTH", "ABORTED", "ESTOP_HOLD"}),
    "RTH": frozenset({"RTH", "LANDED", "DOCKED", "ABORTED", "ESTOP_HOLD"}),
    "LANDED": frozenset({"DOCKED", "PREFLIGHT", "ESTOP_HOLD"}),
    "ABORTED": frozenset({"DOCKED", "PREFLIGHT", "ESTOP_HOLD"}),
    "ESTOP_HOLD": frozenset({"ESTOP_HOLD"}),
}


class IllegalStateTransitionError(RuntimeError):
    """Raised when an operation attempts an invalid aircraft FSM state transition."""


class FlightBusyError(RuntimeError):
    """Raised when a mission tries to acquire the aircraft while another flight is active."""


@dataclass(slots=True)
class TransitionRecord:
    seq: int
    from_state: str
    to_state: str
    mission_id: str | None
    reason: str
    timestamp: str

    def to_dict(self) -> dict[str, Any]:
        return {
            "seq": self.seq,
            "from_state": self.from_state,
            "to_state": self.to_state,
            "mission_id": self.mission_id,
            "reason": self.reason,
            "timestamp": self.timestamp,
        }


class AircraftFSM:
    """Thread-safe deterministic FSM with single-flight mission lease and E-STOP interlock."""

    def __init__(self, initial_state: str = "DOCKED", estop_active: bool = False) -> None:
        if initial_state not in AIRCRAFT_STATES:
            raise ValueError(f"Unknown aircraft state: {initial_state}")
        self._lock = threading.RLock()
        self._state = "ESTOP_HOLD" if estop_active else initial_state
        self._estop_active = estop_active
        self._active_mission_id: str | None = None
        self._transition_count = 0
        self._history: deque[TransitionRecord] = deque(maxlen=40)

    @property
    def state(self) -> str:
        with self._lock:
            return self._state

    @property
    def estop_active(self) -> bool:
        with self._lock:
            return self._estop_active

    def acquire_mission_slot(self, mission_id: str) -> None:
        """Acquire exclusive physical-drone lease for a mission."""
        with self._lock:
            if self._active_mission_id is not None and self._active_mission_id != mission_id:
                raise FlightBusyError(
                    f"Aircraft busy executing mission '{self._active_mission_id}'; "
                    f"cannot simultaneously command '{mission_id}'."
                )
            self._active_mission_id = mission_id

    def release_mission_slot(self, mission_id: str) -> None:
        """Release exclusive physical-drone lease."""
        with self._lock:
            if self._active_mission_id == mission_id:
                self._active_mission_id = None

    def transition(self, target_state: str, mission_id: str | None = None, reason: str = "") -> str:
        """Transition deterministically to `target_state` or raise IllegalStateTransitionError."""
        if target_state not in AIRCRAFT_STATES:
            raise IllegalStateTransitionError(f"Unknown target state: {target_state}")

        with self._lock:
            if self._estop_active and target_state != "ESTOP_HOLD":
                raise IllegalStateTransitionError(
                    f"Cannot transition {self._state} -> {target_state} while E-STOP is active."
                )
            allowed = ALLOWED_TRANSITIONS[self._state]
            if target_state not in allowed:
                raise IllegalStateTransitionError(
                    f"Illegal aircraft state transition: {self._state} -> {target_state}"
                )
            prev = self._state
            self._state = target_state
            self._transition_count += 1
            self._history.append(
                TransitionRecord(
                    seq=self._transition_count,
                    from_state=prev,
                    to_state=target_state,
                    mission_id=mission_id or self._active_mission_id,
                    reason=reason,
                    timestamp=utc_now_iso(),
                )
            )
            return self._state

    def engage_estop(self, reason: str = "Operator Emergency Stop") -> str:
        """Immediately transition aircraft from any state into ESTOP_HOLD."""
        with self._lock:
            self._estop_active = True
            prev = self._state
            self._state = "ESTOP_HOLD"
            self._transition_count += 1
            self._history.append(
                TransitionRecord(
                    seq=self._transition_count,
                    from_state=prev,
                    to_state="ESTOP_HOLD",
                    mission_id=self._active_mission_id,
                    reason=reason,
                    timestamp=utc_now_iso(),
                )
            )
            return self._state

    def clear_estop(self, reason: str = "Operator cleared E-STOP") -> str:
        """Explicitly clear E-STOP interlock and return aircraft to DOCKED."""
        with self._lock:
            prev = self._state
            self._estop_active = False
            self._active_mission_id = None
            self._state = "DOCKED"
            self._transition_count += 1
            self._history.append(
                TransitionRecord(
                    seq=self._transition_count,
                    from_state=prev,
                    to_state="DOCKED",
                    mission_id=None,
                    reason=reason,
                    timestamp=utc_now_iso(),
                )
            )
            return self._state

    def reset_to_docked(self, reason: str = "Mission complete") -> str:
        """Reset terminal flight state (LANDED/ABORTED/RTH/AWAITING_APPROVAL) back to DOCKED."""
        with self._lock:
            if self._estop_active:
                return self._state
            prev = self._state
            self._active_mission_id = None
            if prev != "DOCKED":
                self._state = "DOCKED"
                self._transition_count += 1
                self._history.append(
                    TransitionRecord(
                        seq=self._transition_count,
                        from_state=prev,
                        to_state="DOCKED",
                        mission_id=None,
                        reason=reason,
                        timestamp=utc_now_iso(),
                    )
                )
            return self._state

    def snapshot(self) -> dict[str, Any]:
        """Return thread-safe snapshot of current FSM state and recent transitions."""
        with self._lock:
            return {
                "state": self._state,
                "estop_active": self._estop_active,
                "active_mission_id": self._active_mission_id,
                "transition_count": self._transition_count,
                "recent_transitions": [r.to_dict() for r in self._history],
            }
