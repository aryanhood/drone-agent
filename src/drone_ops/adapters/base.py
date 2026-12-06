"""Abstract DroneAdapter interface decoupling mission intelligence from flight hardware."""

from __future__ import annotations

from abc import ABC, abstractmethod
from collections.abc import Callable
from typing import Any, Literal

from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
)

TickCallback = Callable[[TelemetrySnapshot], None]


class AdapterError(RuntimeError):
    """Raised when live hardware or companion link cannot complete an operation safely."""


class DroneAdapter(ABC):
    """Unified hardware abstraction for Digital Twin, MAVLink v2, and Companion HTTP drones."""

    name: str
    is_live_hardware: bool

    @abstractmethod
    def get_status(self) -> dict[str, Any]:
        """Return adapter health, link state, and latest hardware metadata."""

    @abstractmethod
    def read_preflight_telemetry(self, site: SiteProfile, alarm: AlarmWebhook) -> TelemetrySnapshot:
        """Read current dock & drone preflight telemetry."""

    @abstractmethod
    def execute_flight(
        self,
        site: SiteProfile,
        alarm: AlarmWebhook,
        plan: FlightPlan,
        preflight: TelemetrySnapshot,
        on_tick: TickCallback | None = None,
    ) -> tuple[TelemetrySnapshot, list[TelemetrySnapshot]]:
        """Launch, follow collision-free waypoints to target, and enter hover inspection."""

    @abstractmethod
    def execute_reposition(
        self,
        current: TelemetrySnapshot,
        target_alt_m: float,
        target_gimbal_pitch_deg: float,
        target_camera_mode: Literal["eo", "thermal"],
        airframe: AirframeProfile,
        on_tick: TickCallback | None = None,
    ) -> TelemetrySnapshot:
        """Reposition altitude, gimbal pitch, and payload sensor for closed-loop perception recovery."""

    @abstractmethod
    def return_to_home(
        self,
        current: TelemetrySnapshot,
        plan: FlightPlan,
        site: SiteProfile,
        on_tick: TickCallback | None = None,
    ) -> list[TelemetrySnapshot]:
        """Execute collision-free Return-to-Home and dock landing."""

    @abstractmethod
    def emergency_stop(self) -> dict[str, Any]:
        """Trigger immediate hardware RTL / Flight Termination interlock."""

    def clear_emergency_stop(self) -> None:
        """Clear software E-STOP latch after operator inspection."""
        return None
