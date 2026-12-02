"""Lightweight typed StateGraph engine for deterministic + agentic mission execution."""

from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass, field
from typing import Any

from drone_ops.config import Settings
from drone_ops.models import (
    AlarmWebhook,
    DispatchDecision,
    EnergyBudget,
    FinalVerdict,
    FlightPlan,
    FlinkDelivery,
    MemoryMatch,
    MissionRecord,
    RecoveryAttempt,
    SiteProfile,
    TelemetrySnapshot,
    VisionResult,
    short_id,
    utc_now_iso,
)
from drone_ops.observability import TraceRecorder


@dataclass
class MissionState:
    """Shared mutable state passed sequentially through the multi-agent graph."""

    alarm: AlarmWebhook
    site: SiteProfile
    settings: Settings
    recorder: TraceRecorder
    adapter_name: str = "digital_twin"
    autonomy_mode: str = "AUTONOMOUS"
    approval_status: str = "AUTO"
    estop_active: bool = False
    prev_audit_sha256: str = "GENESIS"
    mission_id: str = field(default_factory=lambda: short_id("msn"))
    created_at: str = field(default_factory=utc_now_iso)
    preflight: TelemetrySnapshot | None = None
    telemetry: TelemetrySnapshot | None = None
    telemetry_history: list[TelemetrySnapshot] = field(default_factory=list)
    flight_plan: FlightPlan | None = None
    energy_budget: EnergyBudget | None = None
    dispatch: DispatchDecision | None = None
    initial_vision: VisionResult | None = None
    recovery_attempts: list[RecoveryAttempt] = field(default_factory=list)
    vision: VisionResult | None = None
    memory_match: MemoryMatch | None = None
    final_verdict: FinalVerdict = "ALL_CLEAR"
    summary: str = ""
    audit_sha256: str = ""
    flink_delivery: FlinkDelivery | None = None
    record: MissionRecord | None = None
    on_event: Callable[[dict[str, Any]], None] | None = None

    def emit(self, event_type: str, payload: dict[str, Any]) -> None:
        if self.on_event is not None:
            self.on_event({"event": event_type, "mission_id": self.mission_id, **payload})


NodeFn = Callable[[MissionState], MissionState]
RouterFn = Callable[[MissionState], str]
END = "__END__"


class StateGraph:
    """Minimal, zero-magic directed agent state graph with conditional routing."""

    def __init__(self) -> None:
        self._nodes: dict[str, NodeFn] = {}
        self._edges: dict[str, str] = {}
        self._cond_edges: dict[str, RouterFn] = {}
        self._entry: str | None = None

    def set_entry_point(self, name: str) -> None:
        self._entry = name

    def add_node(self, name: str, fn: NodeFn) -> None:
        self._nodes[name] = fn

    def add_edge(self, src: str, dst: str) -> None:
        self._edges[src] = dst

    def add_conditional_edges(self, src: str, router: RouterFn) -> None:
        self._cond_edges[src] = router

    def run(self, state: MissionState) -> MissionState:
        if not self._entry:
            raise RuntimeError("StateGraph entry point not set")
        current = self._entry
        visited = 0
        while current != END:
            if current not in self._nodes:
                raise KeyError(f"Unknown graph node: {current}")
            visited += 1
            if visited > 20:
                raise RuntimeError("StateGraph exceeded max hops")
            state = self._nodes[current](state)
            if current in self._cond_edges:
                current = self._cond_edges[current](state)
            elif current in self._edges:
                current = self._edges[current]
            else:
                current = END
        return state
