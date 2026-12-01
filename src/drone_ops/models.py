"""Typed Pydantic v2 models across Test-Bed, Multi-Agent Pipeline, Flinks, and Observability."""

from __future__ import annotations

import uuid
from datetime import UTC, datetime
from typing import Any, Literal

from pydantic import BaseModel, Field


def utc_now_iso() -> str:
    """Return an ISO-8601 UTC timestamp string."""
    return datetime.now(UTC).isoformat(timespec="milliseconds")


def short_id(prefix: str) -> str:
    """Generate a compact readable identifier."""
    return f"{prefix}_{uuid.uuid4().hex[:8]}"


class AlarmWebhook(BaseModel):
    """Inbound SCADA / perimeter alarm payload sent through Flinks."""

    alarm_id: str = Field(default_factory=lambda: short_id("alm"))
    source: str = Field(default="scada-perimeter", min_length=1)
    zone_id: str = Field(..., min_length=1)
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    rule: str = Field(..., min_length=3)
    severity: Literal["low", "medium", "high", "critical"] = "high"
    scenario: str | None = None

    # Optional test-bed fault injection & anemometer sample overrides
    wind_kmh_override: float | None = Field(default=None, ge=0.0, le=150.0)
    wind_samples_kmh: list[float] | None = Field(default=None, min_length=1, max_length=10)
    battery_pct_override: float | None = Field(default=None, ge=0.0, le=100.0)
    altitude_m_override: float | None = Field(default=None, ge=5.0, le=250.0)
    dock_online_override: bool | None = None


class TelemetrySnapshot(BaseModel):
    """Single point-in-time drone & dock telemetry frame."""

    dock_id: str
    drone_id: str
    state: Literal[
        "DOCKED",
        "PREFLIGHT",
        "LAUNCHING",
        "TRANSIT",
        "INSPECTING",
        "RTH",
        "LANDED",
        "ABORTED",
    ]
    dock_online: bool
    battery_pct: float
    wind_kmh: float
    altitude_m: float
    lat: float
    lon: float
    heading_deg: float
    timestamp: str = Field(default_factory=utc_now_iso)


class DispatchDecision(BaseModel):
    """Deterministic preflight & BVLOS safety go/no-go decision."""

    go: bool
    reason_code: str
    summary: str
    checks: list[dict[str, Any]] = Field(default_factory=list)


class PerceptionQuality(BaseModel):
    """Perception Awareness gate metrics checking frame usability before trusting detections."""

    brightness: float
    glare_ratio: float
    sharpness: float
    visibility_score: float
    altitude_m: float
    passed: bool
    hold_reason: str | None = None


class VisionResult(BaseModel):
    """Output from the aerial VLM / CV inspection agent."""

    provider: str
    detected: bool
    label: str
    confidence: float
    summary: str
    bbox: list[int] | None = None
    quality: PerceptionQuality
    frame_name: str


class MemoryEntry(BaseModel):
    """Geo-tagged operator false-positive correction stored in Spatial RAG memory."""

    memory_id: str = Field(default_factory=lambda: short_id("mem"))
    zone_id: str
    lat: float
    lon: float
    object_label: str
    operator_note: str
    created_at: str = Field(default_factory=utc_now_iso)


class MemoryMatch(BaseModel):
    """Retrieved spatial memory match that explains false-positive suppression."""

    memory_id: str
    zone_id: str
    lat: float
    lon: float
    object_label: str
    operator_note: str
    distance_m: float
    similarity: float


class TraceStep(BaseModel):
    """Single observable node/tool execution step in the multi-agent pipeline."""

    step_index: int
    agent: str
    action: str
    status: Literal["ok", "blocked", "suppressed", "hold", "error"]
    latency_ms: float
    inputs: dict[str, Any] = Field(default_factory=dict)
    outputs: dict[str, Any] = Field(default_factory=dict)
    timestamp: str = Field(default_factory=utc_now_iso)


class FlinkDelivery(BaseModel):
    """Outbound Flink webhook delivery record with HMAC-SHA256 verification."""

    delivery_id: str = Field(default_factory=lambda: short_id("flk"))
    mission_id: str
    target_url: str
    event_type: str
    status_code: int
    success: bool
    latency_ms: float
    signature_sha256: str
    payload: dict[str, Any]
    error: str | None = None
    timestamp: str = Field(default_factory=utc_now_iso)


FinalVerdict = Literal[
    "VERIFIED_INCIDENT",
    "SUPPRESSED_FALSE_POSITIVE",
    "PERCEPTION_HOLD",
    "ALL_CLEAR",
    "ABORTED_PREFLIGHT",
]


class MissionRecord(BaseModel):
    """Complete immutable record of one end-to-end alarm-to-incident mission."""

    mission_id: str = Field(default_factory=lambda: short_id("msn"))
    created_at: str = Field(default_factory=utc_now_iso)
    alarm: AlarmWebhook
    telemetry: TelemetrySnapshot
    telemetry_history: list[TelemetrySnapshot] = Field(default_factory=list)
    dispatch: DispatchDecision
    vision: VisionResult | None = None
    memory_match: MemoryMatch | None = None
    final_verdict: FinalVerdict
    summary: str
    audit_sha256: str
    total_latency_ms: float
    traces: list[TraceStep] = Field(default_factory=list)
    flink_delivery: FlinkDelivery | None = None


class FeedbackRequest(BaseModel):
    """Operator feedback marking a mission alert as a known site false positive."""

    mission_id: str = Field(..., min_length=1)
    operator_note: str = Field(..., min_length=3)
    object_label: str | None = None


class DebugQueryRequest(BaseModel):
    """Plain-English query sent to the Log & Mission Debugger agent."""

    question: str = Field(..., min_length=2)
    mission_id: str | None = None


class DebugAnswer(BaseModel):
    """Grounded diagnostic answer citing exact mission IDs and metrics."""

    answer: str
    cited_missions: list[str] = Field(default_factory=list)
    evidence: list[dict[str, Any]] = Field(default_factory=list)
    provider: str
    latency_ms: float
