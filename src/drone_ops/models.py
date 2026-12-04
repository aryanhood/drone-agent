"""Typed Pydantic v2 domain models across Airspace, Physics, Hardware, Agents, and Audit."""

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


class GeoPoint(BaseModel):
    """WGS84 geographic coordinate."""

    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)


class NoFlyZone(BaseModel):
    """3D restricted airspace exclusion polygon with horizontal safety buffer."""

    nfz_id: str = Field(default_factory=lambda: short_id("nfz"))
    name: str = Field(..., min_length=1)
    polygon: list[GeoPoint] = Field(..., min_length=3)
    min_alt_m: float = Field(default=0.0, ge=0.0)
    max_alt_m: float = Field(default=300.0, ge=1.0)
    buffer_m: float = Field(default=20.0, ge=0.0, le=500.0)
    reason: str = ""


class AirframeProfile(BaseModel):
    """Physical drone airframe, propulsion, and optical sensor calibration."""

    model_name: str = "DJI Matrice 4TD (Dock 3 · LiDAR + Radar + EO/IR)"
    cruise_speed_mps: float = Field(default=10.0, gt=0.5, le=35.0)
    max_airspeed_mps: float = Field(default=15.0, gt=1.0, le=45.0)
    hover_drain_pct_per_min: float = Field(default=2.2, gt=0.1, le=20.0)
    cruise_drain_pct_per_min: float = Field(default=2.6, gt=0.1, le=20.0)
    climb_drain_pct_per_10m: float = Field(default=0.15, ge=0.0, le=5.0)
    sensor_width_mm: float = Field(default=9.6, gt=0.5)
    focal_length_mm: float = Field(default=6.7, gt=0.5)
    image_width_px: int = Field(default=2560, gt=64)
    has_thermal: bool = True


class SafetyEnvelope(BaseModel):
    """Deterministic EASA SORA / FAA Part 107 / site-specific flight limits."""

    max_wind_kmh: float = Field(default=35.0, gt=0.0)
    max_gust_spread_kmh: float = Field(default=22.0, gt=0.0)
    min_launch_battery_pct: float = Field(default=25.0, ge=5.0, le=95.0)
    reserve_landing_battery_pct: float = Field(default=20.0, ge=5.0, le=90.0)
    min_safe_alt_m: float = Field(default=15.0, ge=5.0)
    max_inspection_alt_m: float = Field(default=60.0, ge=10.0)
    max_gsd_cm_px: float = Field(default=3.5, gt=0.1)
    min_gps_sats: int = Field(default=8, ge=0)
    min_gps_fix_type: int = Field(default=3, ge=0, le=6)
    max_hdop: float = Field(default=2.2, gt=0.1)
    max_vdop: float = Field(default=3.0, gt=0.1)
    max_ekf_variance: float = Field(default=0.8, gt=0.05)
    max_vibration_rms: float = Field(default=30.0, gt=1.0)
    min_cell_voltage_v: float = Field(default=3.50, ge=3.0, le=4.2)
    min_battery_temp_c: float = Field(default=0.0, ge=-30.0, le=40.0)
    max_battery_temp_c: float = Field(default=55.0, ge=20.0, le=85.0)
    min_link_quality_pct: float = Field(default=40.0, ge=0.0, le=100.0)
    min_visibility_score: float = Field(default=0.45, ge=0.0, le=1.0)
    max_glare_ratio: float = Field(default=0.28, ge=0.0, le=1.0)


class ScenarioDef(BaseModel):
    """Site-specific operational scenario preset."""

    scenario_id: str
    title: str
    challenge: str
    expected: str
    alarm: dict[str, Any]
    defaults: dict[str, Any]


class SiteProfile(BaseModel):
    """Complete physical deployment site configuration (dock, perimeter, NFZs, airframe, safety)."""

    site_id: str = Field(..., min_length=2)
    name: str = Field(..., min_length=2)
    region: str = "Global"
    industry: str = "Industrial"
    description: str = ""
    dock_id: str = "DOCK_X2_01"
    drone_id: str = "DRONE_M3TD_01"
    dock_home: GeoPoint
    perimeter: list[GeoPoint] = Field(..., min_length=3)
    no_fly_zones: list[NoFlyZone] = Field(default_factory=list)
    airframe: AirframeProfile = Field(default_factory=AirframeProfile)
    safety: SafetyEnvelope = Field(default_factory=SafetyEnvelope)
    scenarios: list[ScenarioDef] = Field(default_factory=list)
    zone_frames: dict[str, str] = Field(default_factory=dict)


class Waypoint(BaseModel):
    """Single 3D navigation waypoint in a planned autonomous route."""

    seq: int
    lat: float
    lon: float
    alt_m: float
    speed_mps: float
    action: Literal["TAKEOFF", "WAYPOINT", "INSPECT", "REPOSITION", "RTH", "LAND"]
    gimbal_pitch_deg: float = -45.0
    heading_deg: float = 0.0


class FlightPlan(BaseModel):
    """Collision-free route produced by ENU visibility-graph A* planner."""

    waypoints: list[Waypoint] = Field(default_factory=list)
    rth_waypoints: list[Waypoint] = Field(default_factory=list)
    direct_distance_m: float
    routed_distance_m: float
    total_roundtrip_m: float
    detour_applied: bool = False
    avoided_nfz_ids: list[str] = Field(default_factory=list)
    min_nfz_clearance_m: float = 9999.0
    valid: bool = True
    reason: str = "Route clear"


class EnergyBudget(BaseModel):
    """Physics-based battery & 2D wind-triangle endurance check."""

    estimated_flight_time_s: float
    outbound_drain_pct: float
    hover_drain_pct: float
    rth_drain_pct: float
    total_drain_pct: float
    start_battery_pct: float
    projected_landing_battery_pct: float
    reserve_required_pct: float
    safe: bool
    wind_triangle_feasible: bool = True
    min_groundspeed_mps: float = 0.0
    max_crab_angle_deg: float = 0.0


class AlarmWebhook(BaseModel):
    """Inbound SCADA / perimeter / manual alarm payload sent through Flinks."""

    alarm_id: str = Field(default_factory=lambda: short_id("alm"))
    idempotency_key: str | None = None
    site_id: str | None = None
    source: str = Field(default="scada-perimeter", min_length=1)
    zone_id: str = Field(..., min_length=1)
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    rule: str = Field(..., min_length=3)
    severity: Literal["low", "medium", "high", "critical"] = "high"
    scenario: str | None = None
    allow_auto_recovery: bool = True
    camera_mode: Literal["eo", "thermal"] = "eo"

    # Optional telemetry & fault-injection overrides
    wind_kmh_override: float | None = Field(default=None, ge=0.0, le=150.0)
    wind_samples_kmh: list[float] | None = Field(default=None, min_length=1, max_length=10)
    wind_dir_deg: float | None = Field(default=None, ge=0.0, lt=360.0)
    battery_pct_override: float | None = Field(default=None, ge=0.0, le=100.0)
    altitude_m_override: float | None = Field(default=None, ge=5.0, le=250.0)
    dock_online_override: bool | None = None
    gps_sats_override: int | None = Field(default=None, ge=0, le=40)
    gps_fix_type_override: int | None = Field(default=None, ge=0, le=6)
    hdop_override: float | None = Field(default=None, ge=0.1, le=50.0)
    vdop_override: float | None = Field(default=None, ge=0.1, le=50.0)
    ekf_healthy_override: bool | None = None
    ekf_mag_ratio_override: float | None = Field(default=None, ge=0.0, le=10.0)
    vibration_rms_override: float | None = Field(default=None, ge=0.0, le=200.0)
    min_cell_voltage_override: float | None = Field(default=None, ge=2.5, le=4.35)
    battery_temp_c_override: float | None = Field(default=None, ge=-40.0, le=100.0)
    link_quality_override: float | None = Field(default=None, ge=0.0, le=100.0)
    has_thermal_override: bool | None = None


class DynamicObstacleTrack(BaseModel):
    """Dynamic obstacle or airspace traffic track fused from LiDAR, mmWave radar, ADS-B, and vision."""

    track_id: str = Field(default_factory=lambda: short_id("trk"))
    label: str = Field(default="Moving Obstacle", min_length=1)
    category: Literal["crane", "vessel_mast", "uav", "manned_aircraft", "bird_flock", "unknown"] = (
        "unknown"
    )
    sensor_sources: list[Literal["lidar_3d", "mmwave_radar", "adsb", "optical_depth", "static_map"]] = (
        Field(default_factory=lambda: ["lidar_3d", "mmwave_radar"])
    )
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    alt_m: float = Field(..., ge=0.0, le=500.0)
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    radius_m: float = Field(default=3.0, ge=0.5, le=200.0)
    distance_m: float = 0.0
    inside_envelope: bool = False
    t_cpa_s: float | None = None
    d_cpa_m: float | None = None
    ttc_s: float | None = None
    threat_level: Literal["NONE", "MONITOR", "WARNING", "CRITICAL"] = "NONE"
    predicted_lat: float | None = None
    predicted_lon: float | None = None
    predicted_alt_m: float | None = None


class AvoidanceDecision(BaseModel):
    """Geofence-safe and battery-constrained 4D Detect-and-Avoid maneuver output."""

    action: Literal[
        "NONE",
        "LATERAL_DETOUR_RIGHT",
        "LATERAL_DETOUR_LEFT",
        "VERTICAL_CLIMB",
        "HOLD_YIELD",
    ] = "NONE"
    triggered_by_track_id: str | None = None
    offset_east_m: float = 0.0
    offset_north_m: float = 0.0
    offset_alt_m: float = 0.0
    geofence_safe: bool = True
    battery_safe: bool = True
    extra_battery_pct: float = 0.0
    reason: str = "Envelope clear"


class PerceptionEnvelope(BaseModel):
    """Ego-centric moving safety square and 4D Detect-and-Avoid state anchored to drone pose."""

    half_width_m: float = Field(default=20.0, gt=2.0, le=500.0)
    half_height_m: float = Field(default=15.0, gt=1.0, le=200.0)
    heading_deg: float = 0.0
    corners: list[GeoPoint] = Field(default_factory=list)
    active_sensors: list[str] = Field(
        default_factory=lambda: ["lidar_3d", "mmwave_radar", "adsb", "optical_depth"]
    )
    status: Literal["CLEAR", "TRACKING", "AVOIDING"] = "CLEAR"
    tracks: list[DynamicObstacleTrack] = Field(default_factory=list)
    avoidance: AvoidanceDecision = Field(default_factory=AvoidanceDecision)


class DynamicEnvelopeRequest(BaseModel):
    """Standalone request payload to evaluate the moving safety square & 4D DAA state."""

    site_id: str | None = None
    drone_lat: float = Field(..., ge=-90.0, le=90.0)
    drone_lon: float = Field(..., ge=-180.0, le=180.0)
    drone_alt_m: float = Field(default=30.0, ge=0.0, le=500.0)
    drone_heading_deg: float = 0.0
    drone_vx_mps: float = 0.0
    drone_vy_mps: float = 0.0
    drone_vz_mps: float = 0.0
    battery_pct: float = Field(default=80.0, ge=0.0, le=100.0)
    half_width_m: float = Field(default=20.0, gt=2.0, le=500.0)
    half_height_m: float = Field(default=15.0, gt=1.0, le=200.0)
    obstacles: list[DynamicObstacleTrack] = Field(default_factory=list)


class TelemetrySnapshot(BaseModel):
    """Single point-in-time drone & dock telemetry frame."""

    dock_id: str
    drone_id: str
    state: Literal[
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
    ]
    telemetry_source: Literal["SIMULATED", "MAVLINK_LIVE", "ROS2_LIVE", "COMPANION_LIVE"] = "SIMULATED"
    altitude_datum: Literal["AGL_RELATIVE", "WGS84_AMSL"] = "AGL_RELATIVE"
    dock_online: bool
    battery_pct: float
    voltage_v: float = 23.4
    min_cell_voltage_v: float | None = None
    battery_current_a: float = 0.0
    battery_temp_c: float | None = None
    wind_kmh: float
    wind_gust_spread_kmh: float = 0.0
    altitude_m: float
    groundspeed_mps: float = 0.0
    lat: float
    lon: float
    heading_deg: float
    roll_deg: float = 0.0
    pitch_deg: float = 0.0
    gps_sats: int = 16
    gps_fix_type: int = 3
    hdop: float = 0.9
    vdop: float = 1.2
    ekf_healthy: bool = True
    ekf_pos_horiz_ratio: float = 0.0
    ekf_mag_ratio: float = 0.0
    vibration_rms: float = 0.0
    accel_clipping: int = 0
    sensor_health_ok: bool = True
    link_quality_pct: float = 96.0
    rssi_dbm: float | None = None
    noise_dbm: float | None = None
    snr_db: float | None = None
    rc_rssi_pct: float | None = None
    gimbal_pitch_deg: float = -45.0
    camera_mode: Literal["eo", "thermal"] = "eo"
    armed: bool = False
    estop_active: bool = False
    landed_state: Literal["UNKNOWN", "ON_GROUND", "IN_AIR", "TAKEOFF", "LANDING"] = "ON_GROUND"
    perception_envelope: PerceptionEnvelope | None = None
    timestamp: str = Field(default_factory=utc_now_iso)


class DispatchDecision(BaseModel):
    """Deterministic preflight & BVLOS safety go/no-go decision."""

    go: bool
    reason_code: str
    summary: str
    checks: list[dict[str, Any]] = Field(default_factory=list)


class PerceptionQuality(BaseModel):
    """Physics-grounded perception gate evaluating frame usability & optical GSD."""

    brightness: float
    glare_ratio: float
    dark_ratio: float = 0.0
    sharpness: float
    laplacian_var: float = 0.0
    visibility_score: float
    altitude_m: float
    gsd_cm_px: float = 1.5
    passed: bool
    recoverable: bool = False
    hold_reason: str | None = None
    recommended_action: str | None = None
    recommended_alt_m: float | None = None
    recommended_sensor: Literal["eo", "thermal"] | None = None
    recommended_gimbal_pitch_deg: float | None = None


class RecoveryAttempt(BaseModel):
    """Closed-loop autonomous reposition / sensor-switch record."""

    attempt: int
    trigger_reason: str
    action_taken: str
    new_altitude_m: float
    new_camera_mode: Literal["eo", "thermal"]
    new_gimbal_pitch_deg: float
    battery_after_pct: float
    new_quality: PerceptionQuality
    succeeded: bool


class VisionResult(BaseModel):
    """Output from the aerial VLM / CV inspection agent."""

    provider: str
    detected: bool
    label: str
    confidence: float
    summary: str
    bbox: list[int] | None = None
    detections: list[dict[str, Any]] = Field(default_factory=list)
    camera_mode: Literal["eo", "thermal"] = "eo"
    quality: PerceptionQuality
    frame_name: str
    frame_source: Literal["simulator", "live_http", "live_rtsp", "operator_upload"] = "simulator"


class MemoryEntry(BaseModel):
    """Geo-tagged operator false-positive correction stored in Spatial-Temporal RAG memory."""

    memory_id: str = Field(default_factory=lambda: short_id("mem"))
    site_id: str = "rotterdam_refinery"
    zone_id: str
    lat: float
    lon: float
    object_label: str
    operator_note: str
    ttl_hours: float | None = None
    expires_at: str | None = None
    hit_count: int = 0
    allow_suppress_critical: bool = False
    created_at: str = Field(default_factory=utc_now_iso)


class MemoryMatch(BaseModel):
    """Retrieved spatial memory match that explains false-positive suppression."""

    memory_id: str
    site_id: str = "rotterdam_refinery"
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
    status: Literal["ok", "blocked", "suppressed", "hold", "recovered", "pending", "error"]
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
    "AWAITING_APPROVAL",
    "REJECTED_BY_OPERATOR",
    "ESTOP_ABORTED",
]


class MissionRecord(BaseModel):
    """Complete immutable record of one end-to-end alarm-to-incident mission."""

    mission_id: str = Field(default_factory=lambda: short_id("msn"))
    site_id: str = "rotterdam_refinery"
    created_at: str = Field(default_factory=utc_now_iso)
    adapter_used: str = "digital_twin"
    autonomy_mode: str = "AUTONOMOUS"
    approval_status: Literal["AUTO", "PENDING", "APPROVED", "REJECTED"] = "AUTO"
    alarm: AlarmWebhook
    telemetry: TelemetrySnapshot
    telemetry_history: list[TelemetrySnapshot] = Field(default_factory=list)
    flight_plan: FlightPlan | None = None
    energy_budget: EnergyBudget | None = None
    dispatch: DispatchDecision
    initial_vision: VisionResult | None = None
    recovery_attempts: list[RecoveryAttempt] = Field(default_factory=list)
    vision: VisionResult | None = None
    memory_match: MemoryMatch | None = None
    final_verdict: FinalVerdict
    summary: str
    prev_audit_sha256: str = "GENESIS"
    audit_sha256: str
    total_latency_ms: float
    traces: list[TraceStep] = Field(default_factory=list)
    flink_delivery: FlinkDelivery | None = None


class FeedbackRequest(BaseModel):
    """Operator feedback marking a mission alert as a known site false positive."""

    mission_id: str = Field(..., min_length=1)
    operator_note: str = Field(..., min_length=3)
    object_label: str | None = None
    ttl_hours: float | None = Field(default=None, gt=0.0, le=8760.0)
    allow_suppress_critical: bool = False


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


class AuditVerification(BaseModel):
    """Cryptographic verification of the entire mission audit hash chain and append-only ledger."""

    valid: bool
    checked_missions: int
    head_hash: str
    broken_at_mission_id: str | None = None
    details: str
    checked_ledger_entries: int = 0
    ledger_head_hash: str = "GENESIS"


class LedgerEntry(BaseModel):
    """Immutable append-only cryptographic audit block for governance & mission lifecycle."""

    seq: int = 0
    entry_id: str = Field(default_factory=lambda: short_id("ldg"))
    entry_type: Literal[
        "MISSION_QUEUED",
        "MISSION_APPROVED",
        "MISSION_REJECTED",
        "MISSION_COMPLETED",
        "ESTOP_TRIGGERED",
        "ESTOP_CLEARED",
        "MEMORY_PINNED",
    ]
    mission_id: str | None = None
    site_id: str | None = None
    actor: str = "system"
    prev_hash: str = "GENESIS"
    entry_hash: str = ""
    payload: dict[str, Any] = Field(default_factory=dict)
    created_at: str = Field(default_factory=utc_now_iso)


class AuditEvent(BaseModel):
    """Operational safety & governance event (E-STOP, approvals, site changes)."""

    event_id: str = Field(default_factory=lambda: short_id("evt"))
    event_type: str
    actor: str = "operator"
    details: dict[str, Any] = Field(default_factory=dict)
    created_at: str = Field(default_factory=utc_now_iso)


class FleetConfig(BaseModel):
    """Runtime-persisted fleet adapter, autonomy, and camera settings."""

    active_site_id: str = "rotterdam_refinery"
    drone_adapter: Literal["digital_twin", "mavlink", "ros2_bridge", "http_companion"] = "digital_twin"
    autonomy_mode: Literal["AUTONOMOUS", "SUPERVISED", "MANUAL_STANDBY"] = "AUTONOMOUS"
    mavlink_uri: str = "udp:0.0.0.0:14540"
    mavlink_signing_secret: str = ""
    ros2_bridge_url: str = "ws://127.0.0.1:9090"
    companion_url: str = ""
    camera_snapshot_url: str = ""
    live_video_url: str = ""
    estop_active: bool = False
    estop_reason: str | None = None


class FleetStatus(BaseModel):
    """Live fleet, adapter, hardware link, and active site state."""

    config: FleetConfig
    adapter_status: dict[str, Any]
    active_site: SiteProfile
    vlm_provider: str
    stats: dict[str, int]
