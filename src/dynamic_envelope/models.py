"""Typed Pydantic v2 domain models for the dynamic spatial perception envelope."""

from __future__ import annotations

import uuid
from typing import Literal

from pydantic import BaseModel, ConfigDict, Field, model_validator


def _track_id() -> str:
    return f"trk_{uuid.uuid4().hex[:8]}"


class GeoPoint(BaseModel):
    """WGS84 geographic coordinate."""

    model_config = ConfigDict(allow_inf_nan=False)

    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)


class NoFlyZone(BaseModel):
    """3D restricted airspace exclusion polygon with horizontal safety buffer."""

    model_config = ConfigDict(allow_inf_nan=False)

    nfz_id: str = Field(..., min_length=1)
    name: str = Field(..., min_length=1)
    polygon: list[GeoPoint] = Field(..., min_length=3)
    min_alt_m: float = Field(default=0.0, ge=0.0)
    max_alt_m: float = Field(default=300.0, ge=1.0)
    buffer_m: float = Field(default=20.0, ge=0.0, le=500.0)

    @model_validator(mode="after")
    def _validate_altitude_band(self) -> NoFlyZone:
        if self.max_alt_m < self.min_alt_m:
            raise ValueError(
                f"NoFlyZone.max_alt_m ({self.max_alt_m}) must be >= min_alt_m ({self.min_alt_m})"
            )
        return self


class AirspaceConfig(BaseModel):
    """Site airspace perimeter, no-fly zones, altitude ceiling, and energy reserve."""

    model_config = ConfigDict(allow_inf_nan=False)

    origin: GeoPoint
    perimeter: list[GeoPoint] = Field(..., min_length=3)
    no_fly_zones: list[NoFlyZone] = Field(default_factory=list)
    max_altitude_m: float = Field(default=120.0, ge=10.0, le=500.0)
    reserve_battery_pct: float = Field(default=20.0, ge=5.0, le=90.0)


class DronePose(BaseModel):
    """Instantaneous 3D position, ENU velocity, heading, and battery state of the aircraft."""

    model_config = ConfigDict(allow_inf_nan=False)

    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    alt_m: float = Field(..., ge=0.0, le=500.0)
    heading_deg: float = 0.0
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    battery_pct: float = Field(default=80.0, ge=0.0, le=100.0)


class ObstacleTrack(BaseModel):
    """Dynamic obstacle or traffic track fused from LiDAR, mmWave radar, ADS-B, and vision."""

    model_config = ConfigDict(allow_inf_nan=False)

    track_id: str = Field(default_factory=_track_id)
    label: str = Field(default="Moving Obstacle", min_length=1)
    category: str = Field(default="unknown", min_length=1)
    sensor_sources: list[
        Literal["lidar_3d", "mmwave_radar", "adsb", "optical_depth", "static_map"]
    ] = Field(default_factory=lambda: ["lidar_3d", "mmwave_radar"])
    lat: float = Field(..., ge=-90.0, le=90.0)
    lon: float = Field(..., ge=-180.0, le=180.0)
    alt_m: float = Field(..., ge=0.0, le=500.0)
    vx_mps: float = 0.0
    vy_mps: float = 0.0
    vz_mps: float = 0.0
    radius_m: float = Field(default=3.0, ge=0.5, le=200.0)
    distance_m: float = Field(default=0.0, ge=0.0)
    inside_envelope: bool = False
    t_cpa_s: float | None = None
    d_cpa_m: float | None = None
    ttc_s: float | None = None
    threat_level: Literal["NONE", "MONITOR", "WARNING", "CRITICAL"] = "NONE"
    predicted_lat: float | None = None
    predicted_lon: float | None = None
    predicted_alt_m: float | None = None


class AvoidanceDecision(BaseModel):
    """Geofence-safe and battery-constrained 4D Detect-and-Avoid maneuver."""

    model_config = ConfigDict(allow_inf_nan=False)

    action: Literal[
        "NONE",
        "LATERAL_DETOUR_RIGHT",
        "LATERAL_DETOUR_LEFT",
        "VERTICAL_CLIMB",
        "ALTITUDE_STEP_DOWN",
        "HOLD_YIELD",
        "DIVERT_ALTERNATE_PAD",
    ] = "NONE"
    deconfliction_mode: Literal["TACTICAL", "STRATEGIC"] = "TACTICAL"
    triggered_by_track_id: str | None = None
    offset_east_m: float = 0.0
    offset_north_m: float = 0.0
    offset_alt_m: float = 0.0
    target_lat: float | None = Field(default=None, ge=-90.0, le=90.0)
    target_lon: float | None = Field(default=None, ge=-180.0, le=180.0)
    target_alt_m: float | None = Field(default=None, ge=0.0, le=500.0)
    geofence_safe: bool = True
    battery_safe: bool = True
    extra_battery_pct: float = Field(default=0.0, ge=0.0)
    reason: str = "Envelope clear"


class LandingPad(BaseModel):
    """Primary dock or Remote Alternate Landing Pad (RALP) diversion candidate."""

    model_config = ConfigDict(allow_inf_nan=False)

    pad_id: str = Field(..., min_length=1)
    name: str = Field(..., min_length=1)
    location: GeoPoint
    available: bool = True
    is_primary: bool = False
    max_wind_mps: float = Field(default=12.0, ge=0.0, le=50.0)
    pad_type: Literal["dock", "ralp"] = "ralp"
    occupied: bool = False


class DiversionPlan(BaseModel):
    """Validated alternate dock or Remote Alternate Landing Pad (RALP) diversion plan."""

    model_config = ConfigDict(allow_inf_nan=False)

    selected_pad_id: str = Field(..., min_length=1)
    selected_pad_name: str = Field(..., min_length=1)
    pad_type: Literal["dock", "ralp"] = "ralp"
    target: GeoPoint
    distance_m: float = Field(..., ge=0.0)
    estimated_battery_pct: float = Field(..., ge=0.0, le=100.0)
    route_geofence_safe: bool = True
    reason: str = Field(..., min_length=1)


class FleetDroneTrack(BaseModel):
    """Active company drone participating in multi-dock fleet operations."""

    model_config = ConfigDict(allow_inf_nan=False)

    drone_id: str = Field(..., min_length=1)
    dock_id: str = Field(..., min_length=1)
    pose: DronePose


class FleetConflict(BaseModel):
    """Detected separation conflict between two simultaneous company drones."""

    model_config = ConfigDict(allow_inf_nan=False)

    drone_a_id: str = Field(..., min_length=1)
    drone_b_id: str = Field(..., min_length=1)
    horizontal_dist_m: float = Field(..., ge=0.0)
    vertical_dist_m: float = Field(..., ge=0.0)
    recommended_action: Literal["ALTITUDE_STRATIFY", "HOLD_YIELD"] = "ALTITUDE_STRATIFY"
    assigned_alt_a_m: float = Field(..., ge=0.0, le=500.0)
    assigned_alt_b_m: float = Field(..., ge=0.0, le=500.0)
    reason: str = Field(..., min_length=1)


class FleetDeconflictionResult(BaseModel):
    """Fleet-wide multi-aircraft deconfliction status and vertical layer assignments."""

    model_config = ConfigDict(allow_inf_nan=False)

    status: Literal["CLEAR", "DECONFLICTING"] = "CLEAR"
    conflicts: list[FleetConflict] = Field(default_factory=list)
    altitude_assignments: dict[str, float] = Field(default_factory=dict)


class EnvelopeState(BaseModel):
    """Ego-centric moving safety square, evaluated obstacle tracks, and active avoidance output."""

    model_config = ConfigDict(allow_inf_nan=False)

    half_width_m: float = Field(default=20.0, gt=2.0, le=500.0)
    half_height_m: float = Field(default=15.0, gt=1.0, le=200.0)
    heading_deg: float = 0.0
    corners: list[GeoPoint] = Field(default_factory=list)
    active_sensors: list[str] = Field(
        default_factory=lambda: ["lidar_3d", "mmwave_radar", "adsb", "optical_depth"]
    )
    status: Literal["CLEAR", "TRACKING", "AVOIDING"] = "CLEAR"
    tracks: list[ObstacleTrack] = Field(default_factory=list)
    avoidance: AvoidanceDecision = Field(default_factory=AvoidanceDecision)
