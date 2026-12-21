"""Dynamic Spatial Envelope & 4D Detect-and-Avoid (DAA) feature module."""

from dynamic_envelope.dji_cloud import pose_from_dji_osd
from dynamic_envelope.geometry import build_envelope_corners
from dynamic_envelope.models import (
    AirspaceConfig,
    AvoidanceDecision,
    DiversionPlan,
    DronePose,
    EnvelopeState,
    FleetConflict,
    FleetDeconflictionResult,
    FleetDroneTrack,
    GeoPoint,
    LandingPad,
    NoFlyZone,
    ObstacleTrack,
)
from dynamic_envelope.solver import (
    compute_4d_cpa,
    compute_effective_horizon,
    compute_rejoin_leg,
    compute_velocity_scaled_clearance,
    evaluate_envelope,
    evaluate_fleet_deconfliction,
    is_point_geofence_safe,
    is_segment_geofence_safe,
    select_alternate_landing_pad,
)

__version__ = "0.1.0"

__all__ = [
    "AirspaceConfig",
    "AvoidanceDecision",
    "DiversionPlan",
    "DronePose",
    "EnvelopeState",
    "FleetConflict",
    "FleetDeconflictionResult",
    "FleetDroneTrack",
    "GeoPoint",
    "LandingPad",
    "NoFlyZone",
    "ObstacleTrack",
    "build_envelope_corners",
    "compute_4d_cpa",
    "compute_effective_horizon",
    "compute_rejoin_leg",
    "compute_velocity_scaled_clearance",
    "evaluate_envelope",
    "evaluate_fleet_deconfliction",
    "is_point_geofence_safe",
    "is_segment_geofence_safe",
    "pose_from_dji_osd",
    "select_alternate_landing_pad",
]
