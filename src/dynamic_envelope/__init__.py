"""Dynamic Spatial Envelope & 4D Detect-and-Avoid (DAA) feature module."""

from dynamic_envelope.dji_cloud import pose_from_dji_osd
from dynamic_envelope.geometry import build_envelope_corners
from dynamic_envelope.models import (
    AirspaceConfig,
    AvoidanceDecision,
    DronePose,
    EnvelopeState,
    GeoPoint,
    NoFlyZone,
    ObstacleTrack,
)
from dynamic_envelope.solver import (
    compute_4d_cpa,
    compute_rejoin_leg,
    evaluate_envelope,
    is_point_geofence_safe,
    is_segment_geofence_safe,
)

__version__ = "0.1.0"

__all__ = [
    "AirspaceConfig",
    "AvoidanceDecision",
    "DronePose",
    "EnvelopeState",
    "GeoPoint",
    "NoFlyZone",
    "ObstacleTrack",
    "build_envelope_corners",
    "compute_4d_cpa",
    "compute_rejoin_leg",
    "evaluate_envelope",
    "is_point_geofence_safe",
    "is_segment_geofence_safe",
    "pose_from_dji_osd",
]
