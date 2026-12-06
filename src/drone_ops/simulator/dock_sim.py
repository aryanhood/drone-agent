"""Compatibility facade delegating site metadata & geometry to `sites.presets` and `flight.airspace`."""

from __future__ import annotations

from typing import Any

from drone_ops.flight.airspace import haversine_m, point_in_polygon
from drone_ops.sites.presets import build_default_sites

_DEFAULT_ROTTERDAM = build_default_sites()[0]

DOCK_ID = _DEFAULT_ROTTERDAM.dock_id
DRONE_ID = _DEFAULT_ROTTERDAM.drone_id
DOCK_HOME = {"lat": _DEFAULT_ROTTERDAM.dock_home.lat, "lon": _DEFAULT_ROTTERDAM.dock_home.lon}
SITE_PERIMETER = [(p.lat, p.lon) for p in _DEFAULT_ROTTERDAM.perimeter]
FLARE_STACK_NFZ = [(p.lat, p.lon) for p in _DEFAULT_ROTTERDAM.no_fly_zones[0].polygon]
SCENARIOS: dict[str, dict[str, Any]] = {
    s.scenario_id: s.model_dump() for s in _DEFAULT_ROTTERDAM.scenarios
}
ZONE_DEFAULT_FRAMES = dict(_DEFAULT_ROTTERDAM.zone_frames)


def site_map_metadata() -> dict[str, Any]:
    """Return default site polygons, dock location, and scenarios."""
    return {
        "site_name": _DEFAULT_ROTTERDAM.name,
        "dock": {"dock_id": DOCK_ID, "drone_id": DRONE_ID, **DOCK_HOME},
        "site_perimeter": [{"lat": p[0], "lon": p[1]} for p in SITE_PERIMETER],
        "flare_stack_nfz": [{"lat": p[0], "lon": p[1]} for p in FLARE_STACK_NFZ],
        "scenarios": list(SCENARIOS.values()),
    }


__all__ = [
    "DOCK_HOME",
    "DOCK_ID",
    "DRONE_ID",
    "FLARE_STACK_NFZ",
    "SCENARIOS",
    "SITE_PERIMETER",
    "ZONE_DEFAULT_FRAMES",
    "haversine_m",
    "point_in_polygon",
    "site_map_metadata",
]
