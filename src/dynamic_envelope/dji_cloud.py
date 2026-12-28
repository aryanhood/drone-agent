"""DJI Cloud API OSD telemetry parser for DJI Dock 3 & Matrice 4TD aircraft."""

from __future__ import annotations

import math
from typing import Any

from dynamic_envelope.models import DronePose


def _parse_finite_float(raw: Any, field: str) -> float:
    if isinstance(raw, bool):
        raise ValueError(f"OSD field '{field}' must be a finite number, got bool")
    try:
        val = float(raw)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"OSD field '{field}' must be a finite number, got {raw!r}") from exc
    if not math.isfinite(val):
        raise ValueError(f"OSD field '{field}' must be finite, got {raw!r}")
    return val


def _parse_required_finite_float(data: dict[str, Any], field: str) -> float:
    if field not in data or data[field] is None:
        raise ValueError(f"OSD payload missing required numeric field '{field}'")
    return _parse_finite_float(data[field], field)


def _parse_optional_finite_float(data: dict[str, Any], field: str, default: float) -> float:
    raw = data.get(field)
    if raw is None:
        return default
    return _parse_finite_float(raw, field)


def pose_from_dji_osd(payload: dict[str, Any]) -> DronePose:
    """Parse DJI Cloud API `thing/product/{sn}/osd` JSON payload into a DronePose.

    Accepts either top-level OSD fields or the nested MQTT envelope ``{"data": {...}}``.
    Prefers ``elevation`` (relative takeoff height AGL) over ``height`` (WGS84 ellipsoid height),
    falling back to ``height`` only when ``elevation`` is missing or ``None``.
    """
    if not isinstance(payload, dict):
        raise ValueError("OSD payload must be a JSON object")

    raw_data = payload.get("data")
    if raw_data is not None:
        if not isinstance(raw_data, dict):
            raise ValueError("OSD payload 'data' field must be a JSON object")
        data = raw_data
    else:
        data = payload

    lat = _parse_required_finite_float(data, "latitude")
    lon = _parse_required_finite_float(data, "longitude")

    if data.get("elevation") is not None:
        raw_alt = _parse_optional_finite_float(data, "elevation", 0.0)
    else:
        raw_alt = _parse_optional_finite_float(data, "height", 0.0)
    alt_m = max(0.0, raw_alt)

    heading_deg = _parse_optional_finite_float(data, "attitude_head", 0.0) % 360.0
    horiz_speed = _parse_optional_finite_float(data, "horizontal_speed", 0.0)
    if horiz_speed < 0.0:
        raise ValueError(f"OSD field 'horizontal_speed' cannot be negative, got {horiz_speed}")
    vz_mps = _parse_optional_finite_float(data, "vertical_speed", 0.0)

    rad = math.radians(heading_deg)
    vx_mps = round(horiz_speed * math.sin(rad), 3)
    vy_mps = round(horiz_speed * math.cos(rad), 3)

    battery_obj = data.get("battery")
    if isinstance(battery_obj, dict) and battery_obj.get("capacity_percent") is not None:
        battery_pct = _parse_finite_float(
            battery_obj["capacity_percent"], "battery.capacity_percent"
        )
    else:
        battery_pct = _parse_optional_finite_float(data, "battery_pct", 80.0)

    return DronePose(
        lat=lat,
        lon=lon,
        alt_m=alt_m,
        heading_deg=heading_deg,
        vx_mps=vx_mps,
        vy_mps=vy_mps,
        vz_mps=vz_mps,
        battery_pct=max(0.0, min(100.0, battery_pct)),
    )
