"""DJI Cloud API OSD telemetry parser for DJI Dock 3 & Matrice 4TD aircraft."""

from __future__ import annotations

import math
from typing import Any

from dynamic_envelope.models import DronePose


def pose_from_dji_osd(payload: dict[str, Any]) -> DronePose:
    """Parse DJI Cloud API `thing/product/{sn}/osd` JSON payload into a DronePose.

    Accepts either top-level OSD fields or the nested MQTT envelope ``{"data": {...}}``.
    """
    data = payload.get("data") if isinstance(payload.get("data"), dict) else payload
    if not isinstance(data, dict):
        raise ValueError("OSD payload must be a JSON object")

    lat = float(data["latitude"])
    lon = float(data["longitude"])
    alt_m = max(0.0, float(data.get("height", data.get("elevation", 0.0))))
    heading_deg = float(data.get("attitude_head", 0.0)) % 360.0
    horiz_speed = float(data.get("horizontal_speed", 0.0))
    vz_mps = float(data.get("vertical_speed", 0.0))

    rad = math.radians(heading_deg)
    vx_mps = round(horiz_speed * math.sin(rad), 3)
    vy_mps = round(horiz_speed * math.cos(rad), 3)

    battery_obj = data.get("battery")
    if isinstance(battery_obj, dict) and "capacity_percent" in battery_obj:
        battery_pct = float(battery_obj["capacity_percent"])
    else:
        battery_pct = float(data.get("battery_pct", 80.0))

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
