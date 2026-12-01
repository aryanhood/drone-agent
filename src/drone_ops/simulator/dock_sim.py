"""Test-bed Drone-in-a-Box simulator: site geofences, telemetry state machine, and scenarios."""

from __future__ import annotations

import math
from typing import Any

from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook, TelemetrySnapshot, utc_now_iso

DOCK_ID = "DOCK_X2_PUNE_01"
DRONE_ID = "DRONE_M3D_01"
DOCK_HOME = {"lat": 18.5200, "lon": 73.8560}

# Industrial site perimeter polygon (approx. 500m x 450m plant in Pune)
SITE_PERIMETER: list[tuple[float, float]] = [
    (18.5180, 73.8540),
    (18.5228, 73.8540),
    (18.5228, 73.8595),
    (18.5180, 73.8595),
]

# Thermal Flare Stack No-Fly Zone (restricted airspace inside the plant)
FLARE_STACK_NFZ: list[tuple[float, float]] = [
    (18.5202, 73.8570),
    (18.5210, 73.8570),
    (18.5210, 73.8578),
    (18.5202, 73.8578),
]

SCENARIOS: dict[str, dict[str, Any]] = {
    "north_gate_intrusion": {
        "scenario_id": "north_gate_intrusion",
        "title": "North Gate Perimeter Breach",
        "challenge": "Real unauthorized vehicle & person near North Gate at dusk.",
        "expected": "VERIFIED_INCIDENT + Flink VMS Alert",
        "alarm": {
            "source": "scada-perimeter",
            "zone_id": "north_gate",
            "lat": 18.5218,
            "lon": 73.8576,
            "rule": "Detect any unauthorized vehicle or person near the North Perimeter Gate",
            "severity": "critical",
            "scenario": "north_gate_intrusion",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 84.0,
            "wind_kmh": 14.2,
            "altitude_m": 32.0,
            "heading_deg": 45.0,
            "frame_name": "north_gate_intruder.png",
        },
    },
    "steam_vent_false_positive": {
        "scenario_id": "steam_vent_false_positive",
        "title": "Sector B Steam Vent (Memory Test)",
        "challenge": "Recurring refinery steam plume mimics smoke until operator pins GPS fix.",
        "expected": "Run 1: Incident -> Pin Fix -> Run 2: Suppressed by Spatial RAG",
        "alarm": {
            "source": "scada-thermal",
            "zone_id": "sector_b_refinery",
            "lat": 18.5194,
            "lon": 73.8584,
            "rule": "Detect smoke, steam leak, or thermal anomaly near Sector B refinery pipes",
            "severity": "high",
            "scenario": "steam_vent_false_positive",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 79.0,
            "wind_kmh": 16.5,
            "altitude_m": 35.0,
            "heading_deg": 122.0,
            "frame_name": "steam_vent_artifact.png",
        },
    },
    "high_wind_abort": {
        "scenario_id": "high_wind_abort",
        "title": "High-Wind Preflight Safety Abort",
        "challenge": "Alarm fires during 46.5 km/h storm gust (above 35 km/h BVLOS limit).",
        "expected": "ABORTED_PREFLIGHT (Deterministic Hard Block)",
        "alarm": {
            "source": "vms-motion",
            "zone_id": "solar_west",
            "lat": 18.5210,
            "lon": 73.8550,
            "rule": "Inspect West Solar array for perimeter intrusion",
            "severity": "medium",
            "scenario": "high_wind_abort",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 88.0,
            "wind_kmh": 46.5,
            "altitude_m": 30.0,
            "heading_deg": 280.0,
            "frame_name": "clear_perimeter.png",
        },
    },
    "sun_glare_hold": {
        "scenario_id": "sun_glare_hold",
        "title": "Sun Glare Perception Hold",
        "challenge": "Drone flies at 85m into harsh lens glare; naive AI guesses 'All Clear'.",
        "expected": "PERCEPTION_HOLD (Refuses blind clearance)",
        "alarm": {
            "source": "scada-perimeter",
            "zone_id": "south_yard",
            "lat": 18.5189,
            "lon": 73.8569,
            "rule": "Inspect South Yard fence for damage or breach",
            "severity": "high",
            "scenario": "sun_glare_hold",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 76.0,
            "wind_kmh": 12.0,
            "altitude_m": 85.0,
            "heading_deg": 175.0,
            "frame_name": "low_vis_glare.png",
        },
    },
}

ZONE_DEFAULT_FRAMES = {
    "north_gate": "north_gate_intruder.png",
    "sector_b_refinery": "steam_vent_artifact.png",
    "south_yard": "low_vis_glare.png",
    "solar_west": "clear_perimeter.png",
    "flare_nfz": "clear_perimeter.png",
}


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two WGS84 coordinates."""
    r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return round(2.0 * r * math.atan2(math.sqrt(a), math.sqrt(1.0 - a)), 2)


def point_in_polygon(lat: float, lon: float, polygon: list[tuple[float, float]]) -> bool:
    """Ray-casting point-in-polygon check."""
    inside = False
    n = len(polygon)
    j = n - 1
    for i in range(n):
        yi, xi = polygon[i]
        yj, xj = polygon[j]
        intersect = ((yi > lat) != (yj > lat)) and (
            lon < (xj - xi) * (lat - yi) / ((yj - yi) or 1e-12) + xi
        )
        if intersect:
            inside = not inside
        j = i
    return inside


def resolve_scenario_defaults(alarm: AlarmWebhook) -> dict[str, Any]:
    """Resolve test-bed telemetry defaults & aerial frame for an incoming alarm."""
    if alarm.scenario and alarm.scenario in SCENARIOS:
        defaults = dict(SCENARIOS[alarm.scenario]["defaults"])
    else:
        defaults = {
            "dock_online": True,
            "battery_pct": 82.0,
            "wind_kmh": 15.0,
            "altitude_m": 34.0,
            "heading_deg": 90.0,
            "frame_name": ZONE_DEFAULT_FRAMES.get(alarm.zone_id, "clear_perimeter.png"),
        }

    if alarm.wind_kmh_override is not None:
        defaults["wind_kmh"] = alarm.wind_kmh_override
    if alarm.battery_pct_override is not None:
        defaults["battery_pct"] = alarm.battery_pct_override
    if alarm.altitude_m_override is not None:
        defaults["altitude_m"] = alarm.altitude_m_override
    if alarm.dock_online_override is not None:
        defaults["dock_online"] = alarm.dock_online_override
    return defaults


def build_preflight_telemetry(alarm: AlarmWebhook) -> TelemetrySnapshot:
    """Return initial docked/preflight telemetry snapshot at DOCK_HOME."""
    d = resolve_scenario_defaults(alarm)
    return TelemetrySnapshot(
        dock_id=DOCK_ID,
        drone_id=DRONE_ID,
        state="PREFLIGHT",
        dock_online=bool(d["dock_online"]),
        battery_pct=float(d["battery_pct"]),
        wind_kmh=float(d["wind_kmh"]),
        altitude_m=0.0,
        lat=DOCK_HOME["lat"],
        lon=DOCK_HOME["lon"],
        heading_deg=float(d["heading_deg"]),
        timestamp=utc_now_iso(),
    )


def simulate_flight_history(
    alarm: AlarmWebhook,
    preflight: TelemetrySnapshot,
    approved: bool,
    settings: Settings,
) -> tuple[TelemetrySnapshot, list[TelemetrySnapshot]]:
    """Produce realistic drone state progression from DOCK_HOME to target and back."""
    d = resolve_scenario_defaults(alarm)
    target_alt = float(d["altitude_m"])
    if not approved:
        aborted = preflight.model_copy(
            update={"state": "ABORTED", "altitude_m": 0.0, "timestamp": utc_now_iso()}
        )
        return aborted, [preflight, aborted]

    mid_lat = round((DOCK_HOME["lat"] + alarm.lat) / 2.0, 6)
    mid_lon = round((DOCK_HOME["lon"] + alarm.lon) / 2.0, 6)
    bat = preflight.battery_pct

    launching = preflight.model_copy(
        update={"state": "LAUNCHING", "altitude_m": 15.0, "battery_pct": round(bat - 1.2, 1)}
    )
    transit = preflight.model_copy(
        update={
            "state": "TRANSIT",
            "altitude_m": target_alt,
            "lat": mid_lat,
            "lon": mid_lon,
            "battery_pct": round(bat - 2.8, 1),
        }
    )
    inspecting = preflight.model_copy(
        update={
            "state": "INSPECTING",
            "altitude_m": target_alt,
            "lat": alarm.lat,
            "lon": alarm.lon,
            "battery_pct": round(max(bat - 4.5, settings.min_battery_pct - 5.0), 1),
        }
    )
    rth = preflight.model_copy(
        update={
            "state": "RTH",
            "altitude_m": target_alt,
            "lat": mid_lat,
            "lon": mid_lon,
            "battery_pct": round(max(bat - 6.0, 5.0), 1),
        }
    )
    landed = preflight.model_copy(
        update={
            "state": "LANDED",
            "altitude_m": 0.0,
            "lat": DOCK_HOME["lat"],
            "lon": DOCK_HOME["lon"],
            "battery_pct": round(max(bat - 7.5, 5.0), 1),
        }
    )
    return inspecting, [preflight, launching, transit, inspecting, rth, landed]


def site_map_metadata() -> dict[str, Any]:
    """Return site polygons, dock location, and scenarios for the live UI map."""
    return {
        "dock": {"dock_id": DOCK_ID, "drone_id": DRONE_ID, **DOCK_HOME},
        "site_perimeter": [{"lat": p[0], "lon": p[1]} for p in SITE_PERIMETER],
        "flare_stack_nfz": [{"lat": p[0], "lon": p[1]} for p in FLARE_STACK_NFZ],
        "scenarios": [
            {
                "scenario_id": s["scenario_id"],
                "title": s["title"],
                "challenge": s["challenge"],
                "expected": s["expected"],
                "alarm": s["alarm"],
                "defaults": s["defaults"],
            }
            for s in SCENARIOS.values()
        ],
    }
