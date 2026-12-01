"""Test-bed Drone-in-a-Box simulator modeled on Shell Pernis Rotterdam 'Rounds by Exception'."""

from __future__ import annotations

import math
import statistics
from typing import Any

from drone_ops.config import Settings
from drone_ops.models import AlarmWebhook, TelemetrySnapshot, utc_now_iso

DOCK_ID = "DOCK_X2_PERNIS_01"
DRONE_ID = "DRONE_M3TD_01"
DOCK_HOME = {"lat": 51.8830, "lon": 4.3540}

# Refinery site perimeter modeled on Shell Pernis Rotterdam (~550 ha port complex)
SITE_PERIMETER: list[tuple[float, float]] = [
    (51.8810, 4.3505),
    (51.8860, 4.3505),
    (51.8860, 4.3595),
    (51.8810, 4.3595),
]

# Thermal Flare Stack No-Fly Zone (restricted high-heat airspace inside refinery)
FLARE_STACK_NFZ: list[tuple[float, float]] = [
    (51.8834, 4.3552),
    (51.8842, 4.3552),
    (51.8842, 4.3562),
    (51.8834, 4.3562),
]

SCENARIOS: dict[str, dict[str, Any]] = {
    "tank_farm_intrusion": {
        "scenario_id": "tank_farm_intrusion",
        "title": "Crude Tank Farm West Breach",
        "challenge": "Unauthorized vehicle & person near Crude Tank Farm West perimeter at dusk.",
        "expected": "VERIFIED_INCIDENT + Flink VMS Alert",
        "alarm": {
            "source": "scada-perimeter",
            "zone_id": "tank_farm_west",
            "lat": 51.8848,
            "lon": 4.3568,
            "rule": "Verify perimeter breach or unauthorized vehicle near Crude Tank Farm West",
            "severity": "critical",
            "scenario": "tank_farm_intrusion",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 84.0,
            "wind_kmh": 14.2,
            "wind_samples_kmh": [13.8, 14.2, 14.6],
            "altitude_m": 32.0,
            "heading_deg": 45.0,
            "frame_name": "north_gate_intruder.png",
        },
    },
    "steam_vent_false_positive": {
        "scenario_id": "steam_vent_false_positive",
        "title": "Cracker Unit B Steam Vent (Memory Test)",
        "challenge": "Routine refinery steam relief mimics smoke until operator pins GPS fix.",
        "expected": "Run 1: Incident -> Pin Fix -> Run 2: Suppressed by Spatial RAG",
        "alarm": {
            "source": "scada-thermal",
            "zone_id": "cracker_unit_b",
            "lat": 51.8824,
            "lon": 4.3578,
            "rule": "Detect abnormal smoke, steam leak, or thermal anomaly at Cracker Unit B manifold",
            "severity": "high",
            "scenario": "steam_vent_false_positive",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 79.0,
            "wind_kmh": 16.5,
            "wind_samples_kmh": [16.1, 16.5, 16.8],
            "altitude_m": 35.0,
            "heading_deg": 122.0,
            "frame_name": "steam_vent_artifact.png",
        },
    },
    "rotterdam_wind_abort": {
        "scenario_id": "rotterdam_wind_abort",
        "title": "Rotterdam Coastal Gust Safety Abort",
        "challenge": "Sustained North Sea wind gusts [44.0, 46.5, 45.2] km/h exceed 35 km/h BVLOS limit.",
        "expected": "ABORTED_PREFLIGHT (Deterministic Hard Block)",
        "alarm": {
            "source": "vms-motion",
            "zone_id": "south_jetty",
            "lat": 51.8842,
            "lon": 4.3522,
            "rule": "Inspect South Jetty perimeter during North Sea wind alert",
            "severity": "medium",
            "scenario": "rotterdam_wind_abort",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 88.0,
            "wind_kmh": 45.2,
            "wind_samples_kmh": [44.0, 46.5, 45.2],
            "altitude_m": 30.0,
            "heading_deg": 280.0,
            "frame_name": "clear_perimeter.png",
        },
    },
    "metallic_glare_hold": {
        "scenario_id": "metallic_glare_hold",
        "title": "Floating-Roof Tank Glare Hold",
        "challenge": "Drone flies at 85m over metallic tank roof into sun glare; naive AI guesses 'All Clear'.",
        "expected": "PERCEPTION_HOLD (Refuses blind clearance)",
        "alarm": {
            "source": "scada-perimeter",
            "zone_id": "tank_14_roof",
            "lat": 51.8819,
            "lon": 4.3554,
            "rule": "Inspect Floating-Roof Tank 14 seal for water pooling or rim damage",
            "severity": "high",
            "scenario": "metallic_glare_hold",
        },
        "defaults": {
            "dock_online": True,
            "battery_pct": 76.0,
            "wind_kmh": 12.0,
            "wind_samples_kmh": [11.8, 12.0, 12.4],
            "altitude_m": 85.0,
            "heading_deg": 175.0,
            "frame_name": "low_vis_glare.png",
        },
    },
}

ZONE_DEFAULT_FRAMES = {
    "tank_farm_west": "north_gate_intruder.png",
    "cracker_unit_b": "steam_vent_artifact.png",
    "tank_14_roof": "low_vis_glare.png",
    "south_jetty": "clear_perimeter.png",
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
    """Resolve telemetry defaults, median wind filtering, and frame for an incoming alarm."""
    if alarm.scenario and alarm.scenario in SCENARIOS:
        defaults = dict(SCENARIOS[alarm.scenario]["defaults"])
    else:
        defaults = {
            "dock_online": True,
            "battery_pct": 82.0,
            "wind_kmh": 15.0,
            "wind_samples_kmh": [14.8, 15.0, 15.2],
            "altitude_m": 34.0,
            "heading_deg": 90.0,
            "frame_name": ZONE_DEFAULT_FRAMES.get(alarm.zone_id, "clear_perimeter.png"),
        }

    defaults["wind_filter_applied"] = False
    if alarm.wind_samples_kmh is not None:
        samples = [float(s) for s in alarm.wind_samples_kmh]
        defaults["wind_samples_kmh"] = samples
        defaults["wind_kmh"] = round(float(statistics.median(samples)), 2)
        defaults["wind_filter_applied"] = len(samples) >= 3
    elif alarm.wind_kmh_override is not None:
        defaults["wind_kmh"] = float(alarm.wind_kmh_override)
        defaults["wind_samples_kmh"] = [float(alarm.wind_kmh_override)]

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
        "site_name": "Shell Pernis Rotterdam (Digital Twin Test-Bed)",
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
