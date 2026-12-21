# Dynamic Envelope

[![CI](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml/badge.svg)](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml)

Dynamic Envelope maintains an ego-centric moving safety volume around an autonomous aircraft, computes analytic 4D Closest Point of Approach (`t_cpa`, `d_cpa`) and Time to Collision (`ttc_s`) across fused obstacle tracks, and selects a geofence-, altitude-, separation-, and battery-constrained Detect-and-Avoid (DAA) maneuver.

Package name: `dynamic-envelope` (PEP 561 typed via `py.typed`, Python 3.11+).

## How it works

1. **Moving Safety Volume** — A heading-aligned box (default `40 m × 40 m` horizontal, `±15 m` vertical) projects around the aircraft in local East-North-Up (ENU) coordinates and maps its four corners to WGS84.
2. **4D CPA/TTC Prediction** — For every fused track (3D LiDAR, mmWave radar, ADS-B, optical depth), `compute_4d_cpa` computes analytic 3D closest approach over `max(15.0, threat_horizon_s)`. Active separation breaches report `ttc_s = 0.0`.
3. **Constrained Avoidance & Rejoin** — When a threat requires avoidance, the solver evaluates candidates in priority order (`LATERAL_DETOUR_RIGHT`, `LATERAL_DETOUR_LEFT`, `VERTICAL_CLIMB`, `HOLD_YIELD`). Every candidate must:
   - stay inside the site perimeter, within `[0, max_altitude_m]`, and clear of buffered No-Fly Zones along the **entire flight segment** (`is_segment_geofence_safe`, preventing narrow-NFZ tunneling);
   - maintain battery above `reserve_battery_pct`;
   - satisfy post-maneuver separation and 4D CPA clearance against **all** active tracks without moving closer to an approaching threat;
   - emit concrete `target_lat`, `target_lon`, and `target_alt_m` coordinates for downstream execution, with `compute_rejoin_leg` verifying the return path to the next mission waypoint.
4. **DJI Cloud API Ingestion** — `pose_from_dji_osd` parses `thing/product/{sn}/osd` JSON payloads (both top-level and nested `{"data": {...}}`) with strict finite-number and null-safe validation.

## Coordinate, Velocity & Heading Conventions

| Quantity | Convention |
|---|---|
| `lat`, `lon` | WGS84 decimal degrees (`lat ∈ [-90, 90]`, `lon ∈ [-180, 180]`) |
| `alt_m` | Altitude AGL in meters (`[0, 500]`) |
| `heading_deg` | Compass azimuth in degrees clockwise from True North (`0° = North`, `90° = East`, `180° = South`, `270° = West`) |
| `vx_mps` | Local ENU **East** velocity component (`+` East, `m/s`) |
| `vy_mps` | Local ENU **North** velocity component (`+` North, `m/s`) |
| `vz_mps` | Local ENU **Up** velocity component (`+` Climb, `m/s`) |

## Example

```python
from dynamic_envelope import (
    AirspaceConfig,
    GeoPoint,
    NoFlyZone,
    ObstacleTrack,
    compute_rejoin_leg,
    evaluate_envelope,
    pose_from_dji_osd,
)

home = GeoPoint(lat=51.8830, lon=4.3540)
perimeter = [
    GeoPoint(lat=51.8810, lon=4.3505),
    GeoPoint(lat=51.8860, lon=4.3505),
    GeoPoint(lat=51.8860, lon=4.3595),
    GeoPoint(lat=51.8810, lon=4.3595),
]
nfzs = [
    NoFlyZone(
        nfz_id="flare_stack",
        name="Flare Stack Exclusion",
        polygon=[
            GeoPoint(lat=51.8831, lon=4.3536),
            GeoPoint(lat=51.8836, lon=4.3536),
            GeoPoint(lat=51.8836, lon=4.3545),
            GeoPoint(lat=51.8831, lon=4.3545),
        ],
        min_alt_m=0.0,
        max_alt_m=150.0,
        buffer_m=12.0,
    )
]

osd_json = {
    "data": {
        "latitude": 51.88327,
        "longitude": 4.35342,
        "height": 32.0,
        "attitude_head": 0.0,
        "horizontal_speed": 5.0,
        "vertical_speed": 0.0,
        "battery": {"capacity_percent": 84},
    }
}
pose = pose_from_dji_osd(osd_json)
airspace = AirspaceConfig(origin=home, perimeter=perimeter, no_fly_zones=nfzs)

state = evaluate_envelope(
    airspace=airspace,
    pose=pose,
    obstacles=[
        ObstacleTrack(
            label="Harbor UAV",
            category="uav",
            sensor_sources=["lidar_3d", "mmwave_radar", "adsb"],
            lat=51.88340,
            lon=4.35342,
            alt_m=32.0,
            vx_mps=0.0,
            vy_mps=-5.0,
            radius_m=4.0,
        )
    ],
)

print(state.status, state.avoidance.action, state.avoidance.geofence_safe)
if state.avoidance.target_lat is not None and state.avoidance.target_lon is not None:
    next_wp = GeoPoint(lat=51.8842, lon=4.3530)
    rejoin_ok = compute_rejoin_leg(
        airspace,
        GeoPoint(lat=state.avoidance.target_lat, lon=state.avoidance.target_lon),
        state.avoidance.target_alt_m or pose.alt_m,
        next_wp,
        pose.alt_m,
    )
    print("Rejoin leg safe:", rejoin_ok)
```

## Results

| Check | Result |
|---|---|
| Unit tests (`pytest -v`) | 28 of 28 pass |
| Throughput (`100` evaluations) | ~32 ms (>3,000 Hz; budget < 500 ms) |
| Static checks | `ruff check` & `ruff format --check` pass (Python 3.11 / 3.12) |

## Run it in 3 steps

```bash
pip install -e ".[dev]"
ruff check src tests && ruff format --check src tests
pytest -v
```

## License

Apache-2.0.

## Built with

Python, Pydantic v2, pytest, Ruff.

Author: Aryan Hood | [LinkedIn](https://www.linkedin.com/in/aryanhood/)
