# Dynamic Envelope

[![CI](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml/badge.svg)](https://github.com/aryanhood/drone-agent/actions/workflows/ci.yml)

Dynamic Envelope is a velocity-scaled strategic and tactical 4D airspace deconfliction, multi-aircraft fleet deconfliction, and Dock-First / Remote Alternate Landing Pad (RALP) diversion engine for autonomous Drone-in-a-Box BVLOS fleets. It combines 60-second ADS-B/UTM manned-traffic well-clear separation, exact polygon-edge geofence-safe detouring, wind-vector and high-temperature battery-aware dock-first diversion, and SOP-050 multi-dock vertical stratification.

Package name: `dynamic-envelope` (PEP 561 typed via `py.typed`, Python 3.11+).

## How it works

1. **Velocity-Scaled Strategic ADS-B / UTM Deconfliction (`STRATEGIC`)** — For manned traffic (`manned_aircraft`, `helicopter`, `adsb_aircraft`), `compute_effective_horizon` expands lookahead to `max(60.0, threat_horizon_s)` and `compute_velocity_scaled_clearance` builds a cylindrical well-clear volume (`120 m–500 m` horizontal scaled by `closing_speed_mps * 10`, `30 m` vertical). Rather than attempting an unrealistic tactical sidestep against fast manned aircraft, the solver prefers smooth `ALTITUDE_STEP_DOWN`, `DIVERT_ALTERNATE_PAD` when airspace or vertical clearance is constrained, or `HOLD_YIELD`.
2. **Tactical Static-Structure & UAV Geofence-Safe Detouring (`TACTICAL`)** — Maintains a heading-aligned moving safety volume (`40 m × 40 m` horizontal, `±15 m` vertical) in local East-North-Up (ENU) coordinates, applies wider buffers (`15–30 m`) for static/slow structures (`crane`, `tower`, `structure`) and standard tactical radii for `uav`/`drone` tracks, and evaluates `LATERAL_DETOUR_RIGHT`, `LATERAL_DETOUR_LEFT`, `VERTICAL_CLIMB`, and `HOLD_YIELD`. Every candidate must:
   - stay inside the site perimeter (verified via exact 2D polygon-edge intersection in `is_segment_geofence_safe`, preventing concave-notch clipping even between discrete sample points), within `[0, max_altitude_m]`, and clear of buffered No-Fly Zones along the **entire flight segment** (preventing narrow-NFZ tunneling);
   - preserve battery above `reserve_battery_pct`;
   - maintain post-maneuver separation and 4D CPA clearance against **all** active tracks without moving closer to an approaching threat;
   - emit concrete `target_lat`, `target_lon`, and `target_alt_m` coordinates, with `compute_rejoin_leg` verifying the return path to the next mission waypoint.
3. **Dock-First Alternate Landing & Environmental Battery Physics** — `select_alternate_landing_pad` evaluates candidate `LandingPad` docks (`pad_type="dock"`) and unpowered RALP pads (`pad_type="ralp"`) when a primary home dock is unavailable or `occupied=True`. It prefers the nearest healthy, unoccupied powered `"dock"` (enabling recharge and mission resumption) before falling back to an unpowered `"ralp"`, filters by `max_wind_mps`, verifies full cruise-and-descent geofence/NFZ safety, computes exact headwind/tailwind vector energy from `wind_from_deg` (or conservatively assumes full headwind if omitted), and applies desert density-altitude & thermal battery derating (`+1.2%/°C` above `35°C`, e.g. `+18%` at `50°C`).
4. **Multi-Aircraft Fleet Deconfliction (`SOP-050`)** — `evaluate_fleet_deconfliction` evaluates simultaneous company `FleetDroneTrack` aircraft across multi-dock sites, detects horizontal/vertical separation breaches now or within a 15-second CPA lookahead, and assigns stratified vertical altitude layers strictly within `[15.0, airspace.max_altitude_m]` (or recommends `HOLD_YIELD` when site ceiling prevents full vertical separation).
5. **DJI Cloud API Ingestion** — `pose_from_dji_osd` parses `thing/product/{sn}/osd` JSON payloads (both top-level and nested `{"data": {...}}`) with strict finite-number and null-safe validation.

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
    DronePose,
    FleetDroneTrack,
    GeoPoint,
    LandingPad,
    NoFlyZone,
    ObstacleTrack,
    compute_rejoin_leg,
    evaluate_envelope,
    evaluate_fleet_deconfliction,
    pose_from_dji_osd,
    select_alternate_landing_pad,
)

home = GeoPoint(lat=51.8830, lon=4.3540)
perimeter = [
    GeoPoint(lat=51.8700, lon=4.3320),
    GeoPoint(lat=51.8960, lon=4.3320),
    GeoPoint(lat=51.8960, lon=4.3760),
    GeoPoint(lat=51.8700, lon=4.3760),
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
airspace = AirspaceConfig(origin=home, perimeter=perimeter, no_fly_zones=nfzs)

osd_json = {
    "data": {
        "latitude": 51.88327,
        "longitude": 4.35342,
        "height": 60.0,
        "attitude_head": 0.0,
        "horizontal_speed": 5.0,
        "vertical_speed": 0.0,
        "battery": {"capacity_percent": 78},
    }
}
pose = pose_from_dji_osd(osd_json)

# 1. Strategic ADS-B deconfliction (60s lookahead, velocity-scaled well-clear)
strategic_state = evaluate_envelope(
    airspace=airspace,
    pose=pose,
    obstacles=[
        ObstacleTrack(
            label="ADS-B Medevac Helicopter",
            category="helicopter",
            sensor_sources=["adsb"],
            lat=51.8960,
            lon=4.35342,
            alt_m=78.0,
            vx_mps=0.0,
            vy_mps=-45.0,
            radius_m=5.0,
        )
    ],
)
print(
    strategic_state.status,
    strategic_state.avoidance.deconfliction_mode,
    strategic_state.avoidance.action,
    strategic_state.avoidance.target_alt_m,
)

# 2. Tactical UAV geofence-safe detour + rejoin check
tactical_state = evaluate_envelope(
    airspace=airspace,
    pose=pose.model_copy(update={"alt_m": 32.0}),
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
print(tactical_state.status, tactical_state.avoidance.action, tactical_state.avoidance.geofence_safe)
if tactical_state.avoidance.target_lat is not None and tactical_state.avoidance.target_lon is not None:
    rejoin_ok = compute_rejoin_leg(
        airspace,
        GeoPoint(lat=tactical_state.avoidance.target_lat, lon=tactical_state.avoidance.target_lon),
        tactical_state.avoidance.target_alt_m or 32.0,
        GeoPoint(lat=51.8842, lon=4.3530),
        32.0,
    )
    print("Rejoin leg safe:", rejoin_ok)

# 3. Dock-First diversion with wind-vector & desert temperature battery derating
pads = [
    LandingPad(
        pad_id="dock_home",
        name="Primary Home Dock",
        location=home,
        available=False,
        is_primary=True,
        pad_type="dock",
    ),
    LandingPad(
        pad_id="ralp_west",
        name="West Perimeter RALP",
        location=GeoPoint(lat=51.8832, lon=4.3515),
        available=True,
        max_wind_mps=14.0,
        pad_type="ralp",
    ),
    LandingPad(
        pad_id="dock_alt_west",
        name="West Substation Dock 2",
        location=GeoPoint(lat=51.8832, lon=4.3490),
        available=True,
        occupied=False,
        max_wind_mps=14.0,
        pad_type="dock",
    ),
]
diversion = select_alternate_landing_pad(
    airspace=airspace,
    pose=pose,
    pads=pads,
    wind_mps=6.5,
    wind_from_deg=270.0,
    ambient_temp_c=45.0,
    reserve_battery_pct=15.0,
)
if diversion is not None:
    print(
        "Diversion:",
        diversion.selected_pad_id,
        diversion.pad_type,
        diversion.distance_m,
        diversion.estimated_battery_pct,
    )

# 4. Multi-aircraft fleet deconfliction (SOP-050 vertical layer stratification)
fleet_result = evaluate_fleet_deconfliction(
    airspace=airspace,
    active_drones=[
        FleetDroneTrack(
            drone_id="m4td_dock1",
            dock_id="dock_1",
            pose=DronePose(lat=51.8830, lon=4.3530, alt_m=45.0, vx_mps=8.0),
        ),
        FleetDroneTrack(
            drone_id="m4td_dock2",
            dock_id="dock_2",
            pose=DronePose(lat=51.8830, lon=4.3542, alt_m=45.0, vx_mps=-8.0),
        ),
    ],
)
print("Fleet deconfliction:", fleet_result.status, fleet_result.altitude_assignments)
```

## Results

| Check | Result |
|---|---|
| Unit tests (`pytest -v`) | 52 of 52 pass |
| Throughput (`100` evaluations) | < 50 ms (>2,000 Hz; budget < 500 ms) |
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
