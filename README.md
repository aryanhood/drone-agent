# Dynamic Envelope (`dynamic-envelope`)

Moving spatial safety volume, analytic 4D Closest Point of Approach (`CPA` / `TTC`), and geofence/battery-constrained Detect-and-Avoid (`DAA`) for autonomous Drone-in-a-Box operations targeting **DJI Dock 3 + Matrice 4TD** (3D LiDAR + mmWave Radar + ADS-B) and MAVLink/ROS 2 fleets.

## High-Level Functionality

### 1. Ego-Centric Moving Envelope
* **Pose-Anchored Geometry (`geometry.py`):** Projects a heading-aligned horizontal square (`40 m × 40 m`, `±15 m` vertical) in local ENU meters around live aircraft coordinates.
* **DJI Cloud API Adapter (`dji_cloud.py`):** Maps DJI Dock 3 / Matrice 4TD `thing/product/{sn}/osd` JSON payloads into typed `DronePose` states (`vx`, `vy`, `vz`, heading, AGL height, battery reserve).

### 2. 4D World Model & Trajectory Prediction
* **Analytic 3D CPA & TTC (`solver.py`):** Computes exact Closest Point of Approach (`t_cpa_s`, `d_cpa_m`) and Time-to-Collision (`ttc_s`) from relative obstacle/aircraft vectors fused across `lidar_3d`, `mmwave_radar`, `adsb`, and `optical_depth`.
* **Threat Classification:** Ranks tracked objects as `NONE`, `MONITOR`, `WARNING`, or `CRITICAL` and outputs predicted WGS84 future positions.

### 3. Geofence & Battery-Constrained Avoidance
* **Ordered Deterministic Solver:** Evaluates candidate maneuvers in priority order (`LATERAL_DETOUR_RIGHT` → `LATERAL_DETOUR_LEFT` → `VERTICAL_CLIMB` → `HOLD_YIELD`).
* **Hard Invariants:** Rejects any avoidance offset that exits the site perimeter, enters a buffered 3D `NoFlyZone`, exceeds `max_altitude_m`, or violates `reserve_battery_pct`.

## Public API

```python
from dynamic_envelope import AirspaceConfig, GeoPoint, ObstacleTrack, evaluate_envelope, pose_from_dji_osd

pose = pose_from_dji_osd(osd_json)
state = evaluate_envelope(
    airspace=AirspaceConfig(origin=home, perimeter=perimeter, no_fly_zones=nfzs),
    pose=pose,
    obstacles=[
        ObstacleTrack(
            label="Jib Crane Boom",
            category="crane",
            sensor_sources=["lidar_3d", "mmwave_radar"],
            lat=51.8832,
            lon=4.3532,
            alt_m=32.0,
            vx_mps=1.2,
            vy_mps=-1.5,
        )
    ],
)
# state.status -> "CLEAR" | "TRACKING" | "AVOIDING"
# state.avoidance -> action, ENU/altitude offsets, geofence_safe, battery_safe
```

## Build & Test

```bash
pip install -e ".[dev]"
ruff check src tests
pytest -v
```
