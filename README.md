<p align="center">
  <img src="assets/banner.svg" alt="DroneOps X2 — Dynamic Spatial Envelope & 4D Detect-and-Avoid" width="100%" />
</p>

<p align="center">
  <strong>Dynamic Spatial Envelope &amp; 4D Detect-and-Avoid (<code>dynamic-envelope</code>)</strong><br/>
  Ego-centric moving safety volume, 4D trajectory prediction, and geofence-constrained avoidance for autonomous Drone-in-a-Box fleets.
</p>

---

## Problem Statement

Enterprise Drone-in-a-Box platforms handle static no-fly zones (buildings, flare stacks, fixed perimeters) well, but BVLOS industrial sites—container ports, offshore vessels, refineries, and rail yards—contain **moving obstacles** that invalidate pre-planned paths mid-flight:

* Slewing gantry and jib crane booms
* Non-cooperative harbor UAVs and bird flocks
* Cooperative low-altitude manned traffic (`ADS-B`)

`dynamic-envelope` adds an autonomous **Perception → 4D World Model → Constrained Action** layer around the active aircraft. Anchored continuously to the drone's live GNSS/IMU radio pose, it maintains a heading-aligned moving spatial envelope (`40 m × 40 m` horizontal, `±15 m` vertical), predicts 3D+time intersections (`t_cpa`, `d_cpa`, `TTC`), and outputs deterministic avoidance maneuvers that strictly honor site perimeters, buffered 3D no-fly zones, altitude limits, and landing battery reserves.

---

## Target Hardware Baseline (`DJI Dock 3 + Matrice 4TD`)

Designed for next-generation enterprise Drone-in-a-Box deployments (`DJI Cloud API` over MQTT/WebSocket), alongside `MAVLink v2` and `ROS 2` bridges for NDAA-compliant and open-autopilot fleets.

| Subsystem | Matrice 4TD / Dock 3 Specification | Role in `dynamic-envelope` |
| :--- | :--- | :--- |
| **Obstacle Sensing Module** | Rotating **3D LiDAR + mmWave Radar** (12 mm wire-level detection at 15 m/s) | All-weather point/velocity tracks inside the moving square |
| **Omnidirectional Vision** | 6-direction fisheye vision + downward IR | Close-range envelope boundary verification |
| **Cooperative Traffic** | Built-in **ADS-B** receiver | Manned aircraft / helicopter intruder tracks |
| **Optics & Thermal** | Wide/Tele RGB EO + 640×512 uncooled VOx thermal | Autonomous glare-to-thermal inspection failover |
| **Flight Envelope** | 54 min max endurance · 12 m/s wind resistance · IP55/IP56 | Wind-compensated energy reserve enforcement |
| **Autopilot Links** | DJI Cloud API · MAVLink v2 (SHA-256 signed) · ROS 2 (`rosbridge`) | Verified command execution & live telemetry ingestion |

---

## Architecture: Perception → 4D World Model → Constrained Action

```text
  [ LiDAR + mmWave Radar + ADS-B + Optical Depth + Radio Pose ]
                               │
                               ▼
  1. PERCEPTION  ──► Heading-aligned moving square (build_envelope_corners)
                     Projects dynamic tracks into aircraft body frame (E, N, U)
                               │
                               ▼
  2. WORLD MODEL ──► Analytic 4D CPA & TTC (compute_4d_cpa)
                     t_cpa = clamp(-(p_rel · v_rel) / ||v_rel||^2, 0, 15s)
                     d_cpa = ||p_rel + v_rel * t_cpa||
                               │
                               ▼
  3. ACTION      ──► Ordered Constrained Solver (evaluate_dynamic_envelope)
                     1) LATERAL_DETOUR_RIGHT (+16 m starboard)
                     2) LATERAL_DETOUR_LEFT  (+16 m port)
                     3) VERTICAL_CLIMB       (+10 m ceiling-checked)
                     4) HOLD_YIELD           (safe hover fallback)
                     Verified against: perimeter, buffered NFZs, & reserve battery
```

### Key Guarantees
* **Zero Blind-Corridor Escapes:** Candidate detour coordinates are validated against the exact ENU `SiteProfile.perimeter` polygon and every inflated `NoFlyZone` (`buffer_m` + active altitude band `[min_alt_m, max_alt_m]`).
* **Energy-Safe Maneuvering:** Lateral and vertical avoidance deltas deduct physics-based maneuver energy; if remaining charge would breach `SafetyEnvelope.reserve_landing_battery_pct`, the solver selects `HOLD_YIELD`.
* **Deterministic Auditability:** Every avoidance decision and track prediction (`t_cpa_s`, `d_cpa_m`, `ttc_s`, `geofence_safe`, `battery_safe`) is attached to `TelemetrySnapshot.perception_envelope` and sealed in the SHA-256 mission audit chain.

---

## Public Python & REST API

### Python Module (`drone_ops.flight.dynamic_envelope`)
```python
from drone_ops.flight import evaluate_dynamic_envelope
from drone_ops.models import DynamicObstacleTrack

envelope = evaluate_dynamic_envelope(
    site=active_site,
    drone_lat=51.8833,
    drone_lon=4.3533,
    drone_alt_m=32.0,
    drone_heading_deg=305.0,
    drone_vx_mps=-8.6,
    drone_vy_mps=6.0,
    battery_pct=84.0,
    obstacles=[
        DynamicObstacleTrack(
            track_id="trk_harbor_uav",
            label="Intruding Harbor UAV",
            category="uav",
            sensor_sources=["lidar_3d", "mmwave_radar", "adsb"],
            lat=51.88322,
            lon=4.35325,
            alt_m=32.0,
            vx_mps=1.4,
            vy_mps=1.6,
            radius_m=4.5,
        )
    ],
)
print(envelope.status, envelope.avoidance.action, envelope.avoidance.reason)
```

### REST Endpoint (`POST /api/v1/envelope/evaluate`)
Evaluates any instantaneous drone pose and fused obstacle track list against a site's live geofences and battery reserve rules, returning a `PerceptionEnvelope` JSON payload (`corners`, per-track `ttc_s` / `threat_level` / predicted position, and constrained `avoidance` vector).

---

## Console & Live Visualization

### 1. Spatial Operations Console (2D Map & Active Alerts)
Displays the site dock, buffered 3D no-fly zones, and active BVLOS dispatch scenarios including `Dynamic Obstacle Corridor (4D DAA)`.

![Spatial operations console map overview](assets/screenshots/01_live_ops_light.png)

### 2. Moving Safety Square & 4D Obstacle Avoidance (Map & Satellite)
Renders the heading-aligned `40 m × 40 m` moving envelope (`CLEAR` / `TRACKING` / `AVOIDING`), fused obstacle tracks with predicted 4D vectors and Time-to-Collision (`TTC`), and the constrained avoidance status.

![Moving 40m safety envelope and 4D avoidance on map](assets/screenshots/02_dynamic_envelope_map.png)

![Moving 40m safety envelope and 4D avoidance on satellite imagery](assets/screenshots/06_dynamic_envelope_satellite.png)

### 3. 3D Airspace Envelope & Site Geofencing
Projects the moving perception envelope, obstacle motion vectors, and 3D restricted volumes in interactive orbit view alongside site/NFZ administration.

![3D airspace view with elevated moving safety envelope](assets/screenshots/07_dynamic_envelope_3d.png)

![Site perimeter and no-fly zone configuration](assets/screenshots/03_sites_geofences.png)

---

## Build, Run & Test

```powershell
# Setup environment & install
python -m venv .venv
.\.venv\Scripts\activate
pip install -e ".[dev]"

# Build UI & run verification suite
cd frontend && npm run build && cd ..
ruff check src tests ros2
pytest -v

# Start console server (http://127.0.0.1:8080)
drone-ops serve
```

### Repository Structure
* `src/drone_ops/flight/dynamic_envelope.py` — Heading-aligned square geometry, 4D CPA/TTC world model, and geofence/battery-constrained avoidance solver
* `src/drone_ops/flight/{airspace,planner,physics,exporters}.py` — Local ENU geometry, visibility-graph A\* 3D routing, wind-triangle & LiPo voltage-sag physics, QGC/MAVLink/ROS 2 exporters
* `src/drone_ops/adapters/` — Closed-loop `MAVLink v2` (`udp`/`tcp`/`serial`, SHA-256 signing), `ROS 2` bridge, `DigitalTwin` physics simulator, fail-closed camera capture
* `src/drone_ops/agents/` — Deterministic dispatch gate, perception quality gate + glare failover, spatial memory, SHA-256 audit ledger, LangGraph orchestrator
* `frontend/src/` — React + TypeScript map/satellite/3D operations console
* `tests/` — 56 unit and integration tests covering 4D DAA, MAVLink/ROS 2 HAL, airspace geometry, physics, and audit integrity
