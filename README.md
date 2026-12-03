<p align="center">
  <img src="assets/banner.svg" alt="DroneOps X2 — Autonomous Site Security Drone Console" width="100%" />
</p>

<p align="center">
  <strong>A calm, map-first control screen for autonomous site security drones.</strong><br/>
  Runs completely on your own site network · Practice simulator built in · Connects to real drones
</p>

---

## What It Does (In Plain English)

Large industrial sites (solar farms, refineries, ports, warehouses) get perimeter and sensor alarms at all hours — often triggered by wind, steam, wildlife, or bright glare. Instead of driving across the site at 2 AM, an operator opens one clean map screen, taps the alert (or clicks anywhere on the map), checks that the weather and battery are safe, and sends a docked drone to take a clear look in seconds.

All safety rules and navigation calculations run quietly underneath, just like a modern map app. You always know **what needs attention**, **what is safe**, **where the drone is**, and **what to do next**.

---

## How It Works (4 Simple Steps)

1. **See what needs attention** — Open directly onto a full-screen map of your site showing the drone dock, off-limits areas, and a short list of incoming alerts (`Ready in dock · Battery 84% · Wind calm`).
2. **Check safety before takeoff** — Click an alert or tap anywhere on the map to preview the safe route and three clear checks: **Weather**, **Battery**, and **Flight path**.
3. **Watch the flight calmly** — Follow the drone moving along the path with a clear 4-step progress strip (`Taking off → Flying there → Checking view → Returning home`) and an always-visible red **Stop Drone** button.
4. **Review & decide** — View the photo with a plain one-sentence explanation. If bright glare blocks the shot, the drone drops lower and switches to its heat camera. If it is routine site work, tap **Mark as Normal Here** so repeat false alarms stay quiet.

---

## Screen Walkthrough

### 1. Map-First Control Screen
Open straight to your site map with one calm floating guide (`Needs your attention`), `Map / Satellite / 3D` controls, and the `☰` menu tucked neatly in the corner.

![Map-first operational screen](assets/screenshots/01_live_ops_light.png)

### 2. Safe Route & Camera Review
Send the drone around restricted areas, view the captured photo with a clear object highlight, mark routine false alarms as normal, or replay the flight path.

![Safe flight path and camera review](assets/screenshots/02_live_ops_dark.png)

### 3. Sites, Drone Connection & Safety Records (Inside `☰ Menu`)
Manage sites and off-limits areas, switch between the built-in practice simulator and a real drone/camera link, or check tamper-free past flight records — all written in plain language.

![Sites and Off-Limits Areas](assets/screenshots/03_sites_geofences.png)

---

## Real-World Hardware Honesty

We are transparent about what runs in software today versus what physical equipment is needed before unsupervised outdoor flights:

* **Ready in software today:** Closed-loop drone communication over standard radio/cable links (`MAVLink v2` and `ROS 2`), built-in weather/battery/GPS/sensor safety blocks before takeoff, optical glare & heat-camera recovery, and a built-in practice simulator.
* **Physical equipment still required outside this software for unsupervised outdoor operations:** A separate physical emergency shutoff / parachute radio link, a high-precision dock landing beacon (RTK + visual tag), dock lid/charger hardware switches, onboard obstacle radar/LiDAR, and local aviation site approvals.

---

## Run It Yourself (60 Seconds)

```powershell
# 1. Create and activate Python 3.12 environment
python -m venv .venv
.\.venv\Scripts\activate

# 2. Install and start
pip install -e ".[dev]"
drone-ops serve
```

Then open **http://127.0.0.1:8080** in your browser.

---

<details>
<summary><strong>For Engineers: Technical Architecture, Avionics, ROS 2 &amp; MAVLink Details</strong></summary>

### Architecture & First-Principles Backend
* **Deterministic Safety & State Machine** (`src/drone_ops/core/fsm.py`, `src/drone_ops/agents/dispatch_agent.py`): Separates deterministic flight safety rules (`ALTITUDE_DATUM_MISMATCH`, `GNSS_NO_3D_FIX`, `GNSS_DEGRADED` HDOP/VDOP, `EKF_INERTIAL_UNHEALTHY`, `EXCESSIVE_VIBRATION`, `BATTERY_CELL_UNDERVOLTAGE`, `BATTERY_THERMAL_LIMIT`, `HIGH_WIND_ABORT`, `NO_FLY_ZONE_BLOCK`) from AI vision perception.
* **3D Airspace & Physics Models** (`src/drone_ops/flight/`): Local ENU projection, Andrew's Monotone Chain convex hull, concave segment-in-polygon collision checks, visibility-graph A\* 3D NFZ + overflight routing, 3-sample median wind filter, 2D wind-triangle kinematics ($\vec{v}_g = \vec{v}_a + \vec{v}_w$), and 6S LiPo OCV + temperature-dependent $I \cdot R_{\text{int}}$ voltage-sag estimation (`estimate_lipo_pack_voltage`).
* **Closed-Loop MAVLink v2 & ROS 2 HAL** (`src/drone_ops/adapters/`, `ros2/drone_ops_ros2_bridge/`):
  * Pure-Python MAVLink v2 wire codec across `udp:`, `tcp:`, and `serial:` (`pyserial`), optional SHA-256 packet signing, 1 Hz GCS `HEARTBEAT`, `MISSION_CLEAR_ALL` + hardware geofence upload (`MAV_MISSION_TYPE_FENCE`), `COMMAND_ACK`-verified `DO_SET_MODE`/`ARM`/`MISSION_START`, closed-loop arrival/landing verification (`MISSION_ITEM_REACHED`, `EXTENDED_SYS_STATE`), cm-accurate `COMMAND_INT` reposition, and Gimbal Manager v2 (`287`).
  * Real parsing for `SYS_STATUS`, `GPS_RAW_INT`, `ATTITUDE`, `EKF_STATUS_REPORT`, `ESTIMATOR_STATUS`, `VIBRATION`, `BATTERY_STATUS`, `RADIO_STATUS` RF SNR, and sequence PDR.
  * `Ros2BridgeAdapter` (`rosbridge_suite`) + `rclpy` package bridging `/mavros/global_position/rel_alt` vs. WGS84 AMSL datum separation, raw GNSS, battery cells, and `/drone_ops/start_mission` / `/drone_ops/rtl` / `/drone_ops/estop`.
* **Fail-Closed Perception & Audit** (`src/drone_ops/adapters/camera.py`, `src/drone_ops/agents/incident_agent.py`, `src/drone_ops/storage.py`): Live hardware refuses synthetic demo frames unless a valid `http(s)://` snapshot or `rtsp://` (`ffmpeg`) stream frame is captured; schema-safe SHA-256 chained audit verification validates raw sealed `payload_json` + SQL columns (`drone-ops verify-audit`).

### PX4 / ArduPilot SITL Quick-Connect (`.env`)
```ini
DRONE_ADAPTER=mavlink                     # digital_twin | mavlink | ros2_bridge | http_companion
MAVLINK_URI=udp:0.0.0.0:14540             # udp:host:port | tcp:host:port | serial:COM3:115200
MAVLINK_SIGNING_SECRET=                   # Optional MAVLink v2 SHA-256 signing secret
ROS2_BRIDGE_URL=ws://127.0.0.1:9090
CAMERA_SNAPSHOT_URL=http://127.0.0.1:8090/snapshot.jpg
LIVE_VIDEO_URL=
```

### Developer Workflows & Layout
* `drone-ops demo` · `drone-ops verify-audit` · `drone-ops export-plan <MISSION_ID> --format ros2` (`qgc`, `waypoints`, `geojson`) · `drone-ops mcp`
* `pytest -v` (51 tests) · `ruff check src tests ros2` · `cd frontend && npm run build` · `docker compose up --build`
* Layout: `src/drone_ops/{core,flight,adapters,perception,memory,agents,api,sites}/`, `frontend/src/{components,humanize.ts,App.tsx}`, `ros2/drone_ops_ros2_bridge/`, `tests/` (51 tests).

</details>
