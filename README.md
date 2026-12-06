<p align="center">
  <img src="assets/banner.svg" alt="DroneOps X2 — Autonomous Site Security Drone Console" width="100%" />
</p>

<p align="center">
  <strong>A calm, map-first control screen for autonomous site security drones.</strong><br/>
  Runs completely on your own site network · Practice simulator built in · Connects to real drones
</p>

---

## Start Using It Today (30 Seconds)

```powershell
# 1. Create and activate Python 3.12 environment
python -m venv .venv
.\.venv\Scripts\activate

# 2. Install and start
pip install -e ".[dev]"
drone-ops serve
```

Then open **http://127.0.0.1:8080** in your browser. It opens straight to your site map in built-in practice mode (`Ready → Check → Flying → Review`, plus an always-visible red **Stop Drone** button).

---

## Physical AI: First Principles

Physical AI is never "just software" or "just an AI model." In the real world, it is always three things working together:

1. **The Hardware (The Physical Body)** — what senses the world and physically moves through the air.
2. **The Software (The Decision Brain)** — what checks safety rules, plans routes, and understands photos.
3. **The Integration** — how body and brain talk over reliable links, enforce hard limits, and verify every command.

---

## 1. The Hardware (The Physical Body)

A real autonomous security drone needs five physical parts:

1. **Airframe, Motors & 6S Battery** — lifts the drone, fights wind, and supplies power. Battery voltage drops under heavy load and cold weather, so safe systems monitor individual cell voltage and battery temperature, not just a rough percentage.
2. **Flight Controller (The Reflex Brain)** — a dedicated real-time board (such as `Pixhawk 6X` or `Cube Orange` running `PX4` or `ArduPilot`). It keeps the drone balanced hundreds of times per second and runs hardware Return-to-Home if radio or software ever drops out. *Python never replaces this board.*
3. **Camera + Stabilized Gimbal** — a dual daylight + thermal (heat) camera on a motorized stabilizer, exposed as a network photo or video stream (`HTTP` snapshot or `RTSP` feed).
4. **Radio Link + Independent Human RC Safety Controller** — a telemetry link (`MAVLink` radio, LTE, or USB) between the drone and this software, **plus** a separate physical hand controller held by a human who can override everything in an instant.
5. **Optional Onboard Mini-Computer** — a small Linux computer (`Jetson` or `Raspberry Pi`) mounted on the aircraft when running local `ROS 2`, onboard video encoding, or obstacle sensing directly on the drone.

---

## 2. The Software (The Decision Brain — DroneOps X2)

DroneOps X2 handles four calm, plain-English jobs on top of the hardware:

1. **Safety Gate (Deterministic, Not AI Guesswork)** — automatically blocks takeoff if GPS fix is weak, inertial sensors or vibrations are unhealthy, battery cells are low or hot, wind exceeds safe margins, or altitude references disagree.
2. **Safe Route Planner** — routes the drone around off-limits areas, factors wind speed and direction into battery reserves, and uploads hard boundary fences directly into the Flight Controller hardware.
3. **Vision & Glare Recovery** — examines the captured photo and explains what it sees in one plain sentence. If bright glare blinds the daylight camera, the drone drops lower and switches to its heat camera. Operators can tap **Mark as Normal Here** so routine site activity stops triggering false alarms.
4. **Map-First Operator Screen** — a Google Maps-simple control screen (`Ready → Check → Flying → Review`) with `Map / Satellite / 3D` views, slide-over `☰ Menu` pages, and a red **Stop Drone** button.

---

## 3. Integration: From Practice Today to a Real Drone

Move forward one safe stage at a time:

| Stage | What Runs | How to Connect (`.env`) | Purpose |
| :--- | :--- | :--- | :--- |
| **1. Practice Simulator** | Built-in digital twin (zero hardware) | `DRONE_ADAPTER=digital_twin` *(default)* | Learn the map, alerts, safety blocks, glare recovery, and review today on any laptop. |
| **2. Real Flight Physics** | `PX4 + Gazebo` simulator | `DRONE_ADAPTER=mavlink`<br/>`MAVLINK_URI=udp:0.0.0.0:14540` | Test real mission upload, hardware fences, arming checks, and closed-loop arrival with zero physical risk. |
| **3. Real Physical Drone** | Real Flight Controller + live camera *(bench test, propellers off first)* | `MAVLINK_URI=serial:COM3:115200` *(or radio `udp:...`)*<br/>`MAVLINK_SIGNING_SECRET=...`<br/>`CAMERA_SNAPSHOT_URL=...` | Connect to live avionics and camera streams. Live mode fails closed — it refuses to substitute fake frames if the camera is offline. |

---

## 4. How Everything Works Together (`Sense → Think → Act → Verify`)

Every flight runs through one continuous physical loop:

1. **Sense** — The Flight Controller streams real GPS fix, battery cell voltage and temperature, vibration, sensor health, and camera frames.
2. **Think** — DroneOps X2 checks every safety rule, plans a safe path around restricted zones, and presents a clear Go / Hold screen.
3. **Act** — You approve the flight; DroneOps X2 uploads the route and hardware geofences and commands takeoff over verified acknowledgments while the Flight Controller stabilizes the motors.
4. **Verify** — DroneOps X2 waits for real arrival confirmation, captures the live photo (or recovers with the heat camera on glare), seals a tamper-proof audit record, and confirms safe landing back at dock.

> **Golden Rule Before Your First Outdoor Flight:** Never skip stages:  
> **1. Built-in Simulator** → **2. PX4 + Gazebo** → **3. Real Drone on Bench (PROPELLERS REMOVED)** → **4. Open Field with a human holding the physical RC override**.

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
