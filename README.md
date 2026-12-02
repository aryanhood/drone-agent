<p align="center">
  <img src="assets/banner.svg" alt="DroneOps X2 — Autonomous Drone Incident & Robotics Platform" width="100%" />
</p>

<p align="center">
  <strong>v2.0</strong> · <strong>Python 3.12 + FastAPI + WebSockets</strong> · <strong>React 19 + TypeScript</strong> · <strong>ROS 2 + MAVLink v2 + QGC</strong> · <strong>51/51 Tests Passing</strong> · <strong>100% Air-Gapped Ready</strong>
</p>

---

## First-Principles Autonomous Drone & Robotics Architecture

Autonomous **Drone-in-a-Box** operations at global industrial sites (refineries, utility solar fields, and maritime terminals) fail when software treats flight safety as prompt engineering, ignores computational geometry or aerodynamics, or assumes uninterrupted cloud connectivity. **DroneOps X2** separates **deterministic CS/physics safety gates & formal state machines** from **closed-loop agentic perception & spatial memory**:

| Real-World Challenge | Computer Science & Robotics First-Principles Solution | Physical & Operational Outcome |
| :--- | :--- | :--- |
| **Concurrent flight safety & state invariants** | **Deterministic Aircraft FSM + Single-Flight Lease** (`core/fsm.py`) & **Typed Pub/Sub EventBus** (`core/event_bus.py`) | Enforces valid transitions (`DOCKED -> PREFLIGHT -> LAUNCHING -> TRANSIT -> INSPECTING -> RTH -> LANDED`), locks exclusive physical aircraft slots, and supports instant `ESTOP_HOLD` from any state. |
| **Obstacles, concave perimeters & 3D NFZs** | **Local ENU Projection, Andrew's Monotone Chain Convex Hull, Exact Concave Segment-in-Polygon & 3D Visibility-Graph A\*** (`flight/airspace.py`, `flight/planner.py`) | Projects WGS84 to local East-North meters, builds self-intersection-free inflated NFZ obstacles, performs per-NFZ buffer relaxation, evaluates 3D overflight above finite NFZ ceilings, and computes collision-free outbound + RTH corridors. |
| **Crosswind crab angle & headwind battery drain** | **3-Sample Median Filter + 2D Wind Triangle Kinematics ($\vec{v}_g = \vec{v}_a + \vec{v}_w$)** (`flight/physics.py`) | Rejects 1-second eddy spikes (`[21.0, 41.5, 22.0] -> 22.0`), resolves crosswind crab angles & aerodynamic drag power penalties leg-by-leg, allows valid tailwind groundspeeds, blocks infeasible crosswinds, and enforces a 20% landing reserve. |
| **Sun glare, darkness & high-altitude blur** | **Optical GSD Gate + Laplacian Variance + Closed-Loop Thermal Recovery** (`perception/quality_gate.py`) | Measures pixel-level sharpness, glare ratio, and cm/px GSD; autonomously commands `MAV_CMD_DO_REPOSITION` / gimbal pitch and switches to Thermal IR rather than guessing *"All Clear"*. |
| **Repeat site false alarms** | **Site-Scoped Sublinear TF-IDF + Char-3gram Spatial-Temporal RAG** (`memory/spatial_rag.py`) | Pins operator corrections to GPS coordinates with TTL expiration and a safety guard preventing unapproved suppression of `critical` alarms. |
| **ROS 2, PX4/ArduPilot & GCS interoperability** | **Closed-Loop HAL: Signed MAVLink v2 (UDP/TCP/Serial), ROS 2 `rosbridge` + `rclpy`, & Exporters** (`adapters/`, `ros2/drone_ops_ros2_bridge/`, `flight/exporters.py`) | Pure-Python MAVLink v2 codec with optional SHA-256 packet signing, 1 Hz GCS heartbeat, hardware geofence upload (`MAV_MISSION_TYPE_FENCE`), `COMMAND_INT` cm-level reposition, Gimbal Manager v2, closed-loop `COMMAND_ACK` / `MISSION_ITEM_REACHED` / `EXTENDED_SYS_STATE` verification, `Ros2BridgeAdapter` with `rel_alt` AGL separation, and QGC/WPL/GeoJSON/`nav_msgs/Path` exports. |
| **Avionics health & LiPo cell sag protection** | **GNSS 3D/VDOP, EKF/IMU/Vibration & 6S LiPo Electrochemistry Gates** (`agents/dispatch_agent.py`, `flight/physics.py`) | Preflight deterministically gates on `GPS_RAW_INT` `fix_type`/VDOP, `ESTIMATOR_STATUS`/`EKF_STATUS_REPORT`, `VIBRATION` RMS/clipping, `SYS_STATUS` sensor health bitmasks, `RADIO_STATUS` SNR/sequence PDR, and `BATTERY_STATUS` per-cell voltage sag & temperature limits. |
| **Governance, RBAC, Observability & Immutable Audit** | **Append-Only Chained SHA-256 Ledger, Byte-Exact HMAC-SHA256, Optional RBAC & Prometheus `/metrics`** (`agents/incident_agent.py`, `core/auth.py`, `integrations/flinks.py`) | Supports Autonomous, Supervised HITL, and Manual Standby modes, `Idempotency-Key` alarm deduplication, immutable `audit_ledger` + mission chain verification offline (`drone-ops verify-audit`), and Prometheus metrics. |

---

## Architecture Pipeline

```text
  [Inbound SCADA Alarm (Idempotency-Key) / Map Pin / EXIF Photo Upload]
                                    │
                                    ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 1. DISPATCH AGENT (AircraftFSM + Deterministic Safety Gate)         │
  │   • E-STOP & Autonomy Mode (Autonomous / Supervised / Standby)      │
  │   • GNSS (3D/RTK + HDOP/VDOP), EKF/IMU/Vibration, AGL Datum         │
  │   • 6S LiPo Cell Voltage/Temp, RF SNR/PDR Link Margin               │
  │   • 3-Sample Median Wind + 2D Wind Triangle + 3D ENU A* NFZ Route   │
  └──────────────────┬──────────────────────────────────────────────────┘
                     │ Approved (or Queued to audit_ledger for HITL)
                     ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 2. PERCEPTION & MEMORY AGENT (Closed-Loop Execution)                │
  │   • Closed-Loop HAL (Twin / Signed MAVLink v2 / ROS 2 / HTTP)       │
  │   • Fail-Closed Live Camera (HTTP/RTSP) + Optical GSD/Glare Gate    │
  │   • Auto-Recovery: COMMAND_INT Descend + Gimbal v2 + Thermal IR     │
  │   • Gemini 4 / Ollama / OpenAI-Compat / Offline CV + Spatial RAG    │
  └──────────────────┬──────────────────────────────────────────────────┘
                     │
                     ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 3. INCIDENT, FLINKS & APPEND-ONLY AUDIT AGENT                       │
  │   • Schema-Safe Immutable SHA-256 Ledger + Mission Hash Chain       │
  │   • Byte-Exact HMAC-SHA256 Outbound Webhooks + Prometheus /metrics  │
  └─────────────────────────────────────────────────────────────────────┘
```

---

## Ergonomic Console Walkthrough (2D Tactical, 3D Spatial AR & Shift Themes)

Designed for 5–6 hour human operator shifts with **Inter + Plus Jakarta Sans + JetBrains Mono** typography, **Daylight**, **Calm Dusk**, and **Night** themes, and an interactive **2D / 3D Spatial AR** airspace twin with a live trajectory replay scrubber and vertical altitude profile.

### 1. Daylight Mode — 2D Tactical Airspace, A\* NFZ Detour & Vertical Elevation Profile
Click anywhere on the 2D airspace map to preview a collision-free A\* route and launch an inspection, or dispatch built-in scenarios across **Rotterdam Petrochemical Terminal**, **Mojave Utility Solar & 500kV Substation**, and **Singapore Tuas Container Terminal**.

![Daylight 2D Tactical Airspace and A* NFZ Detour](assets/screenshots/01_live_ops_light.png)

### 2. Night Cockpit Mode — Interactive 3D Spatial AR Twin & Autonomous Glare Recovery
Orbit and zoom in **3D Spatial** mode to inspect extruded 3D No-Fly Zone prisms, ground-projected EO/Thermal sensor FOV cones, vertical elevation drop profiles (`85m EO -> 35m Thermal IR`), and scrub step-by-step through mission telemetry history.

![Night 3D Spatial AR View and Autonomous Glare Recovery](assets/screenshots/02_live_ops_dark.png)

### 3. Multi-Site Management, Safety Limits & Dynamic No-Fly Zones
Switch global deployment sites, deploy custom physical sites, tune wind/battery/GSD safety envelopes, and manage altitude-layered No-Fly Zones and silenced GPS pins.

![Sites and Geofences Management](assets/screenshots/03_sites_geofences.png)

### 4. Hardware HAL (Signed MAVLink v2, ROS 2 Bridge), Avionics Health & Signed Webhooks
Switch seamlessly between **Digital Twin Simulator** and **Live Hardware** modes (`MAVLink v2 UDP/TCP/Serial` with optional SHA-256 packet signing, `ROS 2 rosbridge WebSocket + MAVROS2`, and `HTTP Companion`), configure `CAMERA_SNAPSHOT_URL` / `LIVE_VIDEO_URL`, review the `Hardware Safety Notice`, monitor live Avionics Health cards (GNSS fix/VDOP, EKF/IMU/vibration, per-cell BMS, RF SNR/datum) alongside `AircraftFSM` / `EventBus` telemetry, and inspect byte-exact HMAC-SHA256 outbound Flinks deliveries.

![Hardware HAL, ROS 2, Aircraft FSM and Outbound Webhooks](assets/screenshots/04_hardware_webhooks.png)

### 5. Tamper-Evident Append-Only SHA-256 Audit Ledger
Every lifecycle transition (`MISSION_QUEUED`, `MISSION_APPROVED`, `MISSION_COMPLETED`, `ESTOP_TRIGGERED`, `MEMORY_PINNED`) appends an immutable hash-chained block verifiable offline in one click or via `drone-ops verify-audit`.

![Tamper-Evident Append-Only Audit Ledger](assets/screenshots/05_audit_ledger.png)

---

## Run Locally in 60 Seconds (100% Air-Gapped Ready)

```powershell
# 1. Create and activate Python 3.12 environment
python -m venv .venv
.\.venv\Scripts\activate

# 2. Install backend + dev tools
pip install -e ".[dev]"

# 3. Start the FastAPI server + built React TypeScript console
drone-ops serve
```

Open **http://127.0.0.1:8080** (interactive OpenAPI docs at **http://127.0.0.1:8080/docs**, Prometheus metrics at **http://127.0.0.1:8080/metrics**).

### CLI, ROS 2, Hardware & Docker Workflows
* **End-to-End Terminal Walkthrough:** `drone-ops demo`
* **Verify Append-Only Ledger & Mission Hash Chain:** `drone-ops verify-audit`
* **Export Mission to ROS 2 / QGC / MAVLink / GeoJSON:** `drone-ops export-plan <MISSION_ID> --format ros2` (or `qgc`, `waypoints`, `geojson`)
* **Start ROS 2 `rclpy` Companion Bridge (in a ROS 2 Humble/Jazzy workspace):** `ros2 run drone_ops_ros2_bridge drone_ops_bridge` (package at [`ros2/drone_ops_ros2_bridge/`](ros2/drone_ops_ros2_bridge/))
* **Start MCP 2.x Read-Only Server:** `drone-ops mcp`
* **Multi-Stage Docker Build (Node 22 + Python 3.12):** `docker compose up --build`
* **Frontend Dev Server (React 19 + Vite):** `cd frontend && npm install && npm run dev`
* **Run Full Verification Suite:** `pytest -v` (51 tests) and `ruff check src tests`

*(Configure `GEMINI_API_KEY` with `GEMINI_MODEL=gemini-4-hydrogen`, `VLM_PROVIDER=ollama`, `VLM_BASE_URL` for on-prem OpenAI-compatible VLMs, or `AUTH_ENABLED=true` + `API_TOKENS` for RBAC in `.env`; see [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) and [`postman/flinks_collection.json`](postman/flinks_collection.json).)*

### PX4 / ArduPilot SITL & ROS 2 Quick-Connect

Point `.env` (or the Hardware HAL view) directly at a live **PX4 / ArduPilot SITL + Gazebo** instance or onboard companion link:

```ini
DRONE_ADAPTER=mavlink                     # digital_twin | mavlink | ros2_bridge | http_companion
MAVLINK_URI=udp:0.0.0.0:14540             # udp:host:port | tcp:host:port | serial:COM3:115200
MAVLINK_SIGNING_SECRET=                   # Optional 32-byte SHA-256 MAVLink v2 signing secret
ROS2_BRIDGE_URL=ws://127.0.0.1:9090       # Used when DRONE_ADAPTER=ros2_bridge
CAMERA_SNAPSHOT_URL=http://127.0.0.1:8090/snapshot.jpg   # Or rtsp://... (required when live_hardware=true)
LIVE_VIDEO_URL=                           # Optional MJPEG / WebRTC live feed URL shown in Inspector
```

---

## Hardware Compatibility & Real-World Flight Readiness

We deliberately maintain strict honesty about what runs in software today versus what physical hardware is required outside this platform before unsupervised outdoor BVLOS flight:

* **Implemented & Verified in Software (PX4 / ArduPilot SITL & Companion Ready):**
  * **Closed-Loop MAVLink v2 Protocol:** UDP, TCP, and Serial (`pyserial`) transports; optional MAVLink v2 SHA-256 packet signing; 1 Hz GCS `HEARTBEAT`; `MISSION_CLEAR_ALL` + hardware geofence upload (`MAV_MISSION_TYPE_FENCE`); `COMMAND_ACK`-verified `DO_SET_MODE` + `ARM` + `MISSION_START`; closed-loop wait for `MISSION_ITEM_REACHED` / `EXTENDED_SYS_STATE` `ON_GROUND`; `COMMAND_INT` $10^{-7}$ deg reposition; and Gimbal Manager v2 (`GIMBAL_MANAGER_SET_PITCHYAW`).
  * **Avionics & RF Safety Gates:** Real parsing and fail-closed dispatch gating on `GPS_RAW_INT` (`fix_type`, HDOP, VDOP), `ESTIMATOR_STATUS` / `EKF_STATUS_REPORT`, `VIBRATION` / clipping, `SYS_STATUS` sensor health bitmasks, `BATTERY_STATUS` per-cell voltage & temperature, `RADIO_STATUS` RF SNR / sequence Packet Delivery Ratio, and ROS 2 `/mavros/global_position/rel_alt` vs. WGS84 AMSL datum separation.
  * **Fail-Closed Perception & Provenance:** `CameraManager` refuses to substitute synthetic demo frames when a live hardware adapter is active without a valid `http(s)://` or `rtsp://` camera feed, and the UI separates `SIMULATOR` vs. `LIVE HARDWARE` telemetry and live video vs. captured snapshots.
* **Physical Hardware & Certifications Still Required Externally Before Unsupervised Outdoor Flight:**
  * **Independent RF Flight Termination System (FTS):** Software C2 E-STOP (`MAV_CMD_NAV_RETURN_TO_LAUNCH` / `DO_FLIGHTTERMINATION`) does not replace an isolated RF safety link, parachute trigger, and human safety-pilot RC override.
  * **RTK Base + Visual Precision Landing:** Standard GNSS ($\pm 1.5\text{–}3\text{ m}$) requires NTRIP/RTCM3 (`GPS_RTCM_DATA`) and an IR/AprilTag `LANDING_TARGET` beacon for autonomous box landing, plus **dual-antenna moving-baseline RTK yaw** near 500 kV substations or steel tank farms.
  * **Physical Dock PLC & Onboard Sense-and-Avoid:** Weatherproof canopy limit switches, charging pogo-pin relay interlocks, physical anemometer Modbus/RS-485 integration, onboard 3D LiDAR/radar (`OBSTACLE_DISTANCE`), ADS-B In, ASTM F3411 Remote ID, and ATEX/IECEx hazardous-area airframe certification.

---

## Project Layout

* [`src/drone_ops/core/`](src/drone_ops/core/) — Formal `AircraftFSM` with single-flight mission leases, ROS-style typed pub/sub `EventBus`, optional RBAC guard (`viewer` / `operator` / `admin`), and Prometheus `/metrics`.
* [`src/drone_ops/flight/`](src/drone_ops/flight/) — Local ENU projections, Andrew's Monotone Chain convex hull, exact concave segment-in-polygon, self-intersection-safe polygon inflation, 3D A\* NFZ + overflight planner, 2D wind-triangle energy + 6S LiPo voltage-sag physics, optical GSD math, and ROS 2 `nav_msgs/Path` / QGC / MAVLink / GeoJSON exporters.
* [`src/drone_ops/adapters/`](src/drone_ops/adapters/) — `DroneAdapter` HAL (`DigitalTwinAdapter`, closed-loop `MavlinkAdapter` with SHA-256 signing, `UDP/TCP/Serial`, hardware geofence upload & EKF/BMS/RF decoding, `Ros2BridgeAdapter` with `rel_alt` AGL datum tracking, fail-closed `HttpCompanionAdapter`, and HTTP/RTSP `CameraManager`).
* [`ros2/drone_ops_ros2_bridge/`](ros2/drone_ops_ros2_bridge/) — Installable `ament_python` ROS 2 `rclpy` companion node bridging MAVROS2 topics (`/mavros/state`, `/mavros/global_position/global`, `/mavros/global_position/rel_alt`, `/mavros/global_position/raw/satellites`, `/mavros/battery`, `/mavros/extended_state`, `/mavros/local_position/velocity_local`) and mission/RTL/E-STOP services (`/drone_ops/start_mission`, `/drone_ops/rtl`, `/drone_ops/estop`).
* [`src/drone_ops/sites/`](src/drone_ops/sites/) — Global industrial site presets (Rotterdam, Mojave Solar, Singapore Port) + scenario resolution.
* [`src/drone_ops/perception/`](src/drone_ops/perception/) — Physics perception quality gate (Laplacian variance, glare, darkness, GSD) and multimodal VLM/CV engine (`gemini-4-hydrogen` Interactions API, Ollama, OpenAI-compat, offline CV).
* [`src/drone_ops/agents/`](src/drone_ops/agents/) & [`src/drone_ops/storage.py`](src/drone_ops/storage.py) — Closed-loop `Dispatch -> Perception+Recovery+Memory -> Incident+Audit` orchestrator, schema-safe append-only SHA-256 ledger verification, and grounded AI Log Debugger.
* [`src/drone_ops/api/app.py`](src/drone_ops/api/app.py) — FastAPI REST + `/ws/live` WebSocket + `/metrics` backend.
* [`frontend/`](frontend/) — React 19 + TypeScript + Vite console with interactive 2D Tactical + 3D Spatial AR twin, Trajectory Replay Scrubber, Daylight/Calm Dusk/Night themes, compiled into [`src/drone_ops/ui/dist/`](src/drone_ops/ui/dist/).
* [`tests/`](tests/) — 51 automated tests covering geometry, 3D A\* corridors, 2D wind-triangle + 6S LiPo physics, closed-loop MAVLink v2 (signing, ACK, geofence, EKF/BMS/RF), ROS 2 `rosbridge` & `rel_alt` datum safety, fail-closed camera/companion, schema-safe SHA-256 ledger verification, HMAC, FSM, EventBus, RBAC, EXIF upload, and spatial memory guards.
