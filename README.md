<p align="center">
  <img src="assets/banner.svg" alt="DroneOps X2 — Autonomous Drone Incident & Robotics Platform" width="100%" />
</p>

<p align="center">
  <strong>v2.0</strong> · <strong>Python 3.12 + FastAPI + WebSockets</strong> · <strong>React 19 + TypeScript</strong> · <strong>MAVLink v2 + QGC .plan</strong> · <strong>35/35 Tests Passing</strong> · <strong>100% Air-Gapped Ready</strong>
</p>

---

## First-Principles Autonomous Drone Architecture

Autonomous **Drone-in-a-Box** operations at global industrial sites (refineries, utility solar fields, and maritime container terminals) fail when software treats flight safety as prompt engineering or assumes clean cloud connectivity. **DroneOps X2** separates **deterministic physics & safety gates** from **closed-loop agentic perception & memory**:

| Real-World 2026 Challenge | First-Principles Engineering Solution | Physical Outcome |
| :--- | :--- | :--- |
| **Obstacles & restricted airspace** | **ENU Visibility-Graph A\* Planner** (`flight/planner.py`) | Projects WGS84 coordinates to local East-North meters, inflates NFZs with miter-clamped safety buffers, and routes collision-free outbound + RTH waypoints. |
| **Wind turbulence vs. headwind drain** | **3-Sample Median + Gust Spread + Energy Budget** (`flight/physics.py`) | Rejects 1-second sensor spikes (`[21.0, 41.5, 22.0] -> 22.0`), blocks violent gust shear, and computes leg-by-leg headwind drag to enforce a 20% landing battery reserve. |
| **Sun glare & high-altitude blur** | **Optical GSD Gate + Closed-Loop Thermal Recovery** (`perception/quality_gate.py`) | Measures Laplacian sharpness, glare ratio, and cm/px GSD; automatically commands the drone to descend and switch to Thermal IR rather than guessing *"All Clear"*. |
| **Repeat site false alarms** | **Site-Scoped Spatial-Temporal RAG Memory** (`memory/spatial_rag.py`) | Pins operator corrections to GPS coordinates with optional TTL expiration and a safety guard preventing unapproved suppression of `critical` alarms. |
| **Physical drone & GCS interoperability** | **Hardware Abstraction Layer + MAVLink v2 + QGC** (`adapters/`, `flight/exporters.py`) | Pure-Python MAVLink v2 UDP codec (`HEARTBEAT`, `SYS_STATUS`, `GPS_RAW_INT`, `MISSION_ITEM_INT`, `COMMAND_LONG`), HTTP Companion bridge, and QGroundControl `.plan` / `.waypoints` / GeoJSON exports. |
| **Human governance & tamper-proof audit** | **Supervised HITL + Global E-STOP + Chained SHA-256** (`agents/incident_agent.py`) | Supports Autonomous, Supervised (Approve/Reject), and Manual Standby modes, instant E-STOP interlock, and a GENESIS-linked SHA-256 ledger verifiable offline. |

---

## Architecture Pipeline

```text
  [Inbound Alarm / Map Pin / Photo Upload]
                     │
                     ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 1. DISPATCH AGENT (Deterministic Safety & Robotics Gate)            │
  │   • E-STOP & Autonomy Mode (Autonomous / Supervised / Standby)      │
  │   • Dock Link, GNSS (Sats + HDOP), C2 Signal, Median Wind & Shear   │
  │   • 3D ENU Visibility-Graph A* NFZ Route + Headwind Energy Budget   │
  └──────────────────┬──────────────────────────────────────────────────┘
                     │ Approved (or Paused for HITL Approval)
                     ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 2. PERCEPTION & MEMORY AGENT (Closed-Loop Execution)                │
  │   • DroneAdapter HAL (Digital Twin / MAVLink v2 UDP / HTTP Bridge)  │
  │   • Optical GSD + Laplacian Sharpness + Glare Quality Gate          │
  │   • Auto-Recovery: Descend & Pitch Gimbal + Switch to Thermal IR    │
  │   • Gemini 4 / Ollama / OpenAI-Compat / Offline CV + Spatial RAG    │
  └──────────────────┬──────────────────────────────────────────────────┘
                     │
                     ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │ 3. INCIDENT, FLINKS & AUDIT AGENT                                   │
  │   • Chained SHA-256 Hash Ledger (GENESIS -> ... -> Head)            │
  │   • HMAC-SHA256 Outbound Flinks Webhook + Trace Waterfall + Log Q&A │
  └─────────────────────────────────────────────────────────────────────┘
```

---

## Live Console Walkthrough

### 1. Daylight Light Mode — Tactical Airspace Map & A\* NFZ Detour
Click anywhere on the interactive map to preview a collision-free A\* route and launch an inspection, or run built-in scenarios across **Rotterdam Petrochemical Terminal**, **Mojave Utility Solar & 500kV Substation**, and **Singapore Tuas Container Terminal**.

![Live Ops Light Mode and A* NFZ Detour](assets/screenshots/01_live_ops_light.png)

### 2. Soft Midnight Dark Mode — Autonomous Glare Recovery & Silenced GPS Pins
Toggle seamlessly between Daylight Light Mode and Soft Midnight Dark Mode. When an 85m EO pass is blinded by sun glare, the Perception Agent autonomously descends to 35m and switches to Thermal IR, while GPS-pinned Spatial Memory silences recurring steam/exhaust false alarms.

![Live Ops Dark Mode and Silenced Spatial Pin](assets/screenshots/02_live_ops_dark.png)

### 3. Multi-Site Management & Dynamic No-Fly Zones
Switch global deployment sites, deploy custom physical sites, tune wind/battery/GSD safety limits, and manage altitude-layered No-Fly Zones and silenced GPS pins.

![Sites and Geofences Management](assets/screenshots/03_sites_geofences.png)

### 4. Hardware HAL & Outbound Signed Alert Webhooks
Switch seamlessly between Digital Twin, MAVLink v2 UDP, and HTTP Companion adapters while inspecting HMAC-SHA256 signed outbound Flink VMS deliveries.

![Hardware Adapter and Outbound Webhooks](assets/screenshots/04_hardware_webhooks.png)

### 5. Tamper-Evident Chained SHA-256 Audit Ledger
Every flight record links cryptographically from `GENESIS` to the latest mission hash and can be verified offline with one click or via `drone-ops verify-audit`.

![Tamper-Evident Chained SHA-256 Audit Ledger](assets/screenshots/05_audit_ledger.png)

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

Open **http://127.0.0.1:8080** (interactive OpenAPI docs at **http://127.0.0.1:8080/docs**).

### CLI, Hardware & Docker Workflows
* **End-to-End Terminal Walkthrough:** `drone-ops demo`
* **Verify Cryptographic Audit Ledger:** `drone-ops verify-audit`
* **Export Mission to QGroundControl / MAVLink / GeoJSON:** `drone-ops export-plan <MISSION_ID> --format qgc`
* **Start MCP 2.x Read-Only Server:** `drone-ops mcp`
* **Multi-Stage Docker Build (Node 22 + Python 3.12):** `docker compose up --build`
* **Frontend Dev Server (React 19 + Vite):** `cd frontend && npm install && npm run dev`
* **Run Full Verification Suite:** `pytest -v` (35 tests) and `ruff check src tests`

*(Configure `GEMINI_API_KEY` with `GEMINI_MODEL=gemini-4-hydrogen`, `VLM_PROVIDER=ollama`, or `VLM_BASE_URL` for on-prem OpenAI-compatible VLMs in `.env`; see [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) and [`postman/flinks_collection.json`](postman/flinks_collection.json).)*

---

## Project Layout

* [`src/drone_ops/flight/`](src/drone_ops/flight/) — Local ENU coordinate projections, mitered polygon inflation, A\* NFZ route planner, headwind energy physics, optical GSD math, and QGC/MAVLink/GeoJSON exporters.
* [`src/drone_ops/adapters/`](src/drone_ops/adapters/) — `DroneAdapter` HAL (`DigitalTwinAdapter`, pure-Python `MavlinkAdapter` UDP codec, `HttpCompanionAdapter`, and EXIF-capable `CameraManager`).
* [`src/drone_ops/sites/`](src/drone_ops/sites/) — Global industrial site presets (Rotterdam, Mojave Solar, Singapore Port) + scenario resolution.
* [`src/drone_ops/perception/`](src/drone_ops/perception/) — Physics perception quality gate (Laplacian variance, glare, darkness, GSD) and multimodal VLM/CV engine (`gemini-4-hydrogen` Interactions API, Ollama, OpenAI-compat, offline CV).
* [`src/drone_ops/agents/`](src/drone_ops/agents/) — Closed-loop `Dispatch -> Perception+Recovery+Memory -> Incident+Audit` orchestrator and grounded AI Log Debugger.
* [`src/drone_ops/api/app.py`](src/drone_ops/api/app.py) — FastAPI REST + `/ws/live` WebSocket backend.
* [`frontend/`](frontend/) — Clean React 19 + TypeScript + Vite tactical console compiled into [`src/drone_ops/ui/dist/`](src/drone_ops/ui/dist/).
* [`tests/`](tests/) — 35 automated tests covering geometry, A\* corridors, energy physics, MAVLink v2 UDP loopback, EXIF photo upload, HITL approvals, E-STOP, spatial memory guards, and hash-chain tampering detection.
