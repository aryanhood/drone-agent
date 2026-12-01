# DroneOps X2 — Alarm-to-Verified-Incident Automation & Log Debugger

**Deployment Model:** On-Prem X2 (Air-Gapped / Sovereign Edge Ready)  
**Layers Covered:** Test-Bed Digital Twin · Multi-Agent Perception & Spatial Memory · Enterprise Flinks & MCP Integration

---

## 1. The Problem Environment

At industrial sites (oil refineries, solar farms, ports, and power plants), perimeter sensors, SCADA alarms, and Video Management Systems (VMS) trigger alerts all day and night. Autonomous Drone-in-a-Box systems are supposed to fly out, verify what is actually happening, and alert the control room—without needing a human pilot on site or constant cloud internet.

## 2. The Real Challenges

1. **Unsafe AI Dispatch:** An AI agent must never override physical flight safety—such as storm gusts above wind limits, low battery reserves, or restricted No-Fly Zones (like thermal flare stacks).
2. **Alert Fatigue from Recurring False Positives:** Vision models flag the same harmless site artifact repeatedly (for example, a scheduled steam vent or parked maintenance rig), causing operators to mute alerts.
3. **Blind Clearance ("Silent False Negatives"):** When a drone flies too high or into heavy sun glare, a naive model says *"Nothing detected — All Clear"* even though the camera simply could not see clearly.
4. **Slow On-Prem Debugging:** When an alarm fails, a mission aborts, or a customer webhook breaks inside a private air-gapped network, engineers waste hours digging through raw telemetry, API payloads, and agent logs.

## 3. How We Solve It (Simple 3-Agent Pipeline)

Instead of a single fragile LLM prompt, `drone-incident-agent` runs a **typed 3-agent StateGraph** backed by deterministic Python safety rules, real pixel-level quality checks, SQLite-persisted Spatial RAG memory, and full trace observability:

```text
Inbound Flink Webhook (POST /api/v1/flinks/alarm)
   │
   ▼
[1. Dispatch Agent] ──(Deterministic BVLOS Rules: Dock, Battery >= 25%, Wind <= 35 km/h, NFZ)
   │                                                                     │
   ├── NO-GO ────────────────────────────────────────────────────────────┼──► [3. Incident Agent]
   │                                                                     │      (SHA-256 Audit +
   ▼ GO                                                                  │       Flink VMS Webhook +
[2. Perception + Spatial Memory Agent]                                   │       AI Log Debugger)
   ├── Perception Awareness Gate (Altitude <= 60m, Glare <= 0.28, Vis >= 0.45) ──► PERCEPTION_HOLD
   ├── Aerial VLM Inspection (Gemini Vision / Ollama / Offline CV Fallback)
   └── Geo-Tagged Spatial RAG Memory (GPS Radius + Cosine Vector Match) ──► SUPPRESSED_FALSE_POSITIVE
                                                                        └──► VERIFIED_INCIDENT
```

### What Each Piece Does
* **Test-Bed Layer (`simulator/`):** Simulates a Drone-in-a-Box state machine (`DOCKED → PREFLIGHT → LAUNCHING → TRANSIT → INSPECTING → RTH → LANDED`), site geofences + a Flare Stack No-Fly Zone, and 4 realistic 960×540 aerial EO/thermal inspection frames in `assets/frames/`:
  * `north_gate_intruder.png` — Night unauthorized vehicle & person heat signature near North Gate.
  * `steam_vent_artifact.png` — Sector B refinery steam plume used to verify GPS false-positive suppression.
  * `low_vis_glare.png` — High-glare low-contrast frame that triggers a `PERCEPTION_HOLD` gate.
  * `clear_perimeter.png` — Clean West Solar yard baseline.
* **Intelligence & Perception Layer (`agents/`, `vlm/`, `memory/`):**
  * **Hard Safety Gate:** Deterministic Python checks always decide GO / NO-GO before takeoff.
  * **Perception Awareness:** Measures real pixel brightness, sun-glare ratio, edge sharpness, and altitude before trusting a frame.
  * **Self-Learning Spatial RAG:** When an operator clicks **"Pin to GPS Memory"** on a false alarm, it stores a vector embedding + GPS coordinates in SQLite. On the next patrol near that spot, the agent retrieves the memory and suppresses repeat noise automatically.
* **Enterprise Integration Layer (`api/`, `integrations/`, `postman/`, `ui/`):**
  * Inbound & outbound **Flinks** webhooks signed with `HMAC-SHA256` (`X-Flink-Signature`).
  * Auto-generated Swagger docs at `/docs` + ready-to-import `postman/flinks_collection.json`.
  * Read-only **MCP 2.x stdio server** (`drone-ops mcp`) for AI coding & SOC assistants.
  * **Trace Observability (`data/traces.jsonl`)** + plain-English **Log Debugger** citing exact mission IDs and metrics.
  * **Field Runbook:** Step-by-step Solutions Engineer diagnostics in [TROUBLESHOOTING.md](TROUBLESHOOTING.md).

---

## 4. 60-Second Quickstart (Runs 100% Offline Out-of-the-Box)

```powershell
# 1. Create & activate Python 3.12 virtual environment
python -m venv .venv
.\.venv\Scripts\activate

# 2. Install package + test tools
pip install -e ".[dev]"

# Optional: install Gemini Vision + MCP support
pip install -e ".[dev,gemini,mcp]"
```

### Run the Live Web Console
```powershell
drone-ops serve
```
Open **http://127.0.0.1:8080** (and Swagger API docs at **http://127.0.0.1:8080/docs**).

### Run the 5-Scenario Terminal Walkthrough
```powershell
drone-ops demo
```

### Run with Docker (On-Prem X2 Single-Command Stack)
```bash
docker compose up --build
```

*(Optional VLM Mode: Copy `.env.example` to `.env` and set `GEMINI_API_KEY=...` for live Gemini Vision or `VLM_PROVIDER=ollama` for local GPU inference. With no key set, the built-in Offline CV analyzer runs deterministically with zero external calls.)*

---

## 5. Live Demo Walkthrough (Show This in 2 Minutes)

1. **North Gate Breach:** Click **Run** on *North Gate Perimeter Breach* → Drone launches, spots unauthorized vehicle/person with bounding box, logs SHA-256 audit hash, and fires an `HMAC-SHA256` Flink webhook to the local VMS.
2. **Self-Learning False-Positive Loop:**
   * Click **Run** on *Sector B Steam Vent* → Alerts as `VERIFIED_INCIDENT`.
   * Click **Pin to GPS Memory** with the pre-filled note (*"Known scheduled steam pressure vent"*).
   * Click **Run** on *Sector B Steam Vent* **a second time** → Automatically returns `SUPPRESSED_FALSE_POSITIVE` citing the exact GPS memory distance (`0.0m`) and similarity score!
3. **High-Wind Safety Abort:** Click **Run** on *High-Wind Preflight Safety Abort* → `46.5 km/h` wind triggers `ABORTED_PREFLIGHT` (`HIGH_WIND_ABORT`); VLM is safely skipped.
4. **Sun-Glare Perception Hold:** Click **Run** on *Sun Glare Perception Hold* → High altitude (`85m`) + lens glare triggers `PERCEPTION_HOLD` instead of falsely declaring `ALL_CLEAR`.
5. **Ask the Log Debugger:** Open the **Log Debugger** tab and ask: *"Why did a mission abort preflight and which alert was suppressed by memory?"*

---

## 6. Key API Endpoints & Postman

Import `postman/flinks_collection.json` into Postman, or test directly:

| Endpoint | Purpose |
| :--- | :--- |
| `GET /api/v1/health` | System status, active VLM provider, and mission KPIs |
| `POST /api/v1/flinks/alarm` | Inbound SCADA/VMS alarm webhook (returns `422` on malformed JSON) |
| `POST /api/v1/scenarios/{id}/run` | One-click test-bed scenario execution |
| `GET /api/v1/missions/{id}/trace` | Step-by-step agent latency & tool I/O waterfall |
| `POST /api/v1/memory/feedback` | Pin an operator false-positive fix to GPS Spatial RAG memory |
| `POST /api/v1/debug/ask` | Natural-language diagnostic Q&A over mission & webhook logs |
| `GET /api/v1/mock-vms/events` | Inspect outbound Flink webhook deliveries + HMAC signatures |

---

## 7. Automated Tests & Linting

```powershell
pytest -v
ruff check src tests
```
