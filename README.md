# DroneOps X2 — On-Premises Refinery Alarm-to-Verified-Incident System

**Deployment Model:** On-Prem X2 (Air-Gapped · Purdue Level 2–3.5 Ready)  
**Layers Covered:** Test-Bed Digital Twin · Multi-Agent Perception & Spatial Memory · Enterprise Flinks & MCP Integration

---

## 1. Real-World Industry Context

This repository is a local digital-twin test-bed modeled on publicly documented BVLOS Drone-in-a-Box challenges at large coastal refineries such as **Shell Energy and Chemicals Park Rotterdam (Shell Pernis)** (~550 hectares, 60+ process units, 1,000+ monthly automated flights) operating **"Rounds by Exception"** across hazardous ATEX zones, floating-roof tank farms, and flare stacks.

*(Note: This is an independent educational/engineering simulation built on public domain facts and standard industrial architectures; it is not affiliated with Shell or private refinery telemetry.)*

## 2. The Four Real-World Challenges It Solves

1. **False Grounds from Coastal Wind Spikes vs. Real Storm Gusts:** Turbulence around tall storage tanks triggers 1-second anemometer spikes that falsely ground emergency flights—while sustained North Sea gusts (`> 35 km/h`) must strictly abort launch.
2. **Flare Stack & Airspace Exclusion:** An AI agent must never dispatch a drone into live flare-stack airspace (`1,000–1,500°F`) or outside refinery boundaries.
3. **Alert Fatigue from Routine Steam Relief:** Scheduled steam vents at cracker units mimic smoke/leaks on camera and flood the Security Operations Center (SOC) with repeat false alarms.
4. **Metallic Tank-Roof Glare ("Blind Clearance"):** Sunlight reflecting off floating-roof storage tanks at high altitude can wash out frames; naive vision models say *"All Clear"* when the camera simply could not see.

## 3. Proven Architectures & How We Solve It

Built on three standard industrial patterns: **Purdue Model (ISA-95 / IEC 62443) L2→L3→L3.5 air-gapped segmentation**, **3-sample median anemometer filtering**, and **EASA SORA SHA-256 tamper-evident audit logging**:

```text
Level 3 SCADA / VMS Alarm Webhook (POST /api/v1/flinks/alarm)
   │
   ▼
[1. Dispatch Agent — Level 2 Edge Safety Interlocks]
   ├── 3-Sample Median Wind Filter (ignores transient 1-sample spike; aborts sustained > 35 km/h)
   ├── Deterministic Rules (Dock Online, Battery >= 25%, Site Perimeter, FLARE_STACK_NFZ)
   │                                                                     │
   ├── NO-GO ────────────────────────────────────────────────────────────┼──► [3. Incident Agent]
   │                                                                     │      (SHA-256 SORA Digest +
   ▼ GO                                                                  │       HMAC Flink VMS Webhook +
[2. Perception + Spatial Memory Agent]                                   │       AI Log Debugger)
   ├── Perception Awareness Gate (Altitude <= 60m, Glare <= 0.28, Vis >= 0.45) ──► PERCEPTION_HOLD
   ├── Aerial VLM Inspection (Gemini Vision / Ollama / Offline CV Fallback)
   └── Geo-Tagged Spatial RAG Memory (GPS Radius + Cosine Vector Match) ──► SUPPRESSED_FALSE_POSITIVE
                                                                        └──► VERIFIED_INCIDENT
```

### What Each Layer Covers
* **Test-Bed (`simulator/`):** Pernis-scale perimeter polygon (`51.8834° N, 4.3550° E`), `FLARE_STACK_NFZ`, Drone-in-a-Box state machine (`PREFLIGHT → LAUNCHING → TRANSIT → INSPECTING → RTH → LANDED`), and 4 realistic 960×540 aerial frames in `assets/frames/`:
  * `north_gate_intruder.png` — Dusk unauthorized vehicle & person heat signature near Tank Farm West.
  * `steam_vent_artifact.png` — Cracker Unit B steam plume used to test GPS false-positive suppression.
  * `low_vis_glare.png` — Washed-out metallic tank-roof glare frame triggering `PERCEPTION_HOLD`.
  * `clear_perimeter.png` — Clean South Jetty perimeter baseline.
* **Intelligence & Perception (`agents/`, `vlm/`, `memory/`):** Deterministic safety gate + pixel Perception Awareness + pluggable VLM (`google-genai`, local Ollama, or air-gapped Offline CV) + SQLite Spatial RAG memory.
* **Enterprise Integration (`api/`, `integrations/`, `postman/`, `ui/`):** FastAPI + WebSocket console, `HMAC-SHA256` signed Flinks webhooks (`X-Flink-Signature`), Swagger `/docs`, 9-request Postman collection, read-only MCP 2.x stdio server (`drone-ops mcp`), `data/traces.jsonl` observability, and [TROUBLESHOOTING.md](TROUBLESHOOTING.md).

---

## 4. 60-Second Quickstart (Runs 100% Offline)

```powershell
# 1. Create & activate Python 3.12 virtual environment
python -m venv .venv
.\.venv\Scripts\activate

# 2. Install package + test tools
pip install -e ".[dev]"

# Optional: Gemini Vision + MCP server
pip install -e ".[dev,gemini,mcp]"
```

```powershell
# Start Live Web Console (http://127.0.0.1:8080 | API Docs: /docs)
drone-ops serve

# Or run the automated terminal walkthrough
drone-ops demo
```

```bash
# Or single-command On-Prem Docker stack
docker compose up --build
```

---

## 5. Live 2-Minute Demo Walkthrough

1. **Crude Tank Farm Breach:** Click **Run** on *Crude Tank Farm West Breach* → `VERIFIED_INCIDENT` with bounding box, `SHA-256` SORA digest, and `HMAC-SHA256` Flink delivery to the local VMS.
2. **Self-Learning Steam Vent Loop:**
   * Run *Cracker Unit B Steam Vent* → Alerts as `VERIFIED_INCIDENT`.
   * Click **Pin to GPS Memory** → Saves vector + coordinates to SQLite.
   * Run *Cracker Unit B Steam Vent* again → Returns `SUPPRESSED_FALSE_POSITIVE` (`0.0m`, `similarity 1.00`).
3. **Transient Spike vs. Sustained Wind Abort:**
   * Send `wind_samples_kmh: [21.0, 41.5, 22.0]` via Custom Flink or Postman → Approved at median `22.0 km/h`.
   * Run *Rotterdam Coastal Gust Safety Abort* (`[44.0, 46.5, 45.2]`) → Deterministically aborts (`HIGH_WIND_ABORT`).
4. **Tank-Roof Glare Hold:** Run *Floating-Roof Tank Glare Hold* → Triggers `PERCEPTION_HOLD` instead of guessing `ALL_CLEAR`.
5. **Log Debugger:** Ask *"Why did a mission abort preflight and which alert was suppressed by memory?"* in the **Log Debugger** tab.

---

## 6. Key API Endpoints & Verification

| Endpoint | Purpose |
| :--- | :--- |
| `GET /api/v1/health` | System status, VLM provider, and mission KPIs |
| `POST /api/v1/flinks/alarm` | Inbound SCADA/VMS alarm webhook (`422` on malformed JSON) |
| `POST /api/v1/scenarios/{id}/run` | One-click test-bed scenario execution |
| `GET /api/v1/missions/{id}/trace` | Per-node latency waterfall & tool I/O |
| `POST /api/v1/memory/feedback` | Pin false-positive fix to GPS Spatial RAG memory |
| `POST /api/v1/debug/ask` | Plain-English diagnostic Q&A over mission & webhook logs |
| `GET /api/v1/mock-vms/events` | Inspect outbound Flink deliveries + HMAC signatures |

```powershell
pytest -v
ruff check src tests
```
