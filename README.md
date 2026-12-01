<p align="center">
  <img src="assets/banner.svg" alt="DroneOps X2 — On-Premises Autonomous Drone Incident Console" width="100%" />
</p>

<p align="center">
  <strong>Python 3.12</strong> · <strong>FastAPI + WebSockets</strong> · <strong>15/15 Automated Tests Passing</strong> · <strong>100% Offline Ready</strong>
</p>

---

## In Simple Words: What Problem Does This Solve?

Large industrial sites—like **Shell Pernis in Rotterdam** (Europe's largest oil refinery, covering 550 hectares with 60+ units and 1,000+ monthly automated drone flights)—use autonomous **Drone-in-a-Box** systems so workers do not have to walk into dangerous zones for routine checks (**"Rounds by Exception"**).

When an alarm goes off at a gate, tank, or pipe at 2:00 AM, sending a drone sounds simple—**until reality hits**:
* **False wind stops:** A 1-second wind eddy near a tall tank tricks a naive weather check into canceling an urgent flight—while a real storm gust (`> 35 km/h`) must strictly stop the drone.
* **Restricted airspace:** An AI must never fly a drone into a live flare stack (`1,000–1,500°F`) or outside site borders.
* **Repeat false alarms:** A harmless routine steam vent looks like a smoke leak on camera, flooding control-room operators with the same alert every day.
* **Sun glare & slow debugging:** Harsh glare off metallic tank roofs blinds cameras, and when a mission aborts inside a private offline network, teams waste time reading raw JSON logs.

**DroneOps X2** solves all four problems in one clean, air-gapped local system—combining **strict safety rules**, **smart site memory**, and **plain-English debugging**.

---

## Proof of Work (Live Screenshots from the Running App)

### 1. Real Intrusion Caught + Hard Safety Checks Passed
When an alarm fires at **Crude Tank Farm West**, the system checks wind, battery, and No-Fly Zones first, inspects the aerial camera image, draws the detection bounding box, and sends a signed alert to the site security system (VMS).

![Verified Incident Detection on Live Map and Camera](assets/screenshots/01_verified_incident.png)

### 2. Self-Learning Site Memory (Stops Repeat False Alarms)
On **Cracker Unit B**, routine venting steam initially triggers an alert. The operator clicks **"Pin to GPS Memory"** once. On the very next flight over those same GPS coordinates, the system remembers the note and automatically marks it `SUPPRESSED_FALSE_POSITIVE` (`0.0m` match).

![Spatial RAG Memory Suppressing Repeat Steam Vent Alert](assets/screenshots/02_spatial_memory_suppressed.png)

### 3. Coastal Storm Safety Abort + Plain-English Log Debugger
When sustained coastal wind (`45.2 km/h`) exceeds the `35 km/h` limit, the drone stays safely inside the dock (`ABORTED_PREFLIGHT`). Anyone on the team can ask the **Log Debugger** in plain English why a flight stopped or held—and get an exact answer with mission IDs and sensor numbers.

![Safety Abort and Plain-English Log Debugger](assets/screenshots/03_wind_abort_and_debugger.png)

---

## How Simple Fundamentals Solve Each Real-World Challenge

| Real-World Problem | Fundamental Solution Used | Why Customers Care |
| :--- | :--- | :--- |
| **1-second wind spikes vs. real storms** | **3-Sample Median Filter** (`wind_samples_kmh`) | Ignores a single noisy sensor spike (`[21.0, 41.5, 22.0] → 22.0`), while safely blocking real storms (`[44.0, 46.5, 45.2] → 45.2`). |
| **Dangerous flare stacks & site borders** | **Deterministic Polygon Geofence** | Hard geometric check runs *before* takeoff. No AI model can ever override it. |
| **Repeat false alarms at the same spot** | **GPS + Vector Site Memory** (SQLite) | One operator click pins a known steam vent to its GPS coordinates so future patrols stay quiet. |
| **Sun glare off metallic tank roofs** | **Pixel Brightness & Glare Gate** | Checks glare ratio, sharpness, and altitude before trusting the camera—refuses to falsely say *"All Clear"* when blinded. |
| **Slow troubleshooting on offline sites** | **Trace Waterfall + Log Debugger** | Every step records latency, inputs, and a tamper-proof `SHA-256` receipt, searchable in plain English. |

---

## How It Works (3 Simple Steps)

```text
  [1. Site Alarm Arrives] ──► Check Dock, Battery (>=25%), Median Wind (<=35 km/h), & No-Fly Zones
                                   │
                    ┌──────────────┴──────────────┐
                    ▼                             ▼
              Unsafe? STOP                 Safe? Inspect Site
        (Drone stays in Dock)        Check Camera Glare + Run Vision AI
                                                  │
                                     Check GPS Memory for Past Fixes
                                                  │
                                                  ▼
                              [3. Alert Control Room + Log Proof]
                    Send signed webhook to VMS + Save SHA-256 audit + Answer Q&A
```

---

## Run It Yourself in 60 Seconds (100% Offline Ready)

No cloud API key, external database, or physical drone hardware is required.

```powershell
# 1. Create and activate Python 3.12 environment
python -m venv .venv
.\.venv\Scripts\activate

# 2. Install the project
pip install -e ".[dev]"

# 3. Start the live web console
drone-ops serve
```

Open **http://127.0.0.1:8080** in your browser (API docs are at **http://127.0.0.1:8080/docs**).

### Other Ways to Run
* **5-Step Terminal Walkthrough:** `drone-ops demo`
* **Single-Command Docker (On-Prem Style):** `docker compose up --build`
* **Postman Testing:** Import [`postman/flinks_collection.json`](postman/flinks_collection.json) (9 ready-to-run requests).
* **Field Runbook:** See [`TROUBLESHOOTING.md`](TROUBLESHOOTING.md) for quick fixes to common site errors.
* **Run Automated Tests:** `pytest -v` (15 tests) and `ruff check src tests`.

*(Optional: Add `GEMINI_API_KEY` or `VLM_PROVIDER=ollama` in `.env` to swap the built-in offline vision analyzer with Gemini Vision or a local Ollama GPU model.)*

---

## Project Layout

* [`src/drone_ops/simulator/`](src/drone_ops/simulator/) — Drone-in-a-Box state machine, site perimeter & flare NFZ polygons, and 4 realistic aerial test frames (`assets/frames/`).
* [`src/drone_ops/agents/`](src/drone_ops/agents/) — 3-step stateful agent workflow (`Dispatch → Perception & Memory → Incident & Debugger`).
* [`src/drone_ops/vlm/`](src/drone_ops/vlm/) — Pixel glare/visibility gate + pluggable VLM/offline CV analyzer.
* [`src/drone_ops/memory/`](src/drone_ops/memory/) — SQLite-persisted GPS + cosine-similarity false-positive memory.
* [`src/drone_ops/integrations/`](src/drone_ops/integrations/) — `HMAC-SHA256` webhook dispatcher (`Flinks`) and optional MCP 2.x server.
* [`src/drone_ops/ui/index.html`](src/drone_ops/ui/index.html) — Live dark-theme operator & customer demo console.

---

> **Scope Note:** This is an independent student engineering project and digital-twin simulation built from publicly documented refinery drone challenges and standard industrial safety/Purdue segmentation patterns. It is not affiliated with Shell or any proprietary refinery system.
