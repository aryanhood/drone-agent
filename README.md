# SkyCrew

Multi-agent autonomous drone mission copilot that plans from aviation SOPs, enforces deterministic Python safety rules, pauses for human approval, and flies headless PX4 SITL on AWS.

[![CI](https://github.com/aryanhood/skycrew/actions/workflows/skycrew-ci.yml/badge.svg?branch=main)](https://github.com/aryanhood/skycrew/actions/workflows/skycrew-ci.yml)
![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)
![Python 3.12](https://img.shields.io/badge/Python-3.12-3776AB.svg)

> The AWS stack is switched off between demos; `terraform -chdir=infra/aws apply` brings it back in about 10 minutes.

![SkyCrew live AWS mission demo](docs/demo.gif)
*Replay of a real run against AWS, rendered from the captured terminal output.*

> **Highlights**
> - Four cooperating agents plus a real headless PX4 flight live on AWS.
> - Deterministic Python safety guardrails and human `y/N` approval.
> - Every run traced in LangSmith, 58 offline tests, and GitHub Actions CI.
> - Measured and reported 40–50% VLM under-counting in dense scenes.

## What it does
Operators enter a plain-English mission in the **Mission Control Web UI** (served at `/` on FastAPI) or CLI; the Planner LLM searches 65 synthetic SOPs and past mission memory in Pinecone to propose waypoints. Deterministic Python rules then check altitude, geofence, No-Fly Zones, battery, and wind, blocking violations or pausing high-risk flights for explicit human approval (`Approve & Fly` / `y/n`). Approved missions fly in headless PX4 SITL via MAVSDK with automatic Return-to-Launch on fault or abort, optional VLM frame inspection, SQLite mission & site persistence, standards-compliant mission exports (QGC `.plan`, MAVLink WPL 110, GeoJSON, ROS 2 `nav_msgs/msg/Path`), a SHA-256 hash-chained audit ledger, and LangSmith tracing.

## Results

| Check | Measured Output | Plain Note |
|---|---|---|
| Unit tests & lint | **58/58 passed**, **0 ruff errors** | Offline suite (`pytest tests/skycrew`); includes 3 prompt-injection defense tests |
| RAG eval (`eval/rag_eval.py`) | **96.0% accuracy**, **100.0% recall@5**, **100.0% grounded**, `1568.5 ms` median | 100 AI-written queries (90 answerable / 10 unanswerable); 4 misses kept; optimistic sanity check |
| VLM overall (`eval/vlm_bench.py`) | **0.0% invalid JSON** (`36/36`), **94.92% presence recall**, `p50=2374.6 ms`, `p95=4701.3 ms` | Remote `gemini-3.5-flash-lite` on 36 VisDrone frames (max `1024 px`, 0 retries, `81.58 MB` client RSS) |
| VLM by slice (9 imgs each) | `bright_sparse`: MAE `1.44` (`100%` presence recall); `darker_sparse`: MAE `1.89` (`76.92%` presence recall) | Crowded slices under-count: `bright_crowded` MAE `99.0` (`p95=18.18 s` from 1 spike); `darker_crowded` MAE `80.33` |
| Headless PX4 SITL flights | `30.15 m` (local), `85.28 m` (AWS), `200 m` blocked before arming | Includes threshold-triggered sim battery Auto-RTH and real mid-flight operator-abort Auto-RTH |
| Docker RAM (`docker stats`) | **115.9 MiB total** (`skycrew-px4` `12.38 MiB` + `skycrew-app` `103.5 MiB`) | Measured across both running Compose containers (`< 4 GB` limit) |
| AWS HTTPS load test (`ap-south-1`) | `/health`: **50/50** (`p50=432 ms`, `p95=1668 ms`); `/sops/query`: **10/10** (`0` `504`s, `p50=1376 ms`, `p95=1983 ms`) | Live ECS Fargate task via API Gateway HTTP API + VPC Link + internal ALB (`148.17 MB` server RSS) |

## What this demonstrates
- **Multi-agent orchestration:** Four-agent LangGraph `StateGraph` (`Planner -> Safety -> HITL -> Executor -> Perception`) — [src/skycrew/graph.py](src/skycrew/graph.py)
- **RAG and persistent memory:** Pinecone Serverless `sops_airspace` (65 SOPs) and `mission_memory` (`gemini-embedding-001`, 768-dim) — [src/skycrew/rag/pinecone_store.py](src/skycrew/rag/pinecone_store.py)
- **Vision (VLM):** Remote Gemini structured-JSON aerial inspection benchmarked on 36 VisDrone frames — [eval/vlm_bench.py](eval/vlm_bench.py)
- **Tool use:** Planner LLM calls `search_sops`, `recall_mission_memory`, and `propose_mission_plan` before execution — [src/skycrew/agents/planner.py](src/skycrew/agents/planner.py)
- **Observability and cost logging:** LangSmith APAC tracing plus per-call token and USD estimation on `/metrics` — [src/skycrew/telemetry_cost.py](src/skycrew/telemetry_cost.py)
- **Human-in-the-loop safety:** Pure Python geofence/NFZ/ceiling gate plus LangGraph `interrupt()` and Auto-RTH — [src/skycrew/agents/safety.py](src/skycrew/agents/safety.py)
- **Mission Control Web UI & Persistence:** React/TypeScript tactical airspace UI (`frontend/`), SQLite mission & site presets (`px4_sitl_yard`, `rotterdam_refinery`, `mojave_solar`, `singapore_port`), QGC/MAVLink/GeoJSON/ROS 2 exporters, and SHA-256 tamper-evident audit ledger — [src/skycrew/storage.py](src/skycrew/storage.py), [src/skycrew/exporters.py](src/skycrew/exporters.py)
- **Cloud and production engineering:** ECS Fargate (`ap-south-1`), internal ALB, VPC Link HTTP API, `X-API-Key` auth, CI, and runbook — [infra/aws/main.tf](infra/aws/main.tf)

## Architecture

```mermaid
flowchart LR
  Op["Operator (CLI / live_demo.py)"] --> Api["FastAPI + X-API-Key (ECS Fargate)"]
  Api --> Graph["LangGraph StateGraph (MemorySaver)"]
  Graph --> Plan["Planner LLM (Gemini + Tools)"]
  Plan <-->|"SOPs & memory"| Pin["Pinecone Serverless (us-east-1)"]
  Plan --> Safe["Deterministic Safety (Python)"]
  Safe -->|"BLOCKED"| Stop["Stop (PX4 never arms)"]
  Safe -->|"HIGH risk"| Hitl["HITL interrupt() (y/N)"]
  Hitl -->|"n"| Stop
  Hitl -->|"y"| Exec["Executor Agent (MAVSDK)"]
  Safe -->|"LOW risk"| Exec
  Exec <-->|"MAVLink UDP (127.0.0.1)"| Px4["Headless PX4 SITL (sihsim_quadx)"]
  Exec -->|"Optional image"| Vlm["Perception Agent (Gemini VLM)"]
  Vlm -->|"Write summary"| Pin
  Graph -.->|"APAC traces"| Ls["LangSmith"]
```

## Demo
![LangSmith APAC trace](docs/screenshots/langsmith-trace.png)
![ECS Fargate running containers](docs/screenshots/ecs-running.png)
![CloudWatch dual-container logs](docs/screenshots/cloudwatch-logs.png)

## Quick start
1. Create a virtual environment, install dependencies, and add your keys (`GEMINI_API_KEY`, `PINECONE_API_KEY`, `LANGSMITH_API_KEY`, `SKYCREW_API_KEY`):

```powershell
# Windows (PowerShell)
python -m venv .venv; .\.venv\Scripts\Activate.ps1
pip install -r requirements-skycrew.txt
Copy-Item .env.example .env
```

```bash
# macOS / Linux
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements-skycrew.txt
cp .env.example .env
```

2. Start PX4 SITL and SkyCrew (serving the Mission Control Web UI at `http://127.0.0.1:8000`), then open the browser or run the interactive CLI demo against it:

```bash
docker compose up -d --build
python scripts/live_demo.py http://127.0.0.1:8000 "Fly a 1-waypoint inspection 30m north at 85m altitude and return home."
```

For local UI development with hot reload (`npm --prefix frontend run dev` on port `5173`), run `npm --prefix frontend ci && npm --prefix frontend run build` when building static assets.

3. Run offline tests and lint (`0` keys or PX4 required): `PYTHONPATH=src:. pytest tests/skycrew -v` and `ruff check src/skycrew tests/skycrew eval scripts`.

**Deploy to AWS (`ap-south-1`):** Run `terraform -chdir=infra/aws init` and apply `aws_ecr_repository.skycrew`, `aws_ecr_repository.px4`, and `aws_secretsmanager_secret.app_secrets`, push `linux/amd64` `skycrew:latest` and `skycrew-px4:v1.18.0` to `<AWS_ACCOUNT_ID>.dkr.ecr.ap-south-1.amazonaws.com`, populate the 4 keys in Secrets Manager, then run `terraform -chdir=infra/aws apply` (and `terraform -chdir=infra/aws destroy` when done).

## Engineering decisions
- **Deterministic safety LLM cannot override:** Polygon NFZs, flight-leg intersections, 120 m AGL ceiling, and battery/wind floors run in pure Python ([safety.py](src/skycrew/agents/safety.py)) after planning.
- **Headless PX4 SIH (`px4io/px4-sitl:v1.18.0`):** Uses real MAVLink flight state machines, navigator feasibility checks, and RTL without GPU Gazebo overhead (~12.4 MiB RAM).
- **Zero silent fallbacks:** Missing keys or unreachable simulators raise `SkyCrewConfigError` or `MavsdkFlightError` immediately ([config.py](src/skycrew/config.py)).
- **One Fargate task, two containers:** Placing `skycrew` and `px4` in one `awsvpc` task lets MAVSDK talk to PX4 over `127.0.0.1:14580` with no cross-node UDP NAT.
- **API Gateway HTTP API + internal ALB:** Account CloudFront creation hit an AWS verification hold, so HTTP API + free VPC Link V2 provides AWS HTTPS in front of a non-public ALB.

## Problems I hit and how I fixed them
1. **PX4 entrypoint routed MAVLink to Windows host:** `px4-entrypoint.sh` rewrote destination IP to `192.168.65.254`; bypassed it with `entrypoint: ["/opt/px4/bin/px4"]`, `command: ["-d"]`, and `PX4_NET_INTERFACE=eth0`.
2. **`mavsdk 4.3.0` `ConnectionResult` is an `IntEnum`:** `str(SUCCESS) == "0"` broke string checks; compared against `ConnectionResult.SUCCESS` directly.
3. **`start_mission()` denied right after takeoff:** Waited for both `relative_altitude_m >= 0.85 * target` and `FlightMode.HOLD`, plus a `1.0 s` settle.
4. **LangSmith `403` on APAC account:** SDK defaulted to the US endpoint; added `LANGSMITH_ENDPOINT` validation with redacted region-mismatch errors.
5. **Decoupled RAG groundedness:** Stopped coupling citation groundedness to literal fact-token match in [eval/rag_eval.py](eval/rag_eval.py) while keeping all 4 misses.
6. **Windows 64-bit `GetProcessMemoryInfo` returned `0.0 MB`:** Typed `GetCurrentProcess.restype = HANDLE` in [perception.py](src/skycrew/agents/perception.py) to read real `81.58 MB` RSS.
7. **One `28.33 s` Gemini tail spike:** Verified `0` retries during the 36-image VLM benchmark; the spike alone pushed `bright_crowded` `p95` to `18.18 s`.
8. **CloudFront verification hold & cross-region Pinecone:** Switched to API Gateway HTTP API + internal ALB and documented `us-east-1` Pinecone latency in [docs/problems.md](docs/problems.md).

## Scope and honesty
- All 65 SOPs are synthetic and the 96% RAG eval uses 100 AI-written queries (optimistic sanity check, not real-world accuracy).
- Headless PX4 SIH has no camera sensor, so the Perception VLM runs on stored VisDrone frames (`"darker"` is brightness-sorted, not night; safety never uses VLM output).
- Evaluated in simulation only (not real drones); PX4 SIH battery drains fast, so `--min-battery-rth` is paired with a real operator-abort RTH test.
- The VLM benchmark uses a 36-image sample (`-45.5` overall bias, 40–50% under-counting in dense scenes).
- API Gateway enforces a hard 30 s limit (async `POST /missions` avoids timeouts; slow `/sops/query` calls could hit `504`), and in-memory mission state resets on container restart.
- Deployed with a dedicated IAM user on broad managed policies (`PowerUserAccess`, `IAMFullAccess`); a production setup would use least-privilege roles.

## Repo map, credits, and license

```text
src/skycrew/        4-agent LangGraph, MAVSDK executor, safety, RAG, SQLite store, exporters, FastAPI app
frontend/           React 19 + TypeScript + Vite Mission Control Web UI (served from FastAPI `/`)
tests/skycrew/      Offline unit, prompt-injection, store, audit-ledger & exporter tests
eval/               rag_eval.py (100 queries), vlm_bench.py (36 frames), load_test.py
knowledge/sops/     65 synthetic aviation SOPs (SOP-001 .. SOP-065)
infra/aws/          Terraform for ECS Fargate, internal ALB, VPC Link, HTTP API, Secrets
scripts/            live_demo.py, prepare_visdrone_subset.py, run_phase2_flight.py
docs/               problems.md, sample flight logs, demo.gif, screenshots/
```

SkyCrew started from my earlier `drone-ops` project and was rebuilt cleanly under `src/skycrew/`. Optional VisDrone2019-DET-val images (ignored at runtime under `data/`) are governed by **CC BY-NC-SA 3.0** (non-commercial research and educational use only). Source code is released under the [MIT License](LICENSE).
