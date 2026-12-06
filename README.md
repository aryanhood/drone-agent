# SkyCrew — Multi-Agent Autonomous Drone Mission Copilot

SkyCrew is a production-structured, fail-fast multi-agent drone operations copilot that turns plain-English inspection requests into verified MAVLink flights inside headless **PX4 SITL**. Built with **LangGraph** (4 cooperating agents + Human-in-the-Loop `interrupt()`), **Gemini LLM/VLM**, **Pinecone Serverless** (65 synthetic aviation SOPs + persistent mission memory), deterministic Python airspace safety guardrails, **LangSmith APAC** tracing, and **FastAPI** deployed on **AWS ECS Fargate** (`ap-south-1`) behind **API Gateway HTTP API** + **VPC Link V2** + an internal **ALB**.

Demo video: [link coming]

> **Origin note:** SkyCrew started from my earlier `drone-ops` project and was rebuilt cleanly from scratch under [`src/skycrew/`](src/skycrew/).

---

## Architecture

```mermaid
flowchart LR
  Op["Operator (CLI / live_demo.py / HTTPS)"] --> Api["FastAPI + X-API-Key (ECS Fargate)"]
  Api --> Graph["LangGraph StateGraph (MemorySaver)"]
  Graph --> Planner["1. Planner Agent (Gemini LLM + Tool Calling)"]
  Planner <-->|"search_sops / recall_mission_memory"| Pinecone["Pinecone Serverless (us-east-1, 768-dim)"]
  Planner --> Safety["2. Deterministic Safety Gate (100% Python, unbypassable)"]
  Safety -->|"BLOCKED (>120m, NFZ, <30% batt, >12m/s wind)"| Stop["Blocked (PX4 never arms)"]
  Safety -->|"HIGH_RISK (>=80m, <45% batt, >=9m/s wind)"| Hitl["HITL interrupt() Approve / Reject"]
  Hitl -->|"Rejected"| Abort["REJECTED_HITL (PX4 never arms)"]
  Hitl -->|"Approved"| Exec["3. Executor Agent (MAVSDK 4.3.0 Sync)"]
  Safety -->|"LOW_RISK"| Exec
  Exec <-->|"MAVLink UDP (127.0.0.1 / px4:14580)"| Px4["Headless PX4 SITL (sihsim_quadx v1.18.0) + Auto-RTH"]
  Exec -->|"COMPLETED + image provided"| Perc["4. Perception Agent (Gemini VLM, Strict JSON)"]
  Perc -->|"Write mission summary"| Pinecone
  Graph -.->|"APAC Tracing"| Ls["LangSmith (APAC Endpoint)"]
```

---

## 10-Goal Proof Table (Observed Real Numbers Only)

| # | Capability / Goal | Real Implementation | Observed Result |
|---:|---|---|---|
| 1 | **4-Agent LangGraph Orchestration** | `Planner -> Safety -> HITL interrupt() -> Executor -> Perception` ([`graph.py`](src/skycrew/graph.py)) | Live E2E Approve & Reject proven locally and on AWS (`COMPLETED` / `REJECTED_HITL`) |
| 2 | **Real Headless PX4 SITL Simulator** | `px4io/px4-sitl:v1.18.0` (`sihsim_quadx`) + `mavsdk 4.3.0` ([`mavsdk_client.py`](src/skycrew/sim/mavsdk_client.py)) | Normal flight (`30.15m` local, `85.28m` AWS) + threshold-triggered sim battery Auto-RTH + real mid-flight operator-abort Auto-RTH ([`sample_operator_abort_log.json`](docs/sample_operator_abort_log.json)) |
| 3 | **Deterministic Safety & Injection Defense** | Pure Python polygon/leg NFZ, ceiling, battery & wind gates ([`safety.py`](src/skycrew/agents/safety.py)) | `200m` unsafe mission blocked before arming; **3/3 prompt-injection tests pass** ([`test_api_and_security.py`](tests/skycrew/test_api_and_security.py)) |
| 4 | **Pinecone RAG & Persistent Memory** | 65 synthetic SOPs (`sops_airspace`) + `mission_memory`, `gemini-embedding-001` 768-dim | **96.0%** accuracy on easy AI-written 100-query sanity set (4 misses kept), **100.0%** recall@5, **100.0%** independent groundedness (**0** fabricated citations), **100.0%** unanswerable abstention, median `1568.51 ms` |
| 5 | **Remote VLM Benchmark (VisDrone)** | `gemini-3.5-flash-lite` on 36 VisDrone2019-DET-val frames (max `1024 px`, zero retries) | **`0.0%` invalid JSON** (`36/36`), `94.92%` presence recall, `p50=2374.60 ms`, `p95=4701.32 ms`, local client RSS `81.58 MB` (see slice table below) |
| 6 | **LangSmith APAC Observability & Cost** | `LANGSMITH_ENDPOINT=https://apac.api.smith.langchain.com` + token tracker ([`telemetry_cost.py`](src/skycrew/telemetry_cost.py)) | Live traces logged per run; `/metrics` reports real token counts & USD estimates |
| 7 | **FastAPI + API Key Auth + Async Missions** | `GET /health` public; `X-API-Key` required on `/sops/query`, `/missions*`, `/metrics` ([`api.py`](src/skycrew/api.py)) | `401` without key; `POST /missions` returns `202` immediately (`~226 ms` on AWS) |
| 8 | **Docker Footprint (< 4 GB Cap)** | Multi-container `docker-compose.yml` + strict `.dockerignore` verified in CI | `skycrew-px4` **`12.38 MiB`** + `skycrew-app` **`103.5 MiB`** = **`115.9 MiB`** total locally (`< 4 GB`) |
| 9 | **Live AWS Deployment (`ap-south-1`)** | ECS Fargate (1 task: `skycrew` + `px4` over `127.0.0.1`) + internal ALB + free VPC Link + HTTP API HTTPS + Secrets Manager | Load test: `/health` **50/50** (`p50=432.02 ms`, `p95=1667.56 ms`); `/sops/query` **10/10** (**0** `504`s, `p50=1376.18 ms`, `p95=1983.41 ms`); server RSS `148.17 MB` |
| 10 | **Tests, Linting & CI** | Unit suite + Ruff + Docker `.dockerignore` build check ([`skycrew-ci.yml`](.github/workflows/skycrew-ci.yml)) | **58/58** `pytest` passing, `ruff` **0** errors, CI requires zero API keys or live PX4 |

### VisDrone VLM Benchmark by Slice (`eval/vlm_bench.py`)

Measured remotely via Google Gemini API (`gemini-3.5-flash-lite`) across 36 images (`9` per slice, `0` retries, client RSS `81.58 MB`):

| Slice | Images | Invalid JSON | Total MAE | Mean Rel. Error | Signed Bias | Presence Recall | `p50` Latency | `p95` Latency |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| `bright_sparse` | 9 | `0.0%` | `1.44` | `26.32%` | `-0.78` | `100.0%` | `2126.06 ms` | `4437.27 ms` |
| `bright_crowded` | 9 | `0.0%` | `99.00` | `42.57%` | `-99.00` | `100.0%` | `2469.14 ms` | `18179.39 ms` *(1 `28.33s` remote spike, 0 retries)* |
| `darker_sparse` | 9 | `0.0%` | `1.89` | `28.97%` | `-1.89` | `76.92%` | `2567.35 ms` | `3668.46 ms` |
| `darker_crowded` | 9 | `0.0%` | `80.33` | `50.29%` | `-80.33` | `100.0%` | `2050.89 ms` | `4187.58 ms` |
| **Overall** | **36** | **`0.0%`** | **`45.67`** | **`37.04%`** | **`-45.50`** | **`94.92%`** | **`2374.60 ms`** | **`4701.32 ms`** |

*VisDrone2019-DET-val (`77.86 MB` zip downloaded locally to ignored `data/visdrone/`) is used under **CC BY-NC-SA 3.0 (non-commercial research & educational use only)**.*

---

## How to Run Locally

```powershell
# 1. Configure Python env & keys (fail-fast: missing required keys raise SkyCrewConfigError)
python -m venv .venv
.\.venv\Scripts\pip install -r requirements-skycrew.txt
Copy-Item .env.example .env   # fill GEMINI_API_KEY, PINECONE_API_KEY, LANGSMITH_API_KEY, SKYCREW_API_KEY

# 2. Run unit tests & lint (zero API keys or PX4 needed)
$env:PYTHONPATH = "src;."
.\.venv\Scripts\python -m pytest tests/skycrew -v
.\.venv\Scripts\python -m ruff check src/skycrew tests/skycrew eval scripts

# 3. Start headless PX4 SITL + FastAPI service locally
docker compose up -d --build
Invoke-RestMethod http://127.0.0.1:8000/health
docker stats --no-stream skycrew-px4 skycrew-app

# 4. Run an interactive end-to-end CLI mission (prompts y/N on HIGH_RISK)
docker compose run --rm skycrew `
  python -m skycrew.cli mission "Inspect north yard at 85m altitude" `
  --image /app/data/visdrone/VisDrone2019-DET-val/images/<IMAGE>.jpg

# 5. Or drive the FastAPI / AWS HTTPS endpoint interactively
.\.venv\Scripts\python scripts/live_demo.py https://<YOUR_API_ENDPOINT> "Inspect north yard at 85m"
```

---

## AWS Deployment & Redeployment (`ap-south-1`)

Infrastructure is defined cleanly with Terraform in [`infra/aws/`](infra/aws/):
- **1 ECS Fargate task** (`1 vCPU` / `2 GiB`, `LINUX/X86_64`) running **`skycrew`** (`MAVSDK_ADDRESS=udpout://127.0.0.1:14580`, `LANGSMITH_ENDPOINT=https://apac.api.smith.langchain.com`) and mirrored **`px4`** (`entrypoint: ["/opt/px4/bin/px4"]`, `command: ["-d"]`, `PX4_SIM_MODEL=sihsim_quadx`) over shared `awsvpc` loopback (`127.0.0.1`).
- **Internal ALB** (`internal = true`), security group restricted strictly to the **API Gateway VPC Link V2** security group.
- **API Gateway HTTP API** providing AWS-managed `https://<api-id>.execute-api.ap-south-1.amazonaws.com` HTTPS without a custom domain.
- **AWS Secrets Manager** (`skycrew/prod/secrets`): Terraform creates the empty shell only; secret values are written out-of-band so keys never touch `.tfstate` or git.
- **CloudWatch Logs:** `/ecs/skycrew` capturing both `skycrew` and `px4` streams.

### Redeploy Steps

```powershell
# Stage A: create ECR repos + empty Secrets Manager shell
terraform -chdir=infra/aws init
terraform -chdir=infra/aws apply `
  -target=aws_ecr_repository.skycrew `
  -target=aws_ecr_repository.px4 `
  -target=aws_secretsmanager_secret.app_secrets

# Populate skycrew/prod/secrets with GEMINI_API_KEY, PINECONE_API_KEY, LANGSMITH_API_KEY, SKYCREW_API_KEY

# Stage B: build amd64 image & push both containers to ECR
aws ecr get-login-password --region ap-south-1 | docker login --username AWS --password-stdin <AWS_ACCOUNT_ID>.dkr.ecr.ap-south-1.amazonaws.com
docker build --platform linux/amd64 -t <AWS_ACCOUNT_ID>.dkr.ecr.ap-south-1.amazonaws.com/skycrew:latest .
docker push <AWS_ACCOUNT_ID>.dkr.ecr.ap-south-1.amazonaws.com/skycrew:latest
docker pull --platform linux/amd64 px4io/px4-sitl:v1.18.0
docker tag px4io/px4-sitl:v1.18.0 <AWS_ACCOUNT_ID>.dkr.ecr.ap-south-1.amazonaws.com/skycrew-px4:v1.18.0
docker push <AWS_ACCOUNT_ID>.dkr.ecr.ap-south-1.amazonaws.com/skycrew-px4:v1.18.0

# Stage D: deploy ECS Fargate + internal ALB + VPC Link + HTTPS HTTP API
terraform -chdir=infra/aws apply

# Tear down all billed resources when finished
terraform -chdir=infra/aws destroy
```

---

## Verification Screenshots

Screenshots of LangSmith APAC traces, CloudWatch dual-container logs, live CLI flights, and AWS Console health checks belong in [`docs/screenshots/`](docs/screenshots/) *(no raw LangSmith URLs or credentials committed)*.

---

## Honest Limitations & Engineering Disclosures

1. **Synthetic SOPs & AI-written RAG eval set:** All 65 SOPs in [`knowledge/sops/`](knowledge/sops/) are synthetic, and the **96.0%** RAG score comes from an easy AI-written 100-query sanity-check set (likely optimistic — not a measure of real-world operational accuracy). The 4 misses (`Q-004`, `Q-013`, `Q-024`, `Q-031`) are preserved unedited.
2. **VLM inspects stored VisDrone frames:** Headless PX4 SIH has no simulated camera sensor, so Perception runs on stored VisDrone2019-DET-val images (**CC BY-NC-SA 3.0, research use only**). Only 36 images were evaluated; the `"darker"` slice is brightness-sorted rather than true night (and Gemini often labels it `"bright"`), outputs vary slightly across runs, and **deterministic Safety never depends on VLM output**.
3. **Simulated PX4 battery drain:** `sihsim_quadx` drains simulated battery unrealistically fast (`100% -> 74%` during takeoff). Therefore the `--min-battery-rth 80` check is labeled *threshold-triggered on simulated battery*, paired with a separate real mid-flight operator-abort Auto-RTH test.
4. **API Gateway 30-second hard limit:** HTTP API integrations cap at `30s` (non-adjustable). Long drone missions avoid this via async `POST /missions` (`202`) + polling, while heavy concurrent `/sops/query` bursts can still hit `504 Gateway Timeout` if upstream Gemini rate-limit retries exceed 30s.
5. **Ephemeral mission state & no custom domain:** Mission records and LangGraph `MemorySaver` state live in memory and are lost if the ECS task restarts; the live URL uses AWS's default `*.execute-api.ap-south-1.amazonaws.com` HTTPS endpoint.
6. **Temporary broad deployer IAM vs. scoped template:** `PowerUserAccess` + `IAMFullAccess` were attached to the temporary `skycrew-deployer` IAM user during deployment; a resource-scoped policy template is included at [`infra/aws/deployer-policy.json`](infra/aws/deployer-policy.json).
7. **Cross-region Pinecone & CloudFront hold:** Pinecone's free tier is hosted in `us-east-1` (adding cross-region latency from Mumbai `ap-south-1`), and CloudFront creation returned a new-account verification `403 AccessDenied`, so API Gateway HTTP API + VPC Link V2 + internal ALB was used instead (AWS App Runner also closed to new customers on April 30, 2026).

---

## Problems I Hit and How I Fixed Them

Full root-cause log in [`docs/problems.md`](docs/problems.md). Highlights:
- **PX4 container routed MAVLink to Windows host (`px4-entrypoint.sh`):** Default entrypoint rewrote `px4-rc.mavlink` to `192.168.65.254` and spammed 52 MB of `pxh>` prompts; bypassed with `entrypoint: ["/opt/px4/bin/px4"]`, `command: ["-d"]`, and `PX4_NET_INTERFACE=eth0`.
- **`mavsdk 4.3.0` `IntEnum` & post-takeoff `DENIED` race:** `str(ConnectionResult.SUCCESS) == "0"` triggered false errors, and `start_mission()` raced `FlightMode.HOLD`; fixed via enum comparison, waiting for `HOLD`, and requiring `ON_GROUND and not armed` before logging `LANDED`.
- **LangSmith `403` on APAC account:** SDK defaulted to the US endpoint; added `LANGSMITH_ENDPOINT` config + region-mismatch validation with key redaction.
- **Groundedness coupled to accuracy & Windows 64-bit RSS bug:** Decoupled citation groundedness in [`eval/rag_eval.py`](eval/rag_eval.py) and fixed `GetCurrentProcess.restype = HANDLE` in [`perception.py`](src/skycrew/agents/perception.py).
- **CloudFront `403` verification block:** Replaced CloudFront cleanly with an internal ALB (`internal = true`) + free VPC Link V2 + API Gateway HTTP API in `ap-south-1`.

---

## License

Licensed under the [MIT License](LICENSE) for SkyCrew source code and tooling.
