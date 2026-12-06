# SkyCrew Operational Runbook

## 1. Prerequisites
- Python `3.12.10` + isolated `.venv` (`pip install -r requirements-skycrew.txt`)
- Docker Desktop (for headless `px4io/px4-sitl:v1.18.0` SIH simulator & SkyCrew container)
- `.env` file (git-ignored) containing:
  - `GEMINI_API_KEY`, `GEMINI_MODEL`
  - `PINECONE_API_KEY`, `PINECONE_INDEX=skycrew-sops`
  - `LANGSMITH_API_KEY`, `LANGSMITH_ENDPOINT` (set `https://apac.api.smith.langchain.com` for APAC, `https://eu.api.smith.langchain.com` for EU, or default US)
  - `LANGSMITH_PROJECT`
  - `SKYCREW_API_KEY` (required by FastAPI auth; fails fast if omitted)
  - `MAVSDK_ADDRESS` (`udpout://px4:14580` inside Docker Compose)

> **Never** print, echo, or commit `.env` values. SkyCrew uses fail-fast validation (`src/skycrew/config.py`) with zero silent fallbacks.

---

## 2. Start & Stop Locally (Docker Compose)

```powershell
# Build & start headless PX4 SITL + SkyCrew FastAPI (port 127.0.0.1:8000)
docker compose -f docker-compose.skycrew.yml up -d --build

# Check health & memory (< 4 GB total)
Invoke-RestMethod http://127.0.0.1:8000/health
docker stats --no-stream skycrew-px4 skycrew-app

# Stop cleanly
docker compose -f docker-compose.skycrew.yml down
```

---

## 3. Running End-to-End Missions (CLI)

Start PX4 first (`docker compose -f docker-compose.skycrew.yml up -d px4`), then:

```powershell
# Interactive HITL approval prompt (omitting --decision pauses and asks [y/N])
docker compose -f docker-compose.skycrew.yml run --rm skycrew `
  python -m skycrew.cli mission "Inspect north yard at 85m altitude" `
  --image /app/data/visdrone/VisDrone2019-DET-val/images/<IMAGE>.jpg
```

Pass `--decision approve` or `--decision reject` for non-interactive runs.
- **Safety `BLOCKED`:** missions > 120m AGL, inside NFZs, outside boundary, < 30% battery, or > 12 m/s wind abort immediately before HITL and never arm PX4.
- **Auto-RTH:** mid-flight link loss, battery below threshold, or operator abort triggers `return_to_launch()` and waits until PX4 reports `ON_GROUND` and `armed=False`.

---

## 4. Running Evals & Bounded Load Test

```powershell
$env:PYTHONPATH = "src;."
.\.venv\Scripts\python eval/rag_eval.py --run-eval --delay-s 2.5
.\.venv\Scripts\python eval/vlm_bench.py --delay-s 4.0
.\.venv\Scripts\python eval/load_test.py --base-url http://127.0.0.1:8000 --api-key <YOUR_SKYCREW_API_KEY> --sop-requests 30
```

---

## 5. Common Failures & Triage (see `docs/problems.md` for full log)

| Symptom | Cause | Action |
| :--- | :--- | :--- |
| `SkyCrewConfigError` on startup | Missing key in `.env` / Secrets Manager | Populate required env var; never bypass validation |
| LangSmith `403 Forbidden` | Key region mismatches `LANGSMITH_ENDPOINT` | Set `LANGSMITH_ENDPOINT` to APAC/EU/US matching the token |
| `MavsdkFlightError: Timed out` | PX4 container missing `-d` / `eth0` or entrypoint rewrite | Ensure `docker-compose.skycrew.yml` uses `entrypoint: ["/opt/px4/bin/px4"]` |
| `401 Unauthorized` on `/sops/query` | Missing or mismatched `X-API-Key` header | Pass `X-API-Key: $SKYCREW_API_KEY` |
| Gemini `429 RESOURCE_EXHAUSTED` | Free-tier RPM/RPD limit hit | Keep `--delay-s` >= 2.5s; resume from JSONL checkpoint |
| `504 Gateway Timeout` on AWS HTTPS `/sops/query` | API Gateway HTTP API hard **30s** integration timeout exceeded (e.g. during Gemini 429 retry/backoff) | Fixed AWS HTTP API quota; keep `/sops/query` load small; use async `POST /missions` + polling for long missions |

---

## 6. AWS Rollback Checklist (Phase 7)
1. Revert ECS Fargate task definition / service to previous pinned ECR image digest in Terraform (`infra/aws/`).
2. Rotate compromised secrets in AWS Secrets Manager (`skycrew/prod/secrets`).
3. Check CloudWatch logs (`/ecs/skycrew`) + `/health` + `/metrics` (`X-API-Key` required on `/metrics`).
4. Remember **30s hard timeout** on the public API Gateway HTTP API (`*.execute-api.ap-south-1.amazonaws.com`); internal ALB (`internal = true`) is only reachable through the VPC Link.
