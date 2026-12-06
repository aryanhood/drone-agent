# Problems Hit and How We Fixed Them

Real engineering issues encountered while building and verifying SkyCrew (never hidden or mocked around).

---

## Phase 1

1. **`tests/skycrew/__init__.py` shadowed `src/skycrew` during `pytest` collection**
   - *Symptom:* `ModuleNotFoundError: No module named 'skycrew.config'` when running `pytest tests/skycrew`.
   - *Cause:* Adding `__init__.py` inside `tests/skycrew/` caused `pytest`'s prepended `tests/` import path to resolve `skycrew` to the test folder instead of `src/skycrew/`.
   - *Fix:* Removed `tests/skycrew/__init__.py` so `PYTHONPATH=src` resolves `skycrew` unambiguously.

---

## Phase 2 (PX4 SITL + MAVSDK + Docker Compose + LangSmith)

2. **`px4io/px4-sitl:v1.18.0` default entrypoint routed MAVLink to Windows host instead of Compose peers**
   - *Symptom:* `MavsdkFlightError: Timed out after 30.0s waiting for PX4 autopilot at 'udpout://px4:14580'`, even though `docker stats` showed UDP traffic. Also interactive `pxh>` prompts spammed ~52 MB of stdout logs.
   - *Cause:* `/opt/px4/bin/px4-entrypoint.sh` detects `host.docker.internal` (`192.168.65.254` on Docker Desktop) and runs `sed` on `px4-rc.mavlink` to force `-t 192.168.65.254`, sending MAVLink packets to the Windows host instead of the `skycrew-net` Docker bridge.
   - *Fix:* Bypassed the entrypoint wrapper in `docker-compose.skycrew.yml` with `entrypoint: ["/opt/px4/bin/px4"]`, `command: ["-d"]` (daemon mode), and `PX4_NET_INTERFACE=eth0`, connecting SkyCrew by service name via `MAVSDK_ADDRESS=udpout://px4:14580`.

3. **`mavsdk 4.3.0` `ConnectionResult` is an `IntEnum`**
   - *Symptom:* `MavsdkFlightError: MAVSDK failed to open connection 'udpout://px4:14580': 0`.
   - *Cause:* In `mavsdk 4.3.0` (Python 3.12), `str(ConnectionResult.SUCCESS)` evaluates to `"0"`, so `str(result).split(".")[-1] != "SUCCESS"` treated `SUCCESS` (`0`) as an error.
   - *Fix:* Compared `result != ConnectionResult.SUCCESS` directly.

4. **Windows Docker Desktop bind-mount permissions on `data/flight_logs`**
   - *Symptom:* First run failed on `mkdir data: Access is denied`, and after creating the directory, the container hit `PermissionError: [Errno 13] Permission denied: 'data/flight_logs/phase2-px4-smoke.json'`.
   - *Cause:* `D:\` inherited read-only (`RX`) ACLs for `BUILTIN\Users`, which Docker Desktop mapped into Linux as `dr-xr-xr-x`.
   - *Fix:* Pre-created `data/flight_logs` and granted `BUILTIN\Users:(OI)(CI)M` on that runtime output folder.

5. **`start_mission()` denied (`Switching to Mission is currently not available`) right after `takeoff()`**
   - *Symptom:* `MissionError: DENIED; origin: start_mission()` immediately after `takeoff()`, followed milliseconds later in PX4 logs by `notify positive`.
   - *Cause:* Two race conditions: (a) `takeoff()` initially returned at 80% altitude while PX4 was still in `FlightMode.TAKEOFF` rather than `FlightMode.HOLD`; and (b) PX4's `navigator` validates uploaded mission feasibility asynchronously right after `MISSION_ACK`.
   - *Fix:* Updated `MavsdkClient.takeoff()` to wait until `relative_altitude_m >= alt_m * 0.85` **and** `telemetry.flight_mode() == FlightMode.HOLD`, and added a `1.0s` feasibility settle (with 1 retry) in `upload_and_start_mission()`.

6. **`LANDED` log recorded `armed: True` before PX4 `COM_DISARM_LAND` completed**
   - *Symptom:* First flight log emitted `LANDED` as soon as `ON_GROUND` and `alt_m <= 0.6`, 2 seconds before PX4 logged `Disarmed by landing`.
   - *Fix:* Tightened `_wait_for_landing()` in `src/skycrew/agents/executor.py` to require `state == "ON_GROUND" and not tel.armed`, and added `LANDED_TIMEOUT_STILL_ARMED` if timeout expires while still armed on ground.

7. **LangSmith 403 because the account is in the APAC region and the SDK defaulted to the US endpoint.**
   - *Symptom:* `HTTPError('403 Client Error: Forbidden for url: https://api.smith.langchain.com/runs')`.
   - *Fix:* Added `LANGSMITH_ENDPOINT` support in `src/skycrew/config.py` (`load_tracing_config()` + `verify_langsmith_connection()`) so APAC (`https://apac.api.smith.langchain.com`) and EU (`https://eu.api.smith.langchain.com`) keys fail loudly with a clear region-mismatch hint instead of silently dropping traces.

8. **PX4 SIH simulated battery drains unrealistically fast**
   - *Observation:* In `px4io/px4-sitl:v1.18.0` (`sihsim_quadx`), `battery.remaining_percent` drops from `100%` to `74%` during a single 15m takeoff and to `50%` after two 35m waypoints.
   - *Honest Labeling:* The `--min-battery-rth 80` PX4 Auto-RTH check is explicitly labeled **"threshold-triggered on simulated battery"**, and we added a separate real PX4 mid-flight **operator-abort RTH** test (`--operator-abort-after-s 5`, `docs/sample_operator_abort_log.json`) where `return_to_launch()` fires on operator command while executing waypoints. *(Carry this note + the AI-written SOP/query disclosure into the Phase 7 `README.md`.)*

---

## Phase 3 (Pinecone RAG + 100-Query Eval)

9. **Groundedness initially coupled to accuracy in `eval/rag_eval.py`**
   - *Symptom:* `grounded` originally checked `accurate and valid_expected_citation and len(fabricated_citations) == 0`, coupling citation faithfulness to literal fact-token matching.
   - *Fix:* Decoupled `grounded` (`valid_expected_citation and len(fabricated_citations) == 0`) from `accurate` (`fact_match and not abstained`). Re-scoring the frozen, untuned 100-query outputs shows `overall_accuracy_pct = 96.0%` (preserving all 4 misses `Q-004`, `Q-013`, `Q-024`, `Q-031`) and `overall_grounded_pct = 100.0%` independently.

---

## Phase 4 & 5 (VisDrone VLM Benchmark + 4-Agent LangGraph CLI)

10. **Windows 64-bit `GetProcessMemoryInfo` returned `0.0 MB` RSS in `eval/vlm_bench.py`**
    - *Symptom:* Initial VLM benchmark printed `"client_rss_mb": 0.0` on Windows 11.
    - *Cause:* `ctypes.windll.kernel32.GetCurrentProcess()` defaults to a 32-bit `c_int` return type, truncating the 64-bit `HANDLE` when passed to `GetProcessMemoryInfo`.
    - *Fix:* Set `GetCurrentProcess.restype = ctypes.wintypes.HANDLE` and typed `K32GetProcessMemoryInfo` argtypes in `src/skycrew/agents/perception.py`, yielding real `81.58 MB` client RSS.

11. **VLM systematically under-counts dense crowds and misses objects in darker sparse scenes**
    - *Observation:* On 36 VisDrone2019-DET-val images (resized to max 1024px), `gemini-3.5-flash-lite` achieved 0% invalid JSON (`36/36` valid) but showed `-45.5` overall signed bias (`total_mae = 99.0` on `bright_crowded`, `80.33` on `darker_crowded`, and `76.92%` presence recall on `darker_sparse` vs `100.0%` on `bright_sparse`).
    - *Takeaway:* Remote VLM works reliably for scene-level triage and sparse counts (`1.44`–`1.89` MAE), whereas exact dense object counting requires a dedicated detector (e.g., YOLO) rather than raw VLM prompting. *(Reported honestly without post-hoc tuning.)*

12. **Single `28.33s` remote Gemini tail-latency spike caused `18.18s` p95 on `bright_crowded`**
    - *Verification:* Zero retries / zero backoff waits occurred during all 36 VLM benchmark calls (`retrying` count = `0`). Eight of nine `bright_crowded` frames completed in `1647.94 ms`–`2947.18 ms`, while `0000295_01000_d_0000026.jpg` hit a single `28,334.2 ms` remote Gemini API latency spike.

---

## Phase 7 (AWS Architecture & Deployment)

13. **Pinecone free tier is hosted in `us-east-1` while AWS deployment is in Mumbai (`ap-south-1`)**
    - *Impact:* Every SOP RAG query and `mission_memory` lookup from the ECS Fargate task in `ap-south-1` crosses to AWS `us-east-1`, adding cross-region network round-trip latency on top of Gemini embedding/generation latency.

14. **AWS App Runner closed to new customers on April 30, 2026**
    - *Fix:* Replaced App Runner with **ECS Fargate** (`ap-south-1`, 1 task running 2 containers: `skycrew` + mirrored `px4` talking over `127.0.0.1` via `MAVSDK_ADDRESS=udpout://127.0.0.1:14580`).

15. **AWS CloudFront account-verification `403 AccessDenied` & API Gateway 30s timeout**
    - *Symptom:* `aws_cloudfront_distribution.skycrew` failed during Stage D `terraform apply` with `AccessDenied: Your account must be verified before you can add new CloudFront resources`.
    - *Fix:* Removed CloudFront entirely and placed **Amazon API Gateway HTTP API** + **VPC Link V2** (`$0.00` hourly VPC Link charge) in front of an **internal** ALB (`internal = true`, ingress restricted strictly to the VPC Link security group) for AWS-managed HTTPS without a custom domain.
    - *Constraint:* API Gateway HTTP API enforces a hard **30-second max integration timeout** (non-adjustable). Synchronous `/sops/query` calls finish in `~1.5–4s` normally but can hit `504 Gateway Timeout` if upstream Gemini 429 backoff retries push a request past 30s; long-running drone missions use async `POST /missions` (`202`) + polling `GET /missions/{id}` + `POST /missions/{id}/decision` so no single HTTP request ever waits near 30s.

---

## Required Honest Disclosures for Phase 7 `README.md`
- **RAG eval scope:** Label the 96% score *"a pipeline sanity check on AI-written questions, likely optimistic"*, not real-world accuracy; keep all 4 misses as misses.
- **VLM & camera simulation:** PX4 SIH has no camera; the Perception Agent inspects a stored VisDrone2019-DET-val image (CC BY-NC-SA 3.0). Only 36 images were benchmarked; `"darker"` is brightness-sorted rather than true nighttime (and Gemini often labels darker frames `"bright"`), outputs vary across runs, and deterministic Safety **never** depends on the VLM.
- **PX4 SIH battery:** Simulated battery drains unrealistically fast; label `--min-battery-rth 80` as *"threshold-triggered on simulated battery"*, separate from the real operator-abort RTH test.
- **LangSmith proofs:** Use screenshots only in the final `README.md` — never paste raw LangSmith URLs or API keys.
