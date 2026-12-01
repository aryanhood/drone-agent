# On-Prem X2 Solutions Engineer Troubleshooting Runbook

Quick field guide for diagnosing the 6 most common mission, perception, and Flinks integration failures.

---

## 1. `ABORTED_PREFLIGHT` — `HIGH_WIND_ABORT`
* **Symptom:** Mission skips flight (`telemetry.state == "ABORTED"`), `vision` is `null`.
* **Root Cause:** Local wind speed (`telemetry.wind_kmh`) exceeded the deterministic BVLOS limit (`35.0 km/h`).
* **How to Verify:**
  ```bash
  curl -s http://127.0.0.1:8080/api/v1/missions/<MISSION_ID>/trace
  ```
  Inspect `dispatch_agent.evaluate_bvlos_safety_rules` -> `MAX_WIND_KMH`.
* **Fix:** Wait for gusts to subside below `35.0 km/h`, or verify site anemometer calibration. **Never bypass hard wind limits in production.**

## 2. `ABORTED_PREFLIGHT` — `LOW_BATTERY_BLOCK`
* **Symptom:** Drone stays docked despite online status.
* **Root Cause:** `battery_pct < 25.0%` (insufficient Reserve-To-Home margin).
* **Fix:** Check dock charging contacts and wait until battery reaches `>= 25%` (recommended `>= 50%` for distant perimeter runs).

## 3. `ABORTED_PREFLIGHT` — `NO_FLY_ZONE_BLOCK` or `OUTSIDE_SITE_PERIMETER`
* **Symptom:** Inbound Flink alarm rejected immediately at geofence check.
* **Root Cause:** Target `(lat, lon)` falls inside `FLARE_STACK_NFZ` (`18.5202..18.5210, 73.8570..73.8578`) or outside `SITE_PERIMETER`.
* **Fix:** Check the SCADA/VMS camera coordinate mapping in the customer's inbound webhook payload; ensure coordinates use decimal WGS84 `(lat, lon)` and are not swapped.

## 4. `PERCEPTION_HOLD` — Unusable Aerial Frame
* **Symptom:** Drone reached target, but mission ended in `PERCEPTION_HOLD` instead of `ALL_CLEAR`.
* **Root Cause:** One or more Perception Awareness thresholds failed:
  * `altitude_m > 60.0m`
  * `glare_ratio > 0.28`
  * `visibility_score < 0.45`
* **Fix:** Re-task drone at lower altitude (`30–40m`), rotate gimbal away from low-angle sun, or switch payload to thermal EO/IR.

## 5. `HTTP 422 Unprocessable Entity` on `POST /api/v1/flinks/alarm`
* **Symptom:** Customer SCADA/VMS webhook caller receives `422`.
* **Root Cause:** Missing required fields (`zone_id`, `lat`, `lon`, `rule`) or out-of-range coordinates/overrides.
* **Quick Test:**
  ```bash
  curl -X POST http://127.0.0.1:8080/api/v1/flinks/alarm \
    -H "Content-Type: application/json" \
    -d '{"zone_id":"north_gate","lat":18.5218,"lon":73.8576,"rule":"Check gate"}'
  ```

## 6. Outbound Flink Webhook Delivery Failure (`success: false`)
* **Symptom:** Mission succeeds locally, but `flink_delivery.success` is `false`.
* **Root Cause:** Customer VMS endpoint (`FLINK_WEBHOOK_URL`) is unreachable from the air-gapped On-Prem X2 subnet, firewall blocks outbound port, or TLS cert mismatch.
* **Fix:**
  1. Check `FLINK_WEBHOOK_URL` in `.env` (use `local://mock-vms` for local standalone validation).
  2. Verify the customer VMS receiver validates `X-Flink-Signature: sha256=<hex>` against `FLINK_WEBHOOK_SECRET`.
  3. Query the Log Debugger: `POST /api/v1/debug/ask` with `{"question": "Check webhook delivery status"}`.
