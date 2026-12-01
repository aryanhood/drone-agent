# On-Prem X2 Solutions Engineer Troubleshooting Runbook

Field guide for diagnosing the 7 most common mission, weather, perception, and Flinks integration issues in a Purdue L2–L3.5 refinery deployment.

---

## 1. `ABORTED_PREFLIGHT` — `HIGH_WIND_ABORT` (vs. Transient Eddy Spikes)
* **Symptom:** Mission skips flight (`telemetry.state == "ABORTED"`), `vision` is `null`.
* **Root Cause:** The 3-sample median wind speed (`sustained_wind_kmh`) exceeded the `35.0 km/h` BVLOS limit.
* **How to Verify:** Check `dispatch_agent.fetch_dock_telemetry` in `/api/v1/missions/<MISSION_ID>/trace` to compare `raw_wind_samples_kmh` vs. `sustained_wind_kmh`. Single-sample turbulence spikes (e.g., `[21.0, 41.5, 22.0]`) are filtered out automatically; sustained gusts (`[44.0, 46.5, 45.2]`) trigger a hard abort.
* **Fix:** Wait for gusts to drop below `35.0 km/h` or inspect dock anemometer placement. **Never bypass hard wind limits.**

## 2. `ABORTED_PREFLIGHT` — `LOW_BATTERY_BLOCK`
* **Symptom:** Drone stays inside `DOCK_X2_PERNIS_01`.
* **Root Cause:** `battery_pct < 25.0%` (insufficient Reserve-To-Home margin).
* **Fix:** Inspect dock charging pads and wait until battery reaches `>= 25%`.

## 3. `ABORTED_PREFLIGHT` — `NO_FLY_ZONE_BLOCK` or `OUTSIDE_SITE_PERIMETER`
* **Symptom:** Inbound Flink alarm rejected at geofence check.
* **Root Cause:** Target `(lat, lon)` falls inside `FLARE_STACK_NFZ` (`51.8834..51.8842, 4.3552..4.3562`) or outside the Pernis site perimeter.
* **Fix:** Verify the customer's SCADA/VMS coordinate mapping sends decimal WGS84 `(lat, lon)` and has not swapped lat/lon.

## 4. `PERCEPTION_HOLD` — Tank-Roof Glare or High Altitude
* **Symptom:** Drone reached target, but ended in `PERCEPTION_HOLD` instead of `ALL_CLEAR`.
* **Root Cause:** `altitude_m > 60.0m`, `glare_ratio > 0.28`, or `visibility_score < 0.45`.
* **Fix:** Re-task at `30–40m`, adjust gimbal away from solar reflection off tank roofs, or switch payload to thermal EO/IR.

## 5. `HTTP 422 Unprocessable Entity` on `POST /api/v1/flinks/alarm`
* **Symptom:** SCADA/VMS webhook caller receives `422`.
* **Root Cause:** Missing required fields (`zone_id`, `lat`, `lon`, `rule`) or out-of-range numeric values.
* **Quick Test:**
  ```bash
  curl -X POST http://127.0.0.1:8080/api/v1/flinks/alarm \
    -H "Content-Type: application/json" \
    -d '{"zone_id":"tank_farm_west","lat":51.8848,"lon":4.3568,"rule":"Check tank perimeter"}'
  ```

## 6. Outbound Flink Webhook Delivery Failure (`success: false`)
* **Symptom:** Mission completes locally, but `flink_delivery.success` is `false`.
* **Root Cause:** Customer VMS receiver (`FLINK_WEBHOOK_URL`) is blocked across the Purdue L3/L3.5 DMZ firewall, or secret mismatch.
* **Fix:** Confirm `FLINK_WEBHOOK_URL` (`local://mock-vms` for standalone validation) and verify `X-Flink-Signature: sha256=<hex>` against `FLINK_WEBHOOK_SECRET`.
