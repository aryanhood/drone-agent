# DroneOps X2 — Field & Solutions Engineering Runbook

Diagnostic guide for autonomous mission safety gates, A* corridor planning, closed-loop perception recovery, MAVLink v2 links, and cryptographic audit verification.

---

## 1. `ABORTED_PREFLIGHT` — `HIGH_WIND_ABORT` vs. `EXCESSIVE_GUST_SHEAR`
* **Symptom:** Mission skips flight (`telemetry.state == "ABORTED"`), `vision` is `null`.
* **Root Cause:**
  - `HIGH_WIND_ABORT`: 3-sample median wind speed exceeded site `max_wind_kmh` (default `35.0 km/h`). Single-sample sensor spikes (e.g., `[21.0, 41.5, 22.0]`) are filtered out automatically (`22.0 km/h`).
  - `EXCESSIVE_GUST_SHEAR`: `max(samples) - min(samples)` exceeded `max_gust_spread_kmh` (`22.0 km/h`), indicating dangerous crosswind shear.
* **Verify:** Inspect `dispatch_agent.fetch_dock_telemetry` in `/api/v1/missions/<MISSION_ID>/trace`.

## 2. `ABORTED_PREFLIGHT` — `INSUFFICIENT_ENERGY_RESERVE` or `LOW_BATTERY_BLOCK`
* **Symptom:** Battery passes `25%` launch floor, or is below `25%`, yet mission blocks.
* **Root Cause:** `compute_energy_budget()` models outbound + hover + RTH legs against headwind drag (`wind_kmh`) and enforces `projected_landing_battery_pct >= reserve_landing_battery_pct` (`20.0%`).
* **Fix:** Wait for dock charging cycle or reduce hover/route distance.

## 3. `ABORTED_PREFLIGHT` — `NO_FLY_ZONE_BLOCK`, `OUTSIDE_SITE_PERIMETER`, or `NO_SAFE_CORRIDOR`
* **Root Cause:** Target `(lat, lon)` lies inside a restricted No-Fly Zone, outside site perimeter, or NFZ safety buffers completely pinch off every visibility-graph corridor.
* **Fix:** Verify WGS84 `(lat, lon)` ordering and inspect NFZ buffers in **Sites & Geofences**.

## 4. `ABORTED_PREFLIGHT` — `GNSS_DEGRADED` or `C2_LINK_DEGRADED`
* **Root Cause:** Satellite count `< 8`, `HDOP > 2.2`, or telemetry link `< 40%`.
* **Fix:** Wait for GNSS constellation lock or inspect dock/relay antenna link.

## 5. `PERCEPTION_HOLD` vs. Closed-Loop Autonomous Recovery
* **Symptom:** Initial high-altitude EO frame (`> 60m` or `GSD > 3.5 cm/px` or `glare_ratio > 0.28`) triggers perception hold.
* **Behavior:** When `allow_auto_recovery=True` and battery reserve permits, `perception_agent` automatically executes `autonomous_reposition_recovery` (descend to optimal GSD altitude `<= 35m`, pitch gimbal `-70deg`, switch to Thermal IR). If recovery is disabled (`allow_auto_recovery=False`), has no thermal payload, or battery is tight, it safely returns `PERCEPTION_HOLD` without guessing `"ALL_CLEAR"`.

## 6. `AWAITING_APPROVAL` (Supervised HITL Mode) & `ESTOP_ABORTED`
* **Symptom:** Mission pauses before takeoff (`AWAITING_APPROVAL`) or blocks with `ESTOP_ACTIVE`.
* **Fix:** In Supervised mode, click **Approve & Launch** (`POST /api/v1/missions/{id}/approve`) or **Reject**. When E-STOP is active, verify physical airspace is clear and call `POST /api/v1/fleet/estop/clear`.

## 7. `DOCK_OFFLINE` on `mavlink` or `http_companion` Adapter
* **Root Cause:** Switching `drone_adapter` to `mavlink` requires a live PX4/ArduPilot/SITL UDP `HEARTBEAT` within the last `5.0s` on `MAVLINK_URI` (default `udp:0.0.0.0:14540`).
* **Verify:** Check `/api/v1/fleet/status` -> `adapter_status.connected` and `heartbeat_age_s`.

## 8. Cryptographic Audit Hash-Chain Break (`GET /api/v1/audit/verify`)
* **Symptom:** `valid: false` with `broken_at_mission_id`.
* **Root Cause:** A mission record in `ops.db` was altered out-of-band after its `prev_audit_sha256 -> audit_sha256` link was sealed.
* **Verify:** Run `drone-ops verify-audit` or open **Audit & Reports** in the console.
