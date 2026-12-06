# DroneOps X2 — Field & Solutions Engineering Runbook

Diagnostic guide for autonomous mission safety gates, 2D wind-triangle aerodynamics, 3D A* corridor planning, closed-loop perception recovery, MAVLink v2 & ROS 2 links, RBAC, and cryptographic ledger verification.

---

## 1. `ABORTED_PREFLIGHT` — `HIGH_WIND_ABORT`, `EXCESSIVE_GUST_SHEAR`, or `WIND_TRIANGLE_INFEASIBLE`
* **Symptom:** Mission skips flight (`telemetry.state == "ABORTED"`), `vision` is `null`.
* **Root Cause:**
  - `HIGH_WIND_ABORT`: 3-sample median wind speed exceeded site `max_wind_kmh` (default `35.0 km/h`). Single-sample sensor spikes (e.g., `[21.0, 41.5, 22.0]`) are filtered out automatically (`22.0 km/h`).
  - `EXCESSIVE_GUST_SHEAR`: `max(samples) - min(samples)` exceeded `max_gust_spread_kmh` (`22.0 km/h`), indicating dangerous crosswind shear.
  - `WIND_TRIANGLE_INFEASIBLE`: Crosswind or headwind component exceeds the airframe's `max_airspeed_mps` envelope ($\vec{v}_g = \vec{v}_a + \vec{v}_w$ has no positive forward groundspeed solution).
* **Verify:** Inspect `dispatch_agent.fetch_dock_telemetry` and `compute_energy_budget` in `/api/v1/missions/<MISSION_ID>/trace`.

## 2. `ABORTED_PREFLIGHT` — `INSUFFICIENT_ENERGY_RESERVE` or `LOW_BATTERY_BLOCK`
* **Symptom:** Battery passes `25%` launch floor, or is below `25%`, yet mission blocks.
* **Root Cause:** `compute_energy_budget()` solves leg-by-leg 2D wind-triangle groundspeed, crab-angle aerodynamic drag power scaling, climb/descent margin, and hover endurance, enforcing `projected_landing_battery_pct >= reserve_landing_battery_pct` (`20.0%`).
* **Fix:** Wait for dock charging cycle or reduce hover/route distance.

## 3. `ABORTED_PREFLIGHT` — `NO_FLY_ZONE_BLOCK`, `OUTSIDE_SITE_PERIMETER`, or `NO_SAFE_CORRIDOR`
* **Root Cause:** Target `(lat, lon)` lies inside a restricted No-Fly Zone, outside the site perimeter (including concave reflex-vertex chords), or NFZ safety buffers block all 2D corridors and ceilings exceed `max_inspection_alt_m` (`60m`) for 3D overflight.
* **Fix:** Verify WGS84 `(lat, lon)` ordering and inspect NFZ buffers/ceilings in **Sites**.

## 4. `ABORTED_PREFLIGHT` — `GNSS_DEGRADED` or `C2_LINK_DEGRADED`
* **Root Cause:** Satellite count `< 8`, `HDOP > 2.2`, or telemetry link `< 40%`.
* **Fix:** Wait for GNSS constellation lock or inspect dock/relay antenna link.

## 5. `PERCEPTION_HOLD` vs. Closed-Loop Autonomous Recovery
* **Symptom:** Initial high-altitude EO frame (`> 60m` or `GSD > 3.5 cm/px` or `glare_ratio > 0.28`) triggers perception hold.
* **Behavior:** When `allow_auto_recovery=True` and battery reserve permits, `perception_agent` automatically executes `autonomous_reposition_recovery` (descend to optimal GSD altitude `<= 35m`, pitch gimbal `-70deg`, switch to Thermal IR; sending `MAV_CMD_DO_REPOSITION` + `MAV_CMD_DO_MOUNT_CONTROL` on MAVLink or `/drone_ops/reposition_cmd` on ROS 2). If recovery is disabled or battery is tight, it returns `PERCEPTION_HOLD` without guessing `"ALL_CLEAR"`.

## 6. `AWAITING_APPROVAL` (Supervised HITL Mode) & `ESTOP_ABORTED`
* **Symptom:** Mission pauses before takeoff (`AWAITING_APPROVAL`) or blocks with `ESTOP_ACTIVE`.
* **Fix:** In Supervised mode, click **Approve & Launch** (`POST /api/v1/missions/{id}/approve`) or **Cancel**. When E-STOP is active, verify physical airspace is clear and call `POST /api/v1/fleet/estop/clear` (note `AircraftFSM` blocks any launch transition until `clear_estop()` is executed).

## 7. `DOCK_OFFLINE` on `mavlink`, `ros2_bridge`, or `http_companion` Adapter
* **MAVLink v2:** Requires a live PX4/ArduPilot/SITL UDP `HEARTBEAT` within the last `5.0s` on `MAVLINK_URI` (default `udp:0.0.0.0:14540`). Check `adapter_status.handshake_mode` and `heartbeat_age_s` at `/api/v1/fleet/status`.
* **ROS 2 Bridge:** Requires a running `rosbridge_suite` WebSocket server at `ROS2_BRIDGE_URL` (default `ws://127.0.0.1:9090`) publishing `/mavros/state`, `/mavros/global_position/global`, `/mavros/battery`, and `/mavros/local_position/velocity_local`.
* **HTTP Companion:** Requires `COMPANION_URL` configured; outbound commands are signed with byte-exact HMAC-SHA256 (`X-DroneOps-Signature`).

## 8. Cryptographic Audit Hash-Chain Break (`GET /api/v1/audit/verify`)
* **Symptom:** `valid: false` with `broken_at_mission_id` or ledger block mismatch.
* **Root Cause:** Either a mission record in `missions` or an immutable block in `audit_ledger` inside `ops.db` was altered out-of-band after sealing.
* **Verify:** Run `drone-ops verify-audit` or open **Audit** in the console.

## 9. HTTP `401 Unauthorized` or `403 Forbidden`
* **Root Cause:** `AUTH_ENABLED=true` is active in `.env`. Supply `Authorization: Bearer <token>` or `X-API-Key: <token>` matching a role in `API_TOKENS` (`viewer`, `operator`, or `admin`).
