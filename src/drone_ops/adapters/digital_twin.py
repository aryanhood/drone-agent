"""Physics-driven Digital Twin DroneAdapter flying waypoint-by-waypoint with E-STOP support."""

from __future__ import annotations

import math
import threading
import time
from typing import Any, Literal

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.flight.airspace import bearing_deg, enu_to_latlon, haversine_m
from drone_ops.flight.dynamic_envelope import evaluate_dynamic_envelope
from drone_ops.flight.physics import estimate_lipo_pack_voltage
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    DynamicObstacleTrack,
    FlightPlan,
    PerceptionEnvelope,
    SiteProfile,
    TelemetrySnapshot,
    utc_now_iso,
)
from drone_ops.sites.presets import resolve_scenario_defaults


def _advance_obstacles(
    base_obstacles: list[DynamicObstacleTrack], elapsed_s: float
) -> list[DynamicObstacleTrack]:
    """Propagate dynamic obstacle tracks linearly by elapsed mission seconds."""
    if not base_obstacles or elapsed_s <= 0.0:
        return list(base_obstacles)
    propagated: list[DynamicObstacleTrack] = []
    for obs in base_obstacles:
        n_lat, n_lon = enu_to_latlon(
            obs.vx_mps * elapsed_s, obs.vy_mps * elapsed_s, obs.lat, obs.lon
        )
        n_alt = round(max(1.0, obs.alt_m + obs.vz_mps * elapsed_s), 2)
        propagated.append(obs.model_copy(update={"lat": n_lat, "lon": n_lon, "alt_m": n_alt}))
    return propagated


def _heading_speed_to_vx_vy(heading_deg: float, speed_mps: float) -> tuple[float, float]:
    rad = math.radians(heading_deg)
    return round(speed_mps * math.sin(rad), 3), round(speed_mps * math.cos(rad), 3)


class DigitalTwinAdapter(DroneAdapter):
    """High-fidelity physics simulator for air-gapped testing, demos, and pre-deployment validation."""

    name = "digital_twin"
    is_live_hardware = False

    def __init__(self, playback_tick_ms: int = 0) -> None:
        self.playback_tick_ms = max(0, playback_tick_ms)
        self._lock = threading.Lock()
        self._estop_active = False
        self._latest_telemetry: TelemetrySnapshot | None = None

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            return {
                "adapter": self.name,
                "live_hardware": False,
                "connected": True,
                "estop_active": self._estop_active,
                "playback_tick_ms": self.playback_tick_ms,
                "latest_telemetry": (
                    self._latest_telemetry.model_dump() if self._latest_telemetry else None
                ),
            }

    def emergency_stop(self) -> dict[str, Any]:
        with self._lock:
            self._estop_active = True
            if self._latest_telemetry:
                self._latest_telemetry = self._latest_telemetry.model_copy(
                    update={"state": "ESTOP_HOLD", "estop_active": True, "groundspeed_mps": 0.0}
                )
        return {"adapter": self.name, "estop_active": True, "action": "RTL_HOLD_ENGAGED"}

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._estop_active = False

    def _emit(self, snap: TelemetrySnapshot, on_tick: TickCallback | None) -> None:
        with self._lock:
            self._latest_telemetry = snap
        if on_tick is not None:
            on_tick(snap)
        if self.playback_tick_ms > 0:
            time.sleep(self.playback_tick_ms / 1000.0)

    def read_preflight_telemetry(self, site: SiteProfile, alarm: AlarmWebhook) -> TelemetrySnapshot:
        d = resolve_scenario_defaults(site, alarm)
        bat = float(d["battery_pct"])
        temp_c = float(d.get("battery_temp_c", 24.0))
        idle_current_a = 1.5
        voltage, min_cell_v = estimate_lipo_pack_voltage(bat, current_a=idle_current_a, temp_c=temp_c)
        if "min_cell_voltage_v" in d:
            min_cell_v = float(d["min_cell_voltage_v"])
            voltage = round(min_cell_v * 6.0, 2)
        with self._lock:
            estop = self._estop_active
        raw_obs = d.get("dynamic_obstacles", [])
        obstacles = [DynamicObstacleTrack.model_validate(o) for o in raw_obs]
        preflight_env = evaluate_dynamic_envelope(
            site=site,
            drone_lat=site.dock_home.lat,
            drone_lon=site.dock_home.lon,
            drone_alt_m=0.0,
            drone_heading_deg=float(d.get("heading_deg", 0.0)),
            battery_pct=bat,
            obstacles=obstacles,
        )
        snap = TelemetrySnapshot(
            dock_id=site.dock_id,
            drone_id=site.drone_id,
            state="ESTOP_HOLD" if estop else "PREFLIGHT",
            telemetry_source="SIMULATED",
            altitude_datum="AGL_RELATIVE",
            dock_online=bool(d["dock_online"]),
            battery_pct=bat,
            voltage_v=voltage,
            min_cell_voltage_v=min_cell_v,
            battery_current_a=idle_current_a,
            battery_temp_c=temp_c,
            wind_kmh=float(d["wind_kmh"]),
            wind_gust_spread_kmh=float(d.get("wind_gust_spread_kmh", 0.0)),
            altitude_m=0.0,
            groundspeed_mps=0.0,
            lat=site.dock_home.lat,
            lon=site.dock_home.lon,
            heading_deg=float(d.get("heading_deg", 0.0)),
            gps_sats=int(d.get("gps_sats", 16)),
            gps_fix_type=int(d.get("gps_fix_type", 3)),
            hdop=float(d.get("hdop", 0.9)),
            vdop=float(d.get("vdop", 1.2)),
            ekf_healthy=bool(d.get("ekf_healthy", True)),
            ekf_pos_horiz_ratio=0.14,
            ekf_mag_ratio=float(d.get("ekf_mag_ratio", 0.12)),
            vibration_rms=float(d.get("vibration_rms", 4.2)),
            accel_clipping=0,
            sensor_health_ok=True,
            link_quality_pct=float(d.get("link_quality_pct", 96.0)),
            gimbal_pitch_deg=-30.0,
            camera_mode=alarm.camera_mode,
            armed=False,
            estop_active=estop,
            landed_state="ON_GROUND",
            perception_envelope=preflight_env,
            timestamp=utc_now_iso(),
        )
        with self._lock:
            self._latest_telemetry = snap
        return snap

    def execute_flight(
        self,
        site: SiteProfile,
        alarm: AlarmWebhook,
        plan: FlightPlan,
        preflight: TelemetrySnapshot,
        on_tick: TickCallback | None = None,
    ) -> tuple[TelemetrySnapshot, list[TelemetrySnapshot]]:
        history: list[TelemetrySnapshot] = [preflight]
        bat = preflight.battery_pct
        wps = plan.waypoints
        if not wps:
            raise AdapterError("Flight plan has zero waypoints")

        # Launch climb
        defaults = resolve_scenario_defaults(site, alarm)
        base_obstacles = [
            DynamicObstacleTrack.model_validate(o) for o in defaults.get("dynamic_obstacles", [])
        ]
        elapsed_s = 2.0

        launch_alt = min(15.0, wps[0].alt_m)
        bat = round(max(1.0, bat - 0.8), 2)
        temp_c = preflight.battery_temp_c if preflight.battery_temp_c is not None else 24.0
        climb_a = 42.0
        climb_v, climb_cell_v = estimate_lipo_pack_voltage(bat, current_a=climb_a, temp_c=temp_c)
        launch_env = evaluate_dynamic_envelope(
            site=site,
            drone_lat=preflight.lat,
            drone_lon=preflight.lon,
            drone_alt_m=launch_alt,
            drone_heading_deg=wps[0].heading_deg,
            battery_pct=bat,
            obstacles=_advance_obstacles(base_obstacles, elapsed_s),
        )
        launching = preflight.model_copy(
            update={
                "state": "LAUNCHING",
                "armed": True,
                "landed_state": "TAKEOFF",
                "altitude_m": launch_alt,
                "battery_pct": bat,
                "voltage_v": climb_v,
                "min_cell_voltage_v": climb_cell_v,
                "battery_current_a": climb_a,
                "heading_deg": wps[0].heading_deg,
                "perception_envelope": launch_env,
                "timestamp": utc_now_iso(),
            }
        )
        history.append(launching)
        self._emit(launching, on_tick)

        prev_lat, prev_lon = preflight.lat, preflight.lon
        current = launching
        cruise_a = round(30.0 + 0.6 * preflight.wind_kmh, 1)
        hover_a = 22.0
        for idx, wp in enumerate(wps):
            with self._lock:
                if self._estop_active:
                    halted = current.model_copy(
                        update={"state": "ESTOP_HOLD", "estop_active": True, "groundspeed_mps": 0.0}
                    )
                    history.append(halted)
                    self._emit(halted, on_tick)
                    raise AdapterError("E-STOP triggered mid-flight")

            leg_m = haversine_m(prev_lat, prev_lon, wp.lat, wp.lon)
            leg_s = leg_m / max(2.0, wp.speed_mps or site.airframe.cruise_speed_mps)
            drain = (leg_s / 60.0) * site.airframe.cruise_drain_pct_per_min
            # Emit an intermediate transit point for smooth map animation on long legs
            if leg_m > 25.0:
                mid_elapsed = elapsed_s + leg_s * 0.5
                mid_lat = round((prev_lat + wp.lat) / 2.0, 6)
                mid_lon = round((prev_lon + wp.lon) / 2.0, 6)
                mid_hdg = bearing_deg(prev_lat, prev_lon, wp.lat, wp.lon)
                mid_spd = round(site.airframe.cruise_speed_mps, 1)
                mid_vx, mid_vy = _heading_speed_to_vx_vy(mid_hdg, mid_spd)
                bat_mid = round(max(1.0, bat - drain * 0.5), 2)
                mid_obs = _advance_obstacles(base_obstacles, mid_elapsed)
                mid_env: PerceptionEnvelope = evaluate_dynamic_envelope(
                    site=site,
                    drone_lat=mid_lat,
                    drone_lon=mid_lon,
                    drone_alt_m=wp.alt_m,
                    drone_heading_deg=mid_hdg,
                    drone_vx_mps=mid_vx,
                    drone_vy_mps=mid_vy,
                    battery_pct=bat_mid,
                    obstacles=mid_obs,
                )
                mid_alt = wp.alt_m
                if mid_env.avoidance.action != "NONE":
                    av = mid_env.avoidance
                    if av.offset_east_m != 0.0 or av.offset_north_m != 0.0:
                        mid_lat, mid_lon = enu_to_latlon(av.offset_east_m, av.offset_north_m, mid_lat, mid_lon)
                    mid_alt = round(mid_alt + av.offset_alt_m, 1)
                    bat_mid = round(max(1.0, bat_mid - av.extra_battery_pct), 2)
                    mid_env = evaluate_dynamic_envelope(
                        site=site,
                        drone_lat=mid_lat,
                        drone_lon=mid_lon,
                        drone_alt_m=mid_alt,
                        drone_heading_deg=mid_hdg,
                        drone_vx_mps=mid_vx,
                        drone_vy_mps=mid_vy,
                        battery_pct=bat_mid,
                        obstacles=mid_obs,
                    ).model_copy(update={"status": "AVOIDING", "avoidance": av})

                mid_v, mid_cell_v = estimate_lipo_pack_voltage(bat_mid, current_a=cruise_a, temp_c=temp_c)
                mid_snap = current.model_copy(
                    update={
                        "state": "TRANSIT",
                        "landed_state": "IN_AIR",
                        "lat": mid_lat,
                        "lon": mid_lon,
                        "altitude_m": mid_alt,
                        "groundspeed_mps": mid_spd,
                        "heading_deg": mid_hdg,
                        "battery_pct": bat_mid,
                        "voltage_v": mid_v,
                        "min_cell_voltage_v": mid_cell_v,
                        "battery_current_a": cruise_a,
                        "perception_envelope": mid_env,
                        "timestamp": utc_now_iso(),
                    }
                )
                history.append(mid_snap)
                self._emit(mid_snap, on_tick)

            elapsed_s += leg_s
            bat = round(max(1.0, bat - drain), 2)
            is_final = idx == len(wps) - 1
            step_spd = 0.0 if is_final else round(wp.speed_mps, 1)
            step_vx, step_vy = _heading_speed_to_vx_vy(wp.heading_deg, step_spd)
            step_obs = _advance_obstacles(base_obstacles, elapsed_s)
            step_env = evaluate_dynamic_envelope(
                site=site,
                drone_lat=wp.lat,
                drone_lon=wp.lon,
                drone_alt_m=wp.alt_m,
                drone_heading_deg=wp.heading_deg,
                drone_vx_mps=step_vx,
                drone_vy_mps=step_vy,
                battery_pct=bat,
                obstacles=step_obs,
            )
            step_lat, step_lon, step_alt = wp.lat, wp.lon, wp.alt_m
            if step_env.avoidance.action != "NONE" and not is_final:
                av = step_env.avoidance
                if av.offset_east_m != 0.0 or av.offset_north_m != 0.0:
                    step_lat, step_lon = enu_to_latlon(av.offset_east_m, av.offset_north_m, step_lat, step_lon)
                step_alt = round(step_alt + av.offset_alt_m, 1)
                bat = round(max(1.0, bat - av.extra_battery_pct), 2)
                step_env = evaluate_dynamic_envelope(
                    site=site,
                    drone_lat=step_lat,
                    drone_lon=step_lon,
                    drone_alt_m=step_alt,
                    drone_heading_deg=wp.heading_deg,
                    drone_vx_mps=step_vx,
                    drone_vy_mps=step_vy,
                    battery_pct=bat,
                    obstacles=step_obs,
                ).model_copy(update={"status": "AVOIDING", "avoidance": av})

            step_a = hover_a if is_final else cruise_a
            step_v, step_cell_v = estimate_lipo_pack_voltage(bat, current_a=step_a, temp_c=temp_c)
            current = current.model_copy(
                update={
                    "state": "INSPECTING" if is_final else "TRANSIT",
                    "landed_state": "IN_AIR",
                    "lat": step_lat,
                    "lon": step_lon,
                    "altitude_m": step_alt,
                    "groundspeed_mps": step_spd,
                    "heading_deg": wp.heading_deg,
                    "gimbal_pitch_deg": wp.gimbal_pitch_deg,
                    "battery_pct": bat,
                    "voltage_v": step_v,
                    "min_cell_voltage_v": step_cell_v,
                    "battery_current_a": step_a,
                    "perception_envelope": step_env,
                    "timestamp": utc_now_iso(),
                }
            )
            history.append(current)
            self._emit(current, on_tick)
            prev_lat, prev_lon = wp.lat, wp.lon

        return current, history

    def execute_reposition(
        self,
        current: TelemetrySnapshot,
        target_alt_m: float,
        target_gimbal_pitch_deg: float,
        target_camera_mode: Literal["eo", "thermal"],
        airframe: AirframeProfile,
        on_tick: TickCallback | None = None,
    ) -> TelemetrySnapshot:
        with self._lock:
            if self._estop_active:
                raise AdapterError("E-STOP active; reposition blocked")

        alt_delta = abs(current.altitude_m - target_alt_m)
        drain = max(0.6, (alt_delta / 10.0) * airframe.climb_drain_pct_per_10m + 0.5)
        new_bat = round(max(1.0, current.battery_pct - drain), 2)
        temp_c = current.battery_temp_c if current.battery_temp_c is not None else 24.0
        repo_a = 28.0
        repo_v, repo_cell_v = estimate_lipo_pack_voltage(new_bat, current_a=repo_a, temp_c=temp_c)
        repositioned = current.model_copy(
            update={
                "state": "REPOSITIONING",
                "landed_state": "IN_AIR",
                "altitude_m": round(target_alt_m, 1),
                "gimbal_pitch_deg": round(target_gimbal_pitch_deg, 1),
                "camera_mode": target_camera_mode,
                "battery_pct": new_bat,
                "voltage_v": repo_v,
                "min_cell_voltage_v": repo_cell_v,
                "battery_current_a": repo_a,
                "timestamp": utc_now_iso(),
            }
        )
        self._emit(repositioned, on_tick)
        hover_v, hover_cell_v = estimate_lipo_pack_voltage(new_bat, current_a=22.0, temp_c=temp_c)
        inspecting = repositioned.model_copy(
            update={
                "state": "INSPECTING",
                "voltage_v": hover_v,
                "min_cell_voltage_v": hover_cell_v,
                "battery_current_a": 22.0,
                "timestamp": utc_now_iso(),
            }
        )
        self._emit(inspecting, on_tick)
        return inspecting

    def return_to_home(
        self,
        current: TelemetrySnapshot,
        plan: FlightPlan,
        site: SiteProfile,
        on_tick: TickCallback | None = None,
    ) -> list[TelemetrySnapshot]:
        history: list[TelemetrySnapshot] = []
        bat = current.battery_pct
        temp_c = current.battery_temp_c if current.battery_temp_c is not None else 24.0
        prev_lat, prev_lon = current.lat, current.lon
        snap = current

        for wp in plan.rth_waypoints:
            leg_m = haversine_m(prev_lat, prev_lon, wp.lat, wp.lon)
            leg_s = leg_m / max(2.0, wp.speed_mps or site.airframe.cruise_speed_mps)
            drain = (leg_s / 60.0) * site.airframe.cruise_drain_pct_per_min
            bat = round(max(1.0, bat - drain - (0.3 if wp.action == "LAND" else 0.0)), 2)
            is_land = wp.action == "LAND"
            step_a = 1.5 if is_land else round(30.0 + 0.6 * current.wind_kmh, 1)
            step_v, step_cell_v = estimate_lipo_pack_voltage(bat, current_a=step_a, temp_c=temp_c)
            rth_env = evaluate_dynamic_envelope(
                site=site,
                drone_lat=wp.lat,
                drone_lon=wp.lon,
                drone_alt_m=wp.alt_m,
                drone_heading_deg=wp.heading_deg,
                battery_pct=bat,
                obstacles=(),
            )
            snap = snap.model_copy(
                update={
                    "state": "LANDED" if is_land else "RTH",
                    "landed_state": "ON_GROUND" if is_land else "IN_AIR",
                    "lat": wp.lat,
                    "lon": wp.lon,
                    "altitude_m": wp.alt_m,
                    "groundspeed_mps": 0.0 if is_land else round(wp.speed_mps, 1),
                    "heading_deg": wp.heading_deg,
                    "gimbal_pitch_deg": wp.gimbal_pitch_deg,
                    "battery_pct": bat,
                    "voltage_v": step_v,
                    "min_cell_voltage_v": step_cell_v,
                    "battery_current_a": step_a,
                    "armed": not is_land,
                    "perception_envelope": rth_env,
                    "timestamp": utc_now_iso(),
                }
            )
            history.append(snap)
            self._emit(snap, on_tick)
            prev_lat, prev_lon = wp.lat, wp.lon

        return history
