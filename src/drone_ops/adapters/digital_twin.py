"""Physics-driven Digital Twin DroneAdapter flying waypoint-by-waypoint with E-STOP support."""

from __future__ import annotations

import threading
import time
from typing import Any, Literal

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.flight.airspace import bearing_deg, haversine_m
from drone_ops.flight.physics import estimate_lipo_pack_voltage
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
    utc_now_iso,
)
from drone_ops.sites.presets import resolve_scenario_defaults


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
        launch_alt = min(15.0, wps[0].alt_m)
        bat = round(max(1.0, bat - 0.8), 2)
        temp_c = preflight.battery_temp_c if preflight.battery_temp_c is not None else 24.0
        climb_a = 42.0
        climb_v, climb_cell_v = estimate_lipo_pack_voltage(bat, current_a=climb_a, temp_c=temp_c)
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
                mid_lat = round((prev_lat + wp.lat) / 2.0, 6)
                mid_lon = round((prev_lon + wp.lon) / 2.0, 6)
                bat_mid = round(max(1.0, bat - drain * 0.5), 2)
                mid_v, mid_cell_v = estimate_lipo_pack_voltage(bat_mid, current_a=cruise_a, temp_c=temp_c)
                mid_snap = current.model_copy(
                    update={
                        "state": "TRANSIT",
                        "landed_state": "IN_AIR",
                        "lat": mid_lat,
                        "lon": mid_lon,
                        "altitude_m": wp.alt_m,
                        "groundspeed_mps": round(site.airframe.cruise_speed_mps, 1),
                        "heading_deg": bearing_deg(prev_lat, prev_lon, wp.lat, wp.lon),
                        "battery_pct": bat_mid,
                        "voltage_v": mid_v,
                        "min_cell_voltage_v": mid_cell_v,
                        "battery_current_a": cruise_a,
                        "timestamp": utc_now_iso(),
                    }
                )
                history.append(mid_snap)
                self._emit(mid_snap, on_tick)

            bat = round(max(1.0, bat - drain), 2)
            is_final = idx == len(wps) - 1
            step_a = hover_a if is_final else cruise_a
            step_v, step_cell_v = estimate_lipo_pack_voltage(bat, current_a=step_a, temp_c=temp_c)
            current = current.model_copy(
                update={
                    "state": "INSPECTING" if is_final else "TRANSIT",
                    "landed_state": "IN_AIR",
                    "lat": wp.lat,
                    "lon": wp.lon,
                    "altitude_m": wp.alt_m,
                    "groundspeed_mps": 0.0 if is_final else round(wp.speed_mps, 1),
                    "heading_deg": wp.heading_deg,
                    "gimbal_pitch_deg": wp.gimbal_pitch_deg,
                    "battery_pct": bat,
                    "voltage_v": step_v,
                    "min_cell_voltage_v": step_cell_v,
                    "battery_current_a": step_a,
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
                    "timestamp": utc_now_iso(),
                }
            )
            history.append(snap)
            self._emit(snap, on_tick)
            prev_lat, prev_lon = wp.lat, wp.lon

        return history
