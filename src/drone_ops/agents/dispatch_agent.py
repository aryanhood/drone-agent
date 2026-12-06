"""Agent 1 — Deterministic Mission Dispatch, 3D NFZ A* Route Planning & Energy Gate."""

from __future__ import annotations

from typing import Any

from drone_ops.adapters.base import DroneAdapter
from drone_ops.agents.graph import MissionState
from drone_ops.flight.airspace import point_in_polygon
from drone_ops.flight.physics import compute_energy_budget
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.models import DispatchDecision, GeoPoint, utc_now_iso
from drone_ops.sites.presets import resolve_scenario_defaults


def build_dispatch_agent(adapter_provider: Any):
    """Create Agent 1 node bound to the active DroneAdapter."""

    def run_dispatch_agent(state: MissionState) -> MissionState:
        alarm = state.alarm
        site = state.site
        safety = site.safety
        rec = state.recorder
        adapter: DroneAdapter = adapter_provider()

        with rec.span("dispatch_agent", "fetch_dock_telemetry", {"site_id": site.site_id, "zone_id": alarm.zone_id}) as span:
            defaults = resolve_scenario_defaults(site, alarm)
            preflight = adapter.read_preflight_telemetry(site, alarm)
            state.preflight = preflight
            span["outputs"] = {
                "adapter": adapter.name,
                "dock_id": preflight.dock_id,
                "dock_online": preflight.dock_online,
                "battery_pct": preflight.battery_pct,
                "raw_wind_samples_kmh": defaults.get("wind_samples_kmh", [preflight.wind_kmh]),
                "wind_filter_applied": defaults.get("wind_filter_applied", False),
                "sustained_wind_kmh": preflight.wind_kmh,
                "wind_gust_spread_kmh": preflight.wind_gust_spread_kmh,
                "gps_sats": preflight.gps_sats,
                "hdop": preflight.hdop,
                "link_quality_pct": preflight.link_quality_pct,
            }

        target_alt = float(defaults.get("altitude_m", 34.0))
        with rec.span(
            "dispatch_agent",
            "plan_collision_free_route",
            {"lat": alarm.lat, "lon": alarm.lon, "alt_m": target_alt},
        ) as span:
            inside_site = point_in_polygon(alarm.lat, alarm.lon, site.perimeter)
            active_nfzs = [n for n in site.no_fly_zones if n.min_alt_m <= target_alt <= n.max_alt_m]
            hit_nfz = next(
                (n for n in active_nfzs if point_in_polygon(alarm.lat, alarm.lon, n.polygon)),
                None,
            )
            plan = plan_collision_free_route(
                origin=site.dock_home,
                target=GeoPoint(lat=alarm.lat, lon=alarm.lon),
                inspection_alt_m=target_alt,
                perimeter=site.perimeter,
                nfzs=site.no_fly_zones,
                cruise_speed_mps=site.airframe.cruise_speed_mps,
                max_overflight_alt_m=safety.max_inspection_alt_m,
            )
            state.flight_plan = plan
            span["outputs"] = {
                "inside_site": inside_site,
                "inside_nfz": hit_nfz is not None,
                "nfz_id": hit_nfz.nfz_id if hit_nfz else None,
                "route_valid": plan.valid,
                "detour_applied": plan.detour_applied,
                "avoided_nfz_ids": plan.avoided_nfz_ids,
                "direct_distance_m": plan.direct_distance_m,
                "routed_distance_m": plan.routed_distance_m,
                "min_nfz_clearance_m": plan.min_nfz_clearance_m,
            }
            if not inside_site or hit_nfz is not None or not plan.valid:
                span["status"] = "blocked"

        with rec.span("dispatch_agent", "compute_energy_budget") as span:
            energy = compute_energy_budget(
                flight_plan=plan,
                start_battery_pct=preflight.battery_pct,
                wind_kmh=preflight.wind_kmh,
                inspection_alt_m=target_alt,
                hover_seconds=25.0,
                airframe=site.airframe,
                reserve_required_pct=safety.reserve_landing_battery_pct,
                wind_dir_deg=defaults.get("wind_dir_deg"),
            )
            state.energy_budget = energy
            span["outputs"] = energy.model_dump()
            if not energy.safe:
                span["status"] = "blocked"

        with rec.span("dispatch_agent", "evaluate_bvlos_safety_rules") as span:
            estop_hit = state.estop_active or preflight.estop_active
            datum_ok = preflight.altitude_datum == "AGL_RELATIVE"
            gnss_fix_ok = preflight.gps_fix_type >= safety.min_gps_fix_type
            gnss_ok = (
                gnss_fix_ok
                and preflight.gps_sats >= safety.min_gps_sats
                and preflight.hdop <= safety.max_hdop
                and preflight.vdop <= safety.max_vdop
            )
            ekf_ok = (
                preflight.ekf_healthy
                and preflight.sensor_health_ok
                and preflight.ekf_pos_horiz_ratio <= safety.max_ekf_variance
                and preflight.ekf_mag_ratio <= safety.max_ekf_variance
            )
            vib_ok = (
                preflight.vibration_rms <= safety.max_vibration_rms
                and preflight.accel_clipping == 0
            )
            cell_v_ok = (
                preflight.min_cell_voltage_v is None
                or preflight.min_cell_voltage_v >= safety.min_cell_voltage_v
            )
            bat_temp_ok = (
                preflight.battery_temp_c is None
                or (safety.min_battery_temp_c <= preflight.battery_temp_c <= safety.max_battery_temp_c)
            )
            link_ok = preflight.link_quality_pct >= safety.min_link_quality_pct
            gust_ok = preflight.wind_gust_spread_kmh <= safety.max_gust_spread_kmh

            checks: list[dict[str, Any]] = [
                {"rule": "ESTOP_CLEAR", "passed": not estop_hit, "observed": not estop_hit, "limit": True},
                {"rule": "DOCK_ONLINE", "passed": preflight.dock_online, "observed": preflight.dock_online, "limit": True},
                {"rule": "ALTITUDE_DATUM_VALID", "passed": datum_ok, "observed": preflight.altitude_datum, "limit": "AGL_RELATIVE"},
                {"rule": "MIN_BATTERY_PCT", "passed": preflight.battery_pct >= safety.min_launch_battery_pct, "observed": preflight.battery_pct, "limit": f">= {safety.min_launch_battery_pct}%"},
                {
                    "rule": "BATTERY_CELL_HEALTHY",
                    "passed": cell_v_ok and bat_temp_ok,
                    "observed": (
                        f"{preflight.min_cell_voltage_v:.2f}V" if preflight.min_cell_voltage_v is not None else f"{preflight.voltage_v}V"
                    ) + (f" · {preflight.battery_temp_c:.1f}C" if preflight.battery_temp_c is not None else ""),
                    "limit": f">= {safety.min_cell_voltage_v}V/cell, {safety.min_battery_temp_c}..{safety.max_battery_temp_c}C",
                },
                {"rule": "MAX_WIND_KMH", "passed": preflight.wind_kmh <= safety.max_wind_kmh, "observed": preflight.wind_kmh, "limit": f"<= {safety.max_wind_kmh} km/h"},
                {"rule": "MAX_GUST_SPREAD", "passed": gust_ok, "observed": preflight.wind_gust_spread_kmh, "limit": f"<= {safety.max_gust_spread_kmh} km/h"},
                {"rule": "INSIDE_SITE_PERIMETER", "passed": inside_site, "observed": inside_site, "limit": True},
                {"rule": "OUTSIDE_NO_FLY_ZONE", "passed": hit_nfz is None, "observed": hit_nfz is None, "limit": "clear of NFZs"},
                {"rule": "CORRIDOR_ROUTE_VALID", "passed": plan.valid, "observed": plan.valid, "limit": True},
                {
                    "rule": "GNSS_FIX_VALID",
                    "passed": gnss_ok,
                    "observed": f"fix={preflight.gps_fix_type} · {preflight.gps_sats} sats · HDOP {preflight.hdop} · VDOP {preflight.vdop}",
                    "limit": f"fix>={safety.min_gps_fix_type}, >={safety.min_gps_sats} sats, HDOP<={safety.max_hdop}, VDOP<={safety.max_vdop}",
                },
                {
                    "rule": "INERTIAL_EKF_HEALTHY",
                    "passed": ekf_ok,
                    "observed": f"ekf={preflight.ekf_healthy} · sensors={preflight.sensor_health_ok} · mag={preflight.ekf_mag_ratio}",
                    "limit": f"healthy & ratios<={safety.max_ekf_variance}",
                },
                {
                    "rule": "VIBRATION_SAFE",
                    "passed": vib_ok,
                    "observed": f"{preflight.vibration_rms} m/s2 (clip={preflight.accel_clipping})",
                    "limit": f"<= {safety.max_vibration_rms} m/s2, clip=0",
                },
                {"rule": "C2_LINK_HEALTHY", "passed": link_ok, "observed": f"{preflight.link_quality_pct}%", "limit": f">= {safety.min_link_quality_pct}%"},
                {"rule": "ENERGY_RESERVE_SAFE", "passed": energy.safe, "observed": f"{energy.projected_landing_battery_pct}%", "limit": f">= {safety.reserve_landing_battery_pct}%"},
            ]

            if estop_hit:
                decision = DispatchDecision(
                    go=False,
                    reason_code="ESTOP_ACTIVE",
                    summary="Emergency Stop interlock is active; flight launch blocked.",
                    checks=checks,
                )
                state.final_verdict = "ESTOP_ABORTED"
            elif state.approval_status == "REJECTED":
                decision = DispatchDecision(
                    go=False,
                    reason_code="REJECTED_BY_OPERATOR",
                    summary="Mission launch rejected by remote operator.",
                    checks=checks,
                )
                state.final_verdict = "REJECTED_BY_OPERATOR"
            elif state.autonomy_mode == "MANUAL_STANDBY":
                decision = DispatchDecision(
                    go=False,
                    reason_code="MANUAL_STANDBY_MODE",
                    summary="System is in MANUAL_STANDBY mode; automated launch suppressed.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not preflight.dock_online:
                decision = DispatchDecision(
                    go=False,
                    reason_code="DOCK_OFFLINE",
                    summary=f"Preflight blocked: {preflight.dock_id} / {adapter.name} link is offline.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not datum_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="ALTITUDE_DATUM_MISMATCH",
                    summary=f"Preflight blocked: telemetry altitude datum is {preflight.altitude_datum}; AGL_RELATIVE required.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif preflight.battery_pct < safety.min_launch_battery_pct:
                decision = DispatchDecision(
                    go=False,
                    reason_code="LOW_BATTERY_BLOCK",
                    summary=f"Preflight blocked: battery {preflight.battery_pct:.1f}% is below {safety.min_launch_battery_pct:.0f}% RTH reserve.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not cell_v_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="BATTERY_CELL_UNDERVOLTAGE",
                    summary=f"Preflight blocked: lowest LiPo cell {preflight.min_cell_voltage_v:.3f}V is below {safety.min_cell_voltage_v:.2f}V.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not bat_temp_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="BATTERY_THERMAL_LIMIT",
                    summary=f"Preflight blocked: battery temp {preflight.battery_temp_c:.1f}C outside [{safety.min_battery_temp_c:.0f}, {safety.max_battery_temp_c:.0f}]C.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif preflight.wind_kmh > safety.max_wind_kmh:
                decision = DispatchDecision(
                    go=False,
                    reason_code="HIGH_WIND_ABORT",
                    summary=f"Preflight aborted: wind {preflight.wind_kmh:.1f} km/h exceeds {safety.max_wind_kmh:.0f} km/h BVLOS limit.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not gust_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="EXCESSIVE_GUST_SHEAR",
                    summary=f"Preflight aborted: gust spread {preflight.wind_gust_spread_kmh:.1f} km/h exceeds {safety.max_gust_spread_kmh:.0f} km/h shear cap.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif hit_nfz is not None:
                decision = DispatchDecision(
                    go=False,
                    reason_code="NO_FLY_ZONE_BLOCK",
                    summary=f"Preflight blocked: target ({alarm.lat:.4f}, {alarm.lon:.4f}) is inside {hit_nfz.name} ({hit_nfz.nfz_id}).",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not inside_site:
                decision = DispatchDecision(
                    go=False,
                    reason_code="OUTSIDE_SITE_PERIMETER",
                    summary=f"Preflight blocked: target ({alarm.lat:.4f}, {alarm.lon:.4f}) is outside approved site perimeter.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not plan.valid:
                decision = DispatchDecision(
                    go=False,
                    reason_code="NO_SAFE_CORRIDOR",
                    summary=f"Preflight blocked: {plan.reason}",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not gnss_fix_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="GNSS_NO_3D_FIX",
                    summary=f"Preflight blocked: GNSS fix_type={preflight.gps_fix_type} (< {safety.min_gps_fix_type} 3D/RTK required).",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not gnss_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="GNSS_DEGRADED",
                    summary=f"Preflight blocked: GNSS degraded ({preflight.gps_sats} sats, HDOP {preflight.hdop}, VDOP {preflight.vdop}).",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not ekf_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="EKF_INERTIAL_UNHEALTHY",
                    summary=(
                        f"Preflight blocked: EKF/IMU/compass unhealthy "
                        f"(ekf={preflight.ekf_healthy}, sensors={preflight.sensor_health_ok}, mag_ratio={preflight.ekf_mag_ratio})."
                    ),
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not vib_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="EXCESSIVE_VIBRATION",
                    summary=f"Preflight blocked: IMU vibration {preflight.vibration_rms:.1f} m/s2 or clipping ({preflight.accel_clipping}) unsafe.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not link_ok:
                decision = DispatchDecision(
                    go=False,
                    reason_code="C2_LINK_DEGRADED",
                    summary=f"Preflight blocked: C2 link quality {preflight.link_quality_pct:.0f}% below {safety.min_link_quality_pct:.0f}%.",
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not energy.wind_triangle_feasible:
                decision = DispatchDecision(
                    go=False,
                    reason_code="WIND_TRIANGLE_INFEASIBLE",
                    summary=(
                        f"Preflight blocked: crosswind/headwind at {preflight.wind_kmh:.1f} km/h exceeds "
                        f"airframe max airspeed ({site.airframe.max_airspeed_mps:.1f} m/s)."
                    ),
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif not energy.safe:
                decision = DispatchDecision(
                    go=False,
                    reason_code="INSUFFICIENT_ENERGY_RESERVE",
                    summary=(
                        f"Preflight blocked: projected landing battery {energy.projected_landing_battery_pct:.1f}% "
                        f"is below {safety.reserve_landing_battery_pct:.0f}% mandatory reserve."
                    ),
                    checks=checks,
                )
                state.final_verdict = "ABORTED_PREFLIGHT"
            elif state.autonomy_mode == "SUPERVISED" and state.approval_status == "PENDING":
                decision = DispatchDecision(
                    go=True,
                    reason_code="AWAITING_OPERATOR_APPROVAL",
                    summary=(
                        f"Safety & route checks passed ({plan.routed_distance_m:.0f}m, landing reserve "
                        f"{energy.projected_landing_battery_pct:.1f}%). Awaiting human operator launch approval."
                    ),
                    checks=checks,
                )
                state.final_verdict = "AWAITING_APPROVAL"
            else:
                decision = DispatchDecision(
                    go=True,
                    reason_code="APPROVED",
                    summary=(
                        f"Preflight approved ({preflight.dock_id}): wind {preflight.wind_kmh:.1f} km/h, "
                        f"battery {preflight.battery_pct:.1f}%, {plan.reason}"
                    ),
                    checks=checks,
                )

            state.dispatch = decision
            if not decision.go:
                aborted = preflight.model_copy(
                    update={
                        "state": "ESTOP_HOLD" if estop_hit else "ABORTED",
                        "altitude_m": 0.0,
                        "timestamp": utc_now_iso(),
                    }
                )
                state.telemetry = aborted
                state.telemetry_history = [preflight, aborted]
                state.summary = decision.summary
                span["status"] = "blocked"
            elif state.final_verdict == "AWAITING_APPROVAL":
                waiting = preflight.model_copy(
                    update={"state": "AWAITING_APPROVAL", "timestamp": utc_now_iso()}
                )
                state.telemetry = waiting
                state.telemetry_history = [preflight, waiting]
                state.summary = decision.summary
                span["status"] = "pending"
            else:
                state.telemetry = preflight
                state.telemetry_history = [preflight]

            span["outputs"] = {
                "go": decision.go,
                "reason_code": decision.reason_code,
                "final_state": state.telemetry.state if state.telemetry else "PREFLIGHT",
            }

        return state

    return run_dispatch_agent
