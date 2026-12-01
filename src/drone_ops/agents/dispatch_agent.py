"""Agent 1 — Deterministic Mission Dispatch & BVLOS/SORA Safety Gate."""

from __future__ import annotations

from typing import Any

from drone_ops.agents.graph import MissionState
from drone_ops.models import DispatchDecision
from drone_ops.simulator.dock_sim import (
    FLARE_STACK_NFZ,
    SITE_PERIMETER,
    build_preflight_telemetry,
    point_in_polygon,
    resolve_scenario_defaults,
    simulate_flight_history,
)


def run_dispatch_agent(state: MissionState) -> MissionState:
    """Validate dock health, weather, battery, and geofences before allowing launch."""
    alarm = state.alarm
    settings = state.settings
    rec = state.recorder

    with rec.span("dispatch_agent", "fetch_dock_telemetry", {"zone_id": alarm.zone_id}) as span:
        defaults = resolve_scenario_defaults(alarm)
        preflight = build_preflight_telemetry(alarm)
        state.preflight = preflight
        span["outputs"] = {
            "dock_id": preflight.dock_id,
            "dock_online": preflight.dock_online,
            "battery_pct": preflight.battery_pct,
            "raw_wind_samples_kmh": defaults.get("wind_samples_kmh", [preflight.wind_kmh]),
            "wind_filter_applied": defaults.get("wind_filter_applied", False),
            "sustained_wind_kmh": preflight.wind_kmh,
        }

    with rec.span(
        "dispatch_agent",
        "check_geofence_and_nfz",
        {"lat": alarm.lat, "lon": alarm.lon},
    ) as span:
        inside_site = point_in_polygon(alarm.lat, alarm.lon, SITE_PERIMETER)
        inside_nfz = point_in_polygon(alarm.lat, alarm.lon, FLARE_STACK_NFZ)
        span["outputs"] = {"inside_site": inside_site, "inside_nfz": inside_nfz}
        if not inside_site or inside_nfz:
            span["status"] = "blocked"

    with rec.span("dispatch_agent", "evaluate_bvlos_safety_rules") as span:
        checks: list[dict[str, Any]] = [
            {
                "rule": "DOCK_ONLINE",
                "passed": preflight.dock_online,
                "observed": preflight.dock_online,
                "limit": True,
            },
            {
                "rule": "MIN_BATTERY_PCT",
                "passed": preflight.battery_pct >= settings.min_battery_pct,
                "observed": preflight.battery_pct,
                "limit": f">= {settings.min_battery_pct}%",
            },
            {
                "rule": "MAX_WIND_KMH",
                "passed": preflight.wind_kmh <= settings.max_wind_kmh,
                "observed": preflight.wind_kmh,
                "limit": f"<= {settings.max_wind_kmh} km/h",
            },
            {
                "rule": "INSIDE_SITE_PERIMETER",
                "passed": inside_site,
                "observed": inside_site,
                "limit": True,
            },
            {
                "rule": "OUTSIDE_NO_FLY_ZONE",
                "passed": not inside_nfz,
                "observed": not inside_nfz,
                "limit": "clear of FLARE_STACK_NFZ",
            },
        ]

        if not preflight.dock_online:
            decision = DispatchDecision(
                go=False,
                reason_code="DOCK_OFFLINE",
                summary=f"Preflight blocked: {preflight.dock_id} is offline.",
                checks=checks,
            )
        elif preflight.battery_pct < settings.min_battery_pct:
            decision = DispatchDecision(
                go=False,
                reason_code="LOW_BATTERY_BLOCK",
                summary=(
                    f"Preflight blocked: battery {preflight.battery_pct:.1f}% is below "
                    f"{settings.min_battery_pct:.0f}% RTH reserve."
                ),
                checks=checks,
            )
        elif preflight.wind_kmh > settings.max_wind_kmh:
            decision = DispatchDecision(
                go=False,
                reason_code="HIGH_WIND_ABORT",
                summary=(
                    f"Preflight aborted: wind {preflight.wind_kmh:.1f} km/h exceeds "
                    f"{settings.max_wind_kmh:.0f} km/h BVLOS limit."
                ),
                checks=checks,
            )
        elif inside_nfz:
            decision = DispatchDecision(
                go=False,
                reason_code="NO_FLY_ZONE_BLOCK",
                summary=(
                    f"Preflight blocked: target ({alarm.lat:.4f}, {alarm.lon:.4f}) is inside "
                    "FLARE_STACK_NFZ restricted airspace."
                ),
                checks=checks,
            )
        elif not inside_site:
            decision = DispatchDecision(
                go=False,
                reason_code="OUTSIDE_SITE_PERIMETER",
                summary=(
                    f"Preflight blocked: target ({alarm.lat:.4f}, {alarm.lon:.4f}) is outside "
                    "approved site perimeter."
                ),
                checks=checks,
            )
        else:
            decision = DispatchDecision(
                go=True,
                reason_code="APPROVED",
                summary=(
                    f"Preflight approved ({preflight.dock_id}): wind {preflight.wind_kmh:.1f} km/h, "
                    f"battery {preflight.battery_pct:.1f}%, airspace clear."
                ),
                checks=checks,
            )

        state.dispatch = decision
        telemetry_final, history = simulate_flight_history(
            alarm=alarm,
            preflight=preflight,
            approved=decision.go,
            settings=settings,
        )
        state.telemetry = telemetry_final
        state.telemetry_history = history

        if not decision.go:
            state.final_verdict = "ABORTED_PREFLIGHT"
            state.summary = decision.summary
            span["status"] = "blocked"
        span["outputs"] = {
            "go": decision.go,
            "reason_code": decision.reason_code,
            "final_state": telemetry_final.state,
        }

    return state
