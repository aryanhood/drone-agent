"""First-principles physics models: wind median/gust filtering, energy endurance, and optical GSD."""

from __future__ import annotations

import math
import statistics

from drone_ops.flight.airspace import bearing_deg, haversine_m
from drone_ops.models import AirframeProfile, EnergyBudget, FlightPlan

_LIPO_OCV_CURVE: tuple[tuple[float, float], ...] = (
    (0.0, 3.30),
    (5.0, 3.45),
    (10.0, 3.58),
    (20.0, 3.69),
    (35.0, 3.76),
    (50.0, 3.82),
    (70.0, 3.92),
    (85.0, 4.04),
    (100.0, 4.20),
)


def estimate_lipo_pack_voltage(
    soc_pct: float,
    current_a: float = 0.0,
    cells: int = 6,
    base_cell_r_ohm: float = 0.012,
    temp_c: float = 20.0,
) -> tuple[float, float]:
    """Return (pack_voltage_v, loaded_cell_voltage_v) via piecewise OCV + I*R_int sag."""
    soc = max(0.0, min(100.0, float(soc_pct)))
    ocv_cell = _LIPO_OCV_CURVE[-1][1]
    for i in range(len(_LIPO_OCV_CURVE) - 1):
        s0, v0 = _LIPO_OCV_CURVE[i]
        s1, v1 = _LIPO_OCV_CURVE[i + 1]
        if s0 <= soc <= s1:
            t = (soc - s0) / max(1e-6, s1 - s0)
            ocv_cell = v0 + t * (v1 - v0)
            break

    r_factor = 1.0 + 0.035 * (20.0 - temp_c) if temp_c < 20.0 else 1.0
    cell_v = max(2.8, ocv_cell - max(0.0, float(current_a)) * base_cell_r_ohm * r_factor)
    pack_v = round(cell_v * cells, 2)
    return pack_v, round(cell_v, 3)


def filter_wind_samples(samples: list[float]) -> tuple[float, float, bool]:
    """Return (sustained_median_kmh, gust_spread_kmh, median_filter_applied)."""
    clean = [float(x) for x in samples]
    if not clean:
        return 0.0, 0.0, False
    median_kmh = round(float(statistics.median(clean)), 2)
    spread_kmh = round(max(clean) - min(clean), 2)
    return median_kmh, spread_kmh, len(clean) >= 3


def compute_gsd_cm_px(altitude_m: float, airframe: AirframeProfile) -> float:
    """Compute Ground Sample Distance in cm/pixel from camera sensor optics and AGL altitude."""
    gsd_m_px = (altitude_m * airframe.sensor_width_mm) / (
        airframe.focal_length_mm * airframe.image_width_px
    )
    return round(gsd_m_px * 100.0, 2)


def optimal_altitude_for_gsd(
    max_gsd_cm_px: float,
    airframe: AirframeProfile,
    min_alt_m: float = 15.0,
    max_alt_m: float = 55.0,
) -> float:
    """Compute highest safe inspection altitude that satisfies target GSD (<= max_gsd_cm_px)."""
    alt_m = (max_gsd_cm_px / 100.0) * airframe.focal_length_mm * airframe.image_width_px / airframe.sensor_width_mm
    # Pick 85% of max optical altitude for margin, clamped inside safe limits
    safe_alt = max(min_alt_m, min(max_alt_m, alt_m * 0.85))
    return round(safe_alt, 1)


def _leg_energy_and_time(
    lat1: float,
    lon1: float,
    lat2: float,
    lon2: float,
    wind_mps: float,
    wind_dir_deg: float | None,
    airframe: AirframeProfile,
) -> tuple[float, float, float, float, bool]:
    """Compute leg (time_s, drain_pct, groundspeed_mps, crab_angle_deg, feasible) via 2D wind triangle."""
    dist_m = haversine_m(lat1, lon1, lat2, lon2)
    if dist_m <= 0.1:
        return 0.0, 0.0, airframe.cruise_speed_mps, 0.0, True

    if wind_dir_deg is not None:
        course = bearing_deg(lat1, lon1, lat2, lon2)
        # Meteorological wind_dir_deg is where wind blows FROM; headwind opposes course
        rel_rad = math.radians(wind_dir_deg - course)
        v_head = wind_mps * math.cos(rel_rad)
        v_cross = wind_mps * math.sin(rel_rad)
    else:
        # Conservative unknown-direction worst-case component split
        v_head = 0.65 * wind_mps
        v_cross = 0.35 * wind_mps

    abs_cross = abs(v_cross)
    if abs_cross >= airframe.max_airspeed_mps - 0.5:
        return 0.0, 100.0, 0.0, 90.0, False

    airspeed = max(airframe.cruise_speed_mps, abs_cross + 1.0)
    airspeed = min(airspeed, airframe.max_airspeed_mps)
    along_air = math.sqrt(max(0.0, airspeed * airspeed - abs_cross * abs_cross))
    groundspeed_mps = along_air - v_head

    # Boost throttle up to max_airspeed_mps if headwind stalls nominal cruise speed
    if groundspeed_mps <= 1.0 and airspeed < airframe.max_airspeed_mps:
        airspeed = airframe.max_airspeed_mps
        along_air = math.sqrt(max(0.0, airspeed * airspeed - abs_cross * abs_cross))
        groundspeed_mps = along_air - v_head

    if groundspeed_mps <= 0.5:
        return 0.0, 100.0, max(0.0, round(groundspeed_mps, 2)), 90.0, False

    crab_deg = round(math.degrees(math.asin(min(1.0, abs_cross / airspeed))), 1)
    time_s = dist_m / groundspeed_mps
    # Aerodynamic drag power scales quadratically with commanded airspeed + turbulence margin
    airspeed_ratio = max(1.0, airspeed / max(1.0, airframe.cruise_speed_mps))
    wind_power_factor = (airspeed_ratio ** 2) * (1.0 + 0.015 * (wind_mps ** 1.3))
    drain_pct = (time_s / 60.0) * airframe.cruise_drain_pct_per_min * wind_power_factor
    return time_s, drain_pct, round(groundspeed_mps, 2), crab_deg, True


def compute_energy_budget(
    flight_plan: FlightPlan,
    start_battery_pct: float,
    wind_kmh: float,
    inspection_alt_m: float,
    hover_seconds: float,
    airframe: AirframeProfile,
    reserve_required_pct: float,
    wind_dir_deg: float | None = None,
) -> EnergyBudget:
    """Compute leg-by-leg outbound + hover + RTH battery consumption using 2D wind triangle."""
    wind_mps = max(0.0, wind_kmh / 3.6)

    outbound_time = 0.0
    outbound_drain = (inspection_alt_m / 10.0) * airframe.climb_drain_pct_per_10m
    min_gs = float("inf")
    max_crab = 0.0
    feasible = True

    pts = flight_plan.waypoints
    for i in range(len(pts) - 1):
        dt, dp, gs, crab, ok = _leg_energy_and_time(
            pts[i].lat,
            pts[i].lon,
            pts[i + 1].lat,
            pts[i + 1].lon,
            wind_mps,
            wind_dir_deg,
            airframe,
        )
        outbound_time += dt
        outbound_drain += dp
        if dt > 0.0 or not ok:
            min_gs = min(min_gs, gs)
        max_crab = max(max_crab, crab)
        feasible = feasible and ok

    wind_hover_factor = 1.0 + 0.018 * (wind_mps ** 1.25)
    hover_drain = (hover_seconds / 60.0) * airframe.hover_drain_pct_per_min * wind_hover_factor

    rth_time = 0.0
    rth_drain = (inspection_alt_m / 10.0) * (airframe.climb_drain_pct_per_10m * 0.35)
    if flight_plan.rth_waypoints and pts:
        prev = pts[-1]
        for wp in flight_plan.rth_waypoints:
            dt, dp, gs, crab, ok = _leg_energy_and_time(
                prev.lat,
                prev.lon,
                wp.lat,
                wp.lon,
                wind_mps,
                wind_dir_deg,
                airframe,
            )
            rth_time += dt
            rth_drain += dp
            if dt > 0.0 or not ok:
                min_gs = min(min_gs, gs)
            max_crab = max(max_crab, crab)
            feasible = feasible and ok
            prev = wp

    if min_gs == float("inf"):
        min_gs = airframe.cruise_speed_mps

    total_time = round(outbound_time + hover_seconds + rth_time, 1)
    total_drain = round(min(100.0, outbound_drain + hover_drain + rth_drain), 2)
    landing_pct = round(max(0.0, start_battery_pct - total_drain), 2)

    return EnergyBudget(
        estimated_flight_time_s=total_time,
        outbound_drain_pct=round(outbound_drain, 2),
        hover_drain_pct=round(hover_drain, 2),
        rth_drain_pct=round(rth_drain, 2),
        total_drain_pct=total_drain,
        start_battery_pct=round(start_battery_pct, 2),
        projected_landing_battery_pct=landing_pct,
        reserve_required_pct=round(reserve_required_pct, 2),
        safe=feasible and (landing_pct >= reserve_required_pct),
        wind_triangle_feasible=feasible,
        min_groundspeed_mps=round(min_gs, 2),
        max_crab_angle_deg=round(max_crab, 1),
    )
