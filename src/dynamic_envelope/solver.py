"""4D Closest Point of Approach (CPA/TTC) and geofence/battery-constrained avoidance solver."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Literal

from dynamic_envelope.geometry import (
    build_envelope_corners,
    enu_to_latlon,
    haversine_m,
    inflate_polygon_enu,
    latlon_to_enu,
    point_in_polygon_2d,
    polygon_to_enu,
    segment_intersects_polygon_2d,
    segment_within_polygon_2d,
)
from dynamic_envelope.models import (
    AirspaceConfig,
    AvoidanceDecision,
    DiversionPlan,
    DronePose,
    EnvelopeState,
    FleetConflict,
    FleetDeconflictionResult,
    FleetDroneTrack,
    GeoPoint,
    LandingPad,
    ObstacleTrack,
)

_STRATEGIC_MANNED_CATEGORIES = frozenset({"manned_aircraft", "helicopter", "adsb_aircraft"})
_STATIC_STRUCTURE_CATEGORIES = frozenset({"crane", "tower", "structure"})
_STRATEGIC_MIN_HORIZONTAL_CLEARANCE_M = 120.0
_STRATEGIC_MAX_HORIZONTAL_CLEARANCE_M = 500.0
_STRATEGIC_VERTICAL_CLEARANCE_M = 30.0
_STRATEGIC_MIN_HORIZON_S = 60.0
_STRATEGIC_MIN_STEP_DOWN_ALT_M = 15.0
_FLEET_MIN_ALT_M = 15.0
_THERMAL_DERATING_THRESHOLD_C = 35.0
_THERMAL_DERATING_PER_C = 0.012
_DIVERSION_MIN_CRUISE_MPS = 10.0
_DIVERSION_DESCENT_MPS = 3.0


def _normalize_category(category: str) -> str:
    return category.strip().lower()


def _is_strategic_category(category: str) -> bool:
    return _normalize_category(category) in _STRATEGIC_MANNED_CATEGORIES


def _is_static_structure_category(category: str) -> bool:
    return _normalize_category(category) in _STATIC_STRUCTURE_CATEGORIES


def _closing_speed_mps(
    rel_p: tuple[float, float, float],
    rel_v: tuple[float, float, float],
) -> float:
    dist = math.sqrt(rel_p[0] ** 2 + rel_p[1] ** 2 + rel_p[2] ** 2)
    if dist <= 1e-6:
        return math.sqrt(rel_v[0] ** 2 + rel_v[1] ** 2 + rel_v[2] ** 2)
    radial_closing = -(rel_p[0] * rel_v[0] + rel_p[1] * rel_v[1] + rel_p[2] * rel_v[2]) / dist
    return max(0.0, radial_closing)


def compute_velocity_scaled_clearance(
    category: str,
    closing_speed_mps: float,
    base_radius_m: float = 12.0,
) -> tuple[float, float]:
    """Return (horizontal_clearance_m, vertical_clearance_m) scaled by intruder class and closing speed."""
    if not math.isfinite(closing_speed_mps):
        raise ValueError("closing_speed_mps must be a finite number")
    if not math.isfinite(base_radius_m) or base_radius_m <= 0.0:
        raise ValueError("base_radius_m must be a finite number > 0")

    speed = max(0.0, closing_speed_mps)
    if _is_strategic_category(category):
        horiz = min(
            _STRATEGIC_MAX_HORIZONTAL_CLEARANCE_M,
            max(_STRATEGIC_MIN_HORIZONTAL_CLEARANCE_M, base_radius_m, speed * 10.0),
        )
        vert = max(_STRATEGIC_VERTICAL_CLEARANCE_M, base_radius_m)
        return (round(horiz, 2), round(vert, 2))

    if _is_static_structure_category(category):
        horiz = max(base_radius_m, min(30.0, max(15.0, base_radius_m + 3.0 + speed * 0.5)))
        vert = max(10.0, base_radius_m)
        return (round(horiz, 2), round(vert, 2))

    return (round(base_radius_m, 2), round(base_radius_m, 2))


def compute_effective_horizon(
    category: str,
    base_horizon_s: float = 10.0,
) -> float:
    """Return lookahead horizon in seconds tailored to intruder traffic class."""
    if not math.isfinite(base_horizon_s) or base_horizon_s <= 0.0:
        raise ValueError("base_horizon_s must be a finite number > 0")

    if _is_strategic_category(category):
        return round(max(_STRATEGIC_MIN_HORIZON_S, base_horizon_s), 2)
    if _is_static_structure_category(category):
        return round(max(15.0, base_horizon_s), 2)
    return round(base_horizon_s, 2)


def _cylindrical_breach_interval(
    rel_p: tuple[float, float, float],
    rel_v: tuple[float, float, float],
    horizon_s: float,
    horiz_threshold: float,
    vert_threshold: float,
) -> tuple[float, float] | None:
    """Return exact (t_enter, t_exit) interval of cylindrical well-clear breach in [0, horizon_s]."""
    px, py, pz = rel_p
    vx, vy, vz = rel_v

    # Horizontal quadratic interval: (px + vx*t)^2 + (py + vy*t)^2 <= horiz_threshold^2
    a = vx * vx + vy * vy
    if a <= 1e-12:
        if math.hypot(px, py) > horiz_threshold:
            return None
        t_h1, t_h2 = 0.0, horizon_s
    else:
        bh = px * vx + py * vy
        c = px * px + py * py - horiz_threshold * horiz_threshold
        disc = bh * bh - a * c
        if disc < 0.0:
            return None
        sqrt_disc = math.sqrt(disc)
        t_h1 = (-bh - sqrt_disc) / a
        t_h2 = (-bh + sqrt_disc) / a

    # Vertical linear interval: |pz + vz*t| <= vert_threshold
    if abs(vz) <= 1e-12:
        if abs(pz) > vert_threshold:
            return None
        t_v1, t_v2 = 0.0, horizon_s
    else:
        t1 = (-vert_threshold - pz) / vz
        t2 = (vert_threshold - pz) / vz
        t_v1, t_v2 = (t1, t2) if t1 <= t2 else (t2, t1)

    t_enter = max(0.0, t_h1, t_v1)
    t_exit = min(horizon_s, t_h2, t_v2)
    if t_enter > t_exit:
        return None
    return (t_enter, t_exit)


def _check_cylindrical_well_clear(
    rel_p: tuple[float, float, float],
    rel_v: tuple[float, float, float],
    t_cpa_3d: float,
    horizon_s: float,
    horiz_threshold: float,
    vert_threshold: float,
) -> tuple[bool, bool, float]:
    """Check current and predicted cylindrical well-clear violation over [0, horizon_s]."""
    breaching_now = (
        math.hypot(rel_p[0], rel_p[1]) <= horiz_threshold and abs(rel_p[2]) <= vert_threshold
    )
    if breaching_now:
        return (True, True, 0.0)

    interval = _cylindrical_breach_interval(
        rel_p, rel_v, horizon_s, horiz_threshold, vert_threshold
    )
    if interval is None:
        return (False, False, round(t_cpa_3d, 2))
    t_enter, _ = interval
    return (False, True, round(t_enter, 2))


def _extract_latlon(point: GeoPoint | tuple[float, float]) -> tuple[float, float]:
    if isinstance(point, GeoPoint):
        return (point.lat, point.lon)
    return (float(point[0]), float(point[1]))


def compute_4d_cpa(
    rel_p: tuple[float, float, float],
    rel_v: tuple[float, float, float],
    horizon_s: float = 15.0,
) -> tuple[float, float]:
    """Compute analytic 3D Time to Closest Point of Approach (t_cpa) and distance (d_cpa)."""
    if not math.isfinite(horizon_s) or horizon_s < 0.0:
        raise ValueError("horizon_s must be a finite number >= 0.0")
    if not all(math.isfinite(v) for v in (*rel_p, *rel_v)):
        raise ValueError("rel_p and rel_v must contain only finite numbers")

    v_sq = rel_v[0] ** 2 + rel_v[1] ** 2 + rel_v[2] ** 2
    if v_sq <= 1e-6:
        t_cpa = 0.0
    else:
        dot = rel_p[0] * rel_v[0] + rel_p[1] * rel_v[1] + rel_p[2] * rel_v[2]
        t_cpa = max(0.0, min(horizon_s, -dot / v_sq))
    cx = rel_p[0] + rel_v[0] * t_cpa
    cy = rel_p[1] + rel_v[1] * t_cpa
    cz = rel_p[2] + rel_v[2] * t_cpa
    d_cpa = math.sqrt(cx * cx + cy * cy + cz * cz)
    return round(t_cpa, 2), round(d_cpa, 2)


def is_point_geofence_safe(
    airspace: AirspaceConfig,
    lat: float,
    lon: float,
    alt_m: float,
) -> bool:
    """Return True if coordinate lies inside perimeter, within altitude limits, and outside buffered NFZs."""
    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(alt_m)):
        return False
    if alt_m < 0.0 or alt_m > airspace.max_altitude_m:
        return False

    origin_lat, origin_lon = airspace.origin.lat, airspace.origin.lon
    pt_enu = latlon_to_enu(lat, lon, origin_lat, origin_lon)
    perim_enu = polygon_to_enu(airspace.perimeter, origin_lat, origin_lon)
    if not point_in_polygon_2d(pt_enu, perim_enu):
        return False

    for nfz in airspace.no_fly_zones:
        if alt_m < nfz.min_alt_m or alt_m > nfz.max_alt_m:
            continue
        nfz_enu = polygon_to_enu(nfz.polygon, origin_lat, origin_lon)
        inflated = inflate_polygon_enu(nfz_enu, nfz.buffer_m)
        if point_in_polygon_2d(pt_enu, inflated):
            return False
    return True


def is_segment_geofence_safe(
    airspace: AirspaceConfig,
    start: GeoPoint | tuple[float, float],
    end: GeoPoint | tuple[float, float],
    start_alt_m: float,
    end_alt_m: float,
    steps: int = 10,
) -> bool:
    """Return True if the entire 3D flight segment stays within perimeter, altitude ceiling, and outside NFZs."""
    if steps < 1:
        raise ValueError("steps must be >= 1")
    s_lat, s_lon = _extract_latlon(start)
    e_lat, e_lon = _extract_latlon(end)
    if not all(math.isfinite(v) for v in (s_lat, s_lon, e_lat, e_lon, start_alt_m, end_alt_m)):
        return False
    if (
        start_alt_m < 0.0
        or start_alt_m > airspace.max_altitude_m
        or end_alt_m < 0.0
        or end_alt_m > airspace.max_altitude_m
    ):
        return False

    origin_lat, origin_lon = airspace.origin.lat, airspace.origin.lon
    start_enu = latlon_to_enu(s_lat, s_lon, origin_lat, origin_lon)
    end_enu = latlon_to_enu(e_lat, e_lon, origin_lat, origin_lon)
    perim_enu = polygon_to_enu(airspace.perimeter, origin_lat, origin_lon)

    if not segment_within_polygon_2d(start_enu, end_enu, perim_enu):
        return False

    da = end_alt_m - start_alt_m
    for nfz in airspace.no_fly_zones:
        if abs(da) < 1e-9:
            if start_alt_m < nfz.min_alt_m or start_alt_m > nfz.max_alt_m:
                continue
            t_lo, t_hi = 0.0, 1.0
        else:
            t1 = (nfz.min_alt_m - start_alt_m) / da
            t2 = (nfz.max_alt_m - start_alt_m) / da
            t_lo = max(0.0, min(t1, t2))
            t_hi = min(1.0, max(t1, t2))
            if t_lo > t_hi:
                continue

        seg_a = (
            start_enu[0] + t_lo * (end_enu[0] - start_enu[0]),
            start_enu[1] + t_lo * (end_enu[1] - start_enu[1]),
        )
        seg_b = (
            start_enu[0] + t_hi * (end_enu[0] - start_enu[0]),
            start_enu[1] + t_hi * (end_enu[1] - start_enu[1]),
        )
        nfz_enu = polygon_to_enu(nfz.polygon, origin_lat, origin_lon)
        inflated = inflate_polygon_enu(nfz_enu, nfz.buffer_m)
        if segment_intersects_polygon_2d(seg_a, seg_b, inflated):
            return False

    return True


def compute_rejoin_leg(
    airspace: AirspaceConfig,
    detour_point: GeoPoint | tuple[float, float],
    detour_alt_m: float,
    next_waypoint: GeoPoint | tuple[float, float],
    next_alt_m: float,
    steps: int = 12,
) -> bool:
    """Return True if rejoining from a detour point back to the next mission waypoint is geofence- and ceiling-safe."""
    return is_segment_geofence_safe(
        airspace=airspace,
        start=detour_point,
        end=next_waypoint,
        start_alt_m=detour_alt_m,
        end_alt_m=next_alt_m,
        steps=steps,
    )


def _compute_wind_energy_factor(
    wind_mps: float,
    wind_from_deg: float | None,
    pose_lat: float,
    pose_lon: float,
    pad_lat: float,
    pad_lon: float,
) -> float:
    """Return multiplicative cruise energy factor accounting for wind vector or conservative headwind."""
    if wind_mps <= 0.0:
        return 1.0
    if wind_from_deg is None:
        return 1.0 + 0.06 * wind_mps + 0.004 * (wind_mps**2)

    de, dn = latlon_to_enu(pad_lat, pad_lon, pose_lat, pose_lon)
    if math.hypot(de, dn) <= 1e-6:
        return 1.0

    bearing_rad = math.atan2(de, dn)
    angle_rad = bearing_rad - math.radians(wind_from_deg)
    headwind_mps = wind_mps * math.cos(angle_rad)
    crosswind_mps = abs(wind_mps * math.sin(angle_rad))
    crosswind_drag = 0.0015 * (crosswind_mps**2)

    if headwind_mps >= 0.0:
        return 1.0 + 0.06 * headwind_mps + 0.004 * (headwind_mps**2) + crosswind_drag

    tailwind_mps = -headwind_mps
    return max(0.70, 1.0 - 0.025 * tailwind_mps + crosswind_drag)


def select_alternate_landing_pad(
    airspace: AirspaceConfig,
    pose: DronePose,
    pads: Sequence[LandingPad],
    wind_mps: float = 0.0,
    reserve_battery_pct: float = 15.0,
    wind_from_deg: float | None = None,
    ambient_temp_c: float = 25.0,
) -> DiversionPlan | None:
    """Select the safest reachable alternate dock or RALP given wind vector, heat derating, NFZs, and battery."""
    if not math.isfinite(wind_mps) or wind_mps < 0.0:
        raise ValueError("wind_mps must be a finite number >= 0.0")
    if not math.isfinite(reserve_battery_pct) or not (0.0 <= reserve_battery_pct <= 100.0):
        raise ValueError("reserve_battery_pct must be a finite number in [0.0, 100.0]")
    if wind_from_deg is not None and not math.isfinite(wind_from_deg):
        raise ValueError("wind_from_deg must be a finite number when provided")
    if not math.isfinite(ambient_temp_c):
        raise ValueError("ambient_temp_c must be a finite number")

    if not pads:
        return None

    start_pt = GeoPoint(lat=pose.lat, lon=pose.lon)
    primary_unavailable = any(
        pad.is_primary and (not pad.available or pad.occupied) for pad in pads
    )
    landing_pct = 1.0 + 0.02 * pose.alt_m
    temp_factor = 1.0 + _THERMAL_DERATING_PER_C * max(
        0.0, ambient_temp_c - _THERMAL_DERATING_THRESHOLD_C
    )

    feasible: list[tuple[int, float, float, int, str, LandingPad]] = []
    for pad in pads:
        if not pad.available or pad.occupied:
            continue
        if wind_mps > pad.max_wind_mps:
            continue

        distance_m = haversine_m(pose.lat, pose.lon, pad.location.lat, pad.location.lon)
        wind_factor = _compute_wind_energy_factor(
            wind_mps=wind_mps,
            wind_from_deg=wind_from_deg,
            pose_lat=pose.lat,
            pose_lon=pose.lon,
            pad_lat=pad.location.lat,
            pad_lon=pad.location.lon,
        )
        estimated_battery_pct = round(
            (distance_m * 0.0045 * wind_factor + landing_pct) * temp_factor,
            2,
        )
        if (
            estimated_battery_pct > 100.0
            or (pose.battery_pct - estimated_battery_pct) < reserve_battery_pct
        ):
            continue

        seg_steps = max(12, min(60, int(distance_m / 25.0) + 1))
        cruise_safe = is_segment_geofence_safe(
            airspace=airspace,
            start=start_pt,
            end=pad.location,
            start_alt_m=pose.alt_m,
            end_alt_m=pose.alt_m,
            steps=seg_steps,
        )
        if not cruise_safe:
            continue
        descent_safe = is_segment_geofence_safe(
            airspace=airspace,
            start=pad.location,
            end=pad.location,
            start_alt_m=pose.alt_m,
            end_alt_m=0.0,
            steps=4,
        )
        if not descent_safe:
            continue

        pad_type_rank = 0 if pad.pad_type == "dock" else 1
        feasible.append(
            (
                pad_type_rank,
                distance_m,
                estimated_battery_pct,
                0 if not pad.is_primary else 1,
                pad.pad_id,
                pad,
            )
        )

    if not feasible:
        return None

    _, distance_m, estimated_battery_pct, _, _, best_pad = min(feasible)
    remaining_pct = round(pose.battery_pct - estimated_battery_pct, 2)
    if best_pad.pad_type == "dock":
        pad_desc = "powered primary dock" if best_pad.is_primary else "powered alternate dock"
    else:
        pad_desc = "unpowered RALP pad"

    prefix = (
        f"Primary dock unavailable; diverting to nearest safe {pad_desc} "
        if primary_unavailable and not best_pad.is_primary
        else f"Selected nearest geofence-safe {pad_desc} "
    )
    temp_note = (
        f", {ambient_temp_c:.0f}C ambient" if ambient_temp_c > _THERMAL_DERATING_THRESHOLD_C else ""
    )
    reason = (
        f"{prefix}{best_pad.name} ({distance_m:.0f}m, est. {estimated_battery_pct:.1f}% battery "
        f"at {wind_mps:.1f} m/s wind{temp_note}, remaining {remaining_pct:.1f}% >= {reserve_battery_pct:.1f}% reserve)"
    )
    return DiversionPlan(
        selected_pad_id=best_pad.pad_id,
        selected_pad_name=best_pad.name,
        pad_type=best_pad.pad_type,
        target=best_pad.location,
        distance_m=distance_m,
        estimated_battery_pct=estimated_battery_pct,
        route_geofence_safe=True,
        reason=reason,
    )


def _build_track_kinematics(
    pose: DronePose,
    tracks_to_check: Sequence[ObstacleTrack],
    safety_radius_m: float,
    threat_horizon_s: float,
) -> list[
    tuple[
        ObstacleTrack,
        float,
        float,
        float,
        tuple[float, float, float],
        float,
        float,
        float,
        float,
        float,
        float,
        bool,
    ]
]:
    kinematics: list[
        tuple[
            ObstacleTrack,
            float,
            float,
            float,
            tuple[float, float, float],
            float,
            float,
            float,
            float,
            float,
            float,
            bool,
        ]
    ] = []
    for obs in tracks_to_check:
        obs_e, obs_n = latlon_to_enu(obs.lat, obs.lon, pose.lat, pose.lon)
        obs_u = obs.alt_m - pose.alt_m
        rel_p = (obs_e, obs_n, obs_u)
        rel_v = (obs.vx_mps - pose.vx_mps, obs.vy_mps - pose.vy_mps, obs.vz_mps - pose.vz_mps)
        orig_dist = math.sqrt(obs_e * obs_e + obs_n * obs_n + obs_u * obs_u)
        eff_horizon = compute_effective_horizon(obs.category, threat_horizon_s)
        obs_cpa_horizon = max(15.0, eff_horizon)
        orig_t_cpa, orig_d_cpa = compute_4d_cpa(rel_p, rel_v, horizon_s=obs_cpa_horizon)
        closing_speed = _closing_speed_mps(rel_p, rel_v)
        horiz_clear, vert_clear = compute_velocity_scaled_clearance(
            obs.category, closing_speed, safety_radius_m
        )
        req_horiz = horiz_clear + obs.radius_m
        req_vert = vert_clear + obs.radius_m
        cylindrical = _is_strategic_category(obs.category) or _is_static_structure_category(
            obs.category
        )
        kinematics.append(
            (
                obs,
                obs_e,
                obs_n,
                obs_u,
                rel_v,
                orig_dist,
                orig_t_cpa,
                orig_d_cpa,
                obs_cpa_horizon,
                req_horiz,
                req_vert,
                cylindrical,
            )
        )
    return kinematics


def _is_diversion_leg_traffic_safe(
    pose: DronePose,
    pad: LandingPad,
    track_kinematics: Sequence[
        tuple[
            ObstacleTrack,
            float,
            float,
            float,
            tuple[float, float, float],
            float,
            float,
            float,
            float,
            float,
            float,
            bool,
        ]
    ],
) -> bool:
    """Return True if the cruise and descent diversion leg to pad clears active traffic tracks."""
    pad_e, pad_n = latlon_to_enu(pad.location.lat, pad.location.lon, pose.lat, pose.lon)
    dist_h = math.hypot(pad_e, pad_n)
    v_cruise = max(_DIVERSION_MIN_CRUISE_MPS, math.hypot(pose.vx_mps, pose.vy_mps))
    t_leg = dist_h / v_cruise if dist_h > 1e-3 else 0.0
    dvx = (v_cruise * pad_e / dist_h) if dist_h > 1e-3 else 0.0
    dvy = (v_cruise * pad_n / dist_h) if dist_h > 1e-3 else 0.0
    t_desc = (pose.alt_m / _DIVERSION_DESCENT_MPS) if pose.alt_m > 0.0 else 0.0

    for (
        obs,
        obs_e,
        obs_n,
        obs_u,
        _rel_v,
        _orig_dist,
        _orig_t_cpa,
        _orig_d_cpa,
        obs_cpa_horizon,
        req_horiz,
        req_vert,
        _cylindrical,
    ) in track_kinematics:
        divert_horiz = (
            min(req_horiz, _STRATEGIC_MIN_HORIZONTAL_CLEARANCE_M + obs.radius_m)
            if _is_strategic_category(obs.category)
            else req_horiz
        )
        obs_speed = math.sqrt(obs.vx_mps**2 + obs.vy_mps**2 + obs.vz_mps**2)
        max_track_t = (
            (t_leg + t_desc)
            if obs_speed <= 0.5
            else max(obs_cpa_horizon, min(t_leg + t_desc, 60.0))
        )

        cruise_horizon = min(t_leg, max_track_t)
        if cruise_horizon > 0.0:
            cruise_rel_p = (obs_e, obs_n, obs_u)
            cruise_rel_v = (obs.vx_mps - dvx, obs.vy_mps - dvy, obs.vz_mps)
            if (
                _cylindrical_breach_interval(
                    cruise_rel_p, cruise_rel_v, cruise_horizon, divert_horiz, req_vert
                )
                is not None
            ):
                return False

        desc_horizon = min(t_desc, max(0.0, max_track_t - t_leg))
        if desc_horizon > 0.0 or (t_leg == 0.0 and t_desc == 0.0):
            desc_rel_p = (
                obs_e + obs.vx_mps * t_leg - pad_e,
                obs_n + obs.vy_mps * t_leg - pad_n,
                obs_u + obs.vz_mps * t_leg,
            )
            desc_rel_v = (obs.vx_mps, obs.vy_mps, obs.vz_mps + _DIVERSION_DESCENT_MPS)
            if (
                _cylindrical_breach_interval(
                    desc_rel_p, desc_rel_v, desc_horizon, divert_horiz, req_vert
                )
                is not None
            ):
                return False

    return True


def _select_traffic_safe_diversion(
    airspace: AirspaceConfig,
    pose: DronePose,
    primary_threat: ObstacleTrack,
    track_kinematics: Sequence[
        tuple[
            ObstacleTrack,
            float,
            float,
            float,
            tuple[float, float, float],
            float,
            float,
            float,
            float,
            float,
            float,
            bool,
        ]
    ],
    landing_pads: Sequence[LandingPad],
    wind_mps: float,
    reserve_pct: float,
    mode: Literal["STRATEGIC", "TACTICAL"],
    wind_from_deg: float | None = None,
    ambient_temp_c: float | None = None,
) -> AvoidanceDecision | None:
    """Filter candidate pads against active traffic along the diversion leg and pick the safest."""
    if not landing_pads:
        return None
    safe_pads = [
        pad for pad in landing_pads if _is_diversion_leg_traffic_safe(pose, pad, track_kinematics)
    ]
    if not safe_pads:
        return None
    diversion = select_alternate_landing_pad(
        airspace=airspace,
        pose=pose,
        pads=safe_pads,
        wind_mps=wind_mps,
        reserve_battery_pct=reserve_pct,
        wind_from_deg=wind_from_deg,
        ambient_temp_c=25.0 if ambient_temp_c is None else ambient_temp_c,
    )
    if diversion is None:
        return None
    pad_e, pad_n = latlon_to_enu(diversion.target.lat, diversion.target.lon, pose.lat, pose.lon)
    mode_label = "Strategic" if mode == "STRATEGIC" else "Tactical"
    return AvoidanceDecision(
        action="DIVERT_ALTERNATE_PAD",
        deconfliction_mode=mode,
        triggered_by_track_id=primary_threat.track_id,
        offset_east_m=round(pad_e, 2),
        offset_north_m=round(pad_n, 2),
        offset_alt_m=round(-pose.alt_m, 2),
        target_lat=diversion.target.lat,
        target_lon=diversion.target.lon,
        target_alt_m=0.0,
        geofence_safe=diversion.route_geofence_safe,
        battery_safe=True,
        extra_battery_pct=diversion.estimated_battery_pct,
        reason=(
            f"{mode_label} {'powered dock' if diversion.pad_type == 'dock' else 'RALP'} "
            f"diversion to {diversion.selected_pad_name} "
            f"({diversion.selected_pad_id}, {diversion.distance_m:.0f}m) clearing "
            f"{primary_threat.label} (TTC {primary_threat.ttc_s or 0.0:.1f}s)"
        ),
    )


def _select_strategic_avoidance(
    airspace: AirspaceConfig,
    pose: DronePose,
    primary_threat: ObstacleTrack,
    track_kinematics: Sequence[
        tuple[
            ObstacleTrack,
            float,
            float,
            float,
            tuple[float, float, float],
            float,
            float,
            float,
            float,
            float,
            float,
            bool,
        ]
    ],
    landing_pads: Sequence[LandingPad] = (),
    wind_mps: float = 0.0,
    wind_from_deg: float | None = None,
    ambient_temp_c: float | None = None,
) -> AvoidanceDecision:
    """Strategic deconfliction for manned/ADS-B traffic: smooth step-down, RALP diversion, or hold."""
    reserve_pct = airspace.reserve_battery_pct
    start_pt = GeoPoint(lat=pose.lat, lon=pose.lon)

    primary_entry = next(
        entry for entry in track_kinematics if entry[0].track_id == primary_threat.track_id
    )
    (_, _, _, _, _, _, orig_t_cpa, _, _, _, primary_req_vert, _) = primary_entry

    # 1. Smooth strategic altitude step-down below manned traffic corridor
    obs_cpa_alt = primary_threat.alt_m + primary_threat.vz_mps * orig_t_cpa
    needed_alt = min(primary_threat.alt_m, obs_cpa_alt) - (primary_req_vert + 5.0)
    cand_alt = max(_STRATEGIC_MIN_STEP_DOWN_ALT_M, min(pose.alt_m - 15.0, needed_alt))

    if pose.alt_m > _STRATEGIC_MIN_STEP_DOWN_ALT_M and cand_alt < pose.alt_m - 1.0:
        off_alt = cand_alt - pose.alt_m
        extra_bat = round(0.15 + 0.01 * abs(off_alt), 2)
        if (
            0.0 <= cand_alt <= airspace.max_altitude_m
            and (pose.battery_pct - extra_bat) >= reserve_pct
            and is_segment_geofence_safe(airspace, start_pt, start_pt, pose.alt_m, cand_alt)
        ):
            step_down_safe = True
            for (
                _obs,
                obs_e,
                obs_n,
                obs_u,
                rel_v,
                _orig_dist,
                _orig_t_cpa,
                _orig_d_cpa,
                obs_cpa_horizon,
                req_horiz,
                req_vert,
                cylindrical,
            ) in track_kinematics:
                post_rel_p = (obs_e, obs_n, obs_u - off_alt)
                post_t_cpa, post_d_cpa = compute_4d_cpa(
                    post_rel_p, rel_v, horizon_s=obs_cpa_horizon
                )
                if cylindrical:
                    breach_now, breach_cpa, _ = _check_cylindrical_well_clear(
                        post_rel_p, rel_v, post_t_cpa, obs_cpa_horizon, req_horiz, req_vert
                    )
                    if breach_now or breach_cpa:
                        step_down_safe = False
                        break
                else:
                    post_dist = math.sqrt(
                        post_rel_p[0] ** 2 + post_rel_p[1] ** 2 + post_rel_p[2] ** 2
                    )
                    if post_dist < req_horiz or post_d_cpa < req_horiz:
                        step_down_safe = False
                        break

            if step_down_safe:
                return AvoidanceDecision(
                    action="ALTITUDE_STEP_DOWN",
                    deconfliction_mode="STRATEGIC",
                    triggered_by_track_id=primary_threat.track_id,
                    offset_east_m=0.0,
                    offset_north_m=0.0,
                    offset_alt_m=round(off_alt, 2),
                    target_lat=pose.lat,
                    target_lon=pose.lon,
                    target_alt_m=round(cand_alt, 2),
                    geofence_safe=True,
                    battery_safe=True,
                    extra_battery_pct=extra_bat,
                    reason=(
                        f"Strategic {off_alt:+.1f}m altitude step-down yielding vertical well-clear "
                        f"below {primary_threat.label} (TTC {primary_threat.ttc_s or 0.0:.1f}s)"
                    ),
                )

    # 2. Divert to Remote Alternate Landing Pad (RALP) when airspace/vertical clearance is constrained
    diversion_decision = _select_traffic_safe_diversion(
        airspace=airspace,
        pose=pose,
        primary_threat=primary_threat,
        track_kinematics=track_kinematics,
        landing_pads=landing_pads,
        wind_mps=wind_mps,
        reserve_pct=reserve_pct,
        mode="STRATEGIC",
        wind_from_deg=wind_from_deg,
        ambient_temp_c=ambient_temp_c,
    )
    if diversion_decision is not None:
        return diversion_decision

    # 3. Strategic hover yield giving way to manned aircraft
    battery_ok = (pose.battery_pct - 0.15) >= reserve_pct
    hold_geofence_ok = is_point_geofence_safe(airspace, pose.lat, pose.lon, pose.alt_m)
    hold_reason = (
        f"Strategic hold yield for {primary_threat.label}: vertical step-down constrained; yielding airspace to manned traffic"
        if hold_geofence_ok
        else f"Strategic hold yield for {primary_threat.label}: current pose violates geofence/altitude limits and no safe strategic path exists"
    )
    return AvoidanceDecision(
        action="HOLD_YIELD",
        deconfliction_mode="STRATEGIC",
        triggered_by_track_id=primary_threat.track_id,
        offset_east_m=0.0,
        offset_north_m=0.0,
        offset_alt_m=0.0,
        target_lat=pose.lat,
        target_lon=pose.lon,
        target_alt_m=round(pose.alt_m, 2),
        geofence_safe=hold_geofence_ok,
        battery_safe=battery_ok,
        extra_battery_pct=0.15 if battery_ok else 0.0,
        reason=hold_reason,
    )


def _select_constrained_avoidance(
    airspace: AirspaceConfig,
    pose: DronePose,
    primary_threat: ObstacleTrack,
    safety_radius_m: float,
    all_tracks: Sequence[ObstacleTrack] = (),
    cpa_horizon_s: float = 15.0,
    threat_horizon_s: float = 10.0,
    landing_pads: Sequence[LandingPad] = (),
    wind_mps: float = 0.0,
    wind_from_deg: float | None = None,
    ambient_temp_c: float | None = None,
) -> AvoidanceDecision:
    tracks_to_check = list(all_tracks) if all_tracks else [primary_threat]
    if all(t.track_id != primary_threat.track_id for t in tracks_to_check):
        tracks_to_check.append(primary_threat)

    track_kinematics = _build_track_kinematics(
        pose=pose,
        tracks_to_check=tracks_to_check,
        safety_radius_m=safety_radius_m,
        threat_horizon_s=threat_horizon_s,
    )

    if _is_strategic_category(primary_threat.category):
        return _select_strategic_avoidance(
            airspace=airspace,
            pose=pose,
            primary_threat=primary_threat,
            track_kinematics=track_kinematics,
            landing_pads=landing_pads,
            wind_mps=wind_mps,
            wind_from_deg=wind_from_deg,
            ambient_temp_c=ambient_temp_c,
        )

    theta = math.radians(pose.heading_deg)
    right_e, right_n = math.cos(theta), -math.sin(theta)
    if _is_static_structure_category(primary_threat.category):
        primary_entry = next(
            entry for entry in track_kinematics if entry[0].track_id == primary_threat.track_id
        )
        lateral_step_m = round(min(35.0, max(16.0, primary_entry[9] + 2.0)), 1)
        vertical_step_m = round(min(25.0, max(10.0, primary_entry[10] + 2.0)), 1)
    else:
        lateral_step_m = 16.0
        vertical_step_m = 10.0

    candidates: list[
        tuple[
            Literal["LATERAL_DETOUR_RIGHT", "LATERAL_DETOUR_LEFT", "VERTICAL_CLIMB"],
            float,
            float,
            float,
            float,
            str,
        ]
    ] = [
        (
            "LATERAL_DETOUR_RIGHT",
            lateral_step_m * right_e,
            lateral_step_m * right_n,
            0.0,
            0.25,
            f"{lateral_step_m:.0f}m starboard detour clearing {primary_threat.label}",
        ),
        (
            "LATERAL_DETOUR_LEFT",
            -lateral_step_m * right_e,
            -lateral_step_m * right_n,
            0.0,
            0.25,
            f"{lateral_step_m:.0f}m port detour clearing {primary_threat.label}",
        ),
        (
            "VERTICAL_CLIMB",
            0.0,
            0.0,
            vertical_step_m,
            0.35,
            f"+{vertical_step_m:.0f}m vertical climb above {primary_threat.label}",
        ),
    ]

    reserve_pct = airspace.reserve_battery_pct
    start_pt = GeoPoint(lat=pose.lat, lon=pose.lon)
    for action, off_e, off_n, off_alt, extra_bat, label_reason in candidates:
        cand_alt = pose.alt_m + off_alt
        if cand_alt < 0.0 or cand_alt > airspace.max_altitude_m:
            continue
        if pose.battery_pct - extra_bat < reserve_pct:
            continue
        cand_lat, cand_lon = enu_to_latlon(off_e, off_n, pose.lat, pose.lon)
        if not is_segment_geofence_safe(
            airspace,
            start_pt,
            GeoPoint(lat=cand_lat, lon=cand_lon),
            pose.alt_m,
            cand_alt,
        ):
            continue

        candidate_safe = True
        for (
            obs,
            obs_e,
            obs_n,
            obs_u,
            rel_v,
            orig_dist,
            orig_t_cpa,
            orig_d_cpa,
            obs_cpa_horizon,
            req_horiz,
            req_vert,
            cylindrical,
        ) in track_kinematics:
            post_rel_p = (obs_e - off_e, obs_n - off_n, obs_u - off_alt)
            post_dist = math.sqrt(post_rel_p[0] ** 2 + post_rel_p[1] ** 2 + post_rel_p[2] ** 2)
            post_t_cpa, post_d_cpa = compute_4d_cpa(post_rel_p, rel_v, horizon_s=obs_cpa_horizon)

            if cylindrical:
                breach_now, breach_cpa, _ = _check_cylindrical_well_clear(
                    post_rel_p, rel_v, post_t_cpa, obs_cpa_horizon, req_horiz, req_vert
                )
                if breach_now or breach_cpa:
                    candidate_safe = False
                    break
            elif post_dist < req_horiz or post_d_cpa < req_horiz:
                candidate_safe = False
                break

            if obs.track_id == primary_threat.track_id and (
                post_d_cpa < orig_d_cpa or post_dist < orig_dist
            ):
                candidate_safe = False
                break
            if (
                obs.threat_level in {"WARNING", "CRITICAL"}
                and orig_t_cpa > 0.0
                and post_dist < orig_dist
            ):
                candidate_safe = False
                break

        if candidate_safe:
            return AvoidanceDecision(
                action=action,
                deconfliction_mode="TACTICAL",
                triggered_by_track_id=primary_threat.track_id,
                offset_east_m=round(off_e, 2),
                offset_north_m=round(off_n, 2),
                offset_alt_m=round(off_alt, 2),
                target_lat=cand_lat,
                target_lon=cand_lon,
                target_alt_m=round(cand_alt, 2),
                geofence_safe=True,
                battery_safe=True,
                extra_battery_pct=extra_bat,
                reason=f"{label_reason} (TTC {primary_threat.ttc_s or 0.0:.1f}s)",
            )

    diversion_decision = _select_traffic_safe_diversion(
        airspace=airspace,
        pose=pose,
        primary_threat=primary_threat,
        track_kinematics=track_kinematics,
        landing_pads=landing_pads,
        wind_mps=wind_mps,
        reserve_pct=reserve_pct,
        mode="TACTICAL",
        wind_from_deg=wind_from_deg,
        ambient_temp_c=ambient_temp_c,
    )
    if diversion_decision is not None:
        return diversion_decision

    battery_ok = (pose.battery_pct - 0.15) >= reserve_pct
    hold_geofence_ok = is_point_geofence_safe(airspace, pose.lat, pose.lon, pose.alt_m)
    hold_reason = (
        f"Hover yield for {primary_threat.label}: lateral/vertical paths constrained by geofence, clearance, or battery"
        if hold_geofence_ok
        else f"Hover yield for {primary_threat.label}: current pose violates geofence/altitude limits and no safe detour exists"
    )
    return AvoidanceDecision(
        action="HOLD_YIELD",
        deconfliction_mode="TACTICAL",
        triggered_by_track_id=primary_threat.track_id,
        offset_east_m=0.0,
        offset_north_m=0.0,
        offset_alt_m=0.0,
        target_lat=pose.lat,
        target_lon=pose.lon,
        target_alt_m=round(pose.alt_m, 2),
        geofence_safe=hold_geofence_ok,
        battery_safe=battery_ok,
        extra_battery_pct=0.15 if battery_ok else 0.0,
        reason=hold_reason,
    )


def evaluate_envelope(
    airspace: AirspaceConfig,
    pose: DronePose,
    obstacles: Sequence[ObstacleTrack] = (),
    half_width_m: float = 20.0,
    half_height_m: float = 15.0,
    safety_radius_m: float = 12.0,
    threat_horizon_s: float = 10.0,
    landing_pads: Sequence[LandingPad] = (),
    wind_mps: float = 0.0,
    wind_from_deg: float | None = None,
    ambient_temp_c: float | None = None,
) -> EnvelopeState:
    """Evaluate ego-centric moving safety square, 4D CPA/TTC, and strategic/tactical avoidance."""
    if not math.isfinite(half_width_m) or half_width_m <= 0.0:
        raise ValueError("half_width_m must be a finite number > 0")
    if not math.isfinite(half_height_m) or half_height_m <= 0.0:
        raise ValueError("half_height_m must be a finite number > 0")
    if not math.isfinite(safety_radius_m) or safety_radius_m <= 0.0:
        raise ValueError("safety_radius_m must be a finite number > 0")
    if not math.isfinite(threat_horizon_s) or threat_horizon_s <= 0.0:
        raise ValueError("threat_horizon_s must be a finite number > 0")
    if not math.isfinite(wind_mps) or wind_mps < 0.0:
        raise ValueError("wind_mps must be a finite number >= 0.0")
    if wind_from_deg is not None and not math.isfinite(wind_from_deg):
        raise ValueError("wind_from_deg must be a finite number when provided")
    if ambient_temp_c is not None and not math.isfinite(ambient_temp_c):
        raise ValueError("ambient_temp_c must be a finite number when provided")

    corners = build_envelope_corners(
        pose.lat, pose.lon, half_width_m=half_width_m, heading_deg=pose.heading_deg
    )
    theta = math.radians(pose.heading_deg)
    fwd_e, fwd_n = math.sin(theta), math.cos(theta)
    right_e, right_n = math.cos(theta), -math.sin(theta)
    cpa_horizon_s = max(15.0, threat_horizon_s)

    evaluated: list[ObstacleTrack] = []
    track_effective_horizons: dict[str, float] = {}
    sensors_used: set[str] = {"lidar_3d", "mmwave_radar", "adsb", "optical_depth"}

    for obs in obstacles:
        sensors_used.update(obs.sensor_sources)
        e_m, n_m = latlon_to_enu(obs.lat, obs.lon, pose.lat, pose.lon)
        u_m = obs.alt_m - pose.alt_m
        rel_p = (e_m, n_m, u_m)
        dist_m = round(math.sqrt(e_m * e_m + n_m * n_m + u_m * u_m), 2)

        body_fwd = e_m * fwd_e + n_m * fwd_n
        body_right = e_m * right_e + n_m * right_n
        inside = (
            abs(body_fwd) <= half_width_m
            and abs(body_right) <= half_width_m
            and abs(u_m) <= half_height_m
        )

        rel_v = (obs.vx_mps - pose.vx_mps, obs.vy_mps - pose.vy_mps, obs.vz_mps - pose.vz_mps)
        strategic = _is_strategic_category(obs.category)
        static_structure = _is_static_structure_category(obs.category)
        eff_horizon = compute_effective_horizon(obs.category, threat_horizon_s)
        track_cpa_horizon = max(15.0, eff_horizon)
        t_cpa, d_cpa = compute_4d_cpa(rel_p, rel_v, horizon_s=track_cpa_horizon)

        closing_speed = _closing_speed_mps(rel_p, rel_v)
        horiz_clear, vert_clear = compute_velocity_scaled_clearance(
            obs.category, closing_speed, safety_radius_m
        )
        horiz_threshold = horiz_clear + obs.radius_m
        vert_threshold = vert_clear + obs.radius_m

        if strategic or static_structure:
            breach_now, breach_cpa, breach_t = _check_cylindrical_well_clear(
                rel_p, rel_v, t_cpa, eff_horizon, horiz_threshold, vert_threshold
            )
            if breach_now:
                ttc: float | None = 0.0
            elif breach_cpa:
                ttc = breach_t
            else:
                ttc = None
        else:
            collision_threshold = safety_radius_m + obs.radius_m
            if dist_m <= collision_threshold:
                ttc = 0.0
            elif d_cpa <= collision_threshold and t_cpa <= eff_horizon:
                ttc = t_cpa
            else:
                ttc = None

        dt_pred = min(max(t_cpa, 1.5), 10.0 if strategic else 6.0)
        pred_lat, pred_lon = enu_to_latlon(
            obs.vx_mps * dt_pred, obs.vy_mps * dt_pred, obs.lat, obs.lon
        )
        pred_alt = round(max(0.0, obs.alt_m + obs.vz_mps * dt_pred), 2)

        threat: Literal["NONE", "MONITOR", "WARNING", "CRITICAL"] = "NONE"
        if strategic:
            if ttc is not None and ttc <= 20.0:
                threat = "CRITICAL"
            elif ttc is not None or inside:
                threat = "WARNING"
            elif math.hypot(e_m, n_m) <= horiz_threshold * 1.5 and abs(u_m) <= vert_threshold * 1.5:
                threat = "MONITOR"
        elif static_structure:
            if ttc is not None and ttc <= 6.0:
                threat = "CRITICAL"
            elif ttc is not None or inside:
                threat = "WARNING"
            elif dist_m <= max(half_width_m * 1.8, horiz_threshold * 1.5):
                threat = "MONITOR"
        else:
            collision_threshold = safety_radius_m + obs.radius_m
            if (ttc is not None and ttc <= 6.0) or dist_m <= collision_threshold:
                threat = "CRITICAL"
            elif ttc is not None or inside:
                threat = "WARNING"
            elif dist_m <= half_width_m * 1.8:
                threat = "MONITOR"

        updated_track = obs.model_copy(
            update={
                "distance_m": dist_m,
                "inside_envelope": inside,
                "t_cpa_s": t_cpa,
                "d_cpa_m": d_cpa,
                "ttc_s": ttc,
                "threat_level": threat,
                "predicted_lat": pred_lat,
                "predicted_lon": pred_lon,
                "predicted_alt_m": pred_alt,
            }
        )
        evaluated.append(updated_track)
        track_effective_horizons[updated_track.track_id] = eff_horizon

    threat_rank = {"CRITICAL": 3, "WARNING": 2, "MONITOR": 1, "NONE": 0}
    avoid_candidates = [
        t
        for t in evaluated
        if t.threat_level == "CRITICAL"
        or (
            t.threat_level == "WARNING"
            and t.ttc_s is not None
            and (
                t.ttc_s <= track_effective_horizons[t.track_id]
                if _is_strategic_category(t.category)
                else t.ttc_s <= 8.0
            )
        )
    ]

    if avoid_candidates:
        primary = max(
            avoid_candidates,
            key=lambda t: (
                threat_rank[t.threat_level],
                -(t.ttc_s if t.ttc_s is not None else 99.0),
                -t.distance_m,
            ),
        )
        avoidance = _select_constrained_avoidance(
            airspace=airspace,
            pose=pose,
            primary_threat=primary,
            safety_radius_m=safety_radius_m,
            all_tracks=evaluated,
            cpa_horizon_s=cpa_horizon_s,
            threat_horizon_s=threat_horizon_s,
            landing_pads=landing_pads,
            wind_mps=wind_mps,
            wind_from_deg=wind_from_deg,
            ambient_temp_c=ambient_temp_c,
        )
        status: Literal["CLEAR", "TRACKING", "AVOIDING"] = "AVOIDING"
    elif any(t.inside_envelope or t.threat_level in {"WARNING", "MONITOR"} for t in evaluated):
        has_strategic = any(
            _is_strategic_category(t.category) and t.threat_level in {"WARNING", "MONITOR"}
            for t in evaluated
        )
        avoidance = AvoidanceDecision(
            action="NONE",
            deconfliction_mode="STRATEGIC" if has_strategic else "TACTICAL",
            reason="Tracking object near safety envelope; no collision course predicted",
        )
        status = "TRACKING"
    else:
        avoidance = AvoidanceDecision(action="NONE", reason="Envelope clear")
        status = "CLEAR"

    return EnvelopeState(
        half_width_m=half_width_m,
        half_height_m=half_height_m,
        heading_deg=round(pose.heading_deg % 360.0, 1) % 360.0,
        corners=corners,
        active_sensors=sorted(sensors_used),
        status=status,
        tracks=evaluated,
        avoidance=avoidance,
    )


def _is_fleet_layer_safe(
    airspace: AirspaceConfig,
    drone: FleetDroneTrack,
    cand_alt: float,
    other_drones: Sequence[tuple[FleetDroneTrack, float]],
    horizontal_sep_m: float,
    vertical_sep_m: float,
    lookahead_s: float,
) -> bool:
    """Validate a candidate vertical layer against NFZs and non-component fleet traffic."""
    pt = GeoPoint(lat=drone.pose.lat, lon=drone.pose.lon)
    if not is_segment_geofence_safe(
        airspace=airspace,
        start=pt,
        end=pt,
        start_alt_m=drone.pose.alt_m,
        end_alt_m=cand_alt,
    ):
        return False

    lo_trans = min(drone.pose.alt_m, cand_alt)
    hi_trans = max(drone.pose.alt_m, cand_alt)

    for other, other_alt in other_drones:
        rel_e, rel_n = latlon_to_enu(other.pose.lat, other.pose.lon, drone.pose.lat, drone.pose.lon)
        rel_vx = other.pose.vx_mps - drone.pose.vx_mps
        rel_vy = other.pose.vy_mps - drone.pose.vy_mps
        horiz_interval = _cylindrical_breach_interval(
            (rel_e, rel_n, 0.0),
            (rel_vx, rel_vy, 0.0),
            lookahead_s,
            horizontal_sep_m,
            1.0,
        )
        if horiz_interval is None:
            continue

        if (
            _cylindrical_breach_interval(
                (rel_e, rel_n, other_alt - cand_alt),
                (rel_vx, rel_vy, other.pose.vz_mps),
                lookahead_s,
                horizontal_sep_m,
                vertical_sep_m,
            )
            is not None
        ):
            return False

        if abs(cand_alt - drone.pose.alt_m) > 1e-6:
            t_h1, t_h2 = horiz_interval
            other_z1 = other_alt + other.pose.vz_mps * t_h1
            other_z2 = other_alt + other.pose.vz_mps * t_h2
            other_lo = min(other_z1, other_z2) - vertical_sep_m
            other_hi = max(other_z1, other_z2) + vertical_sep_m
            if lo_trans <= other_hi and hi_trans >= other_lo:
                return False

    return True


def _match_component_layers(
    members: Sequence[FleetDroneTrack],
    layers: Sequence[float],
    feasible: Sequence[Sequence[bool]],
) -> list[float] | None:
    """Find minimum-displacement feasible 1-to-1 assignment of members to altitude layers."""
    k = len(members)
    if all(feasible[idx][idx] for idx in range(k)):
        return [layers[idx] for idx in range(k)]
    if k > 8:
        return None

    best_cost = math.inf
    best_assign: list[float] | None = None
    used = [False] * k
    current = [0.0] * k

    def _dfs(m_idx: int, acc_cost: float) -> None:
        nonlocal best_cost, best_assign
        if acc_cost >= best_cost:
            return
        if m_idx == k:
            best_cost = acc_cost
            best_assign = list(current)
            return
        for l_idx in range(k):
            if not used[l_idx] and feasible[m_idx][l_idx]:
                used[l_idx] = True
                current[m_idx] = layers[l_idx]
                _dfs(m_idx + 1, acc_cost + abs(layers[l_idx] - members[m_idx].pose.alt_m))
                used[l_idx] = False

    _dfs(0, 0.0)
    return best_assign


def evaluate_fleet_deconfliction(
    airspace: AirspaceConfig,
    active_drones: Sequence[FleetDroneTrack],
    horizontal_sep_m: float = 40.0,
    vertical_sep_m: float = 15.0,
    lookahead_s: float = 15.0,
) -> FleetDeconflictionResult:
    """Detect conflicts between simultaneous company drones and assign SOP-050 vertical separation layers."""
    if not math.isfinite(horizontal_sep_m) or horizontal_sep_m <= 0.0:
        raise ValueError("horizontal_sep_m must be a finite number > 0")
    if not math.isfinite(vertical_sep_m) or vertical_sep_m <= 0.0:
        raise ValueError("vertical_sep_m must be a finite number > 0")
    if not math.isfinite(lookahead_s) or lookahead_s < 0.0:
        raise ValueError("lookahead_s must be a finite number >= 0.0")

    drones = list(active_drones)
    if len({d.drone_id for d in drones}) != len(drones):
        raise ValueError("active_drones must contain unique drone_id values")
    if len(drones) < 2:
        return FleetDeconflictionResult(status="CLEAR", conflicts=[], altitude_assignments={})

    raw_conflicts: list[tuple[int, int, bool, float, float, float]] = []
    adjacency: dict[int, set[int]] = {}
    for i in range(len(drones)):
        for j in range(i + 1, len(drones)):
            a = drones[i]
            b = drones[j]
            rel_e, rel_n = latlon_to_enu(b.pose.lat, b.pose.lon, a.pose.lat, a.pose.lon)
            rel_u = b.pose.alt_m - a.pose.alt_m
            rel_p = (rel_e, rel_n, rel_u)
            rel_v = (
                b.pose.vx_mps - a.pose.vx_mps,
                b.pose.vy_mps - a.pose.vy_mps,
                b.pose.vz_mps - a.pose.vz_mps,
            )
            breach_now = (
                math.hypot(rel_p[0], rel_p[1]) <= horizontal_sep_m
                and abs(rel_p[2]) <= vertical_sep_m
            )
            interval = _cylindrical_breach_interval(
                rel_p, rel_v, lookahead_s, horizontal_sep_m, vertical_sep_m
            )
            if breach_now or interval is not None:
                t_eval = 0.0 if breach_now else interval[0]  # type: ignore[index]
                h_dist = round(
                    math.hypot(rel_p[0] + rel_v[0] * t_eval, rel_p[1] + rel_v[1] * t_eval), 2
                )
                v_dist = round(abs(rel_p[2] + rel_v[2] * t_eval), 2)
                raw_conflicts.append((i, j, breach_now, round(t_eval, 2), h_dist, v_dist))
                adjacency.setdefault(i, set()).add(j)
                adjacency.setdefault(j, set()).add(i)

    if not raw_conflicts:
        return FleetDeconflictionResult(status="CLEAR", conflicts=[], altitude_assignments={})

    min_alt_m = min(_FLEET_MIN_ALT_M, airspace.max_altitude_m)
    max_alt_m = airspace.max_altitude_m
    available_span = max(0.0, max_alt_m - min_alt_m)

    altitude_assignments: dict[str, float] = {}
    component_safe: dict[str, bool] = {}
    component_constraint_reason: dict[str, str] = {}
    visited: set[int] = set()
    for start_idx in sorted(adjacency):
        if start_idx in visited:
            continue
        component: list[int] = []
        stack = [start_idx]
        visited.add(start_idx)
        while stack:
            cur = stack.pop()
            component.append(cur)
            for nxt in adjacency[cur]:
                if nxt not in visited:
                    visited.add(nxt)
                    stack.append(nxt)

        component_set = set(component)
        sorted_members = sorted(
            (drones[idx] for idx in component),
            key=lambda d: (d.pose.alt_m, d.drone_id),
        )
        other_drones = [
            (drones[idx], altitude_assignments.get(drones[idx].drone_id, drones[idx].pose.alt_m))
            for idx in range(len(drones))
            if idx not in component_set
        ]
        k = len(sorted_members)
        required_span = (k - 1) * vertical_sep_m

        assigned_layers: list[float] | None = None
        if required_span <= available_span + 1e-9:
            max_base = max_alt_m - required_span
            preferred_base = min(max(sorted_members[0].pose.alt_m, min_alt_m), max_base)
            raw_bases: list[float] = [preferred_base]
            for member in sorted_members:
                for rank in range(k):
                    raw_bases.append(member.pose.alt_m - rank * vertical_sep_m)
            for mult in (-2, -1, 1, 2):
                raw_bases.append(preferred_base + mult * vertical_sep_m)
            raw_bases.extend([min_alt_m, max_base])
            grid_alt = min_alt_m
            while grid_alt <= max_base + 1e-9:
                raw_bases.append(grid_alt)
                grid_alt += 5.0

            seen_bases: set[float] = set()
            valid_bases: list[float] = []
            for base in raw_bases:
                clamped = round(min(max_base, max(min_alt_m, base)), 2)
                if clamped not in seen_bases:
                    seen_bases.add(clamped)
                    valid_bases.append(clamped)

            pref_rounded = round(preferred_base, 2)
            other_bases = sorted(
                (b for b in valid_bases if b != pref_rounded),
                key=lambda b: (
                    sum(
                        abs(round(b + r * vertical_sep_m, 2) - m.pose.alt_m)
                        for r, m in enumerate(sorted_members)
                    ),
                    abs(b - pref_rounded),
                ),
            )
            ordered_bases = [pref_rounded, *other_bases]

            for base_alt in ordered_bases:
                layers = [
                    round(min(max_alt_m, max(min_alt_m, base_alt + r * vertical_sep_m)), 2)
                    for r in range(k)
                ]
                feasible = [
                    [
                        _is_fleet_layer_safe(
                            airspace=airspace,
                            drone=member,
                            cand_alt=layer,
                            other_drones=other_drones,
                            horizontal_sep_m=horizontal_sep_m,
                            vertical_sep_m=vertical_sep_m,
                            lookahead_s=lookahead_s,
                        )
                        for layer in layers
                    ]
                    for member in sorted_members
                ]
                matched = _match_component_layers(sorted_members, layers, feasible)
                if matched is not None:
                    assigned_layers = matched
                    break

        if assigned_layers is not None:
            for member, alt in zip(sorted_members, assigned_layers, strict=True):
                altitude_assignments[member.drone_id] = alt
                component_safe[member.drone_id] = True
        else:
            if required_span > available_span + 1e-9:
                step = available_span / (k - 1) if k > 1 else 0.0
                for rank, drone in enumerate(sorted_members):
                    assigned = round(min(max_alt_m, max(min_alt_m, min_alt_m + rank * step)), 2)
                    altitude_assignments[drone.drone_id] = assigned
                    component_safe[drone.drone_id] = False
                    component_constraint_reason[drone.drone_id] = (
                        f"site ceiling {max_alt_m:.1f}m prevents full {vertical_sep_m:.1f}m separation"
                    )
            else:
                for drone in sorted_members:
                    assigned = round(min(max_alt_m, max(min_alt_m, drone.pose.alt_m)), 2)
                    altitude_assignments[drone.drone_id] = assigned
                    component_safe[drone.drone_id] = False
                    component_constraint_reason[drone.drone_id] = (
                        "no NFZ- and fleet-traffic-safe vertical separation layer exists"
                    )

    conflicts: list[FleetConflict] = []
    for i, j, breach_now, t_eval, h_dist, v_dist in raw_conflicts:
        a = drones[i]
        b = drones[j]
        alt_a = altitude_assignments[a.drone_id]
        alt_b = altitude_assignments[b.drone_id]
        layers_safe = component_safe.get(a.drone_id, False) and component_safe.get(
            b.drone_id, False
        )
        sep_ok = layers_safe and abs(alt_a - alt_b) >= vertical_sep_m - 1e-2
        action: Literal["ALTITUDE_STRATIFY", "HOLD_YIELD"] = (
            "ALTITUDE_STRATIFY" if sep_ok else "HOLD_YIELD"
        )
        timing_desc = "active separation breach" if breach_now else f"CPA breach in {t_eval:.1f}s"
        if sep_ok:
            reason = (
                f"SOP-050 fleet conflict ({timing_desc}, horiz {h_dist:.1f}m <= {horizontal_sep_m:.1f}m, "
                f"vert {v_dist:.1f}m <= {vertical_sep_m:.1f}m): stratify {a.drone_id} ({a.dock_id}) to "
                f"{alt_a:.1f}m and {b.drone_id} ({b.dock_id}) to {alt_b:.1f}m AGL"
            )
        else:
            constraint_desc = component_constraint_reason.get(
                a.drone_id,
                f"site ceiling {max_alt_m:.1f}m prevents full {vertical_sep_m:.1f}m separation",
            )
            reason = (
                f"SOP-050 fleet conflict ({timing_desc}, horiz {h_dist:.1f}m <= {horizontal_sep_m:.1f}m, "
                f"vert {v_dist:.1f}m <= {vertical_sep_m:.1f}m): {constraint_desc}; "
                f"assign {alt_a:.1f}m/{alt_b:.1f}m and hold/yield"
            )
        conflicts.append(
            FleetConflict(
                drone_a_id=a.drone_id,
                drone_b_id=b.drone_id,
                horizontal_dist_m=h_dist,
                vertical_dist_m=v_dist,
                recommended_action=action,
                assigned_alt_a_m=alt_a,
                assigned_alt_b_m=alt_b,
                reason=reason,
            )
        )

    return FleetDeconflictionResult(
        status="DECONFLICTING",
        conflicts=conflicts,
        altitude_assignments=altitude_assignments,
    )
