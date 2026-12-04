"""4D Closest Point of Approach (CPA/TTC) and geofence/battery-constrained avoidance solver."""

from __future__ import annotations

import math
from collections.abc import Sequence
from typing import Literal

from dynamic_envelope.geometry import (
    build_envelope_corners,
    enu_to_latlon,
    inflate_polygon_enu,
    latlon_to_enu,
    point_in_polygon_2d,
    polygon_to_enu,
)
from dynamic_envelope.models import (
    AirspaceConfig,
    AvoidanceDecision,
    DronePose,
    EnvelopeState,
    ObstacleTrack,
)


def compute_4d_cpa(
    rel_p: tuple[float, float, float],
    rel_v: tuple[float, float, float],
    horizon_s: float = 15.0,
) -> tuple[float, float]:
    """Compute analytic 3D Time to Closest Point of Approach (t_cpa) and distance (d_cpa)."""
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
    """Return True if candidate coordinate lies inside perimeter and outside active buffered NFZs."""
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


def _select_constrained_avoidance(
    airspace: AirspaceConfig,
    pose: DronePose,
    primary_threat: ObstacleTrack,
    safety_radius_m: float,
) -> AvoidanceDecision:
    theta = math.radians(pose.heading_deg)
    right_e, right_n = math.cos(theta), -math.sin(theta)
    lateral_step_m = 16.0
    vertical_step_m = 10.0

    obs_e, obs_n = latlon_to_enu(primary_threat.lat, primary_threat.lon, pose.lat, pose.lon)
    obs_u = primary_threat.alt_m - pose.alt_m
    current_dist = math.sqrt(obs_e * obs_e + obs_n * obs_n + obs_u * obs_u)
    req_clearance = safety_radius_m + primary_threat.radius_m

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
            f"16m starboard detour clearing {primary_threat.label}",
        ),
        (
            "LATERAL_DETOUR_LEFT",
            -lateral_step_m * right_e,
            -lateral_step_m * right_n,
            0.0,
            0.25,
            f"16m port detour clearing {primary_threat.label}",
        ),
        (
            "VERTICAL_CLIMB",
            0.0,
            0.0,
            vertical_step_m,
            0.35,
            f"+10m vertical climb above {primary_threat.label}",
        ),
    ]

    reserve_pct = airspace.reserve_battery_pct
    for action, off_e, off_n, off_alt, extra_bat, label_reason in candidates:
        cand_alt = pose.alt_m + off_alt
        if cand_alt > airspace.max_altitude_m:
            continue
        if pose.battery_pct - extra_bat < reserve_pct:
            continue
        cand_lat, cand_lon = enu_to_latlon(off_e, off_n, pose.lat, pose.lon)
        if not is_point_geofence_safe(airspace, cand_lat, cand_lon, cand_alt):
            continue
        new_dist = math.sqrt((obs_e - off_e) ** 2 + (obs_n - off_n) ** 2 + (obs_u - off_alt) ** 2)
        if new_dist > current_dist or new_dist >= req_clearance:
            return AvoidanceDecision(
                action=action,
                triggered_by_track_id=primary_threat.track_id,
                offset_east_m=round(off_e, 2),
                offset_north_m=round(off_n, 2),
                offset_alt_m=round(off_alt, 2),
                geofence_safe=True,
                battery_safe=True,
                extra_battery_pct=extra_bat,
                reason=f"{label_reason} (TTC {primary_threat.ttc_s or 0.0:.1f}s)",
            )

    battery_ok = (pose.battery_pct - 0.15) >= reserve_pct
    return AvoidanceDecision(
        action="HOLD_YIELD",
        triggered_by_track_id=primary_threat.track_id,
        offset_east_m=0.0,
        offset_north_m=0.0,
        offset_alt_m=0.0,
        geofence_safe=True,
        battery_safe=battery_ok,
        extra_battery_pct=0.15 if battery_ok else 0.0,
        reason=(
            f"Hover yield for {primary_threat.label}: lateral/vertical paths constrained by geofence or battery"
        ),
    )


def evaluate_envelope(
    airspace: AirspaceConfig,
    pose: DronePose,
    obstacles: Sequence[ObstacleTrack] = (),
    half_width_m: float = 20.0,
    half_height_m: float = 15.0,
    safety_radius_m: float = 12.0,
    threat_horizon_s: float = 10.0,
) -> EnvelopeState:
    """Evaluate ego-centric moving safety square, 4D CPA/TTC, and constrained avoidance."""
    corners = build_envelope_corners(
        pose.lat, pose.lon, half_width_m=half_width_m, heading_deg=pose.heading_deg
    )
    theta = math.radians(pose.heading_deg)
    fwd_e, fwd_n = math.sin(theta), math.cos(theta)
    right_e, right_n = math.cos(theta), -math.sin(theta)

    evaluated: list[ObstacleTrack] = []
    sensors_used: set[str] = {"lidar_3d", "mmwave_radar", "adsb", "optical_depth"}

    for obs in obstacles:
        sensors_used.update(obs.sensor_sources)
        e_m, n_m = latlon_to_enu(obs.lat, obs.lon, pose.lat, pose.lon)
        u_m = obs.alt_m - pose.alt_m
        dist_m = round(math.sqrt(e_m * e_m + n_m * n_m + u_m * u_m), 2)

        body_fwd = e_m * fwd_e + n_m * fwd_n
        body_right = e_m * right_e + n_m * right_n
        inside = (
            abs(body_fwd) <= half_width_m
            and abs(body_right) <= half_width_m
            and abs(u_m) <= half_height_m
        )

        rel_v = (obs.vx_mps - pose.vx_mps, obs.vy_mps - pose.vy_mps, obs.vz_mps - pose.vz_mps)
        t_cpa, d_cpa = compute_4d_cpa((e_m, n_m, u_m), rel_v, horizon_s=15.0)
        collision_threshold = safety_radius_m + obs.radius_m
        ttc = t_cpa if (d_cpa <= collision_threshold and t_cpa <= threat_horizon_s) else None

        dt_pred = min(max(t_cpa, 1.5), 6.0)
        pred_lat, pred_lon = enu_to_latlon(
            obs.vx_mps * dt_pred, obs.vy_mps * dt_pred, obs.lat, obs.lon
        )
        pred_alt = round(max(1.0, obs.alt_m + obs.vz_mps * dt_pred), 2)

        threat: Literal["NONE", "MONITOR", "WARNING", "CRITICAL"] = "NONE"
        if (ttc is not None and ttc <= 6.0) or dist_m <= collision_threshold:
            threat = "CRITICAL"
        elif ttc is not None or inside:
            threat = "WARNING"
        elif dist_m <= half_width_m * 1.8:
            threat = "MONITOR"

        evaluated.append(
            obs.model_copy(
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
        )

    threat_rank = {"CRITICAL": 3, "WARNING": 2, "MONITOR": 1, "NONE": 0}
    avoid_candidates = [
        t
        for t in evaluated
        if t.threat_level == "CRITICAL"
        or (t.threat_level == "WARNING" and t.ttc_s is not None and t.ttc_s <= 8.0)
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
        )
        status: Literal["CLEAR", "TRACKING", "AVOIDING"] = "AVOIDING"
    elif any(t.inside_envelope or t.threat_level in {"WARNING", "MONITOR"} for t in evaluated):
        avoidance = AvoidanceDecision(
            action="NONE",
            reason="Tracking object near safety envelope; no collision course predicted",
        )
        status = "TRACKING"
    else:
        avoidance = AvoidanceDecision(action="NONE", reason="Envelope clear")
        status = "CLEAR"

    return EnvelopeState(
        half_width_m=half_width_m,
        half_height_m=half_height_m,
        heading_deg=round(pose.heading_deg % 360.0, 1),
        corners=corners,
        active_sensors=sorted(sensors_used),
        status=status,
        tracks=evaluated,
        avoidance=avoidance,
    )
