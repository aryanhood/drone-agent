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
    segment_intersects_polygon_2d,
)
from dynamic_envelope.models import (
    AirspaceConfig,
    AvoidanceDecision,
    DronePose,
    EnvelopeState,
    GeoPoint,
    ObstacleTrack,
)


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

    for i in range(steps + 1):
        t = i / steps
        pt_enu = (
            start_enu[0] + t * (end_enu[0] - start_enu[0]),
            start_enu[1] + t * (end_enu[1] - start_enu[1]),
        )
        if not point_in_polygon_2d(pt_enu, perim_enu):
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


def _select_constrained_avoidance(
    airspace: AirspaceConfig,
    pose: DronePose,
    primary_threat: ObstacleTrack,
    safety_radius_m: float,
    all_tracks: Sequence[ObstacleTrack] = (),
    cpa_horizon_s: float = 15.0,
) -> AvoidanceDecision:
    theta = math.radians(pose.heading_deg)
    right_e, right_n = math.cos(theta), -math.sin(theta)
    lateral_step_m = 16.0
    vertical_step_m = 10.0

    tracks_to_check = list(all_tracks) if all_tracks else [primary_threat]
    if all(t.track_id != primary_threat.track_id for t in tracks_to_check):
        tracks_to_check.append(primary_threat)

    track_kinematics: list[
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
        ]
    ] = []
    for obs in tracks_to_check:
        obs_e, obs_n = latlon_to_enu(obs.lat, obs.lon, pose.lat, pose.lon)
        obs_u = obs.alt_m - pose.alt_m
        rel_v = (obs.vx_mps - pose.vx_mps, obs.vy_mps - pose.vy_mps, obs.vz_mps - pose.vz_mps)
        orig_dist = math.sqrt(obs_e * obs_e + obs_n * obs_n + obs_u * obs_u)
        orig_t_cpa, orig_d_cpa = compute_4d_cpa(
            (obs_e, obs_n, obs_u), rel_v, horizon_s=cpa_horizon_s
        )
        req_clearance = safety_radius_m + obs.radius_m
        track_kinematics.append(
            (obs, obs_e, obs_n, obs_u, rel_v, orig_dist, orig_t_cpa, orig_d_cpa, req_clearance)
        )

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
            obs_req,
        ) in track_kinematics:
            post_rel_p = (obs_e - off_e, obs_n - off_n, obs_u - off_alt)
            post_dist = math.sqrt(post_rel_p[0] ** 2 + post_rel_p[1] ** 2 + post_rel_p[2] ** 2)
            _, post_d_cpa = compute_4d_cpa(post_rel_p, rel_v, horizon_s=cpa_horizon_s)

            if post_dist < obs_req or post_d_cpa < obs_req:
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

    battery_ok = (pose.battery_pct - 0.15) >= reserve_pct
    hold_geofence_ok = is_point_geofence_safe(airspace, pose.lat, pose.lon, pose.alt_m)
    hold_reason = (
        f"Hover yield for {primary_threat.label}: lateral/vertical paths constrained by geofence, clearance, or battery"
        if hold_geofence_ok
        else f"Hover yield for {primary_threat.label}: current pose violates geofence/altitude limits and no safe detour exists"
    )
    return AvoidanceDecision(
        action="HOLD_YIELD",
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
) -> EnvelopeState:
    """Evaluate ego-centric moving safety square, 4D CPA/TTC, and constrained avoidance."""
    if not math.isfinite(half_width_m) or half_width_m <= 0.0:
        raise ValueError("half_width_m must be a finite number > 0")
    if not math.isfinite(half_height_m) or half_height_m <= 0.0:
        raise ValueError("half_height_m must be a finite number > 0")
    if not math.isfinite(safety_radius_m) or safety_radius_m <= 0.0:
        raise ValueError("safety_radius_m must be a finite number > 0")
    if not math.isfinite(threat_horizon_s) or threat_horizon_s <= 0.0:
        raise ValueError("threat_horizon_s must be a finite number > 0")

    corners = build_envelope_corners(
        pose.lat, pose.lon, half_width_m=half_width_m, heading_deg=pose.heading_deg
    )
    theta = math.radians(pose.heading_deg)
    fwd_e, fwd_n = math.sin(theta), math.cos(theta)
    right_e, right_n = math.cos(theta), -math.sin(theta)
    cpa_horizon_s = max(15.0, threat_horizon_s)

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
        t_cpa, d_cpa = compute_4d_cpa((e_m, n_m, u_m), rel_v, horizon_s=cpa_horizon_s)
        collision_threshold = safety_radius_m + obs.radius_m
        if dist_m <= collision_threshold:
            ttc: float | None = 0.0
        elif d_cpa <= collision_threshold and t_cpa <= threat_horizon_s:
            ttc = t_cpa
        else:
            ttc = None

        dt_pred = min(max(t_cpa, 1.5), 6.0)
        pred_lat, pred_lon = enu_to_latlon(
            obs.vx_mps * dt_pred, obs.vy_mps * dt_pred, obs.lat, obs.lon
        )
        pred_alt = round(max(0.0, obs.alt_m + obs.vz_mps * dt_pred), 2)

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
            all_tracks=evaluated,
            cpa_horizon_s=cpa_horizon_s,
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
        heading_deg=round(pose.heading_deg % 360.0, 1) % 360.0,
        corners=corners,
        active_sensors=sorted(sensors_used),
        status=status,
        tracks=evaluated,
        avoidance=avoidance,
    )
