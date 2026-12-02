"""Standards-compliant mission plan exporters: QGroundControl .plan, MAVLink WPL 110, GeoJSON."""

from __future__ import annotations

from typing import Any

from drone_ops.models import MissionRecord, SiteProfile


def export_qgc_plan(mission: MissionRecord, site: SiteProfile) -> dict[str, Any]:
    """Export mission waypoints & geofences in QGroundControl `.plan` JSON format."""
    items: list[dict[str, Any]] = []
    do_jump_id = 1

    wps = list(mission.flight_plan.waypoints) if mission.flight_plan else []
    rth_wps = list(mission.flight_plan.rth_waypoints) if mission.flight_plan else []

    for wp in wps:
        cmd = 22 if wp.action == "TAKEOFF" else 16
        items.append(
            {
                "AMSLAltAboveTerrain": None,
                "Altitude": wp.alt_m,
                "AltitudeMode": 1,
                "autoContinue": True,
                "command": cmd,
                "doJumpId": do_jump_id,
                "frame": 3,
                "params": [
                    0 if cmd == 16 else 15,
                    2 if wp.action == "INSPECT" else 0,
                    0,
                    wp.heading_deg,
                    wp.lat,
                    wp.lon,
                    wp.alt_m,
                ],
                "type": "SimpleItem",
            }
        )
        do_jump_id += 1
        if wp.action == "INSPECT":
            # MAV_CMD_DO_MOUNT_CONTROL = 205
            items.append(
                {
                    "autoContinue": True,
                    "command": 205,
                    "doJumpId": do_jump_id,
                    "frame": 2,
                    "params": [wp.gimbal_pitch_deg, 0, 0, 0, 0, 0, 2],
                    "type": "SimpleItem",
                }
            )
            do_jump_id += 1

    for wp in rth_wps:
        if wp.action in ("RTH", "LAND"):
            continue
        items.append(
            {
                "AMSLAltAboveTerrain": None,
                "Altitude": wp.alt_m,
                "AltitudeMode": 1,
                "autoContinue": True,
                "command": 16,
                "doJumpId": do_jump_id,
                "frame": 3,
                "params": [0, 0, 0, wp.heading_deg, wp.lat, wp.lon, wp.alt_m],
                "type": "SimpleItem",
            }
        )
        do_jump_id += 1

    # MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
    items.append(
        {
            "autoContinue": True,
            "command": 20,
            "doJumpId": do_jump_id,
            "frame": 2,
            "params": [0, 0, 0, 0, 0, 0, 0],
            "type": "SimpleItem",
        }
    )

    polygons: list[dict[str, Any]] = [
        {
            "inclusion": True,
            "polygon": [[p.lat, p.lon] for p in site.perimeter],
            "version": 1,
        }
    ]
    for nfz in site.no_fly_zones:
        polygons.append(
            {
                "inclusion": False,
                "polygon": [[p.lat, p.lon] for p in nfz.polygon],
                "version": 1,
            }
        )

    return {
        "fileType": "Plan",
        "version": 1,
        "groundStation": "DroneOps-X2",
        "mission": {
            "cruiseSpeed": site.airframe.cruise_speed_mps,
            "firmwareType": 12,
            "globalPlanAltitudeMode": 1,
            "hoverSpeed": 5,
            "items": items,
            "plannedHomePosition": [site.dock_home.lat, site.dock_home.lon, 0],
            "vehicleType": 2,
            "version": 2,
        },
        "geoFence": {
            "circles": [],
            "polygons": polygons,
            "version": 2,
        },
        "rallyPoints": {"points": [], "version": 2},
        "metadata": {
            "mission_id": mission.mission_id,
            "site_id": site.site_id,
            "audit_sha256": mission.audit_sha256,
        },
    }


def export_mavlink_waypoints(mission: MissionRecord) -> str:
    """Export mission in MAVLink QGC WPL 110 tab-delimited waypoint format."""
    lines = ["QGC WPL 110"]
    wps = list(mission.flight_plan.waypoints) if mission.flight_plan else []
    rth_wps = list(mission.flight_plan.rth_waypoints) if mission.flight_plan else []
    seq = 0

    # Seq 0: Home position
    if wps:
        home = wps[0]
        lines.append(
            f"{seq}\t1\t0\t16\t0\t0\t0\t0\t{home.lat:.7f}\t{home.lon:.7f}\t0.00\t1"
        )
        seq += 1

    for wp in wps:
        cmd = 22 if wp.action == "TAKEOFF" else 16
        hold = 5 if wp.action == "INSPECT" else 0
        lines.append(
            f"{seq}\t0\t3\t{cmd}\t{hold}\t2\t0\t{wp.heading_deg:.1f}\t{wp.lat:.7f}\t{wp.lon:.7f}\t{wp.alt_m:.2f}\t1"
        )
        seq += 1

    for wp in rth_wps:
        if wp.action == "LAND":
            cmd = 21
        elif wp.action == "RTH":
            cmd = 20
        else:
            cmd = 16
        lines.append(
            f"{seq}\t0\t3\t{cmd}\t0\t2\t0\t{wp.heading_deg:.1f}\t{wp.lat:.7f}\t{wp.lon:.7f}\t{wp.alt_m:.2f}\t1"
        )
        seq += 1

    return "\n".join(lines) + "\n"


def export_geojson(site: SiteProfile, mission: MissionRecord | None = None) -> dict[str, Any]:
    """Export site perimeter, No-Fly Zones, dock, and optional mission flight path as RFC 7946 GeoJSON."""
    features: list[dict[str, Any]] = []

    perim_coords = [[p.lon, p.lat] for p in site.perimeter]
    if perim_coords:
        perim_coords.append(perim_coords[0])
    features.append(
        {
            "type": "Feature",
            "properties": {"kind": "site_perimeter", "site_id": site.site_id, "name": site.name},
            "geometry": {"type": "Polygon", "coordinates": [perim_coords]},
        }
    )

    for nfz in site.no_fly_zones:
        coords = [[p.lon, p.lat] for p in nfz.polygon]
        if coords:
            coords.append(coords[0])
        features.append(
            {
                "type": "Feature",
                "properties": {
                    "kind": "no_fly_zone",
                    "nfz_id": nfz.nfz_id,
                    "name": nfz.name,
                    "buffer_m": nfz.buffer_m,
                    "min_alt_m": nfz.min_alt_m,
                    "max_alt_m": nfz.max_alt_m,
                },
                "geometry": {"type": "Polygon", "coordinates": [coords]},
            }
        )

    features.append(
        {
            "type": "Feature",
            "properties": {"kind": "dock_home", "dock_id": site.dock_id, "drone_id": site.drone_id},
            "geometry": {"type": "Point", "coordinates": [site.dock_home.lon, site.dock_home.lat]},
        }
    )

    if mission and mission.flight_plan and mission.flight_plan.waypoints:
        route_coords = [[wp.lon, wp.lat, wp.alt_m] for wp in mission.flight_plan.waypoints]
        features.append(
            {
                "type": "Feature",
                "properties": {
                    "kind": "outbound_route",
                    "mission_id": mission.mission_id,
                    "detour_applied": mission.flight_plan.detour_applied,
                    "routed_distance_m": mission.flight_plan.routed_distance_m,
                },
                "geometry": {"type": "LineString", "coordinates": route_coords},
            }
        )
        for wp in mission.flight_plan.waypoints:
            features.append(
                {
                    "type": "Feature",
                    "properties": {
                        "kind": "waypoint",
                        "seq": wp.seq,
                        "action": wp.action,
                        "alt_m": wp.alt_m,
                    },
                    "geometry": {"type": "Point", "coordinates": [wp.lon, wp.lat, wp.alt_m]},
                }
            )

    return {"type": "FeatureCollection", "features": features}
