"""Collision-free ENU Visibility Graph + A* 3D flight path planner around No-Fly Zones."""

from __future__ import annotations

import heapq
import math

from drone_ops.flight.airspace import (
    Point2D,
    bearing_deg,
    enu_to_latlon,
    haversine_m,
    inflate_polygon_enu,
    latlon_to_enu,
    min_distance_segment_to_polygon,
    point_in_polygon_2d,
    polygon_to_enu,
    segment_inside_polygon,
    segment_intersects_polygon,
)
from drone_ops.models import FlightPlan, GeoPoint, NoFlyZone, Waypoint


def _dist(a: Point2D, b: Point2D) -> float:
    return math.hypot(b[0] - a[0], b[1] - a[1])


def _astar_path(
    nodes: list[Point2D],
    adj: dict[int, list[tuple[int, float]]],
    start_idx: int = 0,
    goal_idx: int = 1,
) -> list[int] | None:
    """Deterministic A* shortest path on a 2D visibility graph."""
    goal = nodes[goal_idx]
    open_heap: list[tuple[float, int]] = [(0.0, start_idx)]
    came_from: dict[int, int] = {}
    g_score: dict[int, float] = {start_idx: 0.0}
    closed: set[int] = set()

    while open_heap:
        _, curr = heapq.heappop(open_heap)
        if curr == goal_idx:
            path = [curr]
            while curr in came_from:
                curr = came_from[curr]
                path.append(curr)
            path.reverse()
            return path
        if curr in closed:
            continue
        closed.add(curr)

        for nxt, weight in adj.get(curr, []):
            if nxt in closed:
                continue
            tentative = g_score[curr] + weight
            if tentative < g_score.get(nxt, float("inf")):
                came_from[nxt] = curr
                g_score[nxt] = tentative
                h = _dist(nodes[nxt], goal)
                heapq.heappush(open_heap, (tentative + h, nxt))
    return None


def _build_visibility_and_route(
    origin_enu: Point2D,
    target_enu: Point2D,
    perimeter_enu: list[Point2D],
    obstacle_polys: list[list[Point2D]],
    vertex_polys: list[list[Point2D]],
) -> list[Point2D] | None:
    nodes: list[Point2D] = [origin_enu, target_enu]
    for vpoly in vertex_polys:
        for pt in vpoly:
            if not point_in_polygon_2d(pt, perimeter_enu):
                continue
            if any(point_in_polygon_2d(pt, obs) for obs in obstacle_polys):
                continue
            nodes.append(pt)

    adj: dict[int, list[tuple[int, float]]] = {i: [] for i in range(len(nodes))}
    for i in range(len(nodes)):
        for j in range(i + 1, len(nodes)):
            u, v = nodes[i], nodes[j]
            if not segment_inside_polygon(u, v, perimeter_enu):
                continue
            if any(segment_intersects_polygon(u, v, obs) for obs in obstacle_polys):
                continue
            w = _dist(u, v)
            adj[i].append((j, w))
            adj[j].append((i, w))

    indices = _astar_path(nodes, adj, 0, 1)
    if indices is None:
        return None
    return [nodes[idx] for idx in indices]


def plan_collision_free_route(
    origin: GeoPoint,
    target: GeoPoint,
    inspection_alt_m: float,
    perimeter: list[GeoPoint],
    nfzs: list[NoFlyZone],
    cruise_speed_mps: float = 10.0,
    max_overflight_alt_m: float | None = None,
) -> FlightPlan:
    """Compute an obstacle-avoiding 3D outbound & RTH flight plan in local ENU meters."""
    direct_m = haversine_m(origin.lat, origin.lon, target.lat, target.lon)
    origin_enu = (0.0, 0.0)
    target_enu = latlon_to_enu(target.lat, target.lon, origin.lat, origin.lon)
    perimeter_enu = polygon_to_enu(perimeter, origin.lat, origin.lon)

    if not point_in_polygon_2d(target_enu, perimeter_enu):
        return FlightPlan(
            direct_distance_m=direct_m,
            routed_distance_m=0.0,
            total_roundtrip_m=0.0,
            valid=False,
            reason="Target coordinate is outside approved site perimeter.",
        )

    active_nfzs = [
        n for n in nfzs if n.min_alt_m <= inspection_alt_m <= n.max_alt_m
    ]
    raw_polys = [polygon_to_enu(n.polygon, origin.lat, origin.lon) for n in active_nfzs]
    inflated_polys = [
        inflate_polygon_enu(raw, max(2.0, n.buffer_m))
        for raw, n in zip(raw_polys, active_nfzs, strict=True)
    ]
    vertex_polys = [
        inflate_polygon_enu(raw, max(4.0, n.buffer_m + 3.0))
        for raw, n in zip(raw_polys, active_nfzs, strict=True)
    ]

    for nfz, raw in zip(active_nfzs, raw_polys, strict=True):
        if point_in_polygon_2d(target_enu, raw):
            return FlightPlan(
                direct_distance_m=direct_m,
                routed_distance_m=0.0,
                total_roundtrip_m=0.0,
                valid=False,
                reason=f"Target is inside restricted airspace '{nfz.name}' ({nfz.nfz_id}).",
            )

    def _try_overflight_3d() -> FlightPlan | None:
        if max_overflight_alt_m is None or not segment_inside_polygon(origin_enu, target_enu, perimeter_enu):
            return None
        blocking = [
            nfz
            for nfz, inf_poly in zip(active_nfzs, inflated_polys, strict=True)
            if segment_intersects_polygon(origin_enu, target_enu, inf_poly)
        ]
        if not blocking:
            return None
        needed_alt = round(max(n.max_alt_m for n in blocking) + 10.0, 1)
        if needed_alt > max_overflight_alt_m or needed_alt <= inspection_alt_m:
            return None
        high_nfzs = [n for n in nfzs if n.min_alt_m <= needed_alt <= n.max_alt_m]
        for n in high_nfzs:
            high_poly = inflate_polygon_enu(polygon_to_enu(n.polygon, origin.lat, origin.lon), max(2.0, n.buffer_m))
            if segment_intersects_polygon(origin_enu, target_enu, high_poly):
                return None

        hdg_out = bearing_deg(origin.lat, origin.lon, target.lat, target.lon)
        hdg_rth = bearing_deg(target.lat, target.lon, origin.lat, origin.lon)
        avoided = [n.nfz_id for n in blocking]
        wps = [
            Waypoint(
                seq=1,
                lat=origin.lat,
                lon=origin.lon,
                alt_m=needed_alt,
                speed_mps=round(cruise_speed_mps, 1),
                action="TAKEOFF",
                gimbal_pitch_deg=-30.0,
                heading_deg=hdg_out,
            ),
            Waypoint(
                seq=2,
                lat=target.lat,
                lon=target.lon,
                alt_m=needed_alt,
                speed_mps=round(cruise_speed_mps, 1),
                action="WAYPOINT",
                gimbal_pitch_deg=-35.0,
                heading_deg=hdg_out,
            ),
            Waypoint(
                seq=3,
                lat=target.lat,
                lon=target.lon,
                alt_m=round(inspection_alt_m, 1),
                speed_mps=0.0,
                action="INSPECT",
                gimbal_pitch_deg=-45.0,
                heading_deg=hdg_out,
            ),
        ]
        rth_wps = [
            Waypoint(
                seq=1,
                lat=target.lat,
                lon=target.lon,
                alt_m=needed_alt,
                speed_mps=round(cruise_speed_mps, 1),
                action="WAYPOINT",
                gimbal_pitch_deg=-20.0,
                heading_deg=hdg_rth,
            ),
            Waypoint(
                seq=2,
                lat=origin.lat,
                lon=origin.lon,
                alt_m=needed_alt,
                speed_mps=round(cruise_speed_mps, 1),
                action="RTH",
                gimbal_pitch_deg=-20.0,
                heading_deg=hdg_rth,
            ),
            Waypoint(
                seq=3,
                lat=origin.lat,
                lon=origin.lon,
                alt_m=0.0,
                speed_mps=0.0,
                action="LAND",
                gimbal_pitch_deg=-90.0,
                heading_deg=0.0,
            ),
        ]
        return FlightPlan(
            waypoints=wps,
            rth_waypoints=rth_wps,
            direct_distance_m=direct_m,
            routed_distance_m=direct_m,
            total_roundtrip_m=round(direct_m * 2.0, 2),
            detour_applied=True,
            avoided_nfz_ids=avoided,
            min_nfz_clearance_m=10.0,
            valid=True,
            reason=(
                f"3D altitude overflight at {needed_alt:.1f}m AGL clearing {', '.join(avoided)} "
                f"ceiling ({direct_m:.1f}m direct)."
            ),
        )

    # Check if direct straight-line route is completely clear of inflated NFZs
    direct_clear = segment_inside_polygon(origin_enu, target_enu, perimeter_enu) and not any(
        segment_intersects_polygon(origin_enu, target_enu, poly) for poly in inflated_polys
    )

    if direct_clear:
        enu_path = [origin_enu, target_enu]
        detour_applied = False
        avoided_ids: list[str] = []
    else:
        # First attempt strict buffer-respecting A* visibility path
        enu_path = _build_visibility_and_route(
            origin_enu,
            target_enu,
            perimeter_enu,
            inflated_polys,
            vertex_polys,
        )
        # Per-NFZ buffer relaxation ONLY for NFZs whose buffer touches origin or target
        if enu_path is None:
            relaxed_obstacles: list[list[Point2D]] = []
            relaxed_vertices: list[list[Point2D]] = []
            for raw, inf_poly, vtx_poly in zip(raw_polys, inflated_polys, vertex_polys, strict=True):
                touches_endpoint = (
                    point_in_polygon_2d(origin_enu, inf_poly)
                    or point_in_polygon_2d(target_enu, inf_poly)
                )
                if touches_endpoint:
                    relaxed_obstacles.append(inflate_polygon_enu(raw, 2.0))
                    relaxed_vertices.append(inflate_polygon_enu(raw, 4.0))
                else:
                    relaxed_obstacles.append(inf_poly)
                    relaxed_vertices.append(vtx_poly)
            enu_path = _build_visibility_and_route(
                origin_enu,
                target_enu,
                perimeter_enu,
                relaxed_obstacles,
                relaxed_vertices,
            )

        if enu_path is None:
            overflight = _try_overflight_3d()
            if overflight is not None:
                return overflight
            return FlightPlan(
                direct_distance_m=direct_m,
                routed_distance_m=0.0,
                total_roundtrip_m=0.0,
                valid=False,
                reason="No collision-free corridor exists around No-Fly Zones within site perimeter.",
            )

        routed_candidate = sum(
            _dist(enu_path[i], enu_path[i + 1]) for i in range(len(enu_path) - 1)
        )
        if max_overflight_alt_m is not None and direct_m > 1.0 and routed_candidate > direct_m * 1.4:
            overflight = _try_overflight_3d()
            if overflight is not None:
                return overflight

        detour_applied = len(enu_path) > 2
        avoided_ids = [
            nfz.nfz_id
            for nfz, inf_poly in zip(active_nfzs, inflated_polys, strict=True)
            if segment_intersects_polygon(origin_enu, target_enu, inf_poly)
        ]

    # Convert ENU polyline to GPS waypoints
    gps_pts = [enu_to_latlon(x, y, origin.lat, origin.lon) for x, y in enu_path]
    routed_m = 0.0
    for i in range(len(enu_path) - 1):
        routed_m += _dist(enu_path[i], enu_path[i + 1])
    routed_m = round(routed_m, 2)

    waypoints: list[Waypoint] = []
    # Takeoff at dock
    init_hdg = (
        bearing_deg(gps_pts[0][0], gps_pts[0][1], gps_pts[1][0], gps_pts[1][1])
        if len(gps_pts) > 1
        else 0.0
    )
    waypoints.append(
        Waypoint(
            seq=1,
            lat=origin.lat,
            lon=origin.lon,
            alt_m=round(inspection_alt_m, 1),
            speed_mps=round(cruise_speed_mps, 1),
            action="TAKEOFF",
            gimbal_pitch_deg=-30.0,
            heading_deg=init_hdg,
        )
    )
    for idx in range(1, len(gps_pts)):
        lat, lon = gps_pts[idx]
        prev_lat, prev_lon = gps_pts[idx - 1]
        hdg = bearing_deg(prev_lat, prev_lon, lat, lon)
        is_last = idx == len(gps_pts) - 1
        waypoints.append(
            Waypoint(
                seq=idx + 1,
                lat=lat,
                lon=lon,
                alt_m=round(inspection_alt_m, 1),
                speed_mps=0.0 if is_last else round(cruise_speed_mps, 1),
                action="INSPECT" if is_last else "WAYPOINT",
                gimbal_pitch_deg=-45.0 if is_last else -25.0,
                heading_deg=hdg,
            )
        )

    # Mirrored collision-free RTH waypoints
    rth_waypoints: list[Waypoint] = []
    rev_pts = list(reversed(gps_pts))
    seq_rth = 1
    for idx in range(1, len(rev_pts)):
        lat, lon = rev_pts[idx]
        prev_lat, prev_lon = rev_pts[idx - 1]
        hdg = bearing_deg(prev_lat, prev_lon, lat, lon)
        is_home = idx == len(rev_pts) - 1
        rth_waypoints.append(
            Waypoint(
                seq=seq_rth,
                lat=lat,
                lon=lon,
                alt_m=round(inspection_alt_m, 1),
                speed_mps=round(cruise_speed_mps, 1),
                action="RTH" if is_home else "WAYPOINT",
                gimbal_pitch_deg=-20.0,
                heading_deg=hdg,
            )
        )
        seq_rth += 1
    rth_waypoints.append(
        Waypoint(
            seq=seq_rth,
            lat=origin.lat,
            lon=origin.lon,
            alt_m=0.0,
            speed_mps=0.0,
            action="LAND",
            gimbal_pitch_deg=-90.0,
            heading_deg=0.0,
        )
    )

    # Hard post-condition clearance calculation against all active raw NFZs
    min_clearance = 9999.0
    if raw_polys:
        for i in range(len(enu_path) - 1):
            for raw in raw_polys:
                c = min_distance_segment_to_polygon(enu_path[i], enu_path[i + 1], raw)
                min_clearance = min(min_clearance, c)
    min_clearance = round(min_clearance, 2)

    reason = (
        f"Collision-free A* detour around {', '.join(avoided_ids)} "
        f"(+{max(0.0, round(routed_m - direct_m, 1))}m, min clearance {min_clearance:.1f}m)."
        if detour_applied
        else (
            f"Direct corridor clear ({routed_m:.1f}m, min NFZ clearance {min_clearance:.1f}m)."
            if raw_polys
            else f"Direct corridor clear ({routed_m:.1f}m)."
        )
    )

    return FlightPlan(
        waypoints=waypoints,
        rth_waypoints=rth_waypoints,
        direct_distance_m=direct_m,
        routed_distance_m=routed_m,
        total_roundtrip_m=round(routed_m * 2.0, 2),
        detour_applied=detour_applied,
        avoided_nfz_ids=avoided_ids,
        min_nfz_clearance_m=min_clearance,
        valid=True,
        reason=reason,
    )
