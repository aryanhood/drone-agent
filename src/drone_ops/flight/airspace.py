"""WGS84 <-> Local ENU geometry, polygon offsets, and exact collision checks."""

from __future__ import annotations

import math
from collections.abc import Sequence

from drone_ops.models import GeoPoint

EARTH_RADIUS_M = 6_371_000.0
Point2D = tuple[float, float]


def _to_pair(pt: GeoPoint | Point2D) -> Point2D:
    if isinstance(pt, GeoPoint):
        return (pt.lat, pt.lon)
    return (float(pt[0]), float(pt[1]))


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two WGS84 coordinates."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return round(2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a))), 2)


def bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Forward azimuth bearing in degrees [0, 360) from (lat1, lon1) to (lat2, lon2)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return round((math.degrees(math.atan2(y, x)) + 360.0) % 360.0, 1)


def latlon_to_enu(lat: float, lon: float, origin_lat: float, origin_lon: float) -> Point2D:
    """Project WGS84 (lat, lon) to local East-North meters centered at origin."""
    cos_lat0 = math.cos(math.radians(origin_lat))
    east_m = math.radians(lon - origin_lon) * cos_lat0 * EARTH_RADIUS_M
    north_m = math.radians(lat - origin_lat) * EARTH_RADIUS_M
    return (east_m, north_m)


def enu_to_latlon(east_m: float, north_m: float, origin_lat: float, origin_lon: float) -> Point2D:
    """Inverse project local East-North meters back to WGS84 (lat, lon)."""
    cos_lat0 = max(1e-6, math.cos(math.radians(origin_lat)))
    lat = origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = origin_lon + math.degrees(east_m / (EARTH_RADIUS_M * cos_lat0))
    return (round(lat, 7), round(lon, 7))


def polygon_to_enu(
    polygon: Sequence[GeoPoint | Point2D],
    origin_lat: float,
    origin_lon: float,
) -> list[Point2D]:
    """Convert a polygon of GeoPoints or (lat, lon) tuples into local ENU meters."""
    return [
        latlon_to_enu(p[0], p[1], origin_lat, origin_lon)
        for p in (_to_pair(pt) for pt in polygon)
    ]


def point_in_polygon(lat: float, lon: float, polygon: Sequence[GeoPoint | Point2D]) -> bool:
    """Ray-casting point-in-polygon check in (lat, lon) coordinates."""
    pts = [_to_pair(p) for p in polygon]
    return point_in_polygon_2d((lat, lon), pts)


def point_in_polygon_2d(pt: Point2D, polygon: Sequence[Point2D]) -> bool:
    """Ray-casting point-in-polygon check for generic 2D coordinates."""
    px, py = pt
    inside = False
    n = len(polygon)
    if n < 3:
        return False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if min_distance_point_to_segment(pt, (xi, yi), (xj, yj)) < 1e-9:
            return True
        intersect = ((yi > py) != (yj > py)) and (
            px < (xj - xi) * (py - yi) / ((yj - yi) or 1e-12) + xi
        )
        if intersect:
            inside = not inside
        j = i
    return inside


def _cross(o: Point2D, a: Point2D, b: Point2D) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _on_segment(p: Point2D, a: Point2D, b: Point2D, eps: float = 1e-9) -> bool:
    return (
        min(a[0], b[0]) - eps <= p[0] <= max(a[0], b[0]) + eps
        and min(a[1], b[1]) - eps <= p[1] <= max(a[1], b[1]) + eps
    )


def segments_intersect(a1: Point2D, a2: Point2D, b1: Point2D, b2: Point2D) -> bool:
    """Return True if closed 2D line segments a1-a2 and b1-b2 intersect."""
    d1 = _cross(b1, b2, a1)
    d2 = _cross(b1, b2, a2)
    d3 = _cross(a1, a2, b1)
    d4 = _cross(a1, a2, b2)

    eps = 1e-9
    if ((d1 > eps and d2 < -eps) or (d1 < -eps and d2 > eps)) and (
        (d3 > eps and d4 < -eps) or (d3 < -eps and d4 > eps)
    ):
        return True

    if abs(d1) <= eps and _on_segment(a1, b1, b2, eps):
        return True
    if abs(d2) <= eps and _on_segment(a2, b1, b2, eps):
        return True
    if abs(d3) <= eps and _on_segment(b1, a1, a2, eps):
        return True
    return bool(abs(d4) <= eps and _on_segment(b2, a1, a2, eps))


def min_distance_point_to_segment(p: Point2D, a: Point2D, b: Point2D) -> float:
    """Euclidean distance from point p to line segment a-b in meters."""
    abx = b[0] - a[0]
    aby = b[1] - a[1]
    len_sq = abx * abx + aby * aby
    if len_sq <= 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq))
    proj_x = a[0] + t * abx
    proj_y = a[1] + t * aby
    return math.hypot(p[0] - proj_x, p[1] - proj_y)


def segment_intersects_polygon(p1: Point2D, p2: Point2D, poly_enu: Sequence[Point2D]) -> bool:
    """Return True if segment p1-p2 enters or crosses poly_enu."""
    n = len(poly_enu)
    if n < 3:
        return False
    for t in (0.0, 0.25, 0.5, 0.75, 1.0):
        sample = (p1[0] + t * (p2[0] - p1[0]), p1[1] + t * (p2[1] - p1[1]))
        if point_in_polygon_2d(sample, poly_enu):
            return True
    for i in range(n):
        e1 = poly_enu[i]
        e2 = poly_enu[(i + 1) % n]
        if segments_intersect(p1, p2, e1, e2):
            return True
    return False


def segment_inside_polygon(p1: Point2D, p2: Point2D, perimeter_enu: Sequence[Point2D]) -> bool:
    """Return True if segment p1-p2 stays completely inside perimeter_enu (exact for concave polygons)."""
    n = len(perimeter_enu)
    if n < 3:
        return False
    if not point_in_polygon_2d(p1, perimeter_enu) or not point_in_polygon_2d(p2, perimeter_enu):
        return False

    dx = p2[0] - p1[0]
    dy = p2[1] - p1[1]
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return True

    t_cuts: list[float] = [0.0, 1.0]
    for i in range(n):
        e1 = perimeter_enu[i]
        e2 = perimeter_enu[(i + 1) % n]
        d1 = _cross(e1, e2, p1)
        d2 = _cross(e1, e2, p2)
        d3 = _cross(p1, p2, e1)
        d4 = _cross(p1, p2, e2)

        # Proper crossing strictly outside both endpoints immediately leaves polygon
        if ((d1 > 1e-6 and d2 < -1e-6) or (d1 < -1e-6 and d2 > 1e-6)) and (
            (d3 > 1e-6 and d4 < -1e-6) or (d3 < -1e-6 and d4 > 1e-6)
        ):
            return False

        # Collect parameter t where edge e1-e2 meets segment p1-p2 (vertices / collinear touches)
        if segments_intersect(p1, p2, e1, e2):
            denom = dx * (e2[1] - e1[1]) - dy * (e2[0] - e1[0])
            if abs(denom) > 1e-9:
                t = ((e1[0] - p1[0]) * (e2[1] - e1[1]) - (e1[1] - p1[1]) * (e2[0] - e1[0])) / denom
                if 0.0 <= t <= 1.0:
                    t_cuts.append(t)
            else:
                # Collinear: project edge endpoints onto segment p1-p2
                for vx, vy in (e1, e2):
                    t_proj = ((vx - p1[0]) * dx + (vy - p1[1]) * dy) / len_sq
                    if 0.0 <= t_proj <= 1.0:
                        t_cuts.append(t_proj)

    t_cuts.sort()
    dedup_t: list[float] = []
    for t in t_cuts:
        if not dedup_t or t - dedup_t[-1] > 1e-7:
            dedup_t.append(t)

    for k in range(len(dedup_t) - 1):
        t_mid = 0.5 * (dedup_t[k] + dedup_t[k + 1])
        mid = (p1[0] + t_mid * dx, p1[1] + t_mid * dy)
        if not point_in_polygon_2d(mid, perimeter_enu):
            return False
    return True


def min_distance_segment_to_polygon(p1: Point2D, p2: Point2D, poly_enu: Sequence[Point2D]) -> float:
    """Minimum Euclidean distance in meters between segment p1-p2 and polygon poly_enu."""
    if segment_intersects_polygon(p1, p2, poly_enu):
        return 0.0
    n = len(poly_enu)
    best = float("inf")
    for i in range(n):
        e1 = poly_enu[i]
        e2 = poly_enu[(i + 1) % n]
        best = min(
            best,
            min_distance_point_to_segment(p1, e1, e2),
            min_distance_point_to_segment(p2, e1, e2),
            min_distance_point_to_segment(e1, p1, p2),
            min_distance_point_to_segment(e2, p1, p2),
        )
    return round(best, 2)


def convex_hull_2d(points: Sequence[Point2D]) -> list[Point2D]:
    """Compute 2D convex hull in CCW order using Andrew's Monotone Chain (O(n log n))."""
    pts = sorted(set((float(p[0]), float(p[1])) for p in points))
    if len(pts) <= 2:
        return pts

    lower: list[Point2D] = []
    for p in pts:
        while len(lower) >= 2 and _cross(lower[-2], lower[-1], p) <= 0.0:
            lower.pop()
        lower.append(p)

    upper: list[Point2D] = []
    for p in reversed(pts):
        while len(upper) >= 2 and _cross(upper[-2], upper[-1], p) <= 0.0:
            upper.pop()
        upper.append(p)

    return lower[:-1] + upper[:-1]


def _polygon_self_intersects(poly: Sequence[Point2D]) -> bool:
    n = len(poly)
    if n < 4:
        return False
    for i in range(n):
        a1, a2 = poly[i], poly[(i + 1) % n]
        for j in range(i + 2, n):
            if i == 0 and j == n - 1:
                continue
            b1, b2 = poly[j], poly[(j + 1) % n]
            if segments_intersect(a1, a2, b1, b2):
                return True
    return False


def _signed_area(poly: Sequence[Point2D]) -> float:
    area = 0.0
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        area += x1 * y2 - x2 * y1
    return area * 0.5


def _deduplicate_polygon(poly_enu: Sequence[Point2D], min_edge_m: float = 1e-6) -> list[Point2D]:
    cleaned: list[Point2D] = []
    for pt in poly_enu:
        p = (float(pt[0]), float(pt[1]))
        if not cleaned or math.hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) >= min_edge_m:
            cleaned.append(p)
    if len(cleaned) > 1 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) < min_edge_m:
        cleaned.pop()
    return cleaned


def _miter_offset_simple(clean: Sequence[Point2D], buffer_m: float) -> list[Point2D]:
    n = len(clean)
    ccw = _signed_area(clean) >= 0.0
    lines: list[tuple[Point2D, Point2D]] = []
    for i in range(n):
        ax, ay = clean[i]
        bx, by = clean[(i + 1) % n]
        dx = bx - ax
        dy = by - ay
        length = math.hypot(dx, dy)
        ux, uy = dx / length, dy / length
        nx, ny = (uy, -ux) if ccw else (-uy, ux)
        lines.append(((ax + buffer_m * nx, ay + buffer_m * ny), (ux, uy)))

    out: list[Point2D] = []
    for i in range(n):
        p_prev, d_prev = lines[(i - 1) % n]
        p_curr, d_curr = lines[i]
        denom = d_prev[0] * d_curr[1] - d_prev[1] * d_curr[0]
        if abs(denom) < 1e-6:
            out.append(p_curr)
            continue
        diff_x = p_curr[0] - p_prev[0]
        diff_y = p_curr[1] - p_prev[1]
        t = (diff_x * d_curr[1] - diff_y * d_curr[0]) / denom
        ix = p_prev[0] + t * d_prev[0]
        iy = p_prev[1] + t * d_prev[1]
        vx, vy = clean[i]
        dist = math.hypot(ix - vx, iy - vy)
        if dist > buffer_m * 2.5:
            scale = (buffer_m * 2.5) / dist
            ix = vx + (ix - vx) * scale
            iy = vy + (iy - vy) * scale
        out.append((ix, iy))
    return out


def inflate_polygon_enu(poly_enu: Sequence[Point2D], buffer_m: float) -> list[Point2D]:
    """Offset a simple ENU polygon outward by `buffer_m` meters with miter clamping & hull fallback."""
    clean = _deduplicate_polygon(poly_enu)
    if len(clean) < 3 or buffer_m <= 0.0:
        return list(clean or poly_enu)

    out = _miter_offset_simple(clean, buffer_m)
    # If concave reflex vertices caused self-intersection or failed enclosure, offset convex hull safely
    if _polygon_self_intersects(out) or not all(point_in_polygon_2d(v, out) for v in clean):
        hull = convex_hull_2d(clean)
        if len(hull) >= 3:
            return _miter_offset_simple(hull, buffer_m)
    return out
