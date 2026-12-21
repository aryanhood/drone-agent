"""WGS84 <-> Local ENU projection, polygon inflation, and moving envelope corners."""

from __future__ import annotations

import math
from collections.abc import Sequence

from dynamic_envelope.models import GeoPoint

EARTH_RADIUS_M = 6_371_000.0
Point2D = tuple[float, float]


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    """Great-circle distance in meters between two WGS84 coordinates."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2.0) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2.0) ** 2
    return round(2.0 * EARTH_RADIUS_M * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a))), 2)


def latlon_to_enu(lat: float, lon: float, origin_lat: float, origin_lon: float) -> Point2D:
    """Project WGS84 (lat, lon) to local East-North meters centered at origin."""
    cos_lat0 = math.cos(math.radians(origin_lat))
    east_m = math.radians(lon - origin_lon) * cos_lat0 * EARTH_RADIUS_M
    north_m = math.radians(lat - origin_lat) * EARTH_RADIUS_M
    return (east_m, north_m)


def enu_to_latlon(east_m: float, north_m: float, origin_lat: float, origin_lon: float) -> Point2D:
    """Inverse project local East-North meters back to WGS84 (lat, lon) clamped/wrapped to valid bounds."""
    cos_lat0 = max(1e-6, math.cos(math.radians(origin_lat)))
    raw_lat = origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
    raw_lon = origin_lon + math.degrees(east_m / (EARTH_RADIUS_M * cos_lat0))

    lat = max(-90.0, min(90.0, raw_lat))
    if raw_lon < -180.0 or raw_lon > 180.0:
        lon = ((raw_lon + 180.0) % 360.0) - 180.0
        if lon == -180.0 and raw_lon > 0.0:
            lon = 180.0
    else:
        lon = raw_lon

    return (max(-90.0, min(90.0, round(lat, 7))), max(-180.0, min(180.0, round(lon, 7))))


def polygon_to_enu(
    polygon: Sequence[GeoPoint],
    origin_lat: float,
    origin_lon: float,
) -> list[Point2D]:
    """Convert GeoPoint sequence into local ENU (east, north) meter pairs."""
    return [latlon_to_enu(p.lat, p.lon, origin_lat, origin_lon) for p in polygon]


def _min_distance_point_to_segment(p: Point2D, a: Point2D, b: Point2D) -> float:
    abx = b[0] - a[0]
    aby = b[1] - a[1]
    len_sq = abx * abx + aby * aby
    if len_sq <= 1e-12:
        return math.hypot(p[0] - a[0], p[1] - a[1])
    t = max(0.0, min(1.0, ((p[0] - a[0]) * abx + (p[1] - a[1]) * aby) / len_sq))
    return math.hypot(p[0] - (a[0] + t * abx), p[1] - (a[1] + t * aby))


def point_in_polygon_2d(pt: Point2D, polygon: Sequence[Point2D]) -> bool:
    """Ray-casting point-in-polygon check for 2D coordinates."""
    px, py = pt
    n = len(polygon)
    if n < 3:
        return False
    inside = False
    j = n - 1
    for i in range(n):
        xi, yi = polygon[i]
        xj, yj = polygon[j]
        if _min_distance_point_to_segment(pt, (xi, yi), (xj, yj)) < 1e-9:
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


def _on_segment(p: Point2D, q: Point2D, r: Point2D, eps: float = 1e-9) -> bool:
    return (
        min(p[0], r[0]) - eps <= q[0] <= max(p[0], r[0]) + eps
        and min(p[1], r[1]) - eps <= q[1] <= max(p[1], r[1]) + eps
    )


def _segments_intersect_2d(
    a: Point2D, b: Point2D, c: Point2D, d: Point2D, eps: float = 1e-9
) -> bool:
    o1 = _cross(a, b, c)
    o2 = _cross(a, b, d)
    o3 = _cross(c, d, a)
    o4 = _cross(c, d, b)

    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)
    ):
        return True
    if abs(o1) <= eps and _on_segment(a, c, b, eps):
        return True
    if abs(o2) <= eps and _on_segment(a, d, b, eps):
        return True
    if abs(o3) <= eps and _on_segment(c, a, d, eps):
        return True
    return abs(o4) <= eps and _on_segment(c, b, d, eps)


def segment_intersects_polygon_2d(
    start: Point2D,
    end: Point2D,
    polygon: Sequence[Point2D],
) -> bool:
    """Return True if 2D segment [start, end] lies inside, touches, or crosses `polygon`."""
    n = len(polygon)
    if n < 3:
        return False
    if point_in_polygon_2d(start, polygon) or point_in_polygon_2d(end, polygon):
        return True
    for i in range(n):
        if _segments_intersect_2d(start, end, polygon[i], polygon[(i + 1) % n]):
            return True
    return False


def _segment_intersection_ts(
    a: Point2D, b: Point2D, c: Point2D, d: Point2D, eps: float = 1e-9
) -> tuple[bool, list[float]]:
    """Return (is_proper_crossing, intersection_ts_along_ab) assuming [a, b] and [c, d] intersect."""
    o1 = _cross(a, b, c)
    o2 = _cross(a, b, d)
    o3 = _cross(c, d, a)
    o4 = _cross(c, d, b)

    if ((o1 > eps and o2 < -eps) or (o1 < -eps and o2 > eps)) and (
        (o3 > eps and o4 < -eps) or (o3 < -eps and o4 > eps)
    ):
        return True, []

    dx = b[0] - a[0]
    dy = b[1] - a[1]
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return False, [0.0]

    ex = d[0] - c[0]
    ey = d[1] - c[1]
    denom = dx * ey - dy * ex
    if abs(denom) > eps * max(1.0, math.hypot(dx, dy) * math.hypot(ex, ey)):
        t = ((c[0] - a[0]) * ey - (c[1] - a[1]) * ex) / denom
        return False, [max(0.0, min(1.0, t))]

    # Collinear overlap: project edge endpoints onto [a, b]
    tc = ((c[0] - a[0]) * dx + (c[1] - a[1]) * dy) / len_sq
    td = ((d[0] - a[0]) * dx + (d[1] - a[1]) * dy) / len_sq
    ts: list[float] = []
    if -eps <= tc <= 1.0 + eps:
        ts.append(max(0.0, min(1.0, tc)))
    if -eps <= td <= 1.0 + eps:
        ts.append(max(0.0, min(1.0, td)))
    return False, ts


def segment_within_polygon_2d(
    start: Point2D,
    end: Point2D,
    polygon: Sequence[Point2D],
) -> bool:
    """Return True if the entire 2D segment [start, end] stays inside (or on the boundary of) `polygon`."""
    n = len(polygon)
    if n < 3:
        return False
    if not point_in_polygon_2d(start, polygon) or not point_in_polygon_2d(end, polygon):
        return False
    dx = end[0] - start[0]
    dy = end[1] - start[1]
    if dx * dx + dy * dy <= 1e-12:
        return True

    ts: list[float] = [0.0, 1.0]
    for i in range(n):
        edge_a = polygon[i]
        edge_b = polygon[(i + 1) % n]
        if not _segments_intersect_2d(start, end, edge_a, edge_b):
            continue
        proper, hit_ts = _segment_intersection_ts(start, end, edge_a, edge_b)
        if proper:
            return False
        ts.extend(hit_ts)

    ts.sort()
    dedup: list[float] = []
    for t in ts:
        if not dedup or t - dedup[-1] > 1e-9:
            dedup.append(t)

    for i in range(len(dedup) - 1):
        t_mid = 0.5 * (dedup[i] + dedup[i + 1])
        mid_pt = (start[0] + t_mid * dx, start[1] + t_mid * dy)
        if not point_in_polygon_2d(mid_pt, polygon):
            return False
    return True


def _convex_hull_2d(points: Sequence[Point2D]) -> list[Point2D]:
    pts = sorted({(float(p[0]), float(p[1])) for p in points})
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


def _signed_area(poly: Sequence[Point2D]) -> float:
    return 0.5 * sum(
        poly[i][0] * poly[(i + 1) % len(poly)][1] - poly[(i + 1) % len(poly)][0] * poly[i][1]
        for i in range(len(poly))
    )


def _miter_offset(clean: Sequence[Point2D], buffer_m: float) -> list[Point2D]:
    n = len(clean)
    ccw = _signed_area(clean) >= 0.0
    lines: list[tuple[Point2D, Point2D]] = []
    for i in range(n):
        ax, ay = clean[i]
        bx, by = clean[(i + 1) % n]
        dx, dy = bx - ax, by - ay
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
        t = ((p_curr[0] - p_prev[0]) * d_curr[1] - (p_curr[1] - p_prev[1]) * d_curr[0]) / denom
        ix, iy = p_prev[0] + t * d_prev[0], p_prev[1] + t * d_prev[1]
        vx, vy = clean[i]
        dist = math.hypot(ix - vx, iy - vy)
        if dist > buffer_m * 2.5:
            scale = (buffer_m * 2.5) / dist
            ix, iy = vx + (ix - vx) * scale, vy + (iy - vy) * scale
        out.append((ix, iy))
    return out


def _buffer_degenerate_points(points: Sequence[Point2D], buffer_m: float) -> list[Point2D]:
    """Build a buffered rectangle (or square for a single point) around collinear/degenerate points."""
    pts = sorted({(float(p[0]), float(p[1])) for p in points})
    a = pts[0]
    b = pts[-1]
    dx = b[0] - a[0]
    dy = b[1] - a[1]
    length = math.hypot(dx, dy)
    if length < 1e-9:
        ax, ay = a
        return [
            (ax - buffer_m, ay - buffer_m),
            (ax + buffer_m, ay - buffer_m),
            (ax + buffer_m, ay + buffer_m),
            (ax - buffer_m, ay + buffer_m),
        ]
    ux, uy = dx / length, dy / length
    nx, ny = -uy, ux
    a_ext = (a[0] - buffer_m * ux, a[1] - buffer_m * uy)
    b_ext = (b[0] + buffer_m * ux, b[1] + buffer_m * uy)
    return [
        (a_ext[0] - buffer_m * nx, a_ext[1] - buffer_m * ny),
        (b_ext[0] - buffer_m * nx, b_ext[1] - buffer_m * ny),
        (b_ext[0] + buffer_m * nx, b_ext[1] + buffer_m * ny),
        (a_ext[0] + buffer_m * nx, a_ext[1] + buffer_m * ny),
    ]


def inflate_polygon_enu(poly_enu: Sequence[Point2D], buffer_m: float) -> list[Point2D]:
    """Offset a simple ENU polygon outward by `buffer_m` meters with convex-hull and collinear safety."""
    clean: list[Point2D] = []
    for pt in poly_enu:
        p = (float(pt[0]), float(pt[1]))
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) >= 1e-6:
            clean.append(p)
    if len(clean) > 1 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-6:
        clean.pop()
    if not clean:
        return list(poly_enu)
    if buffer_m <= 0.0:
        return list(clean)

    hull = _convex_hull_2d(clean)
    if len(clean) < 3 or len(hull) < 3 or abs(_signed_area(hull)) < 1e-6:
        return _buffer_degenerate_points(clean, buffer_m)

    if abs(_signed_area(clean)) < 1e-6:
        return _miter_offset(hull, buffer_m)

    out = _miter_offset(clean, buffer_m)
    if not all(point_in_polygon_2d(v, out) for v in clean):
        return _miter_offset(hull, buffer_m)
    return out


def build_envelope_corners(
    lat: float,
    lon: float,
    half_width_m: float = 20.0,
    heading_deg: float = 0.0,
) -> list[GeoPoint]:
    """Return the 4 WGS84 corners of a heading-aligned square centered on the drone."""
    if not math.isfinite(half_width_m) or half_width_m <= 0.0:
        raise ValueError("half_width_m must be a finite positive number")
    if not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(heading_deg)):
        raise ValueError("lat, lon, and heading_deg must be finite numbers")

    theta = math.radians(heading_deg)
    fwd_e, fwd_n = math.sin(theta), math.cos(theta)
    right_e, right_n = math.cos(theta), -math.sin(theta)

    corners: list[GeoPoint] = []
    for s_fwd, s_right in ((1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)):
        east_m = s_fwd * half_width_m * fwd_e + s_right * half_width_m * right_e
        north_m = s_fwd * half_width_m * fwd_n + s_right * half_width_m * right_n
        c_lat, c_lon = enu_to_latlon(east_m, north_m, lat, lon)
        corners.append(GeoPoint(lat=c_lat, lon=c_lon))
    return corners
