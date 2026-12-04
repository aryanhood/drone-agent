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
    """Inverse project local East-North meters back to WGS84 (lat, lon)."""
    cos_lat0 = max(1e-6, math.cos(math.radians(origin_lat)))
    lat = origin_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = origin_lon + math.degrees(east_m / (EARTH_RADIUS_M * cos_lat0))
    return (round(lat, 7), round(lon, 7))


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


def inflate_polygon_enu(poly_enu: Sequence[Point2D], buffer_m: float) -> list[Point2D]:
    """Offset a simple ENU polygon outward by `buffer_m` meters with convex-hull safety."""
    clean: list[Point2D] = []
    for pt in poly_enu:
        p = (float(pt[0]), float(pt[1]))
        if not clean or math.hypot(p[0] - clean[-1][0], p[1] - clean[-1][1]) >= 1e-6:
            clean.append(p)
    if len(clean) > 1 and math.hypot(clean[0][0] - clean[-1][0], clean[0][1] - clean[-1][1]) < 1e-6:
        clean.pop()
    if len(clean) < 3 or buffer_m <= 0.0:
        return list(clean or poly_enu)

    out = _miter_offset(clean, buffer_m)
    if not all(point_in_polygon_2d(v, out) for v in clean):
        hull = _convex_hull_2d(clean)
        if len(hull) >= 3:
            return _miter_offset(hull, buffer_m)
    return out


def build_envelope_corners(
    lat: float,
    lon: float,
    half_width_m: float = 20.0,
    heading_deg: float = 0.0,
) -> list[GeoPoint]:
    """Return the 4 WGS84 corners of a heading-aligned square centered on the drone."""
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
