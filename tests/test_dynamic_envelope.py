"""Unit tests for dynamic_envelope geometry, 4D CPA/TTC, constraints, DJI OSD, and 50 Hz rate."""

from __future__ import annotations

import math
import time

import pytest
from pydantic import ValidationError

from dynamic_envelope import (
    AirspaceConfig,
    AvoidanceDecision,
    DronePose,
    EnvelopeState,
    GeoPoint,
    NoFlyZone,
    ObstacleTrack,
    build_envelope_corners,
    compute_4d_cpa,
    compute_rejoin_leg,
    evaluate_envelope,
    is_point_geofence_safe,
    is_segment_geofence_safe,
    pose_from_dji_osd,
)
from dynamic_envelope.geometry import (
    enu_to_latlon,
    haversine_m,
    inflate_polygon_enu,
    point_in_polygon_2d,
    segment_intersects_polygon_2d,
)


def _sample_airspace() -> AirspaceConfig:
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    perimeter = [
        GeoPoint(lat=51.8810, lon=4.3505),
        GeoPoint(lat=51.8860, lon=4.3505),
        GeoPoint(lat=51.8860, lon=4.3595),
        GeoPoint(lat=51.8810, lon=4.3595),
    ]
    # Restricted tower immediately to the East/starboard of (-40m, +30m) heading North
    nfz_poly = [
        GeoPoint(lat=51.8831, lon=4.3536),
        GeoPoint(lat=51.8836, lon=4.3536),
        GeoPoint(lat=51.8836, lon=4.3545),
        GeoPoint(lat=51.8831, lon=4.3545),
    ]
    return AirspaceConfig(
        origin=origin,
        perimeter=perimeter,
        no_fly_zones=[
            NoFlyZone(
                nfz_id="tower_nfz",
                name="Flare Stack Exclusion",
                polygon=nfz_poly,
                min_alt_m=0.0,
                max_alt_m=150.0,
                buffer_m=12.0,
            )
        ],
        max_altitude_m=120.0,
        reserve_battery_pct=20.0,
    )


def _open_airspace(max_altitude_m: float = 120.0) -> AirspaceConfig:
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    perimeter = [
        GeoPoint(lat=51.8800, lon=4.3490),
        GeoPoint(lat=51.8860, lon=4.3490),
        GeoPoint(lat=51.8860, lon=4.3590),
        GeoPoint(lat=51.8800, lon=4.3590),
    ]
    return AirspaceConfig(
        origin=origin,
        perimeter=perimeter,
        no_fly_zones=[],
        max_altitude_m=max_altitude_m,
        reserve_battery_pct=20.0,
    )


def _rect_poly_enu(
    origin: GeoPoint, min_e: float, max_e: float, min_n: float, max_n: float
) -> list[GeoPoint]:
    pts = [
        enu_to_latlon(min_e, min_n, origin.lat, origin.lon),
        enu_to_latlon(max_e, min_n, origin.lat, origin.lon),
        enu_to_latlon(max_e, max_n, origin.lat, origin.lon),
        enu_to_latlon(min_e, max_n, origin.lat, origin.lon),
    ]
    return [GeoPoint(lat=lat, lon=lon) for lat, lon in pts]


# --- Original 5 regression tests ---


def test_moving_square_corners_and_heading_rotation() -> None:
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    corners = build_envelope_corners(origin.lat, origin.lon, half_width_m=20.0, heading_deg=35.0)
    assert len(corners) == 4
    expected_diag = math.sqrt(20.0**2 + 20.0**2)
    for c in corners:
        assert abs(haversine_m(origin.lat, origin.lon, c.lat, c.lon) - expected_diag) < 0.8


def test_analytic_4d_cpa_converging_vs_diverging() -> None:
    t_cpa, d_cpa = compute_4d_cpa((50.0, 0.0, 0.0), (-10.0, 0.0, 0.0), horizon_s=15.0)
    assert abs(t_cpa - 5.0) < 0.05
    assert abs(d_cpa - 0.0) < 0.05

    t_div, d_div = compute_4d_cpa((50.0, 0.0, 0.0), (10.0, 0.0, 0.0), horizon_s=15.0)
    assert t_div == 0.0
    assert abs(d_div - 50.0) < 0.05


def test_geofence_blocks_right_detour_and_picks_port_side() -> None:
    airspace = _sample_airspace()
    # Put drone at (-40m E, +30m N) heading North; NFZ is directly to East (+15m..+35m)
    d_lat, d_lon = enu_to_latlon(-40.0, 30.0, airspace.origin.lat, airspace.origin.lon)
    pose = DronePose(
        lat=d_lat, lon=d_lon, alt_m=32.0, heading_deg=0.0, vy_mps=5.0, battery_pct=84.0
    )

    o_lat, o_lon = enu_to_latlon(0.0, 14.0, d_lat, d_lon)
    threat = ObstacleTrack(
        track_id="trk_uav",
        label="Harbor UAV",
        category="uav",
        sensor_sources=["lidar_3d", "mmwave_radar", "adsb"],
        lat=o_lat,
        lon=o_lon,
        alt_m=32.0,
        vx_mps=0.0,
        vy_mps=-5.0,
        radius_m=4.0,
    )

    state = evaluate_envelope(airspace, pose, [threat])
    assert state.status == "AVOIDING"
    # Starboard (+16m East) overlaps tower_nfz buffer, so solver must select port detour
    assert state.avoidance.action == "LATERAL_DETOUR_LEFT"
    assert state.avoidance.offset_east_m < 0.0
    assert state.avoidance.geofence_safe is True
    assert state.tracks[0].inside_envelope is True
    assert state.tracks[0].ttc_s is not None and state.tracks[0].ttc_s <= 3.0


def test_low_battery_forces_hold_yield() -> None:
    airspace = _sample_airspace()
    d_lat, d_lon = enu_to_latlon(-80.0, 30.0, airspace.origin.lat, airspace.origin.lon)
    pose = DronePose(
        lat=d_lat, lon=d_lon, alt_m=32.0, heading_deg=0.0, vy_mps=4.0, battery_pct=20.2
    )

    o_lat, o_lon = enu_to_latlon(0.0, 12.0, d_lat, d_lon)
    threat = ObstacleTrack(
        track_id="trk_crane",
        label="Jib Crane Boom",
        category="crane",
        lat=o_lat,
        lon=o_lon,
        alt_m=32.0,
        vy_mps=-3.0,
        radius_m=4.0,
    )

    state = evaluate_envelope(airspace, pose, [threat])
    assert state.status == "AVOIDING"
    assert state.avoidance.action == "HOLD_YIELD"


def test_dji_cloud_api_osd_ingestion_and_50hz_throughput() -> None:
    airspace = _sample_airspace()
    d_lat, d_lon = enu_to_latlon(-80.0, 20.0, airspace.origin.lat, airspace.origin.lon)
    osd_msg = {
        "data": {
            "latitude": d_lat,
            "longitude": d_lon,
            "height": 34.0,
            "attitude_head": 0.0,
            "horizontal_speed": 8.0,
            "vertical_speed": 0.0,
            "battery": {"capacity_percent": 78},
        }
    }
    pose = pose_from_dji_osd(osd_msg)
    assert pose.alt_m == 34.0
    assert abs(pose.vy_mps - 8.0) < 0.01
    assert pose.battery_pct == 78.0

    o_lat, o_lon = enu_to_latlon(0.0, 15.0, d_lat, d_lon)
    tracks = [
        ObstacleTrack(
            track_id="trk_adsb",
            label="ADS-B Helicopter",
            category="manned_aircraft",
            sensor_sources=["adsb", "mmwave_radar"],
            lat=o_lat,
            lon=o_lon,
            alt_m=35.0,
            vy_mps=-6.0,
            radius_m=5.0,
        )
    ]

    t0 = time.perf_counter()
    state = None
    for _ in range(100):
        state = evaluate_envelope(airspace, pose, tracks)
    elapsed_s = time.perf_counter() - t0

    assert state is not None and state.status == "AVOIDING"
    assert elapsed_s < 0.5, f"100 evaluations took {elapsed_s:.3f}s (expected < 0.5s)"


# --- Model validation & NaN/Inf hardening ---


def test_models_reject_nan_and_inf_across_domain_models() -> None:
    airspace = _open_airspace()
    with pytest.raises(ValidationError):
        GeoPoint(lat=float("nan"), lon=4.35)
    with pytest.raises(ValidationError):
        GeoPoint(lat=51.88, lon=float("inf"))
    with pytest.raises(ValidationError):
        NoFlyZone(
            nfz_id="n1",
            name="Bad NFZ",
            polygon=airspace.perimeter,
            buffer_m=float("nan"),
        )
    with pytest.raises(ValidationError):
        AirspaceConfig(
            origin=airspace.origin,
            perimeter=airspace.perimeter,
            max_altitude_m=float("inf"),
        )
    with pytest.raises(ValidationError):
        DronePose(lat=51.88, lon=4.35, alt_m=30.0, vx_mps=float("nan"))
    with pytest.raises(ValidationError):
        ObstacleTrack(lat=51.88, lon=4.35, alt_m=30.0, vy_mps=float("-inf"))
    with pytest.raises(ValidationError):
        AvoidanceDecision(offset_east_m=float("nan"))
    with pytest.raises(ValidationError):
        EnvelopeState(heading_deg=float("inf"))


def test_models_domain_constraint_validators() -> None:
    airspace = _open_airspace()
    with pytest.raises(ValidationError):
        NoFlyZone(
            nfz_id="bad_alt",
            name="Inverted Band",
            polygon=airspace.perimeter,
            min_alt_m=80.0,
            max_alt_m=40.0,
        )
    with pytest.raises(ValidationError):
        AirspaceConfig(
            origin=airspace.origin,
            perimeter=airspace.perimeter,
            max_altitude_m=501.0,
        )
    with pytest.raises(ValidationError):
        ObstacleTrack(lat=51.88, lon=4.35, alt_m=20.0, distance_m=-1.0)
    with pytest.raises(ValidationError):
        AvoidanceDecision(extra_battery_pct=-0.1)


# --- Geometry hardening ---


def test_build_envelope_corners_rejects_non_positive_half_width() -> None:
    for bad in (0.0, -10.0, float("nan"), float("inf")):
        with pytest.raises(ValueError):
            build_envelope_corners(51.883, 4.354, half_width_m=bad)


def test_enu_to_latlon_clamps_latitude_and_wraps_longitude() -> None:
    lat_n, _ = enu_to_latlon(0.0, 50_000.0, 89.9, 0.0)
    assert lat_n == 90.0

    lat_s, _ = enu_to_latlon(0.0, -50_000.0, -89.9, 0.0)
    assert lat_s == -90.0

    _, lon_pos = enu_to_latlon(20_000.0, 0.0, 0.0, 179.95)
    assert -180.0 <= lon_pos <= 180.0
    assert lon_pos < 0.0

    _, lon_neg = enu_to_latlon(-20_000.0, 0.0, 0.0, -179.95)
    assert -180.0 <= lon_neg <= 180.0
    assert lon_neg > 0.0


def test_inflate_polygon_enu_handles_collinear_and_degenerate_polygons() -> None:
    collinear = [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0)]
    buffered = inflate_polygon_enu(collinear, buffer_m=4.0)
    assert len(buffered) == 4
    for pt in [(0.0, 0.0), (5.0, 0.0), (10.0, 0.0), (5.0, 3.5), (5.0, -3.5), (-3.5, 0.0)]:
        assert point_in_polygon_2d(pt, buffered)
    assert not point_in_polygon_2d((5.0, 5.0), buffered)

    collapsed = [(2.0, 3.0), (2.0, 3.0), (2.0, 3.0)]
    box = inflate_polygon_enu(collapsed, buffer_m=5.0)
    assert len(box) == 4
    assert point_in_polygon_2d((2.0, 3.0), box)
    assert point_in_polygon_2d((6.5, 7.5), box)
    assert not point_in_polygon_2d((8.0, 3.0), box)


def test_segment_intersects_polygon_2d_exact_crossing_and_miss() -> None:
    narrow_box = [(9.5, -20.0), (10.5, -20.0), (10.5, 20.0), (9.5, 20.0)]
    assert segment_intersects_polygon_2d((0.0, 0.0), (20.0, 0.0), narrow_box) is True
    assert segment_intersects_polygon_2d((10.0, 0.0), (10.0, 5.0), narrow_box) is True
    assert segment_intersects_polygon_2d((0.0, 25.0), (20.0, 25.0), narrow_box) is False


# --- DJI Cloud API OSD hardening ---


def test_dji_osd_rejects_non_dict_payload_and_bad_data_field() -> None:
    for bad in (None, [], "osd", 42, {"data": "not-a-dict"}):
        with pytest.raises(ValueError):
            pose_from_dji_osd(bad)  # type: ignore[arg-type]


def test_dji_osd_handles_null_optional_numeric_fields() -> None:
    pose = pose_from_dji_osd(
        {
            "latitude": 51.883,
            "longitude": 4.354,
            "height": None,
            "elevation": 42.5,
            "attitude_head": None,
            "horizontal_speed": None,
            "vertical_speed": None,
            "battery": {"capacity_percent": None},
            "battery_pct": None,
        }
    )
    assert pose.alt_m == 42.5
    assert pose.heading_deg == 0.0
    assert pose.vx_mps == 0.0 and pose.vy_mps == 0.0 and pose.vz_mps == 0.0
    assert pose.battery_pct == 80.0


def test_dji_osd_rejects_missing_coords_non_finite_and_negative_speed() -> None:
    with pytest.raises(ValueError, match="latitude"):
        pose_from_dji_osd({"longitude": 4.354})
    with pytest.raises(ValueError, match="longitude"):
        pose_from_dji_osd({"latitude": 51.883, "longitude": None})
    with pytest.raises(ValueError, match="finite"):
        pose_from_dji_osd({"latitude": float("nan"), "longitude": 4.354})
    with pytest.raises(ValueError, match="finite"):
        pose_from_dji_osd({"latitude": 51.883, "longitude": 4.354, "vertical_speed": float("inf")})
    with pytest.raises(ValueError, match="negative"):
        pose_from_dji_osd({"latitude": 51.883, "longitude": 4.354, "horizontal_speed": -2.0})


# --- Geofence point, segment & rejoin checks ---


def test_is_point_geofence_safe_enforces_altitude_bounds() -> None:
    airspace = _open_airspace(max_altitude_m=100.0)
    assert is_point_geofence_safe(airspace, airspace.origin.lat, airspace.origin.lon, 50.0) is True
    assert is_point_geofence_safe(airspace, airspace.origin.lat, airspace.origin.lon, -0.1) is False
    assert (
        is_point_geofence_safe(airspace, airspace.origin.lat, airspace.origin.lon, 100.1) is False
    )


def test_is_segment_geofence_safe_blocks_narrow_nfz_tunneling() -> None:
    airspace = _open_airspace()
    # 2m-wide NFZ centered at E=8m with 0m buffer; endpoints at E=0m and E=16m are both safe
    thin_nfz = NoFlyZone(
        nfz_id="thin_wall",
        name="Thin Tower Wall",
        polygon=_rect_poly_enu(airspace.origin, 7.0, 9.0, -30.0, 30.0),
        min_alt_m=0.0,
        max_alt_m=100.0,
        buffer_m=0.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [thin_nfz]})
    start = GeoPoint(lat=airspace.origin.lat, lon=airspace.origin.lon)
    end_lat, end_lon = enu_to_latlon(16.0, 0.0, airspace.origin.lat, airspace.origin.lon)
    end = GeoPoint(lat=end_lat, lon=end_lon)

    assert is_point_geofence_safe(airspace, start.lat, start.lon, 30.0) is True
    assert is_point_geofence_safe(airspace, end.lat, end.lon, 30.0) is True
    assert is_segment_geofence_safe(airspace, start, end, 30.0, 30.0, steps=2) is False


def test_is_segment_geofence_safe_blocks_concave_perimeter_exit() -> None:
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    # C-shaped concave perimeter open to the North-Center notch
    c_enu = [
        (-60.0, -60.0),
        (60.0, -60.0),
        (60.0, 60.0),
        (20.0, 60.0),
        (20.0, 10.0),
        (-20.0, 10.0),
        (-20.0, 60.0),
        (-60.0, 60.0),
    ]
    perimeter = [
        GeoPoint(lat=lat, lon=lon)
        for lat, lon in (enu_to_latlon(e, n, origin.lat, origin.lon) for e, n in c_enu)
    ]
    airspace = AirspaceConfig(origin=origin, perimeter=perimeter, max_altitude_m=120.0)
    left_pt = GeoPoint(
        **dict(zip(("lat", "lon"), enu_to_latlon(-40.0, 45.0, origin.lat, origin.lon), strict=True))
    )
    right_pt = GeoPoint(
        **dict(zip(("lat", "lon"), enu_to_latlon(40.0, 45.0, origin.lat, origin.lon), strict=True))
    )

    assert is_point_geofence_safe(airspace, left_pt.lat, left_pt.lon, 30.0) is True
    assert is_point_geofence_safe(airspace, right_pt.lat, right_pt.lon, 30.0) is True
    assert is_segment_geofence_safe(airspace, left_pt, right_pt, 30.0, 30.0) is False


def test_is_segment_geofence_safe_respects_nfz_altitude_band() -> None:
    airspace = _open_airspace()
    low_nfz = NoFlyZone(
        nfz_id="low_pad",
        name="Helipad",
        polygon=_rect_poly_enu(airspace.origin, 5.0, 15.0, -20.0, 20.0),
        min_alt_m=0.0,
        max_alt_m=25.0,
        buffer_m=0.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [low_nfz]})
    start = airspace.origin
    end_lat, end_lon = enu_to_latlon(25.0, 0.0, start.lat, start.lon)
    end = GeoPoint(lat=end_lat, lon=end_lon)

    # Flying safely above NFZ ceiling
    assert is_segment_geofence_safe(airspace, start, end, 40.0, 40.0) is True
    # Descending through NFZ altitude band while crossing horizontally
    assert is_segment_geofence_safe(airspace, start, end, 40.0, 10.0) is False


def test_compute_rejoin_leg_safe_and_blocked() -> None:
    airspace = _open_airspace(max_altitude_m=100.0)
    nfz = NoFlyZone(
        nfz_id="mid_block",
        name="Midline Block",
        polygon=_rect_poly_enu(airspace.origin, -5.0, 5.0, 10.0, 30.0),
        min_alt_m=0.0,
        max_alt_m=80.0,
        buffer_m=2.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [nfz]})
    detour = GeoPoint(
        **dict(
            zip(
                ("lat", "lon"),
                enu_to_latlon(-20.0, 20.0, airspace.origin.lat, airspace.origin.lon),
                strict=True,
            )
        )
    )
    wp_clear = GeoPoint(
        **dict(
            zip(
                ("lat", "lon"),
                enu_to_latlon(-10.0, 50.0, airspace.origin.lat, airspace.origin.lon),
                strict=True,
            )
        )
    )
    wp_across_nfz = GeoPoint(
        **dict(
            zip(
                ("lat", "lon"),
                enu_to_latlon(20.0, 20.0, airspace.origin.lat, airspace.origin.lon),
                strict=True,
            )
        )
    )

    assert compute_rejoin_leg(airspace, detour, 30.0, wp_clear, 30.0) is True
    assert compute_rejoin_leg(airspace, detour, 30.0, wp_across_nfz, 30.0) is False
    assert compute_rejoin_leg(airspace, detour, 30.0, wp_clear, 110.0) is False


# --- Avoidance solver hardening ---


def test_avoidance_blocks_detour_tunneling_through_narrow_nfz() -> None:
    airspace = _open_airspace()
    # Narrow NFZ sits at E=+7..+9m directly on the +16m starboard path; endpoint at +16m is clear
    thin_nfz = NoFlyZone(
        nfz_id="thin_starboard",
        name="Cable Mast",
        polygon=_rect_poly_enu(airspace.origin, 7.0, 9.0, -25.0, 25.0),
        min_alt_m=0.0,
        max_alt_m=100.0,
        buffer_m=0.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [thin_nfz]})
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    o_lat, o_lon = enu_to_latlon(0.0, 14.0, pose.lat, pose.lon)
    threat = ObstacleTrack(
        track_id="trk_front",
        label="Front UAV",
        lat=o_lat,
        lon=o_lon,
        alt_m=30.0,
        vy_mps=-5.0,
        radius_m=3.0,
    )

    state = evaluate_envelope(airspace, pose, [threat])
    assert state.avoidance.action == "LATERAL_DETOUR_LEFT"
    assert state.avoidance.offset_east_m < 0.0
    assert state.avoidance.geofence_safe is True


def test_avoidance_rejects_detour_into_secondary_obstacle() -> None:
    airspace = _open_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    f_lat, f_lon = enu_to_latlon(0.0, 14.0, pose.lat, pose.lon)
    r_lat, r_lon = enu_to_latlon(18.0, 4.0, pose.lat, pose.lon)
    primary = ObstacleTrack(
        track_id="trk_primary",
        label="Primary UAV",
        lat=f_lat,
        lon=f_lon,
        alt_m=30.0,
        vy_mps=-5.0,
        radius_m=3.0,
    )
    starboard_blocker = ObstacleTrack(
        track_id="trk_starboard",
        label="Starboard Crane",
        lat=r_lat,
        lon=r_lon,
        alt_m=30.0,
        vy_mps=0.0,
        radius_m=3.0,
    )

    state = evaluate_envelope(airspace, pose, [primary, starboard_blocker])
    assert state.status == "AVOIDING"
    assert state.avoidance.action == "LATERAL_DETOUR_LEFT"


def test_avoidance_rejects_detour_moving_closer_to_approaching_threat() -> None:
    airspace = _open_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=0.0,
        vy_mps=0.0,
        battery_pct=85.0,
    )
    # Threat approaching from front-starboard (+12m E, +24m N) toward origin
    o_lat, o_lon = enu_to_latlon(12.0, 24.0, pose.lat, pose.lon)
    threat = ObstacleTrack(
        track_id="trk_diag",
        label="Starboard Intruder",
        lat=o_lat,
        lon=o_lon,
        alt_m=30.0,
        vx_mps=-3.0,
        vy_mps=-6.0,
        radius_m=2.0,
    )

    state = evaluate_envelope(airspace, pose, [threat], safety_radius_m=10.0)
    assert state.status == "AVOIDING"
    # Starboard (+16m E) moves closer to the approaching starboard intruder; solver must choose port
    assert state.avoidance.action == "LATERAL_DETOUR_LEFT"


def test_avoidance_vertical_climb_and_ceiling_fallback_to_hold() -> None:
    airspace = _open_airspace(max_altitude_m=60.0)
    # Wall NFZs blocking both starboard (+8..+24m) and port (-24..-8m)
    nfz_right = NoFlyZone(
        nfz_id="wall_e",
        name="East Wall",
        polygon=_rect_poly_enu(airspace.origin, 8.0, 24.0, -30.0, 30.0),
        min_alt_m=0.0,
        max_alt_m=100.0,
        buffer_m=0.0,
    )
    nfz_left = NoFlyZone(
        nfz_id="wall_w",
        name="West Wall",
        polygon=_rect_poly_enu(airspace.origin, -24.0, -8.0, -30.0, 30.0),
        min_alt_m=0.0,
        max_alt_m=100.0,
        buffer_m=0.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [nfz_right, nfz_left]})

    # Drone at 35m, obstacle slightly below at 29m -> +10m climb gives 16m vertical separation (>= 15m)
    pose_room = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=35.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    o_lat, o_lon = enu_to_latlon(0.0, 14.0, pose_room.lat, pose_room.lon)
    threat = ObstacleTrack(
        track_id="trk_corridor",
        label="Corridor UAV",
        lat=o_lat,
        lon=o_lon,
        alt_m=29.0,
        vy_mps=-5.0,
        radius_m=3.0,
    )
    state_climb = evaluate_envelope(airspace, pose_room, [threat])
    assert state_climb.avoidance.action == "VERTICAL_CLIMB"
    assert state_climb.avoidance.offset_alt_m == 10.0
    assert state_climb.avoidance.target_alt_m == 45.0

    # Near 60m ceiling (55m + 10m > 60m) -> climb blocked -> HOLD_YIELD
    pose_high = pose_room.model_copy(update={"alt_m": 55.0})
    threat_high = threat.model_copy(update={"alt_m": 49.0})
    state_hold = evaluate_envelope(airspace, pose_high, [threat_high])
    assert state_hold.avoidance.action == "HOLD_YIELD"
    assert state_hold.avoidance.geofence_safe is True


def test_avoidance_populates_target_coordinates_for_detour_and_hold() -> None:
    airspace = _open_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    o_lat, o_lon = enu_to_latlon(0.0, 14.0, pose.lat, pose.lon)
    threat = ObstacleTrack(
        track_id="trk_t1",
        label="Approaching UAV",
        lat=o_lat,
        lon=o_lon,
        alt_m=30.0,
        vy_mps=-5.0,
        radius_m=3.0,
    )
    state = evaluate_envelope(airspace, pose, [threat])
    assert state.avoidance.action == "LATERAL_DETOUR_RIGHT"
    exp_lat, exp_lon = enu_to_latlon(16.0, 0.0, pose.lat, pose.lon)
    assert state.avoidance.target_lat == exp_lat
    assert state.avoidance.target_lon == exp_lon
    assert state.avoidance.target_alt_m == 30.0

    # Low battery forces HOLD_YIELD with current pose populated
    pose_low = pose.model_copy(update={"battery_pct": 20.1})
    state_hold = evaluate_envelope(airspace, pose_low, [threat])
    assert state_hold.avoidance.action == "HOLD_YIELD"
    assert state_hold.avoidance.target_lat == pose_low.lat
    assert state_hold.avoidance.target_lon == pose_low.lon
    assert state_hold.avoidance.target_alt_m == 30.0


def test_hold_yield_reports_real_geofence_safe_when_pose_violates_geofence() -> None:
    airspace = _open_airspace(max_altitude_m=60.0)
    # Drone is already above ceiling (75m > 60m) with low battery -> HOLD_YIELD must report geofence_safe=False
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=75.0,
        heading_deg=0.0,
        vy_mps=4.0,
        battery_pct=20.1,
    )
    o_lat, o_lon = enu_to_latlon(0.0, 12.0, pose.lat, pose.lon)
    threat = ObstacleTrack(
        track_id="trk_ceil",
        label="High Bird Flock",
        lat=o_lat,
        lon=o_lon,
        alt_m=75.0,
        vy_mps=-4.0,
        radius_m=3.0,
    )

    state = evaluate_envelope(airspace, pose, [threat])
    assert state.avoidance.action == "HOLD_YIELD"
    assert state.avoidance.geofence_safe is False
    assert state.avoidance.target_alt_m == 75.0


# --- CPA, breach TTC, horizon, pred_alt, heading wrap & parameter validation ---


def test_compute_4d_cpa_validates_inputs() -> None:
    with pytest.raises(ValueError, match="horizon_s"):
        compute_4d_cpa((10.0, 0.0, 0.0), (-1.0, 0.0, 0.0), horizon_s=-1.0)
    with pytest.raises(ValueError, match="horizon_s"):
        compute_4d_cpa((10.0, 0.0, 0.0), (-1.0, 0.0, 0.0), horizon_s=float("inf"))
    with pytest.raises(ValueError, match="finite"):
        compute_4d_cpa((float("nan"), 0.0, 0.0), (-1.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="finite"):
        compute_4d_cpa((10.0, 0.0, 0.0), (0.0, float("inf"), 0.0))


def test_evaluate_envelope_breach_sets_zero_ttc_and_respects_long_threat_horizon() -> None:
    airspace = _open_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=0.0,
        vy_mps=0.0,
        battery_pct=85.0,
    )
    # Already inside collision_threshold (10m <= 15m) with slow closing speed (t_cpa=20s > threat_horizon=10s)
    b_lat, b_lon = enu_to_latlon(0.0, 10.0, pose.lat, pose.lon)
    breaching = ObstacleTrack(
        track_id="trk_breach",
        label="Close Mast",
        lat=b_lat,
        lon=b_lon,
        alt_m=30.0,
        vy_mps=-0.5,
        radius_m=3.0,
    )
    state_breach = evaluate_envelope(airspace, pose, [breaching], threat_horizon_s=10.0)
    assert state_breach.tracks[0].ttc_s == 0.0
    assert state_breach.tracks[0].threat_level == "CRITICAL"

    # Distant threat at 100m closing at 5 m/s -> t_cpa = 20s; with threat_horizon_s=25.0 must not clamp to 15s
    far_lat, far_lon = enu_to_latlon(0.0, 100.0, pose.lat, pose.lon)
    far_threat = ObstacleTrack(
        track_id="trk_far",
        label="Long-Range Aircraft",
        lat=far_lat,
        lon=far_lon,
        alt_m=30.0,
        vy_mps=-5.0,
        radius_m=3.0,
    )
    state_far = evaluate_envelope(airspace, pose, [far_threat], threat_horizon_s=25.0)
    assert state_far.tracks[0].t_cpa_s is not None and abs(state_far.tracks[0].t_cpa_s - 20.0) < 0.2
    assert state_far.tracks[0].ttc_s is not None and abs(state_far.tracks[0].ttc_s - 20.0) < 0.2


def test_evaluate_envelope_pred_alt_floor_heading_wrap_and_param_validation() -> None:
    airspace = _open_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=359.96,
        battery_pct=85.0,
    )
    o_lat, o_lon = enu_to_latlon(0.0, 50.0, pose.lat, pose.lon)
    descending = ObstacleTrack(
        track_id="trk_desc",
        label="Descending UAV",
        lat=o_lat,
        lon=o_lon,
        alt_m=2.0,
        vz_mps=-5.0,
        radius_m=2.0,
    )

    state = evaluate_envelope(airspace, pose, [descending])
    assert state.heading_deg == 0.0
    assert state.tracks[0].predicted_alt_m == 0.0

    for kwargs in (
        {"half_width_m": 0.0},
        {"half_height_m": -1.0},
        {"safety_radius_m": 0.0},
        {"threat_horizon_s": -5.0},
        {"safety_radius_m": float("nan")},
    ):
        with pytest.raises(ValueError):
            evaluate_envelope(airspace, pose, [], **kwargs)
