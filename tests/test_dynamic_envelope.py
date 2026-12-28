"""Unit tests for dynamic_envelope geometry, 4D CPA/TTC, constraints, DJI OSD, and 50 Hz rate."""

from __future__ import annotations

import math
import time

import pytest
from pydantic import ValidationError

from dynamic_envelope import (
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
    NoFlyZone,
    ObstacleTrack,
    build_envelope_corners,
    compute_4d_cpa,
    compute_effective_horizon,
    compute_rejoin_leg,
    compute_velocity_scaled_clearance,
    evaluate_envelope,
    evaluate_fleet_deconfliction,
    is_point_geofence_safe,
    is_segment_geofence_safe,
    pose_from_dji_osd,
    select_alternate_landing_pad,
)
from dynamic_envelope.geometry import (
    enu_to_latlon,
    haversine_m,
    inflate_polygon_enu,
    point_in_polygon_2d,
    segment_intersects_polygon_2d,
    segment_within_polygon_2d,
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
        {"wind_mps": -1.0},
    ):
        with pytest.raises(ValueError):
            evaluate_envelope(airspace, pose, [], **kwargs)


# --- Velocity-scaled strategic well-clear, intruder class profiles & RALP diversion ---


def _geo_at(origin: GeoPoint, east_m: float, north_m: float) -> GeoPoint:
    lat, lon = enu_to_latlon(east_m, north_m, origin.lat, origin.lon)
    return GeoPoint(lat=lat, lon=lon)


def _large_airspace(max_altitude_m: float = 120.0) -> AirspaceConfig:
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    perimeter = _rect_poly_enu(origin, -1500.0, 1500.0, -1500.0, 1500.0)
    return AirspaceConfig(
        origin=origin,
        perimeter=perimeter,
        no_fly_zones=[],
        max_altitude_m=max_altitude_m,
        reserve_battery_pct=20.0,
    )


def test_compute_velocity_scaled_clearance_and_effective_horizon_profiles() -> None:
    # Manned / ADS-B traffic: velocity-scaled well-clear [120m..500m], 30m vertical, 60s horizon
    assert compute_velocity_scaled_clearance("manned_aircraft", 5.0, 12.0) == (120.0, 30.0)
    assert compute_velocity_scaled_clearance("helicopter", 30.0, 12.0) == (300.0, 30.0)
    assert compute_velocity_scaled_clearance("adsb_aircraft", 80.0, 12.0) == (500.0, 30.0)
    assert compute_effective_horizon("manned_aircraft", 10.0) == 60.0
    assert compute_effective_horizon("helicopter", 75.0) == 75.0
    assert compute_effective_horizon("adsb_aircraft", 10.0) == 60.0

    # Static / slow structures: 15-30m horizontal buffer, 15s minimum horizon
    crane_h, crane_v = compute_velocity_scaled_clearance("crane", 0.0, 12.0)
    assert 15.0 <= crane_h <= 30.0
    assert crane_v >= 12.0
    tower_h, _ = compute_velocity_scaled_clearance("tower", 10.0, 12.0)
    assert 15.0 <= tower_h <= 30.0
    struct_h, _ = compute_velocity_scaled_clearance("structure", 60.0, 12.0)
    assert struct_h == 30.0
    assert compute_effective_horizon("crane", 10.0) == 15.0

    # UAV / drone / unknown: exact existing base radius and horizon
    assert compute_velocity_scaled_clearance("uav", 15.0, 12.0) == (12.0, 12.0)
    assert compute_velocity_scaled_clearance("drone", 20.0, 14.0) == (14.0, 14.0)
    assert compute_velocity_scaled_clearance("unknown", 10.0, 12.0) == (12.0, 12.0)
    assert compute_effective_horizon("uav", 10.0) == 10.0
    assert compute_effective_horizon("drone", 10.0) == 10.0

    with pytest.raises(ValueError, match="closing_speed_mps"):
        compute_velocity_scaled_clearance("uav", float("nan"), 12.0)
    with pytest.raises(ValueError, match="base_radius_m"):
        compute_velocity_scaled_clearance("uav", 5.0, 0.0)
    with pytest.raises(ValueError, match="base_horizon_s"):
        compute_effective_horizon("manned_aircraft", -1.0)


def test_strategic_manned_aircraft_60s_lookahead_triggers_altitude_step_down() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=65.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=82.0,
    )
    # Helicopter 1,500m North closing at 50 m/s -> t_cpa = 30s (detected only with 60s lookahead)
    heli_pt = _geo_at(airspace.origin, 0.0, 1500.0)
    heli = ObstacleTrack(
        track_id="trk_heli_strategic",
        label="ADS-B Medevac Helicopter",
        category="helicopter",
        sensor_sources=["adsb"],
        lat=heli_pt.lat,
        lon=heli_pt.lon,
        alt_m=80.0,
        vy_mps=-45.0,
        radius_m=5.0,
    )

    state = evaluate_envelope(airspace, pose, [heli], threat_horizon_s=10.0)
    assert state.status == "AVOIDING"
    # CPA is at 30.0s (1500m / 50 m/s), while cylindrical well-clear entry (505m radius) is at 19.9s
    assert state.tracks[0].t_cpa_s is not None and abs(state.tracks[0].t_cpa_s - 30.0) < 0.5
    assert state.tracks[0].ttc_s is not None and abs(state.tracks[0].ttc_s - 19.9) < 0.5
    assert state.avoidance.deconfliction_mode == "STRATEGIC"
    assert state.avoidance.action == "ALTITUDE_STEP_DOWN"
    assert state.avoidance.offset_alt_m < 0.0
    assert state.avoidance.target_alt_m is not None and state.avoidance.target_alt_m <= 40.0
    assert state.avoidance.geofence_safe is True
    assert state.avoidance.battery_safe is True


def test_strategic_manned_aircraft_vertically_separated_no_false_alarm() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=40.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=80.0,
    )
    # ADS-B aircraft overhead at 105m AGL (65m vertical separation > 30m + 5m well-clear)
    ac_pt = _geo_at(airspace.origin, 0.0, 900.0)
    aircraft = ObstacleTrack(
        track_id="trk_adsb_high",
        label="ADS-B Cessna",
        category="adsb_aircraft",
        sensor_sources=["adsb"],
        lat=ac_pt.lat,
        lon=ac_pt.lon,
        alt_m=105.0,
        vy_mps=-45.0,
        radius_m=5.0,
    )

    state = evaluate_envelope(airspace, pose, [aircraft])
    assert state.tracks[0].ttc_s is None
    assert state.status != "AVOIDING"
    assert state.avoidance.action == "NONE"


def test_strategic_manned_aircraft_congested_diverts_to_alternate_pad() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=36.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=75.0,
    )
    # Low-altitude manned helicopter at 38m AGL -> step-down to 15m floor gives only 23m (< 35m vert clear)
    heli_pt = _geo_at(airspace.origin, 0.0, 1000.0)
    heli = ObstacleTrack(
        track_id="trk_low_heli",
        label="Low-Altitude Patrol Helicopter",
        category="manned_aircraft",
        sensor_sources=["adsb"],
        lat=heli_pt.lat,
        lon=heli_pt.lon,
        alt_m=38.0,
        vy_mps=-45.0,
        radius_m=5.0,
    )
    pads = [
        LandingPad(
            pad_id="dock_home",
            name="Primary Home Dock",
            location=_geo_at(airspace.origin, 0.0, -100.0),
            available=False,
            is_primary=True,
        ),
        LandingPad(
            pad_id="ralp_west",
            name="West Perimeter RALP",
            location=_geo_at(airspace.origin, -220.0, -50.0),
            available=True,
            is_primary=False,
        ),
    ]

    state = evaluate_envelope(airspace, pose, [heli], landing_pads=pads, wind_mps=4.0)
    assert state.status == "AVOIDING"
    assert state.avoidance.deconfliction_mode == "STRATEGIC"
    assert state.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert state.avoidance.target_lat == pads[1].location.lat
    assert state.avoidance.target_lon == pads[1].location.lon
    assert state.avoidance.target_alt_m == 0.0
    assert state.avoidance.geofence_safe is True
    assert state.avoidance.battery_safe is True


def test_strategic_manned_aircraft_without_pads_falls_back_to_strategic_hold_yield() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=35.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    # Fast low helicopter -> solver must NOT pretend a 16m lateral sidestep works; falls back to HOLD_YIELD
    heli_pt = _geo_at(airspace.origin, 0.0, 600.0)
    heli = ObstacleTrack(
        track_id="trk_fast_heli",
        label="Coast Guard Helicopter",
        category="manned_aircraft",
        sensor_sources=["adsb"],
        lat=heli_pt.lat,
        lon=heli_pt.lon,
        alt_m=36.0,
        vy_mps=-45.0,
        radius_m=5.0,
    )

    state = evaluate_envelope(airspace, pose, [heli])
    assert state.status == "AVOIDING"
    assert state.avoidance.deconfliction_mode == "STRATEGIC"
    assert state.avoidance.action == "HOLD_YIELD"
    assert state.avoidance.geofence_safe is True


def test_static_structure_profile_applies_wider_buffer_and_tactical_detour() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=35.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    tower_pt = _geo_at(airspace.origin, 0.0, 22.0)
    tower = ObstacleTrack(
        track_id="trk_tower",
        label="Radio Lattice Tower",
        category="tower",
        sensor_sources=["static_map", "lidar_3d"],
        lat=tower_pt.lat,
        lon=tower_pt.lon,
        alt_m=35.0,
        radius_m=3.0,
    )

    state = evaluate_envelope(airspace, pose, [tower])
    assert state.status == "AVOIDING"
    assert state.avoidance.deconfliction_mode == "TACTICAL"
    assert state.avoidance.action == "LATERAL_DETOUR_RIGHT"
    assert state.avoidance.offset_east_m >= 18.0
    assert state.avoidance.geofence_safe is True


def test_select_alternate_landing_pad_primary_jammed_picks_nearest_safe_ralp() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=40.0,
        battery_pct=65.0,
    )
    pads = [
        LandingPad(
            pad_id="dock_primary",
            name="Dock 1 (Primary)",
            location=_geo_at(airspace.origin, 50.0, 0.0),
            available=False,
            is_primary=True,
        ),
        LandingPad(
            pad_id="ralp_far",
            name="North Substation Pad",
            location=_geo_at(airspace.origin, 0.0, 600.0),
            available=True,
            is_primary=False,
        ),
        LandingPad(
            pad_id="ralp_near",
            name="East Helipad RALP",
            location=_geo_at(airspace.origin, 250.0, 0.0),
            available=True,
            is_primary=False,
        ),
    ]

    plan = select_alternate_landing_pad(
        airspace, pose, pads, wind_mps=3.0, reserve_battery_pct=15.0
    )
    assert plan is not None
    assert plan.selected_pad_id == "ralp_near"
    assert plan.selected_pad_name == "East Helipad RALP"
    assert plan.target == pads[2].location
    assert abs(plan.distance_m - 250.0) < 2.0
    assert plan.route_geofence_safe is True
    assert "Primary dock unavailable" in plan.reason


def test_select_alternate_landing_pad_skips_nfz_blocked_pad_and_picks_clear_pad() -> None:
    airspace = _large_airspace()
    # NFZ wall directly East at E=+80..+120m blocking direct flight to East pad
    wall_nfz = NoFlyZone(
        nfz_id="nfz_wall_east",
        name="High-Voltage Switchyard",
        polygon=_rect_poly_enu(airspace.origin, 80.0, 120.0, -300.0, 300.0),
        min_alt_m=0.0,
        max_alt_m=120.0,
        buffer_m=15.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [wall_nfz]})
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=40.0,
        battery_pct=70.0,
    )
    pads = [
        LandingPad(
            pad_id="ralp_blocked_east",
            name="East Pad Behind Switchyard",
            location=_geo_at(airspace.origin, 220.0, 0.0),
            available=True,
        ),
        LandingPad(
            pad_id="ralp_clear_west",
            name="West Open Pad",
            location=_geo_at(airspace.origin, -400.0, 0.0),
            available=True,
        ),
    ]

    plan = select_alternate_landing_pad(airspace, pose, pads)
    assert plan is not None
    assert plan.selected_pad_id == "ralp_clear_west"
    assert plan.route_geofence_safe is True


def test_select_alternate_landing_pad_respects_wind_limit_and_wind_battery_penalty() -> None:
    airspace = _large_airspace()
    pose_high_bat = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        battery_pct=60.0,
    )
    pads = [
        LandingPad(
            pad_id="ralp_exposed",
            name="Exposed Roof Pad",
            location=_geo_at(airspace.origin, 150.0, 0.0),
            available=True,
            max_wind_mps=8.0,
        ),
        LandingPad(
            pad_id="ralp_sheltered",
            name="Sheltered Ground Pad",
            location=_geo_at(airspace.origin, 350.0, 0.0),
            available=True,
            max_wind_mps=14.0,
        ),
    ]
    # Wind 10 m/s exceeds exposed pad limit (8 m/s) -> picks sheltered pad
    plan = select_alternate_landing_pad(airspace, pose_high_bat, pads, wind_mps=10.0)
    assert plan is not None
    assert plan.selected_pad_id == "ralp_sheltered"

    # Wind penalty on battery: 1,000m pad with 23% battery (15% reserve -> 8% budget)
    # Calm (0 m/s): ~6.1% needed -> reachable; Strong wind (10 m/s): ~10.6% needed -> rejected!
    far_pad = [
        LandingPad(
            pad_id="ralp_1km",
            name="1km Outpost Pad",
            location=_geo_at(airspace.origin, 1000.0, 0.0),
            available=True,
            max_wind_mps=15.0,
        )
    ]
    pose_tight_bat = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        battery_pct=23.0,
    )
    calm_plan = select_alternate_landing_pad(
        airspace, pose_tight_bat, far_pad, wind_mps=0.0, reserve_battery_pct=15.0
    )
    windy_plan = select_alternate_landing_pad(
        airspace, pose_tight_bat, far_pad, wind_mps=10.0, reserve_battery_pct=15.0
    )
    assert calm_plan is not None
    assert calm_plan.estimated_battery_pct < 8.0
    assert windy_plan is None


def test_select_alternate_landing_pad_returns_none_when_none_reachable() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=35.0,
        battery_pct=16.0,
    )
    assert select_alternate_landing_pad(airspace, pose, []) is None

    unavailable_only = [
        LandingPad(
            pad_id="dock_1",
            name="Offline Dock",
            location=_geo_at(airspace.origin, 50.0, 0.0),
            available=False,
            is_primary=True,
        )
    ]
    assert select_alternate_landing_pad(airspace, pose, unavailable_only) is None

    # Available pad outside battery reserve (16% - landing_pct < 15% reserve)
    out_of_battery = [
        LandingPad(
            pad_id="ralp_1",
            name="Pad 1",
            location=_geo_at(airspace.origin, 200.0, 0.0),
            available=True,
        )
    ]
    assert (
        select_alternate_landing_pad(airspace, pose, out_of_battery, reserve_battery_pct=15.0)
        is None
    )


def test_select_alternate_landing_pad_rejects_descent_nfz_and_invalid_inputs() -> None:
    airspace = _large_airspace()
    # Low-altitude NFZ (0-20m) directly over the pad: cruise at 40m is clear, descent to 0m is blocked
    pad_loc = _geo_at(airspace.origin, 200.0, 0.0)
    low_nfz = NoFlyZone(
        nfz_id="ground_hazard",
        name="Active Construction Zone",
        polygon=_rect_poly_enu(airspace.origin, 180.0, 220.0, -20.0, 20.0),
        min_alt_m=0.0,
        max_alt_m=20.0,
        buffer_m=5.0,
    )
    airspace = airspace.model_copy(update={"no_fly_zones": [low_nfz]})
    pose = DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=40.0, battery_pct=80.0)
    pads = [LandingPad(pad_id="ralp_low_nfz", name="Hazard Pad", location=pad_loc, available=True)]

    assert select_alternate_landing_pad(airspace, pose, pads) is None

    with pytest.raises(ValueError, match="wind_mps"):
        select_alternate_landing_pad(airspace, pose, pads, wind_mps=-2.0)
    with pytest.raises(ValueError, match="reserve_battery_pct"):
        select_alternate_landing_pad(airspace, pose, pads, reserve_battery_pct=105.0)
    with pytest.raises(ValidationError):
        LandingPad(pad_id="bad", name="Bad Pad", location=pad_loc, max_wind_mps=float("nan"))
    with pytest.raises(ValidationError):
        DiversionPlan(
            selected_pad_id="p1",
            selected_pad_name="Pad 1",
            target=pad_loc,
            distance_m=float("inf"),
            estimated_battery_pct=5.0,
            route_geofence_safe=True,
            reason="invalid",
        )


def test_tactical_uav_and_drone_keep_tactical_deconfliction_mode() -> None:
    airspace = _open_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    o_pt = _geo_at(airspace.origin, 0.0, 14.0)
    for cat in ("uav", "drone"):
        threat = ObstacleTrack(
            track_id=f"trk_{cat}",
            label=f"Nearby {cat.upper()}",
            category=cat,
            lat=o_pt.lat,
            lon=o_pt.lon,
            alt_m=30.0,
            vy_mps=-5.0,
            radius_m=3.0,
        )
        state = evaluate_envelope(airspace, pose, [threat])
        assert state.status == "AVOIDING"
        assert state.avoidance.deconfliction_mode == "TACTICAL"
        assert state.avoidance.action == "LATERAL_DETOUR_RIGHT"
        assert state.avoidance.offset_east_m == 16.0


# --- Phase 1A V2 upgrades: dock-first priority, wind/thermal physics, exact perimeter, fleet deconfliction ---


def test_dock_first_priority_prefers_farther_powered_dock_over_closer_ralp() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=40.0,
        battery_pct=70.0,
    )
    pads = [
        LandingPad(
            pad_id="dock_home",
            name="Dock 1 (Primary)",
            location=_geo_at(airspace.origin, 50.0, 0.0),
            available=False,
            is_primary=True,
            pad_type="dock",
        ),
        LandingPad(
            pad_id="ralp_close",
            name="Concrete RALP Pad A",
            location=_geo_at(airspace.origin, 150.0, 0.0),
            available=True,
            pad_type="ralp",
        ),
        LandingPad(
            pad_id="dock_west",
            name="Dock 2 (West Substation)",
            location=_geo_at(airspace.origin, -350.0, 0.0),
            available=True,
            pad_type="dock",
        ),
    ]

    plan = select_alternate_landing_pad(
        airspace, pose, pads, wind_mps=3.0, reserve_battery_pct=15.0
    )
    assert plan is not None
    assert plan.selected_pad_id == "dock_west"
    assert plan.pad_type == "dock"
    assert "powered alternate dock" in plan.reason
    assert "Primary dock unavailable" in plan.reason


def test_dock_first_priority_skips_occupied_dock_and_picks_next_available_dock() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=35.0,
        battery_pct=75.0,
    )
    pads = [
        LandingPad(
            pad_id="dock_home",
            name="Dock 1 (Primary)",
            location=_geo_at(airspace.origin, 40.0, 0.0),
            available=True,
            occupied=True,
            is_primary=True,
            pad_type="dock",
        ),
        LandingPad(
            pad_id="dock_busy",
            name="Dock 2 (Occupied)",
            location=_geo_at(airspace.origin, 200.0, 0.0),
            available=True,
            occupied=True,
            pad_type="dock",
        ),
        LandingPad(
            pad_id="ralp_close",
            name="Close RALP Pad",
            location=_geo_at(airspace.origin, 120.0, 0.0),
            available=True,
            pad_type="ralp",
        ),
        LandingPad(
            pad_id="dock_free",
            name="Dock 3 (North Yard)",
            location=_geo_at(airspace.origin, 0.0, 450.0),
            available=True,
            occupied=False,
            pad_type="dock",
        ),
    ]

    plan = select_alternate_landing_pad(airspace, pose, pads, reserve_battery_pct=15.0)
    assert plan is not None
    assert plan.selected_pad_id == "dock_free"
    assert plan.pad_type == "dock"
    assert "powered alternate dock" in plan.reason


def test_dock_first_priority_falls_back_to_ralp_when_all_docks_unavailable_or_occupied() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=35.0,
        battery_pct=70.0,
    )
    pads = [
        LandingPad(
            pad_id="dock_1",
            name="Dock 1 (Faulted)",
            location=_geo_at(airspace.origin, 80.0, 0.0),
            available=False,
            is_primary=True,
            pad_type="dock",
        ),
        LandingPad(
            pad_id="dock_2",
            name="Dock 2 (Occupied)",
            location=_geo_at(airspace.origin, 180.0, 0.0),
            available=True,
            occupied=True,
            pad_type="dock",
        ),
        LandingPad(
            pad_id="ralp_south",
            name="South Concrete RALP",
            location=_geo_at(airspace.origin, 0.0, -300.0),
            available=True,
            pad_type="ralp",
        ),
    ]

    plan = select_alternate_landing_pad(airspace, pose, pads, reserve_battery_pct=15.0)
    assert plan is not None
    assert plan.selected_pad_id == "ralp_south"
    assert plan.pad_type == "ralp"
    assert "unpowered RALP pad" in plan.reason


def test_wind_vector_headwind_vs_tailwind_battery_cost_and_conservative_floor() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        battery_pct=80.0,
    )
    east_pad = [
        LandingPad(
            pad_id="pad_east",
            name="East 1km Pad",
            location=_geo_at(airspace.origin, 1000.0, 0.0),
            available=True,
            max_wind_mps=25.0,
        )
    ]

    calm = select_alternate_landing_pad(airspace, pose, east_pad, wind_mps=0.0)
    default_headwind = select_alternate_landing_pad(airspace, pose, east_pad, wind_mps=10.0)
    pure_headwind = select_alternate_landing_pad(
        airspace, pose, east_pad, wind_mps=10.0, wind_from_deg=90.0
    )
    pure_tailwind = select_alternate_landing_pad(
        airspace, pose, east_pad, wind_mps=10.0, wind_from_deg=270.0
    )
    strong_tailwind = select_alternate_landing_pad(
        airspace, pose, east_pad, wind_mps=20.0, wind_from_deg=270.0
    )

    assert calm is not None and default_headwind is not None
    assert pure_headwind is not None and pure_tailwind is not None and strong_tailwind is not None
    assert abs(pure_headwind.estimated_battery_pct - default_headwind.estimated_battery_pct) < 0.05
    assert pure_tailwind.estimated_battery_pct < calm.estimated_battery_pct
    assert calm.estimated_battery_pct < pure_headwind.estimated_battery_pct
    # Conservative 0.70 cruise floor prevents unrealistic near-zero battery consumption in strong tailwinds
    expected_floor = round(1000.0 * 0.0045 * 0.70 + (1.0 + 0.02 * 30.0), 2)
    assert strong_tailwind.estimated_battery_pct >= expected_floor - 0.05

    # Tight battery (22% with 15% reserve -> 7% budget): East headwind pad fails, West tailwind pad succeeds
    pose_tight = pose.model_copy(update={"battery_pct": 22.0})
    dual_pads = [
        LandingPad(
            pad_id="pad_east_hw",
            name="East Headwind Pad",
            location=_geo_at(airspace.origin, 1000.0, 0.0),
            available=True,
            max_wind_mps=15.0,
        ),
        LandingPad(
            pad_id="pad_west_tw",
            name="West Tailwind Pad",
            location=_geo_at(airspace.origin, -1000.0, 0.0),
            available=True,
            max_wind_mps=15.0,
        ),
    ]
    downwind_plan = select_alternate_landing_pad(
        airspace,
        pose_tight,
        dual_pads,
        wind_mps=10.0,
        reserve_battery_pct=15.0,
        wind_from_deg=90.0,
    )
    assert downwind_plan is not None
    assert downwind_plan.selected_pad_id == "pad_west_tw"


def test_desert_high_temperature_50c_density_altitude_battery_derating() -> None:
    airspace = _large_airspace()
    pad = [
        LandingPad(
            pad_id="dock_desert",
            name="Bhadla Solar Dock 2",
            location=_geo_at(airspace.origin, 1000.0, 0.0),
            available=True,
            pad_type="dock",
        )
    ]
    pose_nominal = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=30.0,
        battery_pct=80.0,
    )

    plan_25c = select_alternate_landing_pad(
        airspace, pose_nominal, pad, wind_mps=0.0, ambient_temp_c=25.0
    )
    plan_35c = select_alternate_landing_pad(
        airspace, pose_nominal, pad, wind_mps=0.0, ambient_temp_c=35.0
    )
    plan_50c = select_alternate_landing_pad(
        airspace, pose_nominal, pad, wind_mps=0.0, ambient_temp_c=50.0
    )
    assert plan_25c is not None and plan_35c is not None and plan_50c is not None
    assert plan_25c.estimated_battery_pct == plan_35c.estimated_battery_pct
    # 50C is 15C above 35C -> +18% density-altitude & thermal energy penalty
    assert (
        abs(plan_50c.estimated_battery_pct - round(plan_25c.estimated_battery_pct * 1.18, 2))
        <= 0.02
    )

    # 21.5% battery (6.5% budget above 15% reserve): reachable at 25C (~6.1%), rejected at 50C (~7.2%)
    pose_tight = pose_nominal.model_copy(update={"battery_pct": 21.5})
    assert (
        select_alternate_landing_pad(
            airspace, pose_tight, pad, wind_mps=0.0, reserve_battery_pct=15.0, ambient_temp_c=25.0
        )
        is not None
    )
    assert (
        select_alternate_landing_pad(
            airspace, pose_tight, pad, wind_mps=0.0, reserve_battery_pct=15.0, ambient_temp_c=50.0
        )
        is None
    )

    with pytest.raises(ValueError, match="wind_from_deg"):
        select_alternate_landing_pad(airspace, pose_nominal, pad, wind_from_deg=float("nan"))
    with pytest.raises(ValueError, match="ambient_temp_c"):
        select_alternate_landing_pad(airspace, pose_nominal, pad, ambient_temp_c=float("inf"))


def test_exact_perimeter_edge_intersection_blocks_narrow_concave_notch_even_with_step_1() -> None:
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    # Concave perimeter with a razor-narrow 2m-wide notch at E in [0m, 2m] extending down to N=10m
    notch_enu = [
        (-60.0, -60.0),
        (60.0, -60.0),
        (60.0, 60.0),
        (2.0, 60.0),
        (2.0, 10.0),
        (0.0, 10.0),
        (0.0, 60.0),
        (-60.0, 60.0),
    ]
    perimeter = [_geo_at(origin, e, n) for e, n in notch_enu]
    airspace = AirspaceConfig(origin=origin, perimeter=perimeter, max_altitude_m=120.0)

    # With steps=10, discrete samples jump from E=-2.5m to E=+6.0m, completely missing E in [0m, 2m]
    left_pt = _geo_at(origin, -45.0, 45.0)
    right_pt = _geo_at(origin, 40.0, 45.0)

    assert is_point_geofence_safe(airspace, left_pt.lat, left_pt.lon, 30.0) is True
    assert is_point_geofence_safe(airspace, right_pt.lat, right_pt.lon, 30.0) is True
    assert is_segment_geofence_safe(airspace, left_pt, right_pt, 30.0, 30.0, steps=1) is False
    assert is_segment_geofence_safe(airspace, left_pt, right_pt, 30.0, 30.0, steps=10) is False

    # Segment staying south of the notch (N=-10m) remains strictly inside perimeter
    south_left = _geo_at(origin, -45.0, -10.0)
    south_right = _geo_at(origin, 40.0, -10.0)
    assert is_segment_geofence_safe(airspace, south_left, south_right, 30.0, 30.0, steps=1) is True


def test_segment_within_polygon_2d_exact_edge_and_vertex_cases() -> None:
    c_poly = [
        (-50.0, -50.0),
        (50.0, -50.0),
        (50.0, 50.0),
        (10.0, 50.0),
        (10.0, 0.0),
        (-10.0, 0.0),
        (-10.0, 50.0),
        (-50.0, 50.0),
    ]
    # Strictly inside lower bar
    assert segment_within_polygon_2d((-30.0, -20.0), (30.0, -20.0), c_poly) is True
    # Starts on outer boundary edge and moves inward
    assert segment_within_polygon_2d((-50.0, 10.0), (-25.0, 10.0), c_poly) is True
    # Cuts across notch from interior to interior
    assert segment_within_polygon_2d((-30.0, 25.0), (30.0, 25.0), c_poly) is False
    # Spans across notch between exact inner notch vertices (no proper crossing, exterior midpoint)
    assert segment_within_polygon_2d((-10.0, 50.0), (10.0, 50.0), c_poly) is False
    # Zero-length segment inside vs outside
    assert segment_within_polygon_2d((-30.0, 20.0), (-30.0, 20.0), c_poly) is True
    assert segment_within_polygon_2d((0.0, 20.0), (0.0, 20.0), c_poly) is False


def test_fleet_deconfliction_clear_when_horizontally_or_vertically_separated() -> None:
    airspace = _large_airspace()
    assert evaluate_fleet_deconfliction(airspace, []) == FleetDeconflictionResult(
        status="CLEAR", conflicts=[], altitude_assignments={}
    )

    drone_a = FleetDroneTrack(
        drone_id="m4td_alpha",
        dock_id="dock_1",
        pose=DronePose(
            lat=airspace.origin.lat,
            lon=airspace.origin.lon,
            alt_m=40.0,
            vx_mps=5.0,
        ),
    )
    single = evaluate_fleet_deconfliction(airspace, [drone_a])
    assert single.status == "CLEAR"
    assert single.conflicts == []

    # Horizontally separated (200m apart and diverging)
    far_pt = _geo_at(airspace.origin, 200.0, 0.0)
    drone_b_far = FleetDroneTrack(
        drone_id="m4td_bravo",
        dock_id="dock_2",
        pose=DronePose(lat=far_pt.lat, lon=far_pt.lon, alt_m=40.0, vx_mps=5.0),
    )
    res_far = evaluate_fleet_deconfliction(airspace, [drone_a, drone_b_far])
    assert res_far.status == "CLEAR"
    assert res_far.conflicts == []

    # Crossing horizontally at same position, but separated vertically by 20m (> 15m threshold)
    drone_b_high = FleetDroneTrack(
        drone_id="m4td_bravo",
        dock_id="dock_2",
        pose=DronePose(
            lat=airspace.origin.lat,
            lon=airspace.origin.lon,
            alt_m=60.0,
            vx_mps=-5.0,
        ),
    )
    res_vert = evaluate_fleet_deconfliction(airspace, [drone_a, drone_b_high])
    assert res_vert.status == "CLEAR"
    assert res_vert.conflicts == []


def test_fleet_deconfliction_converging_cpa_within_15s_assigns_sop050_layers() -> None:
    airspace = _large_airspace(max_altitude_m=120.0)
    pt_b = _geo_at(airspace.origin, 100.0, 0.0)
    # 100m apart now (> 40m), converging head-on at 20 m/s -> CPA collision in 5.0s (<= 15s)
    drones = [
        FleetDroneTrack(
            drone_id="m4td_dock1",
            dock_id="dock_1",
            pose=DronePose(
                lat=airspace.origin.lat,
                lon=airspace.origin.lon,
                alt_m=45.0,
                vx_mps=10.0,
            ),
        ),
        FleetDroneTrack(
            drone_id="m4td_dock2",
            dock_id="dock_2",
            pose=DronePose(
                lat=pt_b.lat,
                lon=pt_b.lon,
                alt_m=45.0,
                vx_mps=-10.0,
            ),
        ),
    ]

    result = evaluate_fleet_deconfliction(
        airspace, drones, horizontal_sep_m=40.0, vertical_sep_m=15.0
    )
    assert result.status == "DECONFLICTING"
    assert len(result.conflicts) == 1
    conflict = result.conflicts[0]
    assert conflict.drone_a_id == "m4td_dock1"
    assert conflict.drone_b_id == "m4td_dock2"
    assert conflict.horizontal_dist_m <= 40.0
    assert conflict.vertical_dist_m <= 15.0
    assert conflict.recommended_action == "ALTITUDE_STRATIFY"
    assert abs(conflict.assigned_alt_a_m - conflict.assigned_alt_b_m) >= 15.0
    assert 15.0 <= conflict.assigned_alt_a_m <= airspace.max_altitude_m
    assert 15.0 <= conflict.assigned_alt_b_m <= airspace.max_altitude_m
    assert "SOP-050" in conflict.reason
    assert result.altitude_assignments["m4td_dock1"] == conflict.assigned_alt_a_m
    assert result.altitude_assignments["m4td_dock2"] == conflict.assigned_alt_b_m


def test_fleet_deconfliction_clamps_layers_to_site_ceiling_and_floor() -> None:
    airspace = _large_airspace(max_altitude_m=120.0)
    pt_b = _geo_at(airspace.origin, 20.0, 0.0)

    # Near ceiling (115m and 118m): upper clamped at 120m, lower stepped down to 105m
    high_drones = [
        FleetDroneTrack(
            drone_id="d_a",
            dock_id="dock_1",
            pose=DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=115.0),
        ),
        FleetDroneTrack(
            drone_id="d_b",
            dock_id="dock_2",
            pose=DronePose(lat=pt_b.lat, lon=pt_b.lon, alt_m=118.0),
        ),
    ]
    res_high = evaluate_fleet_deconfliction(airspace, high_drones)
    assert res_high.status == "DECONFLICTING"
    assert res_high.altitude_assignments["d_a"] == 105.0
    assert res_high.altitude_assignments["d_b"] == 120.0
    assert res_high.conflicts[0].recommended_action == "ALTITUDE_STRATIFY"

    # Near ground (10m and 12m): floor enforced at 15m, upper climbed to 30m
    low_drones = [
        FleetDroneTrack(
            drone_id="d_a",
            dock_id="dock_1",
            pose=DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=10.0),
        ),
        FleetDroneTrack(
            drone_id="d_b",
            dock_id="dock_2",
            pose=DronePose(lat=pt_b.lat, lon=pt_b.lon, alt_m=12.0),
        ),
    ]
    res_low = evaluate_fleet_deconfliction(airspace, low_drones)
    assert res_low.status == "DECONFLICTING"
    assert res_low.altitude_assignments["d_a"] == 15.0
    assert res_low.altitude_assignments["d_b"] == 30.0
    assert res_low.conflicts[0].recommended_action == "ALTITUDE_STRATIFY"


def test_fleet_deconfliction_three_drone_cluster_and_tight_ceiling_hold_yield() -> None:
    airspace = _large_airspace(max_altitude_m=120.0)
    pt_b = _geo_at(airspace.origin, 15.0, 0.0)
    pt_c = _geo_at(airspace.origin, 0.0, 15.0)
    three_drones = [
        FleetDroneTrack(
            drone_id="d_1",
            dock_id="dock_1",
            pose=DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=110.0),
        ),
        FleetDroneTrack(
            drone_id="d_2",
            dock_id="dock_2",
            pose=DronePose(lat=pt_b.lat, lon=pt_b.lon, alt_m=110.0),
        ),
        FleetDroneTrack(
            drone_id="d_3",
            dock_id="dock_3",
            pose=DronePose(lat=pt_c.lat, lon=pt_c.lon, alt_m=110.0),
        ),
    ]
    res_three = evaluate_fleet_deconfliction(airspace, three_drones)
    assert res_three.status == "DECONFLICTING"
    assigned = sorted(res_three.altitude_assignments.values())
    assert assigned == [90.0, 105.0, 120.0]
    assert all(c.recommended_action == "ALTITUDE_STRATIFY" for c in res_three.conflicts)

    # Low ceiling site (max 25m -> only 10m span above 15m floor, < 15m vertical_sep_m): HOLD_YIELD
    tight_airspace = _large_airspace(max_altitude_m=25.0)
    res_tight = evaluate_fleet_deconfliction(tight_airspace, three_drones[:2], vertical_sep_m=15.0)
    assert res_tight.status == "DECONFLICTING"
    assert res_tight.conflicts[0].recommended_action == "HOLD_YIELD"
    assert all(15.0 <= alt <= 25.0 for alt in res_tight.altitude_assignments.values())


def test_fleet_deconfliction_validates_inputs_and_models() -> None:
    airspace = _large_airspace()
    d1 = FleetDroneTrack(
        drone_id="dup_id",
        dock_id="dock_1",
        pose=DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=40.0),
    )
    with pytest.raises(ValueError, match="unique"):
        evaluate_fleet_deconfliction(airspace, [d1, d1])
    with pytest.raises(ValueError, match="horizontal_sep_m"):
        evaluate_fleet_deconfliction(airspace, [], horizontal_sep_m=0.0)
    with pytest.raises(ValueError, match="vertical_sep_m"):
        evaluate_fleet_deconfliction(airspace, [], vertical_sep_m=-5.0)
    with pytest.raises(ValueError, match="lookahead_s"):
        evaluate_fleet_deconfliction(airspace, [], lookahead_s=-1.0)
    with pytest.raises(ValidationError):
        FleetConflict(
            drone_a_id="a",
            drone_b_id="b",
            horizontal_dist_m=float("nan"),
            vertical_dist_m=5.0,
            assigned_alt_a_m=40.0,
            assigned_alt_b_m=55.0,
            reason="invalid",
        )


# --- Hardening: Exact 4D cylindrical well-clear, env forwarding, diversion traffic, DJI OSD, fleet safety ---


def test_cylindrical_well_clear_exact_vertical_entry_inside_horizontal_cylinder() -> None:
    from dynamic_envelope.solver import _check_cylindrical_well_clear

    # Descending aircraft: rel_p=(200, 0, 60), rel_v=(-20, 0, -2)
    # Horizontal cylinder (R=200m) occupied for t in [0, 20]; vertical band (|z|<=30m) for t in [15, 45].
    # Both t_cpa_2d=10.0s (z=40m) and t_cpa_3d=10.20s (z=39.6m) miss the breach, while exact interval is [15, 20].
    rel_p = (200.0, 0.0, 60.0)
    rel_v = (-20.0, 0.0, -2.0)
    t_cpa_3d, _ = compute_4d_cpa(rel_p, rel_v, horizon_s=60.0)
    breach_now, breach_in_horizon, t_enter = _check_cylindrical_well_clear(
        rel_p=rel_p,
        rel_v=rel_v,
        t_cpa_3d=t_cpa_3d,
        horizon_s=60.0,
        horiz_threshold=200.0,
        vert_threshold=30.0,
    )
    assert breach_now is False
    assert breach_in_horizon is True
    assert abs(t_enter - 15.0) < 0.05

    # End-to-end check through evaluate_envelope with a descending helicopter
    airspace = _large_airspace(max_altitude_m=150.0)
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=40.0,
        heading_deg=0.0,
        battery_pct=85.0,
    )
    heli_pt = _geo_at(airspace.origin, 200.0, 0.0)
    heli = ObstacleTrack(
        track_id="trk_desc_heli",
        label="Descending Helicopter",
        category="helicopter",
        sensor_sources=["adsb"],
        lat=heli_pt.lat,
        lon=heli_pt.lon,
        alt_m=100.0,
        vx_mps=-20.0,
        vy_mps=0.0,
        vz_mps=-2.0,
        radius_m=5.0,
    )
    state = evaluate_envelope(airspace, pose, [heli])
    assert state.status == "AVOIDING"
    # vert_threshold = 30 + 5 = 35m -> vertical entry at (60 - 35) / 2 = 12.5s (while horizontally inside cylinder)
    assert state.tracks[0].ttc_s is not None
    assert abs(state.tracks[0].ttc_s - 12.5) < 0.2
    assert state.tracks[0].t_cpa_s is not None and state.tracks[0].t_cpa_s < state.tracks[0].ttc_s


def test_cylindrical_well_clear_stationary_parallel_and_edge_cases() -> None:
    from dynamic_envelope.solver import _check_cylindrical_well_clear

    # Stationary inside cylinder -> immediate breach at t=0
    assert _check_cylindrical_well_clear(
        (10.0, 0.0, 5.0), (0.0, 0.0, 0.0), 0.0, 30.0, 50.0, 15.0
    ) == (
        True,
        True,
        0.0,
    )
    # Stationary outside horizontally
    b_now, b_pred, _ = _check_cylindrical_well_clear(
        (80.0, 0.0, 5.0), (0.0, 0.0, 0.0), 0.0, 30.0, 50.0, 15.0
    )
    assert b_now is False and b_pred is False
    # Parallel horizontal pass outside radius
    b_now, b_pred, _ = _check_cylindrical_well_clear(
        (250.0, 100.0, 0.0), (0.0, -20.0, 0.0), 5.0, 30.0, 200.0, 30.0
    )
    assert b_now is False and b_pred is False
    # Parallel vertical pass outside vertical band
    b_now, b_pred, _ = _check_cylindrical_well_clear(
        (0.0, 100.0, 50.0), (0.0, -20.0, 0.0), 5.0, 30.0, 200.0, 30.0
    )
    assert b_now is False and b_pred is False
    # Pure vertical descent inside stationary horizontal cylinder -> enters at t=10.0s
    assert _check_cylindrical_well_clear(
        (50.0, 0.0, 60.0), (0.0, 0.0, -3.0), 20.0, 30.0, 120.0, 30.0
    ) == (
        False,
        True,
        10.0,
    )
    # Breach occurs strictly beyond horizon_s -> no breach within lookahead
    b_now, b_pred, _ = _check_cylindrical_well_clear(
        (50.0, 0.0, 90.0), (0.0, 0.0, -2.0), 15.0, 15.0, 120.0, 30.0
    )
    assert b_now is False and b_pred is False
    # Diverging from outside cylinder -> no future breach
    b_now, b_pred, _ = _check_cylindrical_well_clear(
        (150.0, 0.0, 0.0), (20.0, 0.0, 0.0), 0.0, 30.0, 120.0, 30.0
    )
    assert b_now is False and b_pred is False


def test_evaluate_envelope_forwards_50c_desert_derating_and_wind_direction_to_diversion() -> None:
    airspace = _large_airspace()
    # Reserve battery is 20%; 27.0% gives 7.0% budget.
    # Pad at (-1000m, -50m) needs ~6.23% at 25C (reachable) vs ~7.35% at 50C (rejected!).
    pose_tight = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=36.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=27.0,
    )
    heli_pt = _geo_at(airspace.origin, 0.0, 1000.0)
    heli = ObstacleTrack(
        track_id="trk_desert_heli",
        label="Low Patrol Helicopter",
        category="manned_aircraft",
        sensor_sources=["adsb"],
        lat=heli_pt.lat,
        lon=heli_pt.lon,
        alt_m=38.0,
        vy_mps=-45.0,
        radius_m=5.0,
    )
    pad_west = LandingPad(
        pad_id="ralp_desert_west",
        name="Bhadla West RALP",
        location=_geo_at(airspace.origin, -1000.0, -50.0),
        available=True,
        max_wind_mps=15.0,
    )

    state_25c = evaluate_envelope(
        airspace,
        pose_tight,
        [heli],
        landing_pads=[pad_west],
        wind_mps=0.0,
        ambient_temp_c=25.0,
    )
    assert state_25c.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert state_25c.avoidance.target_lat == pad_west.location.lat

    state_50c_tight = evaluate_envelope(
        airspace,
        pose_tight,
        [heli],
        landing_pads=[pad_west],
        wind_mps=0.0,
        ambient_temp_c=50.0,
    )
    assert state_50c_tight.avoidance.action == "HOLD_YIELD"

    # With sufficient battery, 50C diversion succeeds and reports +18% derated battery cost
    pose_rich = pose_tight.model_copy(update={"battery_pct": 60.0})
    state_50c_rich = evaluate_envelope(
        airspace,
        pose_rich,
        [heli],
        landing_pads=[pad_west],
        wind_mps=0.0,
        ambient_temp_c=50.0,
    )
    assert state_50c_rich.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert (
        abs(
            state_50c_rich.avoidance.extra_battery_pct
            - round(state_25c.avoidance.extra_battery_pct * 1.18, 2)
        )
        <= 0.02
    )

    # Wind direction forwarding: wind from 270 deg (West) makes West headwind unreachable and East tailwind reachable
    pad_east = LandingPad(
        pad_id="ralp_desert_east",
        name="Bhadla East RALP",
        location=_geo_at(airspace.origin, 1000.0, -50.0),
        available=True,
        max_wind_mps=15.0,
    )
    state_wind = evaluate_envelope(
        airspace,
        pose_tight,
        [heli],
        landing_pads=[pad_west, pad_east],
        wind_mps=10.0,
        wind_from_deg=270.0,
        ambient_temp_c=25.0,
    )
    assert state_wind.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert state_wind.avoidance.target_lat == pad_east.location.lat
    assert state_wind.avoidance.target_lon == pad_east.location.lon

    with pytest.raises(ValueError, match="wind_from_deg"):
        evaluate_envelope(airspace, pose_rich, [], wind_from_deg=float("nan"))
    with pytest.raises(ValueError, match="ambient_temp_c"):
        evaluate_envelope(airspace, pose_rich, [], ambient_temp_c=float("inf"))


def test_diversion_rejects_traffic_conflicting_pad_and_picks_clear_pad() -> None:
    airspace = _large_airspace()
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=36.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=75.0,
    )
    heli_pt = _geo_at(airspace.origin, 0.0, 1000.0)
    heli = ObstacleTrack(
        track_id="trk_heli_div",
        label="Low Patrol Helicopter",
        category="manned_aircraft",
        sensor_sources=["adsb"],
        lat=heli_pt.lat,
        lon=heli_pt.lon,
        alt_m=38.0,
        vy_mps=-45.0,
        radius_m=5.0,
    )

    # Closer pad directly North (0, +150m) flies into the approaching helicopter's corridor;
    # solver must reject it and choose the clear West pad (-220, -50).
    pad_north_conflict = LandingPad(
        pad_id="ralp_north_conflict",
        name="North Runway Pad",
        location=_geo_at(airspace.origin, 0.0, 150.0),
        available=True,
    )
    pad_west_clear = LandingPad(
        pad_id="ralp_west_clear",
        name="West Clear RALP",
        location=_geo_at(airspace.origin, -220.0, -50.0),
        available=True,
    )
    state = evaluate_envelope(
        airspace, pose, [heli], landing_pads=[pad_north_conflict, pad_west_clear]
    )
    assert state.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert state.avoidance.target_lat == pad_west_clear.location.lat
    assert state.avoidance.target_lon == pad_west_clear.location.lon

    # Secondary obstacle hovering mid-leg to East pad (+200, 0) forces rejection of East pad -> picks West pad
    pad_east_blocked = LandingPad(
        pad_id="ralp_east_blocked",
        name="East Pad Blocked By Crane",
        location=_geo_at(airspace.origin, 200.0, 0.0),
        available=True,
    )
    mid_crane_pt = _geo_at(airspace.origin, 100.0, 0.0)
    mid_crane = ObstacleTrack(
        track_id="trk_mid_crane",
        label="East Corridor Crane",
        category="crane",
        lat=mid_crane_pt.lat,
        lon=mid_crane_pt.lon,
        alt_m=36.0,
        radius_m=4.0,
    )
    state_sec = evaluate_envelope(
        airspace, pose, [heli, mid_crane], landing_pads=[pad_east_blocked, pad_west_clear]
    )
    assert state_sec.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert state_sec.avoidance.target_lat == pad_west_clear.location.lat

    # When only traffic-conflicting pads exist, solver falls back to HOLD_YIELD
    state_all_blocked = evaluate_envelope(
        airspace, pose, [heli, mid_crane], landing_pads=[pad_north_conflict, pad_east_blocked]
    )
    assert state_all_blocked.avoidance.action == "HOLD_YIELD"


def test_tactical_diversion_fallback_rejects_traffic_conflicting_pad() -> None:
    airspace = _open_airspace(max_altitude_m=60.0)
    # Walls block starboard/port lateral detours and ceiling blocks +10m vertical climb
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
    pose = DronePose(
        lat=airspace.origin.lat,
        lon=airspace.origin.lon,
        alt_m=55.0,
        heading_deg=0.0,
        vy_mps=5.0,
        battery_pct=85.0,
    )
    threat_pt = _geo_at(airspace.origin, 0.0, 22.0)
    threat = ObstacleTrack(
        track_id="trk_front_uav",
        label="Corridor UAV",
        category="uav",
        lat=threat_pt.lat,
        lon=threat_pt.lon,
        alt_m=49.0,
        vy_mps=-5.0,
        radius_m=3.0,
    )
    # Pad North (0, +50m) flies straight through the oncoming UAV; Pad South (0, -60m) escapes away from it
    pad_north = LandingPad(
        pad_id="ralp_n",
        name="North Pad",
        location=_geo_at(airspace.origin, 0.0, 50.0),
        available=True,
    )
    pad_south = LandingPad(
        pad_id="ralp_s",
        name="South Escape Pad",
        location=_geo_at(airspace.origin, 0.0, -60.0),
        available=True,
    )
    state = evaluate_envelope(airspace, pose, [threat], landing_pads=[pad_north, pad_south])
    assert state.avoidance.deconfliction_mode == "TACTICAL"
    assert state.avoidance.action == "DIVERT_ALTERNATE_PAD"
    assert state.avoidance.target_lat == pad_south.location.lat


def test_dji_osd_prefers_elevation_agl_over_wgs84_height_and_falls_back() -> None:
    # Elevated site (e.g. 230m ASL terrain + 35m AGL -> height=265.0, elevation=35.0 -> alt_m=35.0)
    elevated = pose_from_dji_osd(
        {
            "data": {
                "latitude": 27.539,
                "longitude": 71.915,
                "height": 265.0,
                "elevation": 35.0,
                "attitude_head": 90.0,
                "horizontal_speed": 6.0,
                "vertical_speed": 0.0,
                "battery": {"capacity_percent": 82},
            }
        }
    )
    assert elevated.alt_m == 35.0

    # Zero relative elevation (on elevated takeoff pad) must not fall back to WGS84 height
    on_pad = pose_from_dji_osd(
        {"latitude": 27.539, "longitude": 71.915, "height": 230.0, "elevation": 0.0}
    )
    assert on_pad.alt_m == 0.0

    # Negative relative elevation clamps to 0.0 without falling back to WGS84 height
    below_takeoff = pose_from_dji_osd(
        {"latitude": 27.539, "longitude": 71.915, "height": 228.5, "elevation": -1.5}
    )
    assert below_takeoff.alt_m == 0.0

    # Fallback to height when elevation is missing or None
    no_elev = pose_from_dji_osd({"latitude": 51.883, "longitude": 4.354, "height": 48.5})
    assert no_elev.alt_m == 48.5
    null_elev = pose_from_dji_osd(
        {"latitude": 51.883, "longitude": 4.354, "elevation": None, "height": 48.5}
    )
    assert null_elev.alt_m == 48.5


def test_fleet_deconfliction_avoids_nfz_blocked_altitude_layer_and_falls_back_to_hold() -> None:
    airspace = _large_airspace(max_altitude_m=120.0)
    # Overhead NFZ [55m..120m] over the conflict zone blocks climbing to 60m; solver must step down to 30m/45m
    overhead_nfz = NoFlyZone(
        nfz_id="overhead_corridor",
        name="Helicopter Approach Shelf",
        polygon=_rect_poly_enu(airspace.origin, -100.0, 150.0, -100.0, 100.0),
        min_alt_m=55.0,
        max_alt_m=120.0,
        buffer_m=0.0,
    )
    airspace_overhead = airspace.model_copy(update={"no_fly_zones": [overhead_nfz]})
    pt_b = _geo_at(airspace.origin, 20.0, 0.0)
    drones = [
        FleetDroneTrack(
            drone_id="d_alpha",
            dock_id="dock_1",
            pose=DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=45.0),
        ),
        FleetDroneTrack(
            drone_id="d_bravo",
            dock_id="dock_2",
            pose=DronePose(lat=pt_b.lat, lon=pt_b.lon, alt_m=45.0),
        ),
    ]

    res = evaluate_fleet_deconfliction(airspace_overhead, drones, vertical_sep_m=15.0)
    assert res.status == "DECONFLICTING"
    assert res.conflicts[0].recommended_action == "ALTITUDE_STRATIFY"
    alt_a = res.altitude_assignments["d_alpha"]
    alt_b = res.altitude_assignments["d_bravo"]
    assert abs(alt_a - alt_b) >= 15.0
    assert max(alt_a, alt_b) < 55.0
    assert is_segment_geofence_safe(
        airspace_overhead, airspace.origin, airspace.origin, 45.0, alt_a
    )
    assert is_segment_geofence_safe(airspace_overhead, pt_b, pt_b, 45.0, alt_b)

    # NFZ sandwich [0..38m] + [52..120m] leaves only 14m NFZ-free vertical band (< 15m sep) -> HOLD_YIELD
    lower_nfz = NoFlyZone(
        nfz_id="ground_hazard",
        name="Steam Plume Exclusion",
        polygon=_rect_poly_enu(airspace.origin, -100.0, 150.0, -100.0, 100.0),
        min_alt_m=0.0,
        max_alt_m=38.0,
        buffer_m=0.0,
    )
    tight_overhead = overhead_nfz.model_copy(update={"min_alt_m": 52.0})
    airspace_sandwich = airspace.model_copy(update={"no_fly_zones": [lower_nfz, tight_overhead]})

    res_hold = evaluate_fleet_deconfliction(airspace_sandwich, drones, vertical_sep_m=15.0)
    assert res_hold.status == "DECONFLICTING"
    assert res_hold.conflicts[0].recommended_action == "HOLD_YIELD"
    assert res_hold.altitude_assignments["d_alpha"] == 45.0
    assert res_hold.altitude_assignments["d_bravo"] == 45.0


def test_fleet_deconfliction_avoids_third_drone_altitude_collision_and_falls_back_to_hold() -> None:
    airspace = _large_airspace(max_altitude_m=120.0)
    pt_b = _geo_at(airspace.origin, 20.0, 0.0)
    pt_c = _geo_at(airspace.origin, 10.0, 0.0)

    # Drones A and B conflict at 45m; non-conflicting 3rd drone C hovers overhead at 62m (> 15m above 45m).
    # Naive stratification (45m/60m) would collide with C at 62m; solver must stratify downward to 30m/45m.
    drone_a = FleetDroneTrack(
        drone_id="d_a",
        dock_id="dock_1",
        pose=DronePose(lat=airspace.origin.lat, lon=airspace.origin.lon, alt_m=45.0),
    )
    drone_b = FleetDroneTrack(
        drone_id="d_b",
        dock_id="dock_2",
        pose=DronePose(lat=pt_b.lat, lon=pt_b.lon, alt_m=45.0),
    )
    drone_c = FleetDroneTrack(
        drone_id="d_c_overhead",
        dock_id="dock_3",
        pose=DronePose(lat=pt_c.lat, lon=pt_c.lon, alt_m=62.0),
    )

    res = evaluate_fleet_deconfliction(
        airspace, [drone_a, drone_b, drone_c], horizontal_sep_m=40.0, vertical_sep_m=15.0
    )
    assert res.status == "DECONFLICTING"
    assert len(res.conflicts) == 1
    assert res.conflicts[0].recommended_action == "ALTITUDE_STRATIFY"
    alt_a = res.altitude_assignments["d_a"]
    alt_b = res.altitude_assignments["d_b"]
    assert abs(alt_a - alt_b) >= 15.0
    assert abs(alt_a - 62.0) > 15.0
    assert abs(alt_b - 62.0) > 15.0
    assert sorted([alt_a, alt_b]) == [30.0, 45.0]

    # Add 4th non-conflicting drone D hovering below at 28m -> both climb (hits C at 62m) and descent (hits D at 28m) blocked!
    drone_d = FleetDroneTrack(
        drone_id="d_d_below",
        dock_id="dock_4",
        pose=DronePose(lat=pt_c.lat, lon=pt_c.lon, alt_m=28.0),
    )
    res_hold = evaluate_fleet_deconfliction(
        airspace,
        [drone_a, drone_b, drone_c, drone_d],
        horizontal_sep_m=40.0,
        vertical_sep_m=15.0,
    )
    assert res_hold.status == "DECONFLICTING"
    assert len(res_hold.conflicts) == 1
    assert res_hold.conflicts[0].recommended_action == "HOLD_YIELD"
    assert res_hold.altitude_assignments["d_a"] == 45.0
    assert res_hold.altitude_assignments["d_b"] == 45.0
