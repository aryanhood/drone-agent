"""Unit tests for dynamic_envelope geometry, 4D CPA/TTC, constraints, DJI OSD, and 50 Hz rate."""

from __future__ import annotations

import math
import time

from dynamic_envelope import (
    AirspaceConfig,
    DronePose,
    GeoPoint,
    NoFlyZone,
    ObstacleTrack,
    build_envelope_corners,
    compute_4d_cpa,
    evaluate_envelope,
    pose_from_dji_osd,
)
from dynamic_envelope.geometry import enu_to_latlon, haversine_m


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
    pose = DronePose(lat=d_lat, lon=d_lon, alt_m=32.0, heading_deg=0.0, vy_mps=5.0, battery_pct=84.0)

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
    pose = DronePose(lat=d_lat, lon=d_lon, alt_m=32.0, heading_deg=0.0, vy_mps=4.0, battery_pct=20.2)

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
