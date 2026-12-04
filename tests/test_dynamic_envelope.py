"""Unit and integration tests for the 4D dynamic spatial perception envelope & DAA solver."""

from __future__ import annotations

import math

from fastapi.testclient import TestClient

from drone_ops.adapters.digital_twin import DigitalTwinAdapter
from drone_ops.api.app import create_app
from drone_ops.config import Settings
from drone_ops.flight.airspace import enu_to_latlon, haversine_m
from drone_ops.flight.dynamic_envelope import (
    build_envelope_corners,
    compute_4d_cpa,
    evaluate_dynamic_envelope,
)
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.models import AlarmWebhook, DynamicObstacleTrack, GeoPoint
from drone_ops.sites.presets import build_default_sites


def _rotterdam():
    return build_default_sites()[0]


def test_build_envelope_corners_geometry() -> None:
    site = _rotterdam()
    corners = build_envelope_corners(
        site.dock_home.lat, site.dock_home.lon, half_width_m=20.0, heading_deg=0.0
    )
    assert len(corners) == 4
    expected_diag = math.sqrt(20.0**2 + 20.0**2)
    for c in corners:
        d = haversine_m(site.dock_home.lat, site.dock_home.lon, c.lat, c.lon)
        assert abs(d - expected_diag) < 0.8


def test_compute_4d_cpa_converging_and_diverging() -> None:
    t_cpa, d_cpa = compute_4d_cpa((50.0, 0.0, 0.0), (-10.0, 0.0, 0.0), horizon_s=15.0)
    assert abs(t_cpa - 5.0) < 0.05
    assert abs(d_cpa - 0.0) < 0.05

    # Diverging obstacle has t_cpa clamped at 0 and d_cpa equal to initial range
    t_div, d_div = compute_4d_cpa((50.0, 0.0, 0.0), (10.0, 0.0, 0.0), horizon_s=15.0)
    assert t_div == 0.0
    assert abs(d_div - 50.0) < 0.05


def test_dynamic_envelope_geofence_and_battery_constraints() -> None:
    site = _rotterdam()
    # Position drone inside valid airspace west of dock heading North
    d_lat, d_lon = enu_to_latlon(-80.0, 30.0, site.dock_home.lat, site.dock_home.lon)
    # Threat directly ahead at +10m North moving South toward drone
    o_lat, o_lon = enu_to_latlon(0.0, 14.0, d_lat, d_lon)
    obs = DynamicObstacleTrack(
        track_id="trk_test_1",
        label="Harbor UAV",
        category="uav",
        sensor_sources=["lidar_3d", "mmwave_radar", "adsb"],
        lat=o_lat,
        lon=o_lon,
        alt_m=32.0,
        vx_mps=0.0,
        vy_mps=-6.0,
        vz_mps=0.0,
        radius_m=4.0,
    )

    env = evaluate_dynamic_envelope(
        site=site,
        drone_lat=d_lat,
        drone_lon=d_lon,
        drone_alt_m=32.0,
        drone_heading_deg=0.0,
        drone_vx_mps=0.0,
        drone_vy_mps=4.0,
        battery_pct=82.0,
        obstacles=[obs],
    )
    assert env.status == "AVOIDING"
    assert env.avoidance.action in {"LATERAL_DETOUR_RIGHT", "LATERAL_DETOUR_LEFT", "VERTICAL_CLIMB"}
    assert env.avoidance.geofence_safe is True
    assert env.avoidance.battery_safe is True
    assert env.tracks[0].inside_envelope is True
    assert env.tracks[0].ttc_s is not None and env.tracks[0].ttc_s <= 6.0

    # Low battery near reserve threshold (20%) must fall back to HOLD_YIELD instead of expensive lateral detour
    low_bat_env = evaluate_dynamic_envelope(
        site=site,
        drone_lat=d_lat,
        drone_lon=d_lon,
        drone_alt_m=32.0,
        drone_heading_deg=0.0,
        drone_vx_mps=0.0,
        drone_vy_mps=4.0,
        battery_pct=20.2,
        obstacles=[obs],
    )
    assert low_bat_env.status == "AVOIDING"
    assert low_bat_env.avoidance.action == "HOLD_YIELD"


def test_crane_boom_daa_scenario_end_to_end() -> None:
    site = _rotterdam()
    sc = next(s for s in site.scenarios if s.scenario_id == "crane_boom_daa")
    alarm = AlarmWebhook.model_validate(sc.alarm)
    plan = plan_collision_free_route(
        origin=site.dock_home,
        target=GeoPoint(lat=alarm.lat, lon=alarm.lon),
        inspection_alt_m=32.0,
        perimeter=site.perimeter,
        nfzs=site.no_fly_zones,
        cruise_speed_mps=site.airframe.cruise_speed_mps,
    )
    adapter = DigitalTwinAdapter()
    pre = adapter.read_preflight_telemetry(site, alarm)
    _, history = adapter.execute_flight(site, alarm, plan, pre)

    envelopes = [snap.perception_envelope for snap in history if snap.perception_envelope]
    assert len(envelopes) >= 2
    assert any(env.status == "AVOIDING" for env in envelopes)
    avoid_env = next(env for env in envelopes if env.status == "AVOIDING")
    assert avoid_env.avoidance.action != "NONE"
    assert avoid_env.avoidance.geofence_safe is True
    assert len(avoid_env.corners) == 4


def test_envelope_evaluate_rest_endpoint(tmp_path) -> None:
    cfg = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    cfg.auth_enabled = False
    app = create_app(cfg)
    with TestClient(app) as client:
        site = _rotterdam()
        d_lat, d_lon = enu_to_latlon(-60.0, 20.0, site.dock_home.lat, site.dock_home.lon)
        o_lat, o_lon = enu_to_latlon(0.0, 10.0, d_lat, d_lon)

        resp = client.post(
            "/api/v1/envelope/evaluate",
            json={
                "site_id": site.site_id,
                "drone_lat": d_lat,
                "drone_lon": d_lon,
                "drone_alt_m": 30.0,
                "drone_heading_deg": 0.0,
                "drone_vy_mps": 6.0,
                "battery_pct": 85.0,
                "obstacles": [
                    {
                        "track_id": "trk_api_uav",
                        "label": "Rogue Quadrotor",
                        "category": "uav",
                        "sensor_sources": ["lidar_3d", "mmwave_radar"],
                        "lat": o_lat,
                        "lon": o_lon,
                        "alt_m": 30.0,
                        "vx_mps": 0.0,
                        "vy_mps": -4.0,
                        "vz_mps": 0.0,
                        "radius_m": 3.5,
                    }
                ],
            },
        )
        assert resp.status_code == 200
        data = resp.json()
        assert data["status"] == "AVOIDING"
        assert len(data["corners"]) == 4
        assert data["avoidance"]["action"] in {"LATERAL_DETOUR_RIGHT", "LATERAL_DETOUR_LEFT", "VERTICAL_CLIMB"}
