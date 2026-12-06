"""Tests for local ENU projections, polygon offsets, and A* collision-free NFZ path planning."""

from __future__ import annotations

from drone_ops.flight.airspace import (
    enu_to_latlon,
    haversine_m,
    inflate_polygon_enu,
    latlon_to_enu,
    min_distance_segment_to_polygon,
    polygon_to_enu,
    segment_intersects_polygon,
)
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.models import GeoPoint, NoFlyZone
from drone_ops.sites.presets import build_default_sites


def test_enu_roundtrip_sub_decimeter_accuracy() -> None:
    origin_lat, origin_lon = 51.8830, 4.3540
    target_lat, target_lon = 51.8848, 4.3568
    east, north = latlon_to_enu(target_lat, target_lon, origin_lat, origin_lon)
    rt_lat, rt_lon = enu_to_latlon(east, north, origin_lat, origin_lon)
    assert haversine_m(target_lat, target_lon, rt_lat, rt_lon) < 0.1


def test_inflate_polygon_enu_expands_area_and_clears_raw() -> None:
    square = [(-20.0, -20.0), (20.0, -20.0), (20.0, 20.0), (-20.0, 20.0)]
    inflated = inflate_polygon_enu(square, buffer_m=15.0)
    assert len(inflated) == 4
    assert all(abs(x) >= 34.5 and abs(y) >= 34.5 for x, y in inflated)


def test_astar_detours_around_flare_stack_nfz_outbound_and_rth() -> None:
    rotterdam = build_default_sites()[0]
    target = GeoPoint(lat=51.8848, lon=4.3568)
    plan = plan_collision_free_route(
        origin=rotterdam.dock_home,
        target=target,
        inspection_alt_m=32.0,
        perimeter=rotterdam.perimeter,
        nfzs=rotterdam.no_fly_zones,
        cruise_speed_mps=10.5,
    )
    assert plan.valid is True
    assert plan.detour_applied is True
    assert "flare_stack_nfz" in plan.avoided_nfz_ids
    assert plan.routed_distance_m > plan.direct_distance_m
    assert plan.min_nfz_clearance_m > 10.0

    nfz_enu = polygon_to_enu(
        rotterdam.no_fly_zones[0].polygon, rotterdam.dock_home.lat, rotterdam.dock_home.lon
    )
    # Check outbound legs
    for i in range(len(plan.waypoints) - 1):
        p1 = latlon_to_enu(
            plan.waypoints[i].lat, plan.waypoints[i].lon, rotterdam.dock_home.lat, rotterdam.dock_home.lon
        )
        p2 = latlon_to_enu(
            plan.waypoints[i + 1].lat, plan.waypoints[i + 1].lon, rotterdam.dock_home.lat, rotterdam.dock_home.lon
        )
        assert not segment_intersects_polygon(p1, p2, nfz_enu)
        assert min_distance_segment_to_polygon(p1, p2, nfz_enu) > 0.0

    # Check mirrored RTH legs back to dock
    rth_pts = [plan.waypoints[-1], *plan.rth_waypoints]
    for i in range(len(rth_pts) - 1):
        p1 = latlon_to_enu(
            rth_pts[i].lat, rth_pts[i].lon, rotterdam.dock_home.lat, rotterdam.dock_home.lon
        )
        p2 = latlon_to_enu(
            rth_pts[i + 1].lat, rth_pts[i + 1].lon, rotterdam.dock_home.lat, rotterdam.dock_home.lon
        )
        assert not segment_intersects_polygon(p1, p2, nfz_enu)


def test_astar_detours_on_mojave_and_singapore_global_sites() -> None:
    sites = {s.site_id: s for s in build_default_sites()}

    mojave = sites["mojave_solar"]
    m_plan = plan_collision_free_route(
        origin=mojave.dock_home,
        target=GeoPoint(lat=35.0129, lon=-117.6705),
        inspection_alt_m=28.0,
        perimeter=mojave.perimeter,
        nfzs=mojave.no_fly_zones,
    )
    assert m_plan.valid is True
    assert m_plan.detour_applied is True
    assert "hv_corridor_nfz" in m_plan.avoided_nfz_ids

    sg = sites["singapore_port"]
    sg_plan = plan_collision_free_route(
        origin=sg.dock_home,
        target=GeoPoint(lat=1.2658, lon=103.8252),
        inspection_alt_m=32.0,
        perimeter=sg.perimeter,
        nfzs=sg.no_fly_zones,
    )
    assert sg_plan.valid is True
    assert sg_plan.detour_applied is True
    assert "sts_crane_nfz" in sg_plan.avoided_nfz_ids


def test_direct_route_when_corridor_unobstructed() -> None:
    rotterdam = build_default_sites()[0]
    south_jetty = GeoPoint(lat=51.8842, lon=4.3522)
    plan = plan_collision_free_route(
        origin=rotterdam.dock_home,
        target=south_jetty,
        inspection_alt_m=30.0,
        perimeter=rotterdam.perimeter,
        nfzs=rotterdam.no_fly_zones,
    )
    assert plan.valid is True
    assert plan.detour_applied is False
    assert len(plan.waypoints) == 2


def test_rejects_target_inside_nfz_and_outside_perimeter() -> None:
    rotterdam = build_default_sites()[0]
    inside_nfz = plan_collision_free_route(
        origin=rotterdam.dock_home,
        target=GeoPoint(lat=51.8838, lon=4.3557),
        inspection_alt_m=30.0,
        perimeter=rotterdam.perimeter,
        nfzs=rotterdam.no_fly_zones,
    )
    assert inside_nfz.valid is False

    outside_perim = plan_collision_free_route(
        origin=rotterdam.dock_home,
        target=GeoPoint(lat=51.8950, lon=4.3700),
        inspection_alt_m=30.0,
        perimeter=rotterdam.perimeter,
        nfzs=rotterdam.no_fly_zones,
    )
    assert outside_perim.valid is False


def test_altitude_layered_nfz_allows_overflight_above_ceiling() -> None:
    rotterdam = build_default_sites()[0]
    low_nfz = NoFlyZone(
        nfz_id="low_crane",
        name="Low Crane",
        polygon=rotterdam.no_fly_zones[0].polygon,
        min_alt_m=0.0,
        max_alt_m=25.0,
        buffer_m=15.0,
    )
    plan = plan_collision_free_route(
        origin=rotterdam.dock_home,
        target=GeoPoint(lat=51.8848, lon=4.3568),
        inspection_alt_m=45.0,
        perimeter=rotterdam.perimeter,
        nfzs=[low_nfz],
    )
    assert plan.valid is True
    assert plan.detour_applied is False
