"""Tests for MAVLink v2 wire codec, UDP loopback hardware adapter, and QGC/WPL/GeoJSON exporters."""

from __future__ import annotations

import socket
import struct
import time
from pathlib import Path

from drone_ops.adapters.http_companion import HttpCompanionAdapter
from drone_ops.adapters.mavlink_adapter import MavlinkAdapter, pack_mavlink_v2, parse_mavlink_v2
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.flight.exporters import export_geojson, export_mavlink_waypoints, export_qgc_plan
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.models import AlarmWebhook, GeoPoint
from drone_ops.sites.presets import build_default_sites
from drone_ops.storage import OpsStore


def test_mavlink_v2_codec_roundtrip_and_telemetry_ingestion() -> None:
    hb_payload = struct.pack("<IBBBBB", 0, 2, 12, 0x80, 4, 3)
    # SYS_STATUS: 3*I (12) + H (2) + H voltage (2, offset 14) + h (2) + 6*H (12) + b battery_remaining (1, offset 30) = 31 bytes
    sys_payload = struct.pack("<IIIHHhHHHHHHb", 0, 0, 0, 0, 24100, 1200, 0, 0, 0, 0, 0, 0, 88)
    # GPS_RAW_INT: Q time_usec (8) + i lat (4) + i lon (4) + i alt (4) + H eph (2, offset 20) + 3*H (6) + B fix_type (1) + B satellites_visible (1, offset 29) = 30 bytes
    gps_payload = struct.pack("<QiiiHHHHBB", 0, 518830000, 43540000, 15000, 85, 110, 0, 0, 3, 17)
    pos_payload = struct.pack("<IiiiihhhH", 100, 518830000, 43540000, 15000, 32000, 500, 0, 0, 9000)

    stream = (
        pack_mavlink_v2(0, hb_payload, seq=1, sysid=1, compid=1)
        + pack_mavlink_v2(1, sys_payload, seq=2, sysid=1, compid=1)
        + pack_mavlink_v2(24, gps_payload, seq=3, sysid=1, compid=1)
        + pack_mavlink_v2(33, pos_payload, seq=4, sysid=1, compid=1)
    )
    frames = parse_mavlink_v2(stream)
    assert [f.msgid for f in frames] == [0, 1, 24, 33]

    adapter = MavlinkAdapter(uri="udp:127.0.0.1:0", start_listener=False)
    for f in frames:
        adapter.ingest_frame(f)

    status = adapter.get_status()
    assert status["connected"] is True
    assert status["armed"] is True
    assert status["battery_pct"] == 88.0
    assert status["gps_sats"] == 17
    assert abs(status["lat"] - 51.883) < 1e-5


def test_mavlink_live_udp_loopback_and_mission_tx() -> None:
    # Reserve an ephemeral free UDP port on localhost
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    adapter = MavlinkAdapter(uri=f"udp:127.0.0.1:{port}", start_listener=True)
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.settimeout(2.0)
    try:
        hb = pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x00, 4, 3), seq=1, sysid=1, compid=1)
        sys_p = pack_mavlink_v2(
            1, struct.pack("<IIIHHhHHHHHHb", 0, 0, 0, 0, 24200, 1000, 0, 0, 0, 0, 0, 0, 91), seq=2, sysid=1, compid=1
        )
        gps_p = pack_mavlink_v2(
            24, struct.pack("<QiiiHHHHBB", 0, 518830000, 43540000, 15000, 90, 120, 0, 0, 3, 18), seq=3, sysid=1, compid=1
        )
        client.sendto(hb + sys_p + gps_p, ("127.0.0.1", port))

        for _ in range(25):
            if adapter.get_status()["connected"]:
                break
            time.sleep(0.05)

        st = adapter.get_status()
        assert st["connected"] is True
        assert st["battery_pct"] == 91.0
        assert st["gps_sats"] == 18

        site = build_default_sites()[0]
        alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")
        preflight = adapter.read_preflight_telemetry(site, alarm)
        plan = plan_collision_free_route(
            site.dock_home, GeoPoint(lat=51.8842, lon=4.3522), 30.0, site.perimeter, site.no_fly_zones
        )
        adapter.execute_flight(site, alarm, plan, preflight)
        adapter.emergency_stop()

        received_ids: list[int] = []
        deadline = time.time() + 1.5
        while time.time() < deadline and len(received_ids) < 5:
            try:
                data, _ = client.recvfrom(4096)
                received_ids.extend(f.msgid for f in parse_mavlink_v2(data))
            except TimeoutError:
                break

        # Should have emitted MISSION_COUNT (44), MISSION_ITEM_INT (73), and COMMAND_LONG (76)
        assert 44 in received_ids
        assert 73 in received_ids
        assert 76 in received_ids
    finally:
        client.close()
        adapter.close()


def test_mavlink_offline_blocks_preflight_safely() -> None:
    site = build_default_sites()[0]
    adapter = MavlinkAdapter(uri="udp:127.0.0.1:0", start_listener=False)
    tel = adapter.read_preflight_telemetry(
        site,
        AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Check jetty"),
    )
    assert tel.dock_online is False
    assert adapter.get_status()["connected"] is False


def test_http_companion_unconfigured_fails_safely() -> None:
    comp = HttpCompanionAdapter(base_url="")
    st = comp.get_status()
    assert st["connected"] is False
    assert st["configured"] is False


def test_exporters_qgc_waypoints_and_geojson(tmp_path: Path) -> None:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    orch = MissionOrchestrator(store=OpsStore(settings.db_path), settings=settings)
    site = orch.get_active_site("rotterdam_refinery")
    sc = next(s for s in site.scenarios if s.scenario_id == "tank_farm_intrusion")
    mission = orch.execute_alarm(AlarmWebhook(**sc.alarm))

    qgc = export_qgc_plan(mission, site)
    assert qgc["fileType"] == "Plan"
    assert len(qgc["mission"]["items"]) >= 4
    assert len(qgc["geoFence"]["polygons"]) >= 2

    wpl = export_mavlink_waypoints(mission)
    assert wpl.startswith("QGC WPL 110\n")
    assert "\t22\t" in wpl

    gj = export_geojson(site, mission)
    assert gj["type"] == "FeatureCollection"
    kinds = {f["properties"]["kind"] for f in gj["features"]}
    assert {"site_perimeter", "no_fly_zone", "dock_home", "outbound_route"}.issubset(kinds)
