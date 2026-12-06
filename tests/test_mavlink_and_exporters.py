"""Tests for MAVLink v2 wire codec, UDP loopback hardware adapter, and QGC/WPL/GeoJSON exporters."""

from __future__ import annotations

import socket
import struct
import threading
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

    adapter = MavlinkAdapter(
        uri=f"udp:127.0.0.1:{port}",
        start_listener=True,
        handshake_timeout_s=1.5,
        initial_request_wait_s=0.8,
        command_ack_timeout_s=1.5,
        flight_timeout_s=3.0,
    )
    client = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    client.settimeout(0.2)
    stop_evt = threading.Event()
    received_ids: list[int] = []
    mission_count_total = 0

    def _autopilot_sim() -> None:
        nonlocal mission_count_total
        hb = pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x00, 4, 3), seq=1, sysid=1, compid=1)
        sys_p = pack_mavlink_v2(
            1, struct.pack("<IIIHHhHHHHHHb", 0x1F, 0x1F, 0x1F, 0, 24200, 1000, 0, 0, 0, 0, 0, 0, 91), seq=2, sysid=1, compid=1
        )
        gps_p = pack_mavlink_v2(
            24, struct.pack("<QiiiHHHHBB", 0, 518830000, 43540000, 15000, 90, 120, 0, 0, 3, 18), seq=3, sysid=1, compid=1
        )
        client.sendto(hb + sys_p + gps_p, ("127.0.0.1", port))

        seq_tx = 4
        next_req = 0
        expected_count = 0
        expected_mtype = 0
        while not stop_evt.is_set():
            try:
                data, _ = client.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                break
            for f in parse_mavlink_v2(data):
                received_ids.append(f.msgid)
                if f.msgid == 45:  # MISSION_CLEAR_ALL
                    mtype = f.payload[2] if len(f.payload) > 2 else 0
                    client.sendto(pack_mavlink_v2(47, struct.pack("<BBBB", 255, 190, 0, mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif f.msgid == 44:  # MISSION_COUNT
                    expected_count = struct.unpack_from("<H", f.payload, 0)[0]
                    expected_mtype = f.payload[4] if len(f.payload) > 4 else 0
                    if expected_mtype == 0:
                        mission_count_total = expected_count
                    next_req = 0
                    client.sendto(pack_mavlink_v2(51, struct.pack("<HBBB", next_req, 255, 190, expected_mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif f.msgid == 73:  # MISSION_ITEM_INT
                    wp_seq = struct.unpack_from("<H", f.payload, 28)[0]
                    next_req = wp_seq + 1
                    if next_req < expected_count:
                        client.sendto(pack_mavlink_v2(51, struct.pack("<HBBB", next_req, 255, 190, expected_mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    else:
                        client.sendto(pack_mavlink_v2(47, struct.pack("<BBBB", 255, 190, 0, expected_mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif f.msgid == 76:  # COMMAND_LONG
                    cmd = struct.unpack_from("<H", f.payload, 28)[0]
                    client.sendto(pack_mavlink_v2(77, struct.pack("<HB", cmd, 0), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                    if cmd == 300:  # MAV_CMD_MISSION_START -> stream arrived position + reached
                        pos_p = pack_mavlink_v2(
                            33,
                            struct.pack("<IiiiihhhH", 500, 518842000, 43522000, 30000, 30000, 0, 0, 0, 9000),
                            seq=seq_tx,
                            sysid=1,
                            compid=1,
                        )
                        seq_tx += 1
                        reached = pack_mavlink_v2(
                            46,
                            struct.pack("<H", max(0, mission_count_total - 1)),
                            seq=seq_tx,
                            sysid=1,
                            compid=1,
                        )
                        seq_tx += 1
                        client.sendto(pos_p + reached, ("127.0.0.1", port))

    t = threading.Thread(target=_autopilot_sim, daemon=True)
    t.start()
    try:
        for _ in range(30):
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
        arrived, _ = adapter.execute_flight(site, alarm, plan, preflight)
        assert abs(arrived.altitude_m - 30.0) < 0.2
        adapter.emergency_stop()
        time.sleep(0.1)

        # Should have emitted MISSION_COUNT (44), MISSION_CLEAR_ALL (45), MISSION_ITEM_INT (73), and COMMAND_LONG (76)
        assert 44 in received_ids
        assert 45 in received_ids
        assert 73 in received_ids
        assert 76 in received_ids
    finally:
        stop_evt.set()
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
