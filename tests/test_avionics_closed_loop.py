"""Zero-Fake Avionics, Closed-Loop Flight Control, Fail-Closed Camera & Electrochemistry Tests."""

from __future__ import annotations

import json
import socket
import struct
import threading
import time
from pathlib import Path

import pytest

from drone_ops.adapters.base import AdapterError
from drone_ops.adapters.camera import CameraManager
from drone_ops.adapters.http_companion import HttpCompanionAdapter
from drone_ops.adapters.mavlink_adapter import (
    MAV_CMD_COMPONENT_ARM_DISARM,
    MAV_CMD_DO_REPOSITION,
    MavlinkAdapter,
    derive_signing_key,
    pack_mavlink_v2,
    parse_mavlink_v2,
    parse_mavlink_v2_stream,
)
from drone_ops.adapters.ros2_adapter import Ros2BridgeAdapter
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.flight.physics import estimate_lipo_pack_voltage
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.models import AlarmWebhook, GeoPoint
from drone_ops.sites.presets import build_default_sites
from drone_ops.storage import OpsStore


def _healthy_mavlink_bundle(seq_start: int = 1, sysid: int = 1, compid: int = 1) -> list[bytes]:
    hb = pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x00, 4, 3), seq=seq_start, sysid=sysid, compid=compid)
    sys_p = pack_mavlink_v2(
        1,
        struct.pack("<IIIHHhHHHHHHb", 0x1F, 0x1F, 0x1F, 200, 24100, 150, 0, 0, 0, 0, 0, 0, 86),
        seq=seq_start + 1,
        sysid=sysid,
        compid=compid,
    )
    gps_p = pack_mavlink_v2(
        24,
        struct.pack("<QiiiHHHHBB", 0, 518830000, 43540000, 15000, 80, 120, 0, 0, 3, 18),
        seq=seq_start + 2,
        sysid=sysid,
        compid=compid,
    )
    pos_p = pack_mavlink_v2(
        33,
        struct.pack("<IiiiihhhH", 100, 518830000, 43540000, 15000, 0, 0, 0, 0, 4500),
        seq=seq_start + 3,
        sysid=sysid,
        compid=compid,
    )
    ekf_p = pack_mavlink_v2(
        230,
        struct.pack("<QffffffffH", 0, 0.1, 0.12, 0.1, 0.15, 0.0, 0.0, 0.5, 0.8, 0x09),
        seq=seq_start + 4,
        sysid=sysid,
        compid=compid,
    )
    vib_p = pack_mavlink_v2(
        241,
        struct.pack("<QfffIII", 0, 1.5, 1.2, 2.0, 0, 0, 0),
        seq=seq_start + 5,
        sysid=sysid,
        compid=compid,
    )
    bat_p = pack_mavlink_v2(
        147,
        struct.pack("<iih10HhBBBb", 250, 2000, 2450, 4010, 4020, 4015, 4005, 4025, 4010, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 250, 0, 1, 1, 86),
        seq=seq_start + 6,
        sysid=sysid,
        compid=compid,
    )
    radio_p = pack_mavlink_v2(
        109,
        struct.pack("<HHBBBBB", 0, 0, 210, 205, 90, 160, 162),
        seq=seq_start + 7,
        sysid=sysid,
        compid=compid,
    )
    return [hb, sys_p, gps_p, pos_p, ekf_p, vib_p, bat_p, radio_p]


def test_mavlink_v2_sha256_packet_signing_and_tamper_rejection() -> None:
    key = derive_signing_key("flight-link-secret-2026")
    assert key is not None and len(key) == 32

    hb = struct.pack("<IBBBBB", 0, 2, 12, 0x80, 4, 3)
    signed_pkt = pack_mavlink_v2(0, hb, seq=7, sysid=1, compid=1, signing_key=key, timestamp_10us=123456)
    unsigned_pkt = pack_mavlink_v2(0, hb, seq=8, sysid=1, compid=1)

    parsed = parse_mavlink_v2(signed_pkt, signing_key=key, require_signed=True)
    assert len(parsed) == 1
    assert parsed[0].signed is True

    # Unsigned packets must be rejected when require_signed=True
    rejected: list[str] = []
    parsed_unsigned = parse_mavlink_v2(unsigned_pkt, signing_key=key, require_signed=True, rejected_out=rejected)
    assert parsed_unsigned == []
    assert rejected == ["unsigned_frame"]

    # Tampering a signature byte must be rejected
    tampered = bytearray(signed_pkt)
    tampered[-1] ^= 0xFF
    rejected_tamper: list[str] = []
    parsed_tamper = parse_mavlink_v2(bytes(tampered), signing_key=key, require_signed=True, rejected_out=rejected_tamper)
    assert parsed_tamper == []
    assert rejected_tamper == ["invalid_signature"]


def test_mavlink_tcp_stream_arbitrary_chunk_reassembly() -> None:
    pkts = b"".join(_healthy_mavlink_bundle())
    buf = bytearray()
    frames = []
    # Feed 3 bytes at a time across frame boundaries
    for i in range(0, len(pkts), 3):
        buf.extend(pkts[i : i + 3])
        frames.extend(parse_mavlink_v2_stream(buf))
    assert len(buf) == 0
    assert [f.msgid for f in frames] == [0, 1, 24, 33, 230, 241, 147, 109]


def test_mavlink_fail_closed_on_arm_denied_and_arrival_timeout() -> None:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    adapter = MavlinkAdapter(
        uri=f"udp:127.0.0.1:{port}",
        start_listener=True,
        handshake_timeout_s=1.0,
        initial_request_wait_s=0.6,
        command_ack_timeout_s=0.8,
        flight_timeout_s=0.6,
    )
    peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer.settimeout(0.15)
    stop_evt = threading.Event()
    arm_result = 2  # MAV_RESULT_DENIED

    def _peer() -> None:
        for seq_i, pkt in enumerate(_healthy_mavlink_bundle()):
            peer.sendto(pkt, ("127.0.0.1", port))
            del seq_i
        seq_tx = 20
        expected_count = 0
        expected_mtype = 0
        while not stop_evt.is_set():
            try:
                data, _ = peer.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                break
            for f in parse_mavlink_v2(data):
                if f.msgid == 45:
                    mtype = f.payload[2] if len(f.payload) > 2 else 0
                    peer.sendto(pack_mavlink_v2(47, struct.pack("<BBBB", 255, 190, 0, mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif f.msgid == 44:
                    expected_count = struct.unpack_from("<H", f.payload, 0)[0]
                    expected_mtype = f.payload[4] if len(f.payload) > 4 else 0
                    peer.sendto(pack_mavlink_v2(51, struct.pack("<HBBB", 0, 255, 190, expected_mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif f.msgid == 73:
                    wp_seq = struct.unpack_from("<H", f.payload, 28)[0]
                    nxt = wp_seq + 1
                    if nxt < expected_count:
                        peer.sendto(pack_mavlink_v2(51, struct.pack("<HBBB", nxt, 255, 190, expected_mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    else:
                        peer.sendto(pack_mavlink_v2(47, struct.pack("<BBBB", 255, 190, 0, expected_mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif f.msgid == 76:
                    cmd = struct.unpack_from("<H", f.payload, 28)[0]
                    res = arm_result if cmd == MAV_CMD_COMPONENT_ARM_DISARM else 0
                    peer.sendto(pack_mavlink_v2(77, struct.pack("<HB", cmd, res), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1

    t = threading.Thread(target=_peer, daemon=True)
    t.start()
    try:
        for _ in range(30):
            if adapter.get_status()["connected"]:
                break
            time.sleep(0.05)

        site = build_default_sites()[0]
        alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")
        preflight = adapter.read_preflight_telemetry(site, alarm)
        plan = plan_collision_free_route(site.dock_home, GeoPoint(lat=51.8842, lon=4.3522), 30.0, site.perimeter, site.no_fly_zones)

        # Case 1: Pre-arm rejected -> must raise AdapterError (never fake flight)
        with pytest.raises(AdapterError, match="rejected by autopilot"):
            adapter.execute_flight(site, alarm, plan, preflight)

        # Case 2: Arm succeeds, but drone never reaches target waypoint -> must timeout cleanly
        arm_result = 0
        with pytest.raises(AdapterError, match="timed out"):
            adapter.execute_flight(site, alarm, plan, preflight)
    finally:
        stop_evt.set()
        peer.close()
        adapter.close()


def test_mavlink_closed_loop_rth_waits_for_landed_state() -> None:
    probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    probe.bind(("127.0.0.1", 0))
    port = probe.getsockname()[1]
    probe.close()

    adapter = MavlinkAdapter(
        uri=f"udp:127.0.0.1:{port}",
        start_listener=True,
        command_ack_timeout_s=1.0,
        rth_timeout_s=2.0,
    )
    peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer.settimeout(0.15)
    stop_evt = threading.Event()

    def _peer() -> None:
        site = build_default_sites()[0]
        for pkt in _healthy_mavlink_bundle():
            peer.sendto(pkt, ("127.0.0.1", port))
        # Put vehicle genuinely in-air & armed at remote coordinate
        hb_air = pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x80, 4, 3), seq=20, sysid=1, compid=1)
        pos_air = pack_mavlink_v2(
            33,
            struct.pack("<IiiiihhhH", 500, 518842000, 43522000, 30000, 30000, 0, 0, 0, 0),
            seq=21,
            sysid=1,
            compid=1,
        )
        ext_air = pack_mavlink_v2(245, struct.pack("<BB", 0, 2), seq=22, sysid=1, compid=1)
        peer.sendto(hb_air + pos_air + ext_air, ("127.0.0.1", port))
        seq_tx = 23
        while not stop_evt.is_set():
            try:
                data, _ = peer.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                break
            for f in parse_mavlink_v2(data):
                if f.msgid == 76:
                    cmd = struct.unpack_from("<H", f.payload, 28)[0]
                    peer.sendto(pack_mavlink_v2(77, struct.pack("<HB", cmd, 0), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                    if cmd == 20:  # RTL -> descend, land at dock home, disarm, report ON_GROUND
                        hb_gnd = pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x00, 4, 3), seq=seq_tx, sysid=1, compid=1)
                        pos_p = pack_mavlink_v2(
                            33,
                            struct.pack("<IiiiihhhH", 999, int(site.dock_home.lat * 1e7), int(site.dock_home.lon * 1e7), 0, 0, 0, 0, 0, 0),
                            seq=seq_tx + 1,
                            sysid=1,
                            compid=1,
                        )
                        landed_p = pack_mavlink_v2(245, struct.pack("<BB", 0, 1), seq=seq_tx + 2, sysid=1, compid=1)
                        seq_tx += 3
                        peer.sendto(hb_gnd + pos_p + landed_p, ("127.0.0.1", port))

    t = threading.Thread(target=_peer, daemon=True)
    t.start()
    try:
        for _ in range(30):
            st = adapter.get_status()
            if st["connected"] and st["armed"] and st["landed_state"] == "IN_AIR":
                break
            time.sleep(0.05)

        site = build_default_sites()[0]
        alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")
        preflight = adapter.read_preflight_telemetry(site, alarm)
        plan = plan_collision_free_route(site.dock_home, GeoPoint(lat=51.8842, lon=4.3522), 30.0, site.perimeter, site.no_fly_zones)
        rth_hist = adapter.return_to_home(preflight, plan, site)
        assert rth_hist[-1].state == "LANDED"
        assert rth_hist[-1].landed_state == "ON_GROUND"
    finally:
        stop_evt.set()
        peer.close()
        adapter.close()


def test_mavlink_avionics_gates_gnss_ekf_vibration_bms_and_rf(tmp_path: Path) -> None:
    adapter = MavlinkAdapter(uri="udp:127.0.0.1:0", start_listener=False)
    for raw in _healthy_mavlink_bundle():
        for frame in parse_mavlink_v2(raw):
            adapter.ingest_frame(frame)

    site = build_default_sites()[0]
    alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")
    healthy = adapter.read_preflight_telemetry(site, alarm)
    assert healthy.gps_fix_type == 3
    assert healthy.vdop == 1.2
    assert healthy.ekf_healthy is True
    assert healthy.min_cell_voltage_v == 4.005
    assert healthy.snr_db is not None
    # Computed from RADIO_STATUS SNR (never hardcoded 95.0)
    assert healthy.link_quality_pct != 95.0

    # Inject RF sequence drops -> PDR lowers link_quality_pct dynamically
    for f in parse_mavlink_v2(pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x00, 4, 3), seq=40, sysid=1, compid=1)):
        adapter.ingest_frame(f)
    dropped = adapter.read_preflight_telemetry(site, alarm)
    assert dropped.link_quality_pct < healthy.link_quality_pct

    # Test deterministic preflight blocks via MissionOrchestrator fault injections
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    orch = MissionOrchestrator(store=OpsStore(settings.db_path), settings=settings)

    no_3d = orch.execute_alarm(alarm.model_copy(update={"gps_fix_type_override": 2}))
    assert no_3d.final_verdict == "ABORTED_PREFLIGHT"
    assert no_3d.dispatch.reason_code == "GNSS_NO_3D_FIX"

    mag_emi = orch.execute_alarm(alarm.model_copy(update={"ekf_mag_ratio_override": 1.6}))
    assert mag_emi.final_verdict == "ABORTED_PREFLIGHT"
    assert mag_emi.dispatch.reason_code == "EKF_INERTIAL_UNHEALTHY"

    bad_vib = orch.execute_alarm(alarm.model_copy(update={"vibration_rms_override": 44.0}))
    assert bad_vib.final_verdict == "ABORTED_PREFLIGHT"
    assert bad_vib.dispatch.reason_code == "EXCESSIVE_VIBRATION"

    weak_cell = orch.execute_alarm(alarm.model_copy(update={"min_cell_voltage_override": 3.18}))
    assert weak_cell.final_verdict == "ABORTED_PREFLIGHT"
    assert weak_cell.dispatch.reason_code == "BATTERY_CELL_UNDERVOLTAGE"


def test_ros2_altitude_datum_mismatch_and_zero_hardcoded_telemetry() -> None:
    site = build_default_sites()[0]
    alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")
    adapter = Ros2BridgeAdapter(bridge_url="ws://127.0.0.1:0", start_client=False)

    offline = adapter.read_preflight_telemetry(site, alarm)
    assert offline.dock_online is False
    assert offline.link_quality_pct == 0.0

    adapter.ingest_rosbridge_message(
        {
            "op": "publish",
            "topic": "/mavros/global_position/global",
            "msg": {"latitude": 35.01, "longitude": -117.02, "altitude": 650.0},
        }
    )
    tel = adapter.read_preflight_telemetry(site, alarm)

    # Without /mavros/global_position/rel_alt or /raw/satellites -> fails closed!
    assert tel.altitude_datum == "WGS84_AMSL"
    assert tel.gps_sats == 0
    assert tel.gps_fix_type == 0
    assert tel.hdop == 9.9
    assert tel.link_quality_pct == 100.0  # measured freshness right after msg, NOT hardcoded 96.0

    # Once rel_alt arrives, altitude switches strictly to AGL_RELATIVE instead of 650m AMSL
    adapter.ingest_rosbridge_message(
        {"op": "publish", "topic": "/mavros/global_position/rel_alt", "msg": {"data": 32.5}}
    )
    with adapter._lock:
        adapter._connected = True
    tel_rel = adapter.read_preflight_telemetry(site, alarm)
    assert tel_rel.altitude_datum == "AGL_RELATIVE"
    assert tel_rel.altitude_m == 32.5


def test_camera_and_companion_fail_closed_without_fake_fallback(tmp_path: Path) -> None:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    cam = CameraManager(settings=settings)
    site = build_default_sites()[0]
    alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")

    # Live hardware with no URL must fail closed (never return synthetic frame)
    with pytest.raises(AdapterError, match="refusing to substitute synthetic simulator frames"):
        cam.capture_frame(site, alarm, live_hardware=True)

    # Digital twin intentionally uses simulator frames and tags provenance cleanly
    sim_frame = cam.capture_frame(site, alarm, live_hardware=False)
    assert sim_frame.exists()
    assert cam.last_frame_source == "simulator"

    # HttpCompanionAdapter must fail closed on return_to_home when unconfigured
    comp = HttpCompanionAdapter(base_url="")
    tel = comp.read_preflight_telemetry(site, alarm)
    assert tel.dock_online is False
    assert tel.gps_sats == 0
    assert tel.telemetry_source == "COMPANION_LIVE"
    plan = plan_collision_free_route(site.dock_home, GeoPoint(lat=51.8842, lon=4.3522), 30.0, site.perimeter, site.no_fly_zones)
    with pytest.raises(AdapterError, match="Companion URL not configured"):
        comp.return_to_home(tel, plan, site)


def test_6s_lipo_voltage_sag_under_load_and_cold_temp() -> None:
    v_idle, cell_idle = estimate_lipo_pack_voltage(50.0, current_a=1.5, temp_c=25.0)
    v_load, cell_load = estimate_lipo_pack_voltage(50.0, current_a=55.0, temp_c=25.0)
    v_cold, cell_cold = estimate_lipo_pack_voltage(50.0, current_a=55.0, temp_c=0.0)

    assert v_idle > v_load > v_cold
    assert cell_idle > cell_load > cell_cold
    assert cell_cold < 3.55
    assert MAV_CMD_DO_REPOSITION == 192


def test_audit_chain_verifies_legacy_schema_and_still_catches_tampering(tmp_path: Path) -> None:
    from drone_ops.agents.incident_agent import compute_mission_hash

    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    orch = MissionOrchestrator(store=OpsStore(settings.db_path), settings=settings)

    alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect south jetty")
    mission = orch.execute_alarm(alarm)

    # Simulate a pre-upgrade stored record missing newly introduced TelemetrySnapshot/VisionResult fields
    raw = json.loads(mission.model_dump_json())
    for k in ("telemetry_source", "altitude_datum", "gps_fix_type", "ekf_healthy"):
        raw["telemetry"].pop(k, None)
    if raw.get("vision"):
        raw["vision"].pop("frame_source", None)

    legacy_hash = compute_mission_hash(
        prev_hash=raw["prev_audit_sha256"],
        mission_id=raw["mission_id"],
        site_id=raw["site_id"],
        alarm=raw["alarm"],
        flight_plan=raw.get("flight_plan"),
        energy_budget=raw.get("energy_budget"),
        dispatch=raw.get("dispatch"),
        telemetry=raw.get("telemetry"),
        recovery_attempts=raw.get("recovery_attempts", []),
        vision=raw.get("vision"),
        memory_match=raw.get("memory_match"),
        final_verdict=raw["final_verdict"],
    )
    raw["audit_sha256"] = legacy_hash
    with orch.store._connect() as conn:
        conn.execute(
            "UPDATE missions SET audit_sha256 = ?, payload_json = ? WHERE mission_id = ?",
            (legacy_hash, json.dumps(raw), mission.mission_id),
        )
        conn.commit()

    # Must still verify cleanly across Pydantic schema evolution
    ok = orch.verify_audit_chain()
    assert ok.valid is True
    assert ok.checked_missions == 1

    # Tampering a nested field inside payload_json must still fail immediately
    raw["telemetry"]["battery_pct"] = 99.9
    with orch.store._connect() as conn:
        conn.execute(
            "UPDATE missions SET payload_json = ? WHERE mission_id = ?",
            (json.dumps(raw), mission.mission_id),
        )
        conn.commit()
    broken = orch.verify_audit_chain()
    assert broken.valid is False
    assert broken.broken_at_mission_id == mission.mission_id
