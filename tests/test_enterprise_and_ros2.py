"""Enterprise, ROS 2, MAVLink Handshake, Wind Triangle, Geometry, FSM, RBAC & Ledger tests."""

from __future__ import annotations

import json
import math
import socket
import struct
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path

import pytest
from fastapi.testclient import TestClient
from websockets.sync.server import serve

from drone_ops.adapters.http_companion import HttpCompanionAdapter
from drone_ops.adapters.mavlink_adapter import (
    MAV_CMD_DO_REPOSITION,
    MavlinkAdapter,
    pack_mavlink_v2,
    parse_mavlink_v2,
)
from drone_ops.adapters.ros2_adapter import Ros2BridgeAdapter
from drone_ops.agents.orchestrator import MissionOrchestrator
from drone_ops.config import Settings
from drone_ops.core.event_bus import EventBus
from drone_ops.core.fsm import AircraftFSM, FlightBusyError, IllegalStateTransitionError
from drone_ops.flight.airspace import (
    convex_hull_2d,
    inflate_polygon_enu,
    point_in_polygon_2d,
    segment_inside_polygon,
)
from drone_ops.flight.exporters import export_ros2_nav_path
from drone_ops.flight.physics import compute_energy_budget
from drone_ops.flight.planner import plan_collision_free_route
from drone_ops.integrations.flinks import FlinkDispatcher, verify_payload_signature
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    GeoPoint,
    NoFlyZone,
    Waypoint,
)
from drone_ops.sites.presets import build_default_sites
from drone_ops.storage import OpsStore


def _make_orch(tmp_path: Path) -> MissionOrchestrator:
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    return MissionOrchestrator(store=OpsStore(settings.db_path), settings=settings)


def test_supervised_interleaved_missions_and_append_only_ledger(tmp_path: Path) -> None:
    orch = _make_orch(tmp_path)
    cfg = orch.get_fleet_config().model_copy(update={"autonomy_mode": "SUPERVISED"})
    orch.update_fleet_config(cfg)

    site = orch.get_active_site("rotterdam_refinery")
    alarm_a = AlarmWebhook(**next(s for s in site.scenarios if s.scenario_id == "tank_farm_intrusion").alarm)
    alarm_b = AlarmWebhook(**next(s for s in site.scenarios if s.scenario_id == "steam_vent_false_positive").alarm)

    m1 = orch.execute_alarm(alarm_a)
    m2 = orch.execute_alarm(alarm_b)
    assert m1.final_verdict == "AWAITING_APPROVAL"
    assert m2.final_verdict == "AWAITING_APPROVAL"
    assert m1.prev_audit_sha256 == "PENDING"

    # Approve m1 AFTER m2 was already queued -> finalized chain must stay 100% valid
    done1 = orch.approve_mission(m1.mission_id)
    done2 = orch.reject_mission(m2.mission_id, reason="False trigger")
    assert done1.final_verdict == "VERIFIED_INCIDENT"
    assert done2.final_verdict == "REJECTED_BY_OPERATOR"

    check = orch.verify_audit_chain()
    assert check.valid is True
    assert check.checked_missions == 2
    assert check.checked_ledger_entries >= 5

    # Tampering a ledger block must also be caught
    with orch.store._connect() as conn:
        conn.execute("UPDATE audit_ledger SET entry_type = 'ESTOP_CLEARED' WHERE seq = 1")
        conn.commit()
    tampered_check = orch.verify_audit_chain()
    assert tampered_check.valid is False


def test_byte_exact_hmac_signatures_for_flinks_and_http_companion(tmp_path: Path) -> None:
    captured: list[tuple[bytes, str]] = []
    secret = "super-secret-2026-key"

    class Handler(BaseHTTPRequestHandler):
        def do_POST(self) -> None:  # noqa: N802
            length = int(self.headers.get("Content-Length", "0"))
            raw = self.rfile.read(length)
            sig = self.headers.get("X-Flink-Signature") or self.headers.get("X-DroneOps-Signature") or ""
            captured.append((raw, sig))
            body = json.dumps(
                {
                    "dock_id": "D1",
                    "drone_id": "DR1",
                    "state": "INSPECTING",
                    "dock_online": True,
                    "battery_pct": 80.0,
                    "wind_kmh": 12.0,
                    "altitude_m": 32.0,
                    "lat": 51.8848,
                    "lon": 4.3568,
                    "heading_deg": 45.0,
                }
            ).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def log_message(self, format: str, *args: object) -> None:
            return None

    server = HTTPServer(("127.0.0.1", 0), Handler)
    port = server.server_address[1]
    t = threading.Thread(target=server.serve_forever, daemon=True)
    t.start()
    try:
        settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
        settings.flink_webhook_url = f"http://127.0.0.1:{port}/webhook"
        settings.flink_webhook_secret = secret
        store = OpsStore(settings.db_path)

        flinks = FlinkDispatcher(store=store, settings=settings)
        delivery = flinks.send_event("msn_test01", "drone.mission.verified_incident", {"z": 1, "a": 2})
        assert delivery.success is True

        comp = HttpCompanionAdapter(base_url=f"http://127.0.0.1:{port}", secret=secret)
        site = build_default_sites()[0]
        alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Check jetty")
        plan = plan_collision_free_route(
            site.dock_home, GeoPoint(lat=51.8842, lon=4.3522), 30.0, site.perimeter, site.no_fly_zones
        )
        preflight = comp.read_preflight_telemetry(site, alarm)
        comp.execute_flight(site, alarm, plan, preflight)

        assert len(captured) == 2
        for raw_bytes, sig_hdr in captured:
            assert verify_payload_signature(raw_bytes, sig_hdr, secret) is True
            assert verify_payload_signature(raw_bytes, sig_hdr, "wrong-secret") is False
    finally:
        server.shutdown()
        server.server_close()


def test_mavlink_strict_mission_handshake_wind_cov_and_reposition() -> None:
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
        reposition_timeout_s=2.0,
    )
    peer = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    peer.settimeout(0.2)

    stop_peer = threading.Event()
    rx_commands: list[int] = []
    rx_cmd_ints: list[tuple[int, int, int, float]] = []
    rx_msgids: list[int] = []
    mission_items_rx: list[int] = []
    fence_items_rx: list[int] = []

    def _peer_loop() -> None:
        # Send HEARTBEAT, SYS_STATUS, GPS_RAW_INT, WIND_COV (wx=3.0, wy=4.0 -> 5 m/s = 18.0 km/h)
        hb = pack_mavlink_v2(0, struct.pack("<IBBBBB", 0, 2, 12, 0x00, 4, 3), seq=1, sysid=1, compid=1)
        sys_p = pack_mavlink_v2(
            1, struct.pack("<IIIHHhHHHHHHb", 0x1F, 0x1F, 0x1F, 0, 24300, 1000, 0, 0, 0, 0, 0, 0, 92), seq=2, sysid=1, compid=1
        )
        gps_p = pack_mavlink_v2(
            24, struct.pack("<QiiiHHHHBB", 0, 518830000, 43540000, 15000, 80, 110, 0, 0, 3, 19), seq=3, sysid=1, compid=1
        )
        wind_p = pack_mavlink_v2(
            231, struct.pack("<Qffffffff", 0, 3.0, 4.0, 0.0, 0.1, 0.1, 30.0, 0.1, 0.1), seq=4, sysid=1, compid=1
        )
        peer.sendto(hb + sys_p + gps_p + wind_p, ("127.0.0.1", port))

        expected_count = 0
        expected_mtype = 0
        mission_total = 0
        next_req = 0
        seq_tx = 5
        while not stop_peer.is_set():
            try:
                data, _ = peer.recvfrom(4096)
            except TimeoutError:
                continue
            except OSError:
                break
            for frame in parse_mavlink_v2(data):
                rx_msgids.append(frame.msgid)
                if frame.msgid == 45:  # MISSION_CLEAR_ALL
                    mtype = frame.payload[2] if len(frame.payload) > 2 else 0
                    peer.sendto(pack_mavlink_v2(47, struct.pack("<BBBB", 255, 190, 0, mtype), seq=seq_tx, sysid=1, compid=1), ("127.0.0.1", port))
                    seq_tx += 1
                elif frame.msgid == 44:  # MISSION_COUNT
                    expected_count = struct.unpack_from("<H", frame.payload, 0)[0]
                    expected_mtype = frame.payload[4] if len(frame.payload) > 4 else 0
                    if expected_mtype == 0:
                        mission_total = expected_count
                    next_req = 0
                    req = pack_mavlink_v2(51, struct.pack("<HBBB", next_req, 255, 190, expected_mtype), seq=seq_tx, sysid=1, compid=1)
                    seq_tx += 1
                    peer.sendto(req, ("127.0.0.1", port))
                elif frame.msgid == 73:  # MISSION_ITEM_INT
                    wp_seq = struct.unpack_from("<H", frame.payload, 28)[0]
                    item_mtype = frame.payload[37] if len(frame.payload) > 37 else 0
                    if item_mtype == 1:
                        fence_items_rx.append(wp_seq)
                    else:
                        mission_items_rx.append(wp_seq)
                    next_req = wp_seq + 1
                    if next_req < expected_count:
                        req = pack_mavlink_v2(51, struct.pack("<HBBB", next_req, 255, 190, expected_mtype), seq=seq_tx, sysid=1, compid=1)
                        seq_tx += 1
                        peer.sendto(req, ("127.0.0.1", port))
                    else:
                        ack = pack_mavlink_v2(47, struct.pack("<BBBB", 255, 190, 0, expected_mtype), seq=seq_tx, sysid=1, compid=1)
                        seq_tx += 1
                        peer.sendto(ack, ("127.0.0.1", port))
                elif frame.msgid == 75:  # COMMAND_INT
                    x_i, y_i, z_f, cmd = struct.unpack_from("<iifH", frame.payload, 16)
                    rx_cmd_ints.append((cmd, x_i, y_i, z_f))
                    cack = pack_mavlink_v2(77, struct.pack("<HB", cmd, 0), seq=seq_tx, sysid=1, compid=1)
                    seq_tx += 1
                    peer.sendto(cack, ("127.0.0.1", port))
                    if cmd == MAV_CMD_DO_REPOSITION:
                        pos_p = pack_mavlink_v2(
                            33,
                            struct.pack("<IiiiihhhH", 900, x_i, y_i, int(z_f * 1000), int(z_f * 1000), 0, 0, 0, 9000),
                            seq=seq_tx,
                            sysid=1,
                            compid=1,
                        )
                        seq_tx += 1
                        peer.sendto(pos_p, ("127.0.0.1", port))
                elif frame.msgid == 76:  # COMMAND_LONG
                    cmd = struct.unpack_from("<H", frame.payload, 28)[0]
                    rx_commands.append(cmd)
                    cack = pack_mavlink_v2(77, struct.pack("<HB", cmd, 0), seq=seq_tx, sysid=1, compid=1)
                    seq_tx += 1
                    peer.sendto(cack, ("127.0.0.1", port))
                    if cmd == 300:  # MAV_CMD_MISSION_START -> stream live arrival
                        pos_p = pack_mavlink_v2(
                            33,
                            struct.pack("<IiiiihhhH", 700, 518848000, 43568000, 32000, 32000, 0, 0, 0, 4500),
                            seq=seq_tx,
                            sysid=1,
                            compid=1,
                        )
                        seq_tx += 1
                        reached = pack_mavlink_v2(46, struct.pack("<H", max(0, mission_total - 1)), seq=seq_tx, sysid=1, compid=1)
                        seq_tx += 1
                        peer.sendto(pos_p + reached, ("127.0.0.1", port))

    t = threading.Thread(target=_peer_loop, daemon=True)
    t.start()
    try:
        for _ in range(30):
            st = adapter.get_status()
            if st["connected"] and st["wind_kmh"] is not None:
                break
            time.sleep(0.05)

        st = adapter.get_status()
        assert st["connected"] is True
        assert abs(float(st["wind_kmh"]) - 18.0) < 0.2

        site = build_default_sites()[0]
        alarm = AlarmWebhook(zone_id="tank_farm_west", lat=51.8848, lon=4.3568, rule="Inspect tank")
        preflight = adapter.read_preflight_telemetry(site, alarm)
        assert abs(preflight.wind_kmh - 18.0) < 0.2

        plan = plan_collision_free_route(
            site.dock_home, GeoPoint(lat=51.8848, lon=4.3568), 32.0, site.perimeter, site.no_fly_zones
        )
        tel, _ = adapter.execute_flight(site, alarm, plan, preflight)
        repo_tel = adapter.execute_reposition(tel, 35.0, -70.0, "thermal", site.airframe)
        time.sleep(0.1)

        final_st = adapter.get_status()
        assert final_st["handshake_mode"] == "mission_protocol_ack"
        assert final_st["last_mission_ack"] == 0
        assert final_st["last_fence_upload"]["accepted"] is True
        assert len(mission_items_rx) == len(plan.waypoints)
        assert len(fence_items_rx) == 4
        assert any(cmd == MAV_CMD_DO_REPOSITION and abs(z - 35.0) < 0.1 for cmd, _, _, z in rx_cmd_ints)
        assert 287 in rx_msgids  # GIMBAL_MANAGER_SET_PITCHYAW
        assert abs(repo_tel.altitude_m - 35.0) < 0.1
    finally:
        stop_peer.set()
        peer.close()
        adapter.close()


def test_ros2_rosbridge_adapter_and_nav_path_exporter(tmp_path: Path) -> None:
    received: list[dict] = []

    def handler(ws) -> None:
        ws.send(json.dumps({"op": "publish", "topic": "/mavros/state", "msg": {"armed": True, "mode": "OFFBOARD"}}))
        ws.send(
            json.dumps(
                {
                    "op": "publish",
                    "topic": "/mavros/global_position/global",
                    "msg": {"latitude": 51.883, "longitude": 4.354, "altitude": 650.0},
                }
            )
        )
        ws.send(json.dumps({"op": "publish", "topic": "/mavros/global_position/rel_alt", "msg": {"data": 0.0}}))
        ws.send(json.dumps({"op": "publish", "topic": "/mavros/global_position/raw/satellites", "msg": {"data": 17}}))
        ws.send(
            json.dumps(
                {
                    "op": "publish",
                    "topic": "/mavros/global_position/raw/fix",
                    "msg": {"status": {"status": 0}, "position_covariance": [1.8, 0, 0, 0, 1.8, 0, 0, 0, 3.2]},
                }
            )
        )
        ws.send(json.dumps({"op": "publish", "topic": "/mavros/battery", "msg": {"voltage": 24.4, "percentage": 0.89}}))
        ws.send(
            json.dumps(
                {
                    "op": "publish",
                    "topic": "/mavros/local_position/velocity_local",
                    "msg": {"twist": {"linear": {"x": 3.0, "y": 4.0, "z": 0.0}}},
                }
            )
        )
        for raw in ws:
            pkt = json.loads(raw)
            received.append(pkt)
            if pkt.get("op") == "call_service" and pkt.get("service") == "/drone_ops/start_mission":
                ws.send(
                    json.dumps(
                        {
                            "op": "service_response",
                            "id": pkt.get("id"),
                            "service": "/drone_ops/start_mission",
                            "result": True,
                            "values": {"success": True, "message": "Mission started"},
                        }
                    )
                )
                ws.send(
                    json.dumps(
                        {
                            "op": "publish",
                            "topic": "/mavros/global_position/global",
                            "msg": {"latitude": 51.8842, "longitude": 4.3522, "altitude": 680.0},
                        }
                    )
                )
                ws.send(json.dumps({"op": "publish", "topic": "/mavros/global_position/rel_alt", "msg": {"data": 30.0}}))

    server = serve(handler, "127.0.0.1", 0)
    port = server.socket.getsockname()[1]
    srv_thread = threading.Thread(target=server.serve_forever, daemon=True)
    srv_thread.start()

    adapter = Ros2BridgeAdapter(
        bridge_url=f"ws://127.0.0.1:{port}",
        start_client=True,
        service_timeout_s=2.0,
        flight_timeout_s=3.0,
    )
    try:
        for _ in range(40):
            st = adapter.get_status()
            if st["connected"] and st["msgs_rx"] >= 7:
                break
            time.sleep(0.05)

        st = adapter.get_status()
        assert st["connected"] is True
        assert st["battery_pct"] == 89.0
        assert st["armed"] is True
        assert st["gps_sats"] == 17
        assert st["altitude_datum"] == "AGL_RELATIVE"

        site = build_default_sites()[0]
        alarm = AlarmWebhook(zone_id="south_jetty", lat=51.8842, lon=4.3522, rule="Inspect jetty")
        preflight = adapter.read_preflight_telemetry(site, alarm)
        assert preflight.dock_online is True
        assert preflight.groundspeed_mps == 5.0
        assert preflight.altitude_datum == "AGL_RELATIVE"

        plan = plan_collision_free_route(
            site.dock_home, GeoPoint(lat=51.8842, lon=4.3522), 30.0, site.perimeter, site.no_fly_zones
        )
        arrived, _ = adapter.execute_flight(site, alarm, plan, preflight)
        assert abs(arrived.altitude_m - 30.0) < 0.2
        adapter.emergency_stop()
        time.sleep(0.1)

        ops = [msg.get("op") for msg in received]
        assert "subscribe" in ops
        assert "publish" in ops
        assert "call_service" in ops
        path_msgs = [m for m in received if m.get("op") == "publish" and m.get("topic") == "/drone_ops/mission_path"]
        assert len(path_msgs) == 1
        assert len(path_msgs[0]["msg"]["poses"]) == len(plan.waypoints) + len(plan.rth_waypoints)
    finally:
        adapter.close()
        server.shutdown()
        srv_thread.join(timeout=2.0)

    # Also verify ROS 2 nav_msgs/Path HTTP exporter + unit quaternion normalization
    orch = _make_orch(tmp_path)
    mission = orch.execute_alarm(
        AlarmWebhook(zone_id="tank_farm_west", lat=51.8848, lon=4.3568, rule="Inspect tank")
    )
    ros2_doc = export_ros2_nav_path(mission, orch.get_active_site())
    assert ros2_doc["ros2_msg_type"] == "nav_msgs/msg/Path"
    assert ros2_doc["header"]["frame_id"] == "map"
    assert len(ros2_doc["poses"]) >= 4
    q = ros2_doc["poses"][0]["pose"]["orientation"]
    assert abs(q["z"] ** 2 + q["w"] ** 2 - 1.0) < 1e-4


def test_wind_triangle_kinematics_crosswind_tailwind_and_infeasible() -> None:
    site = build_default_sites()[0]
    airframe = AirframeProfile(cruise_speed_mps=10.0, max_airspeed_mps=15.0)
    plan = FlightPlan(
        waypoints=[
            Waypoint(seq=1, lat=site.dock_home.lat, lon=site.dock_home.lon, alt_m=30.0, speed_mps=10.0, action="TAKEOFF", heading_deg=0.0),
            Waypoint(seq=2, lat=site.dock_home.lat + 0.004, lon=site.dock_home.lon, alt_m=30.0, speed_mps=10.0, action="INSPECT", heading_deg=0.0),
        ],
        rth_waypoints=[
            Waypoint(seq=1, lat=site.dock_home.lat, lon=site.dock_home.lon, alt_m=30.0, speed_mps=10.0, action="RTH", heading_deg=180.0),
        ],
        direct_distance_m=444.8,
        routed_distance_m=444.8,
        total_roundtrip_m=889.6,
    )

    # Pure 90-deg crosswind at 21.6 km/h (6 m/s) -> crab angle ~ asin(6/10) = 36.9 deg
    cross = compute_energy_budget(
        flight_plan=plan,
        start_battery_pct=85.0,
        wind_kmh=21.6,
        inspection_alt_m=30.0,
        hover_seconds=20.0,
        airframe=airframe,
        reserve_required_pct=20.0,
        wind_dir_deg=90.0,
    )
    assert cross.wind_triangle_feasible is True
    assert cross.max_crab_angle_deg > 30.0
    assert cross.min_groundspeed_mps < 10.0

    # Pure tailwind outbound (course 0, wind FROM 180) at 25.2 km/h (7 m/s) -> groundspeed 17 m/s > max_airspeed!
    tail_plan = plan.model_copy(update={"rth_waypoints": []})
    tail = compute_energy_budget(
        flight_plan=tail_plan,
        start_battery_pct=85.0,
        wind_kmh=25.2,
        inspection_alt_m=30.0,
        hover_seconds=0.0,
        airframe=airframe,
        reserve_required_pct=20.0,
        wind_dir_deg=180.0,
    )
    assert tail.min_groundspeed_mps > 15.0

    # Hurricane wind (90 km/h = 25 m/s > max_airspeed 15 m/s) -> infeasible
    hurricane = compute_energy_budget(
        flight_plan=plan,
        start_battery_pct=95.0,
        wind_kmh=90.0,
        inspection_alt_m=30.0,
        hover_seconds=20.0,
        airframe=airframe,
        reserve_required_pct=20.0,
        wind_dir_deg=90.0,
    )
    assert hurricane.wind_triangle_feasible is False
    assert hurricane.safe is False


def test_computational_geometry_hardening_and_3d_overflight() -> None:
    # 1. Convex hull & degenerate duplicate vertex inflation
    pts = [(0.0, 0.0), (10.0, 0.0), (5.0, 3.0), (10.0, 10.0), (0.0, 10.0)]
    hull = convex_hull_2d(pts)
    assert len(hull) == 4
    dup_square = [(0.0, 0.0), (0.0, 0.0), (20.0, 0.0), (20.0, 20.0), (0.0, 20.0)]
    inflated = inflate_polygon_enu(dup_square, 10.0)
    assert len(inflated) == 4
    assert all(point_in_polygon_2d(v, inflated) for v in dup_square)

    # 2. Concave L-shaped perimeter must reject diagonal chord passing through reflex notch
    l_perim = [(0.0, 0.0), (100.0, 0.0), (100.0, 40.0), (40.0, 40.0), (40.0, 100.0), (0.0, 100.0)]
    assert segment_inside_polygon((10.0, 90.0), (90.0, 10.0), l_perim) is False
    assert segment_inside_polygon((10.0, 10.0), (90.0, 10.0), l_perim) is True

    # 3. 3D Overflight over a 20m-ceiling NFZ blocking the entire width of a narrow corridor
    origin = GeoPoint(lat=51.8830, lon=4.3540)
    perim = [
        GeoPoint(lat=51.8825, lon=4.3530),
        GeoPoint(lat=51.8855, lon=4.3530),
        GeoPoint(lat=51.8855, lon=4.3550),
        GeoPoint(lat=51.8825, lon=4.3550),
    ]
    wall_nfz = NoFlyZone(
        nfz_id="low_pipe_rack",
        name="Low Pipe Rack",
        polygon=[
            GeoPoint(lat=51.8837, lon=4.3525),
            GeoPoint(lat=51.8841, lon=4.3525),
            GeoPoint(lat=51.8841, lon=4.3555),
            GeoPoint(lat=51.8837, lon=4.3555),
        ],
        min_alt_m=0.0,
        max_alt_m=20.0,
        buffer_m=10.0,
    )
    target = GeoPoint(lat=51.8848, lon=4.3540)
    plan_3d = plan_collision_free_route(
        origin=origin,
        target=target,
        inspection_alt_m=15.0,
        perimeter=perim,
        nfzs=[wall_nfz],
        max_overflight_alt_m=60.0,
    )
    assert plan_3d.valid is True
    assert plan_3d.detour_applied is True
    assert "low_pipe_rack" in plan_3d.avoided_nfz_ids
    assert any(wp.alt_m >= 30.0 for wp in plan_3d.waypoints)
    assert math.isclose(plan_3d.waypoints[-1].alt_m, 15.0, abs_tol=0.2)


def test_fsm_event_bus_idempotency_rbac_and_prometheus(tmp_path: Path) -> None:
    # 1. Formal FSM & single-flight lease
    fsm = AircraftFSM()
    fsm.acquire_mission_slot("m1")
    with pytest.raises(FlightBusyError):
        fsm.acquire_mission_slot("m2")
    fsm.transition("PREFLIGHT", mission_id="m1")
    with pytest.raises(IllegalStateTransitionError):
        fsm.transition("LANDED", mission_id="m1")
    fsm.engage_estop("test")
    with pytest.raises(IllegalStateTransitionError):
        fsm.transition("PREFLIGHT", mission_id="m1")
    fsm.clear_estop()
    assert fsm.state == "DOCKED"

    # 2. EventBus pub/sub
    bus = EventBus()
    seen: list[str] = []
    unsub = bus.subscribe("*", lambda env: seen.append(env.topic))
    bus.publish("telemetry.frame", {"alt": 30})
    unsub()
    bus.publish("telemetry.frame", {"alt": 31})
    assert seen == ["telemetry.frame"]

    # 3. RBAC + Idempotency-Key + Prometheus + ROS 2 export via FastAPI
    settings = Settings.from_env(base_dir=tmp_path, data_dir=tmp_path / "data")
    settings.vlm_provider = "offline"
    settings.auth_enabled = True
    settings.api_tokens = "adm_tok:admin,ops_tok:operator,view_tok:viewer"
    from drone_ops.api.app import create_app

    app = create_app(settings=settings)
    with TestClient(app) as client:
        # Unauthenticated blocked (401)
        assert client.get("/api/v1/sites").status_code == 401
        # Viewer allowed on GET, blocked (403) on POST alarm
        assert client.get("/api/v1/sites", headers={"Authorization": "Bearer view_tok"}).status_code == 200
        assert (
            client.post(
                "/api/v1/scenarios/tank_farm_intrusion/run",
                headers={"Authorization": "Bearer view_tok"},
            ).status_code
            == 403
        )
        # Operator can dispatch alarm with Idempotency-Key deduplication, blocked (403) on admin reset
        hdr_op = {"Authorization": "Bearer ops_tok", "Idempotency-Key": "scada-dup-99"}
        alarm_body = {
            "site_id": "rotterdam_refinery",
            "zone_id": "south_jetty",
            "lat": 51.8842,
            "lon": 4.3522,
            "rule": "Check jetty",
        }
        r1 = client.post("/api/v1/flinks/alarm", json=alarm_body, headers=hdr_op)
        r2 = client.post("/api/v1/flinks/alarm", json=alarm_body, headers=hdr_op)
        assert r1.status_code == 200 and r2.status_code == 200
        mid = r1.json()["mission_id"]
        assert r2.json()["mission_id"] == mid

        assert client.post("/api/v1/reset", headers={"Authorization": "Bearer ops_tok"}).status_code == 403
        assert client.get(f"/api/v1/missions/{mid}/export/ros2", headers={"Authorization": "Bearer view_tok"}).status_code == 200
        assert client.get("/api/v1/system/fsm", headers={"Authorization": "Bearer view_tok"}).status_code == 200
        assert client.get("/api/v1/audit/ledger", headers={"Authorization": "Bearer view_tok"}).status_code == 200

        metrics = client.get("/metrics")
        assert metrics.status_code == 200
        assert "droneops_missions_total" in metrics.text
        assert "droneops_audit_ledger_entries_total" in metrics.text
