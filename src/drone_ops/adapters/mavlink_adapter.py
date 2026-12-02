"""Pure-Python MAVLink v2 wire-protocol codec & live PX4/ArduPilot UDP hardware adapter."""

from __future__ import annotations

import contextlib
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Any, Literal

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
    utc_now_iso,
)

# MAVLink v2 CRC_EXTRA lookup for core telemetry, mission, and command messages
MAVLINK_CRC_EXTRA: dict[int, int] = {
    0: 50,    # HEARTBEAT
    1: 124,   # SYS_STATUS
    24: 24,   # GPS_RAW_INT
    33: 104,  # GLOBAL_POSITION_INT
    44: 221,  # MISSION_COUNT
    73: 38,   # MISSION_ITEM_INT
    74: 20,   # VFR_HUD
    76: 152,  # COMMAND_LONG
    77: 143,  # COMMAND_ACK
}

MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_MOUNT_CONTROL = 205
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_MISSION_START = 300


def mavlink_crc_x25(data: bytes, crc_extra: int) -> int:
    """Compute MAVLink X.25 CRC-16/MCRF4XX checksum including CRC_EXTRA byte."""
    crc = 0xFFFF
    for b in data:
        tmp = b ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    tmp = crc_extra ^ (crc & 0xFF)
    tmp ^= (tmp << 4) & 0xFF
    crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def pack_mavlink_v2(
    msgid: int,
    payload: bytes,
    seq: int = 0,
    sysid: int = 255,
    compid: int = 190,
) -> bytes:
    """Serialize a MAVLink v2 frame (STX=0xFD) with trailing zero-trimming and X.25 CRC."""
    if msgid not in MAVLINK_CRC_EXTRA:
        raise ValueError(f"Unsupported MAVLink msgid {msgid}")
    trimmed = payload.rstrip(b"\x00")
    if not trimmed:
        trimmed = b"\x00"
    header = struct.pack(
        "<BBBBBBBHB",
        0xFD,
        len(trimmed),
        0,  # incompat_flags
        0,  # compat_flags
        seq & 0xFF,
        sysid & 0xFF,
        compid & 0xFF,
        msgid & 0xFFFF,
        (msgid >> 16) & 0xFF,
    )
    crc = mavlink_crc_x25(header[1:] + trimmed, MAVLINK_CRC_EXTRA[msgid])
    return header + trimmed + struct.pack("<H", crc)


@dataclass
class MavlinkFrame:
    msgid: int
    sysid: int
    compid: int
    seq: int
    payload: bytes


def parse_mavlink_v2(buffer: bytes) -> list[MavlinkFrame]:
    """Parse one or more MAVLink v2 frames from a UDP datagram/byte stream, validating X.25 CRC."""
    frames: list[MavlinkFrame] = []
    idx = 0
    n = len(buffer)
    while idx + 12 <= n:
        if buffer[idx] != 0xFD:
            idx += 1
            continue
        length = buffer[idx + 1]
        incompat = buffer[idx + 2]
        sig_len = 13 if (incompat & 0x01) else 0
        total_len = 10 + length + 2 + sig_len
        if idx + total_len > n:
            break
        seq = buffer[idx + 4]
        sysid = buffer[idx + 5]
        compid = buffer[idx + 6]
        msgid = buffer[idx + 7] | (buffer[idx + 8] << 8) | (buffer[idx + 9] << 16)
        payload = buffer[idx + 10 : idx + 10 + length]
        rx_crc = struct.unpack_from("<H", buffer, idx + 10 + length)[0]
        if msgid in MAVLINK_CRC_EXTRA:
            calc = mavlink_crc_x25(buffer[idx + 1 : idx + 10 + length], MAVLINK_CRC_EXTRA[msgid])
            if calc == rx_crc:
                frames.append(MavlinkFrame(msgid=msgid, sysid=sysid, compid=compid, seq=seq, payload=payload))
        idx += total_len
    return frames


def _pad_payload(payload: bytes, expected_len: int) -> bytes:
    if len(payload) >= expected_len:
        return payload[:expected_len]
    return payload + b"\x00" * (expected_len - len(payload))


class MavlinkAdapter(DroneAdapter):
    """Live PX4 / ArduPilot / Gazebo SITL MAVLink v2 UDP adapter."""

    name = "mavlink"
    is_live_hardware = True

    def __init__(self, uri: str = "udp:0.0.0.0:14540", start_listener: bool = True) -> None:
        self.uri = uri
        self._lock = threading.Lock()
        self._seq = 0
        self._sock: socket.socket | None = None
        self._peer_addr: tuple[str, int] | None = None
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._estop_active = False

        # Live vehicle state populated from incoming MAVLink frames
        self._last_heartbeat_ts: float = 0.0
        self._target_sysid: int = 1
        self._target_compid: int = 1
        self._armed: bool = False
        self._lat: float = 0.0
        self._lon: float = 0.0
        self._alt_m: float = 0.0
        self._heading_deg: float = 0.0
        self._groundspeed_mps: float = 0.0
        self._battery_pct: float = 0.0
        self._voltage_v: float = 0.0
        self._gps_sats: int = 0
        self._hdop: float = 9.9
        self._frames_rx: int = 0
        self._frames_tx: int = 0

        if start_listener:
            self._start_udp_listener()

    def _parse_udp_uri(self) -> tuple[str, int]:
        clean = self.uri.replace("udp://", "").replace("udp:", "")
        if ":" in clean:
            host, port_s = clean.rsplit(":", 1)
            return (host or "0.0.0.0", int(port_s))
        return ("0.0.0.0", 14540)

    def _start_udp_listener(self) -> None:
        host, port = self._parse_udp_uri()
        try:
            sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.settimeout(0.5)
            sock.bind((host, port))
            self._sock = sock
            self._thread = threading.Thread(target=self._rx_loop, daemon=True)
            self._thread.start()
        except OSError:
            self._sock = None

    def _rx_loop(self) -> None:
        while not self._stop_evt.is_set() and self._sock is not None:
            try:
                data, addr = self._sock.recvfrom(4096)
                self._peer_addr = addr
                for frame in parse_mavlink_v2(data):
                    self.ingest_frame(frame)
            except TimeoutError:
                continue
            except OSError:
                break

    def ingest_frame(self, frame: MavlinkFrame) -> None:
        """Decode incoming MAVLink v2 telemetry frame into live vehicle state."""
        with self._lock:
            self._frames_rx += 1
            self._target_sysid = frame.sysid
            if frame.msgid == 0:  # HEARTBEAT
                p = _pad_payload(frame.payload, 9)
                _, _, _, base_mode, _ = struct.unpack("<IBBBB", p[:8])
                self._armed = bool(base_mode & 0x80)
                self._last_heartbeat_ts = time.time()
            elif frame.msgid == 1:  # SYS_STATUS
                p = _pad_payload(frame.payload, 31)
                voltage_mv = struct.unpack_from("<H", p, 14)[0]
                rem_pct = struct.unpack_from("<b", p, 30)[0]
                if voltage_mv != 65535:
                    self._voltage_v = round(voltage_mv / 1000.0, 2)
                if rem_pct >= 0:
                    self._battery_pct = float(rem_pct)
            elif frame.msgid == 24:  # GPS_RAW_INT
                p = _pad_payload(frame.payload, 30)
                eph = struct.unpack_from("<H", p, 20)[0]
                sats = struct.unpack_from("<B", p, 29)[0]
                self._gps_sats = int(sats)
                if eph != 65535:
                    self._hdop = round(eph / 100.0, 2)
            elif frame.msgid == 33:  # GLOBAL_POSITION_INT
                p = _pad_payload(frame.payload, 28)
                _, lat_i, lon_i, _, rel_alt_mm, vx, vy, _, hdg_cdeg = struct.unpack("<IiiiihhhH", p[:28])
                self._lat = round(lat_i / 1e7, 7)
                self._lon = round(lon_i / 1e7, 7)
                self._alt_m = round(rel_alt_mm / 1000.0, 2)
                self._groundspeed_mps = round(((vx / 100.0) ** 2 + (vy / 100.0) ** 2) ** 0.5, 2)
                if hdg_cdeg != 65535:
                    self._heading_deg = round(hdg_cdeg / 100.0, 1)
            elif frame.msgid == 74:  # VFR_HUD
                p = _pad_payload(frame.payload, 20)
                _, groundspeed, _, _, heading, _ = struct.unpack("<ffffHh", p[:20])
                self._groundspeed_mps = round(groundspeed, 2)
                self._heading_deg = float(heading)

    def _send_packet(self, msgid: int, payload: bytes) -> None:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFF
            pkt = pack_mavlink_v2(msgid=msgid, payload=payload, seq=self._seq)
            self._frames_tx += 1
            if self._sock is not None and self._peer_addr is not None:
                self._sock.sendto(pkt, self._peer_addr)

    def _heartbeat_age_s(self) -> float | None:
        with self._lock:
            if self._last_heartbeat_ts <= 0.0:
                return None
            return round(time.time() - self._last_heartbeat_ts, 2)

    def get_status(self) -> dict[str, Any]:
        age = self._heartbeat_age_s()
        connected = age is not None and age <= 5.0
        with self._lock:
            return {
                "adapter": self.name,
                "live_hardware": True,
                "uri": self.uri,
                "connected": connected,
                "heartbeat_age_s": age,
                "frames_rx": self._frames_rx,
                "frames_tx": self._frames_tx,
                "armed": self._armed,
                "estop_active": self._estop_active,
                "lat": self._lat,
                "lon": self._lon,
                "alt_m": self._alt_m,
                "battery_pct": self._battery_pct,
                "gps_sats": self._gps_sats,
            }

    def close(self) -> None:
        self._stop_evt.set()
        if self._sock is not None:
            with contextlib.suppress(OSError):
                self._sock.close()
            self._sock = None

    def read_preflight_telemetry(self, site: SiteProfile, alarm: AlarmWebhook) -> TelemetrySnapshot:
        age = self._heartbeat_age_s()
        connected = age is not None and age <= 5.0
        with self._lock:
            return TelemetrySnapshot(
                dock_id=site.dock_id,
                drone_id=f"MAVLINK_SYS_{self._target_sysid}",
                state="ESTOP_HOLD" if self._estop_active else "PREFLIGHT",
                dock_online=connected,
                battery_pct=self._battery_pct if connected else 0.0,
                voltage_v=self._voltage_v if connected else 0.0,
                wind_kmh=alarm.wind_kmh_override or 0.0,
                altitude_m=self._alt_m,
                groundspeed_mps=self._groundspeed_mps,
                lat=self._lat or site.dock_home.lat,
                lon=self._lon or site.dock_home.lon,
                heading_deg=self._heading_deg,
                gps_sats=self._gps_sats,
                hdop=self._hdop,
                link_quality_pct=95.0 if connected else 0.0,
                camera_mode=alarm.camera_mode,
                armed=self._armed,
                estop_active=self._estop_active,
                timestamp=utc_now_iso(),
            )

    def _send_command_long(self, command: int, p1: float = 0, p2: float = 0, p3: float = 0, p7: float = 0) -> None:
        payload = struct.pack(
            "<fffffffHBBB",
            p1, p2, p3, 0.0, 0.0, 0.0, p7,
            command,
            self._target_sysid,
            self._target_compid,
            0,
        )
        self._send_packet(76, payload)

    def execute_flight(
        self,
        site: SiteProfile,
        alarm: AlarmWebhook,
        plan: FlightPlan,
        preflight: TelemetrySnapshot,
        on_tick: TickCallback | None = None,
    ) -> tuple[TelemetrySnapshot, list[TelemetrySnapshot]]:
        age = self._heartbeat_age_s()
        if age is None or age > 5.0:
            raise AdapterError(f"MAVLink vehicle offline on {self.uri} (no HEARTBEAT in last 5s)")

        # Upload MISSION_COUNT + MISSION_ITEM_INT frames over MAVLink v2
        wps = plan.waypoints
        self._send_packet(44, struct.pack("<HBB", len(wps), self._target_sysid, self._target_compid))
        for seq, wp in enumerate(wps):
            cmd = MAV_CMD_NAV_TAKEOFF if wp.action == "TAKEOFF" else MAV_CMD_NAV_WAYPOINT
            payload = struct.pack(
                "<ffffiifHHBBBBB",
                0.0,
                2.0,
                0.0,
                wp.heading_deg,
                int(wp.lat * 1e7),
                int(wp.lon * 1e7),
                float(wp.alt_m),
                seq,
                cmd,
                self._target_sysid,
                self._target_compid,
                3,  # MAV_FRAME_GLOBAL_RELATIVE_ALT
                1 if seq == 0 else 0,  # current
                1,  # autocontinue
            )
            self._send_packet(73, payload)

        # Arm + Start Mission
        self._send_command_long(MAV_CMD_COMPONENT_ARM_DISARM, p1=1.0)
        self._send_command_long(MAV_CMD_MISSION_START, p1=0.0, p2=float(len(wps) - 1))

        snap = preflight.model_copy(
            update={
                "state": "INSPECTING",
                "armed": True,
                "lat": wps[-1].lat,
                "lon": wps[-1].lon,
                "altitude_m": wps[-1].alt_m,
                "timestamp": utc_now_iso(),
            }
        )
        if on_tick:
            on_tick(snap)
        return snap, [preflight, snap]

    def execute_reposition(
        self,
        current: TelemetrySnapshot,
        target_alt_m: float,
        target_gimbal_pitch_deg: float,
        target_camera_mode: Literal["eo", "thermal"],
        airframe: AirframeProfile,
        on_tick: TickCallback | None = None,
    ) -> TelemetrySnapshot:
        self._send_command_long(MAV_CMD_DO_MOUNT_CONTROL, p1=target_gimbal_pitch_deg, p7=2.0)
        snap = current.model_copy(
            update={
                "state": "INSPECTING",
                "altitude_m": target_alt_m,
                "gimbal_pitch_deg": target_gimbal_pitch_deg,
                "camera_mode": target_camera_mode,
                "timestamp": utc_now_iso(),
            }
        )
        if on_tick:
            on_tick(snap)
        return snap

    def return_to_home(
        self,
        current: TelemetrySnapshot,
        plan: FlightPlan,
        site: SiteProfile,
        on_tick: TickCallback | None = None,
    ) -> list[TelemetrySnapshot]:
        self._send_command_long(MAV_CMD_NAV_RETURN_TO_LAUNCH)
        snap = current.model_copy(
            update={"state": "RTH", "lat": site.dock_home.lat, "lon": site.dock_home.lon, "timestamp": utc_now_iso()}
        )
        if on_tick:
            on_tick(snap)
        return [snap]

    def emergency_stop(self) -> dict[str, Any]:
        with self._lock:
            self._estop_active = True
        self._send_command_long(MAV_CMD_NAV_RETURN_TO_LAUNCH)
        return {"adapter": self.name, "estop_active": True, "command_sent": "MAV_CMD_NAV_RETURN_TO_LAUNCH"}

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._estop_active = False
