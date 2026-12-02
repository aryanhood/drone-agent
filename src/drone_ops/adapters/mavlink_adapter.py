"""Pure-Python MAVLink v2 wire-protocol codec & closed-loop PX4/ArduPilot hardware adapter."""

from __future__ import annotations

import contextlib
import hashlib
import math
import socket
import struct
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Any, Literal

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.flight.airspace import haversine_m
from drone_ops.flight.physics import filter_wind_samples
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
    utc_now_iso,
)

# MAVLink v2 epoch: 2015-01-01T00:00:00Z in Unix seconds
_MAVLINK_SIGNING_EPOCH_S = 1420070400.0

# Spec-verified MAVLink v2 CRC_EXTRA bytes (common.xml + ardupilotmega EKF_STATUS_REPORT)
MAVLINK_CRC_EXTRA: dict[int, int] = {
    0: 50,     # HEARTBEAT
    1: 124,    # SYS_STATUS
    24: 24,    # GPS_RAW_INT
    30: 39,    # ATTITUDE
    33: 104,   # GLOBAL_POSITION_INT
    40: 230,   # MISSION_REQUEST
    42: 28,    # MISSION_CURRENT
    44: 221,   # MISSION_COUNT
    45: 232,   # MISSION_CLEAR_ALL
    46: 11,    # MISSION_ITEM_REACHED
    47: 153,   # MISSION_ACK
    51: 196,   # MISSION_REQUEST_INT
    65: 118,   # RC_CHANNELS
    73: 38,    # MISSION_ITEM_INT
    74: 20,    # VFR_HUD
    75: 158,   # COMMAND_INT
    76: 152,   # COMMAND_LONG
    77: 143,   # COMMAND_ACK
    109: 185,  # RADIO_STATUS
    147: 154,  # BATTERY_STATUS
    193: 71,   # EKF_STATUS_REPORT (ardupilotmega)
    230: 163,  # ESTIMATOR_STATUS (common / PX4)
    231: 105,  # WIND_COV
    241: 90,   # VIBRATION
    245: 130,  # EXTENDED_SYS_STATE
    285: 137,  # GIMBAL_DEVICE_ATTITUDE_STATUS
    287: 1,    # GIMBAL_MANAGER_SET_PITCHYAW
}

MAV_CMD_NAV_WAYPOINT = 16
MAV_CMD_NAV_RETURN_TO_LAUNCH = 20
MAV_CMD_NAV_LAND = 21
MAV_CMD_NAV_TAKEOFF = 22
MAV_CMD_DO_SET_MODE = 176
MAV_CMD_DO_FLIGHTTERMINATION = 185
MAV_CMD_DO_REPOSITION = 192
MAV_CMD_DO_MOUNT_CONTROL = 205
MAV_CMD_MISSION_START = 300
MAV_CMD_COMPONENT_ARM_DISARM = 400
MAV_CMD_SET_CAMERA_MODE = 530
MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION = 5002

MAV_MISSION_TYPE_MISSION = 0
MAV_MISSION_TYPE_FENCE = 1

MAV_FRAME_GLOBAL_RELATIVE_ALT = 3
MAV_FRAME_GLOBAL_RELATIVE_ALT_INT = 6

# SYS_STATUS bits: Gyro (0x01) | Accel (0x02) | Mag (0x04) | AbsPressure (0x10)
MAV_SYS_STATUS_CRITICAL_SENSORS = 0x01 | 0x02 | 0x04 | 0x10

_LANDED_STATE_MAP: dict[int, Literal["UNKNOWN", "ON_GROUND", "IN_AIR", "TAKEOFF", "LANDING"]] = {
    0: "UNKNOWN",
    1: "ON_GROUND",
    2: "IN_AIR",
    3: "TAKEOFF",
    4: "LANDING",
}


def derive_signing_key(secret: str) -> bytes | None:
    """Derive a 32-byte MAVLink v2 SHA-256 signing key from a shared secret string."""
    clean = secret.strip()
    if not clean:
        return None
    return hashlib.sha256(clean.encode("utf-8")).digest()


def _mavlink_timestamp_10us(ts_s: float | None = None) -> int:
    now = ts_s if ts_s is not None else time.time()
    ticks = int(max(0.0, (now - _MAVLINK_SIGNING_EPOCH_S) * 100_000.0))
    return ticks & 0xFFFFFFFFFFFF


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
    signing_key: bytes | None = None,
    link_id: int = 0,
    timestamp_10us: int | None = None,
) -> bytes:
    """Serialize a MAVLink v2 frame (STX=0xFD) with zero-trimming, X.25 CRC, and optional SHA-256 signature."""
    if msgid not in MAVLINK_CRC_EXTRA:
        raise ValueError(f"Unsupported MAVLink msgid {msgid}")
    trimmed = payload.rstrip(b"\x00")
    if not trimmed:
        trimmed = b"\x00"
    incompat = 0x01 if signing_key is not None else 0x00
    header = struct.pack(
        "<BBBBBBBHB",
        0xFD,
        len(trimmed),
        incompat,
        0,  # compat_flags
        seq & 0xFF,
        sysid & 0xFF,
        compid & 0xFF,
        msgid & 0xFFFF,
        (msgid >> 16) & 0xFF,
    )
    crc = mavlink_crc_x25(header[1:] + trimmed, MAVLINK_CRC_EXTRA[msgid])
    packet_no_sig = header + trimmed + struct.pack("<H", crc)
    if signing_key is None:
        return packet_no_sig

    ts_val = timestamp_10us if timestamp_10us is not None else _mavlink_timestamp_10us()
    ts_bytes = ts_val.to_bytes(6, byteorder="little", signed=False)
    sig_prefix = struct.pack("<B", link_id & 0xFF) + ts_bytes
    sig6 = hashlib.sha256(signing_key + packet_no_sig + sig_prefix).digest()[:6]
    return packet_no_sig + sig_prefix + sig6


@dataclass
class MavlinkFrame:
    msgid: int
    sysid: int
    compid: int
    seq: int
    payload: bytes
    signed: bool = False


def parse_mavlink_v2_stream(
    buffer: bytearray,
    signing_key: bytes | None = None,
    require_signed: bool = False,
    rejected_out: list[str] | None = None,
) -> list[MavlinkFrame]:
    """Parse MAVLink v2 frames in-place from a stream buffer, retaining partial trailing bytes."""
    frames: list[MavlinkFrame] = []
    idx = 0
    n = len(buffer)
    while idx < n:
        if buffer[idx] != 0xFD:
            idx += 1
            continue
        if idx + 12 > n:
            break
        length = buffer[idx + 1]
        incompat = buffer[idx + 2]
        is_signed = bool(incompat & 0x01)
        sig_len = 13 if is_signed else 0
        total_len = 10 + length + 2 + sig_len
        if idx + total_len > n:
            break

        seq = buffer[idx + 4]
        sysid = buffer[idx + 5]
        compid = buffer[idx + 6]
        msgid = buffer[idx + 7] | (buffer[idx + 8] << 8) | (buffer[idx + 9] << 16)
        payload = bytes(buffer[idx + 10 : idx + 10 + length])
        rx_crc = struct.unpack_from("<H", buffer, idx + 10 + length)[0]

        if msgid not in MAVLINK_CRC_EXTRA:
            idx += total_len
            continue

        calc = mavlink_crc_x25(bytes(buffer[idx + 1 : idx + 10 + length]), MAVLINK_CRC_EXTRA[msgid])
        if calc != rx_crc:
            # Resynchronize past false STX byte if CRC failed
            idx += 1
            continue

        if signing_key is not None:
            if not is_signed:
                if require_signed:
                    if rejected_out is not None:
                        rejected_out.append("unsigned_frame")
                    idx += total_len
                    continue
            else:
                pkt_no_sig = bytes(buffer[idx : idx + 10 + length + 2])
                sig_block = bytes(buffer[idx + 10 + length + 2 : idx + total_len])
                expected_sig = hashlib.sha256(signing_key + pkt_no_sig + sig_block[:7]).digest()[:6]
                if sig_block[7:13] != expected_sig:
                    if rejected_out is not None:
                        rejected_out.append("invalid_signature")
                    idx += total_len
                    continue

        frames.append(
            MavlinkFrame(
                msgid=msgid,
                sysid=sysid,
                compid=compid,
                seq=seq,
                payload=payload,
                signed=is_signed,
            )
        )
        idx += total_len

    if idx > 0:
        del buffer[:idx]
    return frames


def parse_mavlink_v2(
    buffer: bytes,
    signing_key: bytes | None = None,
    require_signed: bool = False,
    rejected_out: list[str] | None = None,
) -> list[MavlinkFrame]:
    """Parse one or more MAVLink v2 frames from a datagram or byte slice."""
    return parse_mavlink_v2_stream(
        bytearray(buffer),
        signing_key=signing_key,
        require_signed=require_signed,
        rejected_out=rejected_out,
    )


def _pad_payload(payload: bytes, expected_len: int) -> bytes:
    if len(payload) >= expected_len:
        return payload[:expected_len]
    return payload + b"\x00" * (expected_len - len(payload))


class MavlinkAdapter(DroneAdapter):
    """Live PX4 / ArduPilot / Gazebo SITL MAVLink v2 adapter with closed-loop verification."""

    name = "mavlink"
    is_live_hardware = True

    def __init__(
        self,
        uri: str = "udp:0.0.0.0:14540",
        start_listener: bool = True,
        handshake_timeout_s: float = 2.0,
        initial_request_wait_s: float = 1.0,
        command_ack_timeout_s: float = 2.0,
        flight_timeout_s: float = 180.0,
        reposition_timeout_s: float = 45.0,
        rth_timeout_s: float = 180.0,
        arrival_radius_m: float = 5.0,
        altitude_tolerance_m: float = 2.5,
        signing_secret: str = "",
        require_signed: bool = False,
    ) -> None:
        self.uri = uri.strip()
        self.handshake_timeout_s = handshake_timeout_s
        self.initial_request_wait_s = initial_request_wait_s
        self.command_ack_timeout_s = command_ack_timeout_s
        self.flight_timeout_s = flight_timeout_s
        self.reposition_timeout_s = reposition_timeout_s
        self.rth_timeout_s = rth_timeout_s
        self.arrival_radius_m = arrival_radius_m
        self.altitude_tolerance_m = altitude_tolerance_m
        self._signing_key = derive_signing_key(signing_secret)
        self.require_signed = require_signed

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._seq = 0
        self._sock: socket.socket | None = None
        self._serial: Any = None
        self._transport_mode: str = "udp"
        self._transport_error: str | None = None
        self._peer_addr: tuple[str, int] | None = None
        self._rx_buf = bytearray()
        self._stop_evt = threading.Event()
        self._thread: threading.Thread | None = None
        self._hb_thread: threading.Thread | None = None
        self._estop_active = False

        # Live vehicle state populated strictly from incoming MAVLink telemetry
        self._last_heartbeat_ts: float = 0.0
        self._target_sysid: int = 1
        self._target_compid: int = 1
        self._autopilot: int = 12  # Default PX4 (12); updated on HEARTBEAT (3=ArduPilot)
        self._armed: bool = False
        self._lat: float = 0.0
        self._lon: float = 0.0
        self._alt_m: float = 0.0
        self._alt_amsl_m: float = 0.0
        self._has_rel_alt: bool = False
        self._heading_deg: float = 0.0
        self._roll_deg: float = 0.0
        self._pitch_deg: float = 0.0
        self._gimbal_pitch_deg: float = -45.0
        self._groundspeed_mps: float = 0.0
        self._battery_pct: float = 0.0
        self._voltage_v: float = 0.0
        self._min_cell_voltage_v: float | None = None
        self._battery_current_a: float = 0.0
        self._battery_temp_c: float | None = None
        self._gps_sats: int = 0
        self._gps_fix_type: int = 0
        self._hdop: float = 9.9
        self._vdop: float = 9.9
        self._ekf_status_received: bool = False
        self._ekf_healthy: bool = True
        self._ekf_pos_horiz_ratio: float = 0.0
        self._ekf_mag_ratio: float = 0.0
        self._vibration_rms: float = 0.0
        self._accel_clipping: int = 0
        self._sensor_health_ok: bool = True
        self._landed_state: Literal["UNKNOWN", "ON_GROUND", "IN_AIR", "TAKEOFF", "LANDING"] = "UNKNOWN"
        self._wind_kmh: float | None = None
        self._wind_dir_deg: float | None = None

        # Real RF & packet-delivery link stats (no hardcoded fake percentages)
        self._last_seq_by_src: dict[tuple[int, int], int] = {}
        self._rx_window: deque[tuple[int, int]] = deque(maxlen=50)  # (received, expected)
        self._rssi_dbm: float | None = None
        self._noise_dbm: float | None = None
        self._snr_db: float | None = None
        self._last_radio_status_ts: float = 0.0
        self._rc_rssi_pct: float | None = None

        self._frames_rx: int = 0
        self._frames_tx: int = 0
        self._sig_rejected_rx: int = 0
        self._gcs_heartbeats_tx: int = 0

        # Handshake, waypoint reach & ACK tracking
        self._requested_seqs: deque[int] = deque()
        self._reached_seqs: set[int] = set()
        self._current_wp_seq: int | None = None
        self._last_mission_ack: int | None = None
        self._last_mission_ack_type: int | None = None
        self._mission_ack_seq: int = 0
        self._command_acks: dict[int, tuple[int, int]] = {}  # cmd -> (seq_counter, result)
        self._command_ack_counter: int = 0
        self._last_command_ack: dict[str, int] | None = None
        self._handshake_mode: str = "idle"
        self._last_fence_upload: dict[str, Any] = {"uploaded_polygons": 0, "accepted": False}

        if start_listener:
            self._start_transport()

    def _parse_uri(self) -> tuple[str, str, int]:
        raw = self.uri
        if raw.startswith("serial://") or raw.startswith("serial:"):
            clean = raw.replace("serial://", "").replace("serial:", "")
            if ":" in clean:
                dev, baud_s = clean.rsplit(":", 1)
                return ("serial", dev, int(baud_s))
            return ("serial", clean or "/dev/ttyACM0", 57600)
        if raw.startswith("tcp://") or raw.startswith("tcp:"):
            clean = raw.replace("tcp://", "").replace("tcp:", "")
            host, port_s = clean.rsplit(":", 1) if ":" in clean else (clean or "127.0.0.1", "5760")
            return ("tcp", host or "127.0.0.1", int(port_s))
        clean = raw.replace("udp://", "").replace("udp:", "")
        if ":" in clean:
            host, port_s = clean.rsplit(":", 1)
            return ("udp", host or "0.0.0.0", int(port_s))
        return ("udp", "0.0.0.0", 14540)

    def _start_transport(self) -> None:
        scheme, target, param = self._parse_uri()
        self._transport_mode = scheme
        try:
            if scheme == "udp":
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
                sock.settimeout(0.25)
                sock.bind((target, param))
                self._sock = sock
            elif scheme == "tcp":
                sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
                sock.settimeout(2.0)
                sock.connect((target, param))
                sock.settimeout(0.25)
                self._sock = sock
                self._peer_addr = (target, param)
            elif scheme == "serial":
                try:
                    import serial  # type: ignore[import-untyped]
                except ImportError:
                    self._transport_error = "pyserial is not installed for serial:// MAVLink transport"
                    return
                self._serial = serial.Serial(target, baudrate=param, timeout=0.25)
        except OSError as exc:
            self._transport_error = str(exc)
            self._sock = None
            self._serial = None
            return

        self._thread = threading.Thread(target=self._rx_loop, daemon=True)
        self._thread.start()
        self._hb_thread = threading.Thread(target=self._gcs_heartbeat_loop, daemon=True)
        self._hb_thread.start()

    def _rx_loop(self) -> None:
        while not self._stop_evt.is_set():
            try:
                if self._transport_mode == "udp" and self._sock is not None:
                    data, addr = self._sock.recvfrom(4096)
                    with self._lock:
                        self._peer_addr = addr
                    rejected: list[str] = []
                    for frame in parse_mavlink_v2(
                        data,
                        signing_key=self._signing_key,
                        require_signed=self.require_signed,
                        rejected_out=rejected,
                    ):
                        self.ingest_frame(frame)
                    if rejected:
                        with self._lock:
                            self._sig_rejected_rx += len(rejected)
                elif self._transport_mode == "tcp" and self._sock is not None:
                    chunk = self._sock.recv(4096)
                    if not chunk:
                        break
                    self._rx_buf.extend(chunk)
                    rejected_t: list[str] = []
                    for frame in parse_mavlink_v2_stream(
                        self._rx_buf,
                        signing_key=self._signing_key,
                        require_signed=self.require_signed,
                        rejected_out=rejected_t,
                    ):
                        self.ingest_frame(frame)
                    if rejected_t:
                        with self._lock:
                            self._sig_rejected_rx += len(rejected_t)
                elif self._transport_mode == "serial" and self._serial is not None:
                    chunk = self._serial.read(512)
                    if chunk:
                        self._rx_buf.extend(chunk)
                        rejected_s: list[str] = []
                        for frame in parse_mavlink_v2_stream(
                            self._rx_buf,
                            signing_key=self._signing_key,
                            require_signed=self.require_signed,
                            rejected_out=rejected_s,
                        ):
                            self.ingest_frame(frame)
                        if rejected_s:
                            with self._lock:
                                self._sig_rejected_rx += len(rejected_s)
                else:
                    break
            except TimeoutError:
                continue
            except OSError:
                break

    def _gcs_heartbeat_loop(self) -> None:
        """Emit 1 Hz MAVLink GCS HEARTBEAT whenever a vehicle peer is active."""
        while not self._stop_evt.wait(1.0):
            with self._lock:
                can_tx = (
                    (self._transport_mode == "udp" and self._sock is not None and self._peer_addr is not None)
                    or (self._transport_mode == "tcp" and self._sock is not None)
                    or (self._transport_mode == "serial" and self._serial is not None)
                )
            if can_tx:
                # MAV_TYPE_GCS=6, MAV_AUTOPILOT_INVALID=8
                hb = struct.pack("<IBBBBB", 0, 6, 8, 0, 0, 4)
                with contextlib.suppress(OSError):
                    self._send_packet(0, hb)
                    with self._lock:
                        self._gcs_heartbeats_tx += 1

    def ingest_frame(self, frame: MavlinkFrame) -> None:
        """Decode incoming MAVLink v2 telemetry, estimator, RF, BMS, and ACK frames."""
        with self._cond:
            self._frames_rx += 1
            src = (frame.sysid, frame.compid)
            if src in self._last_seq_by_src:
                gap = (frame.seq - self._last_seq_by_src[src] - 1) & 0xFF
                # Treat sudden huge wrap (>64) as peer restart rather than sustained loss
                expected = 1 if gap > 64 else (1 + gap)
                self._rx_window.append((1, expected))
            else:
                self._rx_window.append((1, 1))
            self._last_seq_by_src[src] = frame.seq
            self._target_sysid = frame.sysid

            if frame.msgid == 0:  # HEARTBEAT
                p = _pad_payload(frame.payload, 9)
                _, _, autopilot, base_mode, _, _ = struct.unpack("<IBBBBB", p[:9])
                self._autopilot = int(autopilot)
                self._armed = bool(base_mode & 0x80)
                self._last_heartbeat_ts = time.time()
                self._cond.notify_all()
            elif frame.msgid == 1:  # SYS_STATUS
                p = _pad_payload(frame.payload, 31)
                _, enabled, health = struct.unpack_from("<III", p, 0)
                voltage_mv, current_ca = struct.unpack_from("<Hh", p, 14)
                rem_pct = struct.unpack_from("<b", p, 30)[0]
                if enabled != 0:
                    critical_req = enabled & MAV_SYS_STATUS_CRITICAL_SENSORS
                    self._sensor_health_ok = (health & critical_req) == critical_req
                if voltage_mv != 65535:
                    self._voltage_v = round(voltage_mv / 1000.0, 2)
                if current_ca != -1:
                    self._battery_current_a = round(current_ca / 100.0, 2)
                if rem_pct >= 0:
                    self._battery_pct = float(rem_pct)
            elif frame.msgid == 24:  # GPS_RAW_INT
                p = _pad_payload(frame.payload, 30)
                eph, epv = struct.unpack_from("<HH", p, 20)
                fix_type, sats = struct.unpack_from("<BB", p, 28)
                self._gps_fix_type = int(fix_type)
                self._gps_sats = int(sats)
                if eph != 65535:
                    self._hdop = round(eph / 100.0, 2)
                if epv != 65535:
                    self._vdop = round(epv / 100.0, 2)
            elif frame.msgid == 30:  # ATTITUDE
                p = _pad_payload(frame.payload, 28)
                _, roll_r, pitch_r, yaw_r = struct.unpack_from("<Ifff", p, 0)
                self._roll_deg = round(math.degrees(roll_r), 1)
                self._pitch_deg = round(math.degrees(pitch_r), 1)
                self._heading_deg = round(math.degrees(yaw_r) % 360.0, 1)
            elif frame.msgid == 33:  # GLOBAL_POSITION_INT
                p = _pad_payload(frame.payload, 28)
                _, lat_i, lon_i, alt_mm, rel_alt_mm, vx, vy, _, hdg_cdeg = struct.unpack("<IiiiihhhH", p[:28])
                self._lat = round(lat_i / 1e7, 7)
                self._lon = round(lon_i / 1e7, 7)
                self._alt_amsl_m = round(alt_mm / 1000.0, 2)
                self._alt_m = round(rel_alt_mm / 1000.0, 2)
                self._has_rel_alt = True
                self._groundspeed_mps = round(((vx / 100.0) ** 2 + (vy / 100.0) ** 2) ** 0.5, 2)
                if hdg_cdeg != 65535:
                    self._heading_deg = round(hdg_cdeg / 100.0, 1)
                self._cond.notify_all()
            elif frame.msgid in (40, 51):  # MISSION_REQUEST / MISSION_REQUEST_INT
                p = _pad_payload(frame.payload, 5)
                req_seq = struct.unpack_from("<H", p, 0)[0]
                self._requested_seqs.append(req_seq)
                self._cond.notify_all()
            elif frame.msgid == 42:  # MISSION_CURRENT
                p = _pad_payload(frame.payload, 2)
                self._current_wp_seq = int(struct.unpack_from("<H", p, 0)[0])
            elif frame.msgid == 46:  # MISSION_ITEM_REACHED
                p = _pad_payload(frame.payload, 2)
                self._reached_seqs.add(int(struct.unpack_from("<H", p, 0)[0]))
                self._cond.notify_all()
            elif frame.msgid == 47:  # MISSION_ACK
                p = _pad_payload(frame.payload, 4)
                ack_type, mtype = struct.unpack_from("<BB", p, 2)
                self._last_mission_ack = int(ack_type)
                self._last_mission_ack_type = int(mtype)
                self._mission_ack_seq += 1
                self._cond.notify_all()
            elif frame.msgid == 65:  # RC_CHANNELS
                p = _pad_payload(frame.payload, 42)
                rssi = p[41]
                if rssi <= 254:
                    self._rc_rssi_pct = round((rssi / 254.0) * 100.0, 1)
            elif frame.msgid == 74:  # VFR_HUD
                p = _pad_payload(frame.payload, 20)
                _, groundspeed, _, _, heading, _ = struct.unpack("<ffffHh", p[:20])
                self._groundspeed_mps = round(groundspeed, 2)
                self._heading_deg = float(heading)
            elif frame.msgid == 77:  # COMMAND_ACK
                p = _pad_payload(frame.payload, 3)
                cmd, result = struct.unpack_from("<HB", p, 0)
                self._command_ack_counter += 1
                self._command_acks[int(cmd)] = (self._command_ack_counter, int(result))
                self._last_command_ack = {"command": int(cmd), "result": int(result)}
                self._cond.notify_all()
            elif frame.msgid == 109:  # RADIO_STATUS
                p = _pad_payload(frame.payload, 9)
                _, _, rssi, remrssi, _, noise, remnoise = struct.unpack("<HHBBBBB", p[:9])
                self._last_radio_status_ts = time.time()
                # Standard SiK / MAVLink RSSI & noise mapping (0..254, 255 = invalid)
                local_dbm = round((rssi / 1.9) - 127.0, 1) if rssi < 255 else None
                local_noise = round((noise / 1.9) - 127.0, 1) if noise < 255 else None
                rem_dbm = round((remrssi / 1.9) - 127.0, 1) if remrssi < 255 else None
                rem_noise = round((remnoise / 1.9) - 127.0, 1) if remnoise < 255 else None
                self._rssi_dbm = local_dbm
                self._noise_dbm = local_noise
                snrs: list[float] = []
                if local_dbm is not None and local_noise is not None:
                    snrs.append(local_dbm - local_noise)
                if rem_dbm is not None and rem_noise is not None:
                    snrs.append(rem_dbm - rem_noise)
                if snrs:
                    self._snr_db = round(min(snrs), 1)
            elif frame.msgid == 147:  # BATTERY_STATUS
                p = _pad_payload(frame.payload, 36)
                temp_cdeg = struct.unpack_from("<h", p, 8)[0]
                voltages = struct.unpack_from("<10H", p, 10)
                current_ca = struct.unpack_from("<h", p, 30)[0]
                rem_pct = struct.unpack_from("<b", p, 35)[0]
                if temp_cdeg != 32767:
                    self._battery_temp_c = round(temp_cdeg / 100.0, 1)
                valid_cells = [mv / 1000.0 for mv in voltages if 0 < mv < 65535]
                if valid_cells:
                    self._min_cell_voltage_v = round(min(valid_cells), 3)
                    if self._voltage_v <= 0.0:
                        self._voltage_v = round(sum(valid_cells), 2)
                if current_ca != -1:
                    self._battery_current_a = round(current_ca / 100.0, 2)
                if rem_pct >= 0:
                    self._battery_pct = float(rem_pct)
            elif frame.msgid == 193:  # EKF_STATUS_REPORT (ArduPilot)
                p = _pad_payload(frame.payload, 22)
                _, pos_h_var, _, compass_var, _, flags = struct.unpack("<fffffH", p[:22])
                self._ekf_status_received = True
                self._ekf_pos_horiz_ratio = round(float(pos_h_var), 3)
                self._ekf_mag_ratio = round(float(compass_var), 3)
                # EKF_ATTITUDE (0x01) + POS_HORIZ_ABS/REL (0x08|0x10) and NOT CONST_POS_MODE (0x80)
                self._ekf_healthy = bool((flags & 0x01) and (flags & (0x08 | 0x10)) and not (flags & 0x80))
            elif frame.msgid == 230:  # ESTIMATOR_STATUS (PX4)
                p = _pad_payload(frame.payload, 42)
                _, _, pos_h_ratio, _, mag_ratio = struct.unpack_from("<Qffff", p, 0)
                flags = struct.unpack_from("<H", p, 40)[0]
                self._ekf_status_received = True
                self._ekf_pos_horiz_ratio = round(float(pos_h_ratio), 3)
                self._ekf_mag_ratio = round(float(mag_ratio), 3)
                self._ekf_healthy = bool((flags & 0x01) and (flags & (0x08 | 0x10)) and not (flags & 0x80))
            elif frame.msgid == 231:  # WIND_COV
                p = _pad_payload(frame.payload, 16)
                _, wx, wy = struct.unpack_from("<Qff", p, 0)
                speed_mps = math.hypot(wx, wy)
                self._wind_kmh = round(speed_mps * 3.6, 2)
                if speed_mps > 0.05:
                    to_deg = math.degrees(math.atan2(wy, wx))
                    self._wind_dir_deg = round((to_deg + 180.0) % 360.0, 1)
            elif frame.msgid == 241:  # VIBRATION
                p = _pad_payload(frame.payload, 32)
                _, vx, vy, vz, c0, c1, c2 = struct.unpack("<QfffIII", p[:32])
                self._vibration_rms = round(math.sqrt(vx * vx + vy * vy + vz * vz), 2)
                self._accel_clipping = int(c0 + c1 + c2)
            elif frame.msgid == 245:  # EXTENDED_SYS_STATE
                p = _pad_payload(frame.payload, 2)
                landed = p[1]
                self._landed_state = _LANDED_STATE_MAP.get(landed, "UNKNOWN")
                self._cond.notify_all()
            elif frame.msgid == 285:  # GIMBAL_DEVICE_ATTITUDE_STATUS
                p = _pad_payload(frame.payload, 40)
                _, qw, qx, qy, qz = struct.unpack_from("<Iffff", p, 0)
                sinp = max(-1.0, min(1.0, 2.0 * (qw * qy - qz * qx)))
                self._gimbal_pitch_deg = round(math.degrees(math.asin(sinp)), 1)

    def _compute_link_quality_pct_locked(self) -> float:
        """Compute honest link quality from RADIO_STATUS SNR or measured MAVLink sequence PDR."""
        if self._last_heartbeat_ts <= 0.0:
            return 0.0
        hb_age = time.time() - self._last_heartbeat_ts
        if hb_age > 5.0:
            return 0.0
        freshness = max(0.0, 1.0 - max(0.0, hb_age - 1.5) / 3.5)

        total_rx = sum(item[0] for item in self._rx_window)
        total_exp = sum(item[1] for item in self._rx_window)
        pdr = min(1.0, total_rx / max(1, total_exp)) if total_exp > 0 else 1.0

        if (
            self._snr_db is not None
            and self._last_radio_status_ts > 0.0
            and (time.time() - self._last_radio_status_ts) <= 10.0
        ):
            snr_norm = max(0.0, min(1.0, self._snr_db / 25.0))
            return round(100.0 * snr_norm * pdr * freshness, 1)

        return round(100.0 * pdr * freshness, 1)

    def _send_packet(self, msgid: int, payload: bytes) -> None:
        with self._lock:
            self._seq = (self._seq + 1) & 0xFF
            pkt = pack_mavlink_v2(
                msgid=msgid,
                payload=payload,
                seq=self._seq,
                signing_key=self._signing_key,
            )
            self._frames_tx += 1
            if self._transport_mode == "udp" and self._sock is not None and self._peer_addr is not None:
                self._sock.sendto(pkt, self._peer_addr)
            elif self._transport_mode == "tcp" and self._sock is not None:
                self._sock.sendall(pkt)
            elif self._transport_mode == "serial" and self._serial is not None:
                self._serial.write(pkt)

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
                "transport": self._transport_mode,
                "transport_error": self._transport_error,
                "signing_enabled": self._signing_key is not None,
                "require_signed": self.require_signed,
                "sig_rejected_rx": self._sig_rejected_rx,
                "connected": connected,
                "heartbeat_age_s": age,
                "link_quality_pct": self._compute_link_quality_pct_locked(),
                "snr_db": self._snr_db,
                "frames_rx": self._frames_rx,
                "frames_tx": self._frames_tx,
                "gcs_heartbeats_tx": self._gcs_heartbeats_tx,
                "handshake_mode": self._handshake_mode,
                "last_fence_upload": self._last_fence_upload,
                "last_mission_ack": self._last_mission_ack,
                "last_command_ack": self._last_command_ack,
                "armed": self._armed,
                "landed_state": self._landed_state,
                "estop_active": self._estop_active,
                "lat": self._lat,
                "lon": self._lon,
                "alt_m": self._alt_m,
                "battery_pct": self._battery_pct,
                "min_cell_voltage_v": self._min_cell_voltage_v,
                "gps_sats": self._gps_sats,
                "gps_fix_type": self._gps_fix_type,
                "hdop": self._hdop,
                "vdop": self._vdop,
                "ekf_status_received": self._ekf_status_received,
                "ekf_healthy": self._ekf_healthy,
                "ekf_mag_ratio": self._ekf_mag_ratio,
                "vibration_rms": self._vibration_rms,
                "wind_kmh": self._wind_kmh,
            }

    def close(self) -> None:
        self._stop_evt.set()
        if self._sock is not None:
            with contextlib.suppress(OSError):
                self._sock.close()
            self._sock = None
        if self._serial is not None:
            with contextlib.suppress(Exception):
                self._serial.close()
            self._serial = None

    def _snapshot_locked(
        self,
        site: SiteProfile,
        state: Literal[
            "DOCKED",
            "PREFLIGHT",
            "AWAITING_APPROVAL",
            "LAUNCHING",
            "TRANSIT",
            "INSPECTING",
            "REPOSITIONING",
            "RTH",
            "LANDED",
            "ABORTED",
            "ESTOP_HOLD",
        ],
        wind_kmh: float,
        gust_spread: float,
        camera_mode: Literal["eo", "thermal"],
    ) -> TelemetrySnapshot:
        connected = self._last_heartbeat_ts > 0.0 and (time.time() - self._last_heartbeat_ts) <= 5.0
        link_pct = self._compute_link_quality_pct_locked()
        return TelemetrySnapshot(
            dock_id=site.dock_id,
            drone_id=f"MAVLINK_SYS_{self._target_sysid}",
            state="ESTOP_HOLD" if self._estop_active else state,
            telemetry_source="MAVLINK_LIVE",
            altitude_datum="AGL_RELATIVE",
            dock_online=connected,
            battery_pct=self._battery_pct if connected else 0.0,
            voltage_v=self._voltage_v if connected else 0.0,
            min_cell_voltage_v=self._min_cell_voltage_v if connected else None,
            battery_current_a=self._battery_current_a if connected else 0.0,
            battery_temp_c=self._battery_temp_c if connected else None,
            wind_kmh=wind_kmh,
            wind_gust_spread_kmh=gust_spread,
            altitude_m=self._alt_m,
            groundspeed_mps=self._groundspeed_mps,
            lat=self._lat or site.dock_home.lat,
            lon=self._lon or site.dock_home.lon,
            heading_deg=self._heading_deg,
            roll_deg=self._roll_deg,
            pitch_deg=self._pitch_deg,
            gps_sats=self._gps_sats if connected else 0,
            gps_fix_type=self._gps_fix_type if connected else 0,
            hdop=self._hdop if connected else 9.9,
            vdop=self._vdop if connected else 9.9,
            ekf_healthy=self._ekf_healthy,
            ekf_pos_horiz_ratio=self._ekf_pos_horiz_ratio,
            ekf_mag_ratio=self._ekf_mag_ratio,
            vibration_rms=self._vibration_rms,
            accel_clipping=self._accel_clipping,
            sensor_health_ok=self._sensor_health_ok,
            link_quality_pct=link_pct,
            rssi_dbm=self._rssi_dbm,
            noise_dbm=self._noise_dbm,
            snr_db=self._snr_db,
            rc_rssi_pct=self._rc_rssi_pct,
            gimbal_pitch_deg=self._gimbal_pitch_deg,
            camera_mode=camera_mode,
            armed=self._armed,
            estop_active=self._estop_active,
            landed_state=self._landed_state,
            timestamp=utc_now_iso(),
        )

    def read_preflight_telemetry(self, site: SiteProfile, alarm: AlarmWebhook) -> TelemetrySnapshot:
        wind_kmh = self._wind_kmh if self._wind_kmh is not None else 0.0
        gust_spread = 0.0
        if alarm.wind_samples_kmh:
            wind_kmh, gust_spread, _ = filter_wind_samples(alarm.wind_samples_kmh)
        elif alarm.wind_kmh_override is not None:
            wind_kmh = float(alarm.wind_kmh_override)

        with self._lock:
            return self._snapshot_locked(
                site=site,
                state="PREFLIGHT",
                wind_kmh=wind_kmh,
                gust_spread=gust_spread,
                camera_mode=alarm.camera_mode,
            )

    def _send_command_long(
        self,
        command: int,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
    ) -> None:
        payload = struct.pack(
            "<fffffffHBBB",
            p1, p2, p3, p4, p5, p6, p7,
            command,
            self._target_sysid,
            self._target_compid,
            0,
        )
        self._send_packet(76, payload)

    def _send_command_int(
        self,
        command: int,
        frame: int = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        x: int = 0,
        y: int = 0,
        z: float = 0.0,
    ) -> None:
        payload = struct.pack(
            "<ffffiifHBBBBB",
            p1, p2, p3, p4,
            int(x), int(y), float(z),
            command,
            self._target_sysid,
            self._target_compid,
            frame,
            0,
            0,
        )
        self._send_packet(75, payload)

    def _send_command_and_wait_ack(
        self,
        command: int,
        *,
        use_int: bool = False,
        frame: int = MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        p1: float = 0.0,
        p2: float = 0.0,
        p3: float = 0.0,
        p4: float = 0.0,
        p5: float = 0.0,
        p6: float = 0.0,
        p7: float = 0.0,
        x: int = 0,
        y: int = 0,
        z: float = 0.0,
    ) -> int:
        with self._cond:
            prev_seq = self._command_acks.get(command, (0, -1))[0]

        def _dispatch() -> None:
            if use_int:
                self._send_command_int(command, frame=frame, p1=p1, p2=p2, p3=p3, p4=p4, x=x, y=y, z=z)
            else:
                self._send_command_long(command, p1=p1, p2=p2, p3=p3, p4=p4, p5=p5, p6=p6, p7=p7)

        _dispatch()
        half_wait = max(0.25, self.command_ack_timeout_s * 0.5)
        with self._cond:
            got = self._cond.wait_for(
                lambda: self._command_acks.get(command, (0, -1))[0] > prev_seq,
                timeout=half_wait,
            )
        if not got:
            _dispatch()
            with self._cond:
                got = self._cond.wait_for(
                    lambda: self._command_acks.get(command, (0, -1))[0] > prev_seq,
                    timeout=half_wait,
                )
        if not got:
            raise AdapterError(f"MAVLink COMMAND_ACK timed out for command {command}")
        with self._lock:
            result = self._command_acks[command][1]
        if result != 0:
            raise AdapterError(f"MAVLink command {command} rejected by autopilot (MAV_RESULT={result})")
        return result

    def _pack_mission_item_int(
        self,
        seq: int,
        wp: Any,
        mission_type: int = MAV_MISSION_TYPE_MISSION,
    ) -> bytes:
        cmd = MAV_CMD_NAV_TAKEOFF if wp.action == "TAKEOFF" else MAV_CMD_NAV_WAYPOINT
        return struct.pack(
            "<ffffiifHHBBBBBB",
            0.0,
            2.0,
            0.0,
            wp.heading_deg,
            int(round(wp.lat * 1e7)),
            int(round(wp.lon * 1e7)),
            float(wp.alt_m),
            seq,
            cmd,
            self._target_sysid,
            self._target_compid,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            1 if seq == 0 else 0,
            1,
            mission_type,
        )

    def _pack_fence_item_int(self, seq: int, lat: float, lon: float, vertex_count: int) -> bytes:
        return struct.pack(
            "<ffffiifHHBBBBBB",
            float(vertex_count),
            0.0,
            0.0,
            0.0,
            int(round(lat * 1e7)),
            int(round(lon * 1e7)),
            0.0,
            seq,
            MAV_CMD_NAV_FENCE_POLYGON_VERTEX_EXCLUSION,
            self._target_sysid,
            self._target_compid,
            MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            0,
            1,
            MAV_MISSION_TYPE_FENCE,
        )

    def _upload_mission_protocol(self, items: list[bytes], mission_type: int) -> bool:
        with self._cond:
            self._requested_seqs.clear()
            prev_ack_seq = self._mission_ack_seq
            self._last_mission_ack = None

        # Clear stale autopilot mission/fence items first
        self._send_packet(45, struct.pack("<BBB", self._target_sysid, self._target_compid, mission_type))
        with self._cond:
            self._cond.wait_for(
                lambda: self._mission_ack_seq > prev_ack_seq,
                timeout=min(0.4, self.initial_request_wait_s),
            )
            self._requested_seqs.clear()
            prev_ack_seq = self._mission_ack_seq
            self._last_mission_ack = None

        # Send MISSION_COUNT (44) with mission_type extension
        self._send_packet(44, struct.pack("<HBBB", len(items), self._target_sysid, self._target_compid, mission_type))

        with self._cond:
            self._cond.wait_for(
                lambda: len(self._requested_seqs) > 0 or self._mission_ack_seq > prev_ack_seq,
                timeout=self.initial_request_wait_s,
            )

        deadline = time.time() + self.handshake_timeout_s
        while time.time() < deadline:
            with self._cond:
                if self._mission_ack_seq > prev_ack_seq:
                    return self._last_mission_ack == 0
                if not self._requested_seqs:
                    rem = deadline - time.time()
                    if rem <= 0:
                        break
                    self._cond.wait(timeout=min(0.08, rem))
                    continue
                req_seq = self._requested_seqs.popleft()
            if 0 <= req_seq < len(items):
                self._send_packet(73, items[req_seq])

        with self._lock:
            return self._mission_ack_seq > prev_ack_seq and self._last_mission_ack == 0

    def _upload_hardware_geofences(self, site: SiteProfile) -> dict[str, Any]:
        fence_items: list[bytes] = []
        seq = 0
        for nfz in site.no_fly_zones:
            vcount = len(nfz.polygon)
            if vcount < 3:
                continue
            for pt in nfz.polygon:
                fence_items.append(self._pack_fence_item_int(seq, pt.lat, pt.lon, vcount))
                seq += 1
        if not fence_items:
            info = {"uploaded_polygons": 0, "accepted": True}
            with self._lock:
                self._last_fence_upload = info
            return info

        ok = self._upload_mission_protocol(fence_items, mission_type=MAV_MISSION_TYPE_FENCE)
        info = {"uploaded_polygons": len(site.no_fly_zones), "vertices": len(fence_items), "accepted": ok}
        with self._lock:
            self._last_fence_upload = info
        return info

    def _set_auto_mission_mode(self) -> None:
        with self._lock:
            autopilot = self._autopilot
        if autopilot == 3:
            # ArduPilot Copter AUTO = custom_mode 3
            self._send_command_and_wait_ack(MAV_CMD_DO_SET_MODE, p1=1.0, p2=3.0, p3=0.0)
        else:
            # PX4 MAIN_MODE_AUTO (4), SUB_MODE_AUTO_MISSION (4)
            self._send_command_and_wait_ack(MAV_CMD_DO_SET_MODE, p1=1.0, p2=4.0, p3=4.0)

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
        with self._lock:
            if self._estop_active:
                raise AdapterError("E-STOP active on MAVLink adapter")

        wps = plan.waypoints
        if not wps:
            raise AdapterError("Flight plan has zero waypoints")

        # 1. Push NFZ polygons to flight controller hardware geofence
        self._upload_hardware_geofences(site)

        # 2. Strict mission upload handshake (fail closed on rejection/timeout)
        mission_items = [self._pack_mission_item_int(seq, wp, MAV_MISSION_TYPE_MISSION) for seq, wp in enumerate(wps)]
        accepted = self._upload_mission_protocol(mission_items, mission_type=MAV_MISSION_TYPE_MISSION)
        with self._lock:
            self._handshake_mode = "mission_protocol_ack" if accepted else "mission_protocol_failed"
            self._reached_seqs.clear()
        if not accepted:
            raise AdapterError("MAVLink mission upload rejected or timed out (no MISSION_ACK=ACCEPTED)")

        # 3. Switch mode -> Arm -> Start Mission, verifying every COMMAND_ACK
        self._set_auto_mission_mode()
        self._send_command_and_wait_ack(MAV_CMD_COMPONENT_ARM_DISARM, p1=1.0)
        self._send_command_and_wait_ack(MAV_CMD_MISSION_START, p1=0.0, p2=float(len(wps) - 1))

        # 4. Closed-loop telemetry wait until vehicle actually reaches final waypoint
        target_wp = wps[-1]
        history: list[TelemetrySnapshot] = [preflight]
        last_key: tuple[float, float, float, int] | None = None
        deadline = time.time() + self.flight_timeout_s

        while time.time() < deadline:
            with self._cond:
                if self._estop_active:
                    halted = self._snapshot_locked(
                        site, "ESTOP_HOLD", preflight.wind_kmh, preflight.wind_gust_spread_kmh, alarm.camera_mode
                    )
                    history.append(halted)
                    if on_tick:
                        on_tick(halted)
                    self._send_command_long(MAV_CMD_NAV_RETURN_TO_LAUNCH)
                    raise AdapterError("E-STOP triggered mid-flight on MAVLink link")

                hb_age = time.time() - self._last_heartbeat_ts if self._last_heartbeat_ts > 0 else 999.0
                if hb_age > 5.0:
                    raise AdapterError("MAVLink C2 link lost mid-flight (>5s without HEARTBEAT)")

                if self._ekf_status_received and not self._ekf_healthy:
                    self._send_command_long(MAV_CMD_NAV_RETURN_TO_LAUNCH)
                    raise AdapterError("EKF inertial estimator reported unhealthy mid-flight; RTL commanded")

                dist_m = haversine_m(self._lat, self._lon, target_wp.lat, target_wp.lon)
                alt_err = abs(self._alt_m - target_wp.alt_m)
                arrived = (
                    (len(wps) - 1) in self._reached_seqs
                    or (
                        self._has_rel_alt
                        and dist_m <= self.arrival_radius_m
                        and alt_err <= self.altitude_tolerance_m
                    )
                )

                pos_key = (self._lat, self._lon, self._alt_m, 1 if arrived else 0)
                snap = self._snapshot_locked(
                    site=site,
                    state="INSPECTING" if arrived else ("LAUNCHING" if self._alt_m < 3.0 else "TRANSIT"),
                    wind_kmh=self._wind_kmh if self._wind_kmh is not None else preflight.wind_kmh,
                    gust_spread=preflight.wind_gust_spread_kmh,
                    camera_mode=alarm.camera_mode,
                )
                if pos_key != last_key:
                    last_key = pos_key
                    history.append(snap)
                    if on_tick:
                        on_tick(snap)

                if arrived:
                    return snap, history

                rem = deadline - time.time()
                if rem <= 0:
                    break
                self._cond.wait(timeout=min(0.2, rem))

        raise AdapterError(
            f"MAVLink mission timed out after {self.flight_timeout_s:.1f}s before reaching target waypoint"
        )

    def execute_reposition(
        self,
        current: TelemetrySnapshot,
        target_alt_m: float,
        target_gimbal_pitch_deg: float,
        target_camera_mode: Literal["eo", "thermal"],
        airframe: AirframeProfile,
        on_tick: TickCallback | None = None,
    ) -> TelemetrySnapshot:
        del airframe
        with self._lock:
            if self._estop_active:
                raise AdapterError("E-STOP active; reposition blocked")

        # High-precision COMMAND_INT (1e-7 deg lat/lon) + Gimbal Manager v2
        self._send_command_and_wait_ack(
            MAV_CMD_DO_REPOSITION,
            use_int=True,
            frame=MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            p1=-1.0,
            p2=1.0,
            p4=math.radians(current.heading_deg),
            x=int(round(current.lat * 1e7)),
            y=int(round(current.lon * 1e7)),
            z=float(target_alt_m),
        )

        # GIMBAL_MANAGER_SET_PITCHYAW (287): angles in radians
        gimbal_payload = struct.pack(
            "<IffffBBB",
            0,
            math.radians(target_gimbal_pitch_deg),
            float("nan"),
            float("nan"),
            float("nan"),
            self._target_sysid,
            self._target_compid,
            0,
        )
        self._send_packet(287, gimbal_payload)

        if target_camera_mode != current.camera_mode:
            cam_mode_param = 1.0 if target_camera_mode == "thermal" else 0.0
            with contextlib.suppress(AdapterError):
                self._send_command_and_wait_ack(MAV_CMD_SET_CAMERA_MODE, p2=cam_mode_param)

        deadline = time.time() + self.reposition_timeout_s
        while time.time() < deadline:
            with self._cond:
                if self._estop_active:
                    raise AdapterError("E-STOP triggered during reposition")
                hb_age = time.time() - self._last_heartbeat_ts if self._last_heartbeat_ts > 0 else 999.0
                if hb_age > 5.0:
                    raise AdapterError("MAVLink C2 link lost during reposition")

                if abs(self._alt_m - target_alt_m) <= self.altitude_tolerance_m:
                    snap = current.model_copy(
                        update={
                            "state": "INSPECTING",
                            "lat": self._lat or current.lat,
                            "lon": self._lon or current.lon,
                            "altitude_m": self._alt_m,
                            "gimbal_pitch_deg": round(target_gimbal_pitch_deg, 1),
                            "camera_mode": target_camera_mode,
                            "battery_pct": self._battery_pct or current.battery_pct,
                            "voltage_v": self._voltage_v or current.voltage_v,
                            "min_cell_voltage_v": self._min_cell_voltage_v,
                            "link_quality_pct": self._compute_link_quality_pct_locked(),
                            "timestamp": utc_now_iso(),
                        }
                    )
                    if on_tick:
                        on_tick(snap)
                    return snap

                rem = deadline - time.time()
                if rem <= 0:
                    break
                self._cond.wait(timeout=min(0.2, rem))

        raise AdapterError(f"Reposition to {target_alt_m:.1f}m timed out after {self.reposition_timeout_s:.1f}s")

    def return_to_home(
        self,
        current: TelemetrySnapshot,
        plan: FlightPlan,
        site: SiteProfile,
        on_tick: TickCallback | None = None,
    ) -> list[TelemetrySnapshot]:
        del plan
        self._send_command_and_wait_ack(MAV_CMD_NAV_RETURN_TO_LAUNCH)
        history: list[TelemetrySnapshot] = []
        last_key: tuple[float, float, float, str] | None = None
        deadline = time.time() + self.rth_timeout_s

        while time.time() < deadline:
            with self._cond:
                hb_age = time.time() - self._last_heartbeat_ts if self._last_heartbeat_ts > 0 else 999.0
                if hb_age > 5.0:
                    raise AdapterError("MAVLink C2 link lost during RTH")

                home_dist = haversine_m(self._lat, self._lon, site.dock_home.lat, site.dock_home.lon)
                landed = self._landed_state == "ON_GROUND" or (
                    not self._armed and home_dist <= self.arrival_radius_m * 2.0 and self._alt_m <= 1.5
                )
                state_now: Literal["RTH", "LANDED"] = "LANDED" if landed else "RTH"
                pos_key = (self._lat, self._lon, self._alt_m, state_now)
                snap = self._snapshot_locked(
                    site=site,
                    state=state_now,
                    wind_kmh=self._wind_kmh if self._wind_kmh is not None else current.wind_kmh,
                    gust_spread=current.wind_gust_spread_kmh,
                    camera_mode=current.camera_mode,
                )
                if pos_key != last_key:
                    last_key = pos_key
                    history.append(snap)
                    if on_tick:
                        on_tick(snap)
                if landed:
                    return history

                rem = deadline - time.time()
                if rem <= 0:
                    break
                self._cond.wait(timeout=min(0.2, rem))

        raise AdapterError(f"MAVLink RTH landing timed out after {self.rth_timeout_s:.1f}s")

    def emergency_stop(self, terminate: bool = False) -> dict[str, Any]:
        with self._lock:
            self._estop_active = True
        if terminate:
            self._send_command_long(MAV_CMD_DO_FLIGHTTERMINATION, p1=1.0)
            cmd_name = "MAV_CMD_DO_FLIGHTTERMINATION"
        else:
            self._send_command_long(MAV_CMD_NAV_RETURN_TO_LAUNCH)
            cmd_name = "MAV_CMD_NAV_RETURN_TO_LAUNCH"
        return {
            "adapter": self.name,
            "estop_active": True,
            "command_sent": cmd_name,
            "fts_notice": "Software C2 E-STOP does not replace an independent RF hardware Flight Termination System (FTS)",
        }

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._estop_active = False
