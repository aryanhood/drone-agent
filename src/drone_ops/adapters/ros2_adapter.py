"""ROS 2 Hardware Abstraction Adapter via rosbridge_suite WebSocket JSON protocol."""

from __future__ import annotations

import contextlib
import json
import math
import threading
import time
from typing import Any, Literal

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.flight.airspace import haversine_m, latlon_to_enu
from drone_ops.flight.physics import filter_wind_samples
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
    utc_now_iso,
)

_MAVROS_LANDED_STATE: dict[int, Literal["UNKNOWN", "ON_GROUND", "IN_AIR", "TAKEOFF", "LANDING"]] = {
    0: "UNKNOWN",
    1: "ON_GROUND",
    2: "IN_AIR",
    3: "TAKEOFF",
    4: "LANDING",
}


class Ros2BridgeAdapter(DroneAdapter):
    """Connects DroneOps X2 to a live ROS 2 / MAVROS2 / PX4 graph with closed-loop verification."""

    name = "ros2_bridge"
    is_live_hardware = True

    def __init__(
        self,
        bridge_url: str = "ws://127.0.0.1:9090",
        start_client: bool = True,
        service_timeout_s: float = 3.0,
        flight_timeout_s: float = 180.0,
        reposition_timeout_s: float = 45.0,
        rth_timeout_s: float = 180.0,
        arrival_radius_m: float = 5.0,
        altitude_tolerance_m: float = 2.5,
    ) -> None:
        self.bridge_url = bridge_url.strip()
        self.service_timeout_s = service_timeout_s
        self.flight_timeout_s = flight_timeout_s
        self.reposition_timeout_s = reposition_timeout_s
        self.rth_timeout_s = rth_timeout_s
        self.arrival_radius_m = arrival_radius_m
        self.altitude_tolerance_m = altitude_tolerance_m

        self._lock = threading.Lock()
        self._cond = threading.Condition(self._lock)
        self._stop_evt = threading.Event()
        self._ws: Any = None
        self._thread: threading.Thread | None = None
        self._connected = False
        self._estop_active = False

        # Live ROS 2 MAVROS2 topic state (fail closed before topics arrive)
        self._last_msg_ts: float = 0.0
        self._armed: bool = False
        self._mode: str = "AUTO.LOITER"
        self._lat: float = 0.0
        self._lon: float = 0.0
        self._amsl_alt_m: float = 0.0
        self._rel_alt_m: float = 0.0
        self._has_rel_alt: bool = False
        self._battery_pct: float = 0.0
        self._voltage_v: float = 0.0
        self._min_cell_voltage_v: float | None = None
        self._battery_current_a: float = 0.0
        self._battery_temp_c: float | None = None
        self._groundspeed_mps: float = 0.0
        self._heading_deg: float = 0.0
        self._gps_sats: int = 0
        self._gps_fix_type: int = 0
        self._hdop: float = 9.9
        self._vdop: float = 9.9
        self._wind_kmh: float | None = None
        self._rc_rssi_pct: float | None = None
        self._landed_state: Literal["UNKNOWN", "ON_GROUND", "IN_AIR", "TAKEOFF", "LANDING"] = "UNKNOWN"

        # Correlation map for synchronous rosbridge service_response verification
        self._svc_seq: int = 0
        self._svc_responses: dict[str, dict[str, Any]] = {}

        self._msgs_rx: int = 0
        self._msgs_tx: int = 0
        self._last_error: str | None = None

        if start_client and self.bridge_url:
            self._thread = threading.Thread(target=self._ws_loop, daemon=True)
            self._thread.start()

    def _ws_loop(self) -> None:
        from websockets.sync.client import connect

        while not self._stop_evt.is_set():
            try:
                with connect(self.bridge_url, open_timeout=2.0, close_timeout=1.0) as ws:
                    with self._cond:
                        self._ws = ws
                        self._connected = True
                        self._last_error = None
                        self._cond.notify_all()
                    self._subscribe_topics(ws)
                    while not self._stop_evt.is_set():
                        try:
                            raw = ws.recv(timeout=0.5)
                        except TimeoutError:
                            continue
                        self.ingest_rosbridge_message(json.loads(raw))
            except Exception as exc:
                with self._cond:
                    self._ws = None
                    self._connected = False
                    self._last_error = str(exc)
                    self._cond.notify_all()
                if self._stop_evt.wait(2.0):
                    break

    def _subscribe_topics(self, ws: Any) -> None:
        topics = [
            ("/mavros/state", "mavros_msgs/msg/State"),
            ("/mavros/global_position/global", "sensor_msgs/msg/NavSatFix"),
            ("/mavros/global_position/rel_alt", "std_msgs/msg/Float64"),
            ("/mavros/global_position/raw/satellites", "std_msgs/msg/UInt32"),
            ("/mavros/global_position/raw/fix", "sensor_msgs/msg/NavSatFix"),
            ("/mavros/battery", "sensor_msgs/msg/BatteryState"),
            ("/mavros/local_position/velocity_local", "geometry_msgs/msg/TwistStamped"),
            ("/mavros/extended_state", "mavros_msgs/msg/ExtendedState"),
            ("/mavros/rc/in", "mavros_msgs/msg/RCIn"),
            ("/mavros/wind_estimation", "geometry_msgs/msg/TwistWithCovarianceStamped"),
        ]
        for topic, msg_type in topics:
            ws.send(json.dumps({"op": "subscribe", "topic": topic, "type": msg_type}))
        ws.send(json.dumps({"op": "advertise", "topic": "/drone_ops/mission_path", "type": "nav_msgs/msg/Path"}))

    def ingest_rosbridge_message(self, packet: dict[str, Any]) -> None:
        """Decode incoming rosbridge `publish` and `service_response` JSON packets."""
        op = packet.get("op")
        if op == "service_response":
            req_id = str(packet.get("id", ""))
            with self._cond:
                self._msgs_rx += 1
                self._last_msg_ts = time.time()
                self._connected = True
                if req_id:
                    self._svc_responses[req_id] = packet
                self._cond.notify_all()
            return

        if op != "publish":
            return
        topic = packet.get("topic", "")
        msg = packet.get("msg") or {}
        with self._cond:
            self._msgs_rx += 1
            self._last_msg_ts = time.time()
            self._connected = True

            if topic == "/mavros/state":
                self._armed = bool(msg.get("armed", False))
                self._mode = str(msg.get("mode", self._mode))
            elif topic == "/mavros/global_position/global":
                if "latitude" in msg:
                    self._lat = round(float(msg["latitude"]), 7)
                if "longitude" in msg:
                    self._lon = round(float(msg["longitude"]), 7)
                if "altitude" in msg:
                    self._amsl_alt_m = round(float(msg["altitude"]), 2)
            elif topic == "/mavros/global_position/rel_alt":
                if "data" in msg and msg["data"] is not None:
                    self._rel_alt_m = round(float(msg["data"]), 2)
                    self._has_rel_alt = True
            elif topic == "/mavros/global_position/raw/satellites":
                if "data" in msg and msg["data"] is not None:
                    self._gps_sats = int(msg["data"])
            elif topic == "/mavros/global_position/raw/fix":
                status_val = int((msg.get("status") or {}).get("status", -1))
                if status_val < 0:
                    self._gps_fix_type = 0
                elif status_val == 0:
                    self._gps_fix_type = 3
                elif status_val == 1:
                    self._gps_fix_type = 4
                else:
                    self._gps_fix_type = 6
                cov = msg.get("position_covariance") or []
                if isinstance(cov, list) and len(cov) >= 9:
                    if cov[0] is not None and float(cov[0]) > 0.0:
                        self._hdop = round(min(20.0, max(0.3, math.sqrt(float(cov[0])) / 1.5)), 2)
                    if cov[8] is not None and float(cov[8]) > 0.0:
                        self._vdop = round(min(20.0, max(0.4, math.sqrt(float(cov[8])) / 1.5)), 2)
            elif topic == "/mavros/battery":
                if "voltage" in msg and msg["voltage"] is not None:
                    self._voltage_v = round(float(msg["voltage"]), 2)
                if "percentage" in msg and msg["percentage"] is not None:
                    pct = float(msg["percentage"])
                    self._battery_pct = round(pct * 100.0 if pct <= 1.0 else pct, 1)
                if "current" in msg and msg["current"] is not None and not math.isnan(float(msg["current"])):
                    self._battery_current_a = round(abs(float(msg["current"])), 2)
                if "temperature" in msg and msg["temperature"] is not None and not math.isnan(float(msg["temperature"])):
                    self._battery_temp_c = round(float(msg["temperature"]), 1)
                cells = msg.get("cell_voltage")
                if isinstance(cells, list):
                    valid = [float(v) for v in cells if v is not None and not math.isnan(float(v)) and float(v) > 0.5]
                    if valid:
                        self._min_cell_voltage_v = round(min(valid), 3)
            elif topic == "/mavros/local_position/velocity_local":
                linear = (msg.get("twist") or {}).get("linear") or {}
                vx = float(linear.get("x", 0.0))
                vy = float(linear.get("y", 0.0))
                self._groundspeed_mps = round(math.hypot(vx, vy), 2)
                if self._groundspeed_mps > 0.1:
                    # ENU (x=East, y=North) -> compass bearing (0=North, CW)
                    self._heading_deg = round((90.0 - math.degrees(math.atan2(vy, vx))) % 360.0, 1)
            elif topic == "/mavros/extended_state":
                ls = int(msg.get("landed_state", 0))
                self._landed_state = _MAVROS_LANDED_STATE.get(ls, "UNKNOWN")
            elif topic == "/mavros/rc/in":
                rssi = msg.get("rssi")
                if rssi is not None and int(rssi) <= 254:
                    self._rc_rssi_pct = round((int(rssi) / 254.0) * 100.0, 1)
            elif topic == "/mavros/wind_estimation":
                linear = ((msg.get("twist") or {}).get("twist") or {}).get("linear") or {}
                wx = float(linear.get("x", 0.0))
                wy = float(linear.get("y", 0.0))
                self._wind_kmh = round(math.hypot(wx, wy) * 3.6, 2)

            self._cond.notify_all()

    def _compute_link_quality_pct_locked(self) -> float:
        if not self._connected or self._last_msg_ts <= 0.0:
            return 0.0
        age = time.time() - self._last_msg_ts
        if age > 5.0:
            return 0.0
        freshness = max(0.0, 1.0 - max(0.0, age - 1.5) / 3.5)
        return round(100.0 * freshness, 1)

    def _send_json(self, obj: dict[str, Any]) -> bool:
        with self._lock:
            ws = self._ws
            if ws is None:
                return False
            try:
                ws.send(json.dumps(obj))
                self._msgs_tx += 1
                return True
            except Exception as exc:
                self._last_error = str(exc)
                return False

    def _call_service_and_wait(
        self,
        service: str,
        srv_type: str = "std_srvs/srv/Trigger",
        args: dict[str, Any] | None = None,
    ) -> dict[str, Any]:
        with self._cond:
            self._svc_seq += 1
            req_id = f"srv_{self._svc_seq}"
        sent = self._send_json(
            {
                "op": "call_service",
                "id": req_id,
                "service": service,
                "type": srv_type,
                "args": args or {},
            }
        )
        if not sent:
            raise AdapterError(f"Failed to send ROS 2 service call {service}")

        with self._cond:
            got = self._cond.wait_for(lambda: req_id in self._svc_responses, timeout=self.service_timeout_s)
            resp = self._svc_responses.pop(req_id, None) if got else None
        if resp is None:
            raise AdapterError(f"ROS 2 service {service} timed out after {self.service_timeout_s:.1f}s")
        if resp.get("result") is False:
            raise AdapterError(f"ROS 2 service {service} execution failed: {resp.get('values')}")
        values = resp.get("values") or {}
        if isinstance(values, dict) and values.get("success") is False:
            raise AdapterError(f"ROS 2 service {service} rejected: {values.get('message', 'unknown')}")
        return resp

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            age = round(time.time() - self._last_msg_ts, 2) if self._last_msg_ts > 0 else None
            return {
                "adapter": self.name,
                "live_hardware": True,
                "bridge_url": self.bridge_url,
                "connected": self._connected,
                "last_msg_age_s": age,
                "link_quality_pct": self._compute_link_quality_pct_locked(),
                "msgs_rx": self._msgs_rx,
                "msgs_tx": self._msgs_tx,
                "armed": self._armed,
                "mode": self._mode,
                "landed_state": self._landed_state,
                "estop_active": self._estop_active,
                "lat": self._lat,
                "lon": self._lon,
                "alt_m": self._rel_alt_m if self._has_rel_alt else self._amsl_alt_m,
                "altitude_datum": "AGL_RELATIVE" if self._has_rel_alt else "WGS84_AMSL",
                "gps_sats": self._gps_sats,
                "gps_fix_type": self._gps_fix_type,
                "hdop": self._hdop,
                "vdop": self._vdop,
                "battery_pct": self._battery_pct,
                "min_cell_voltage_v": self._min_cell_voltage_v,
                "last_error": self._last_error,
            }

    def close(self) -> None:
        self._stop_evt.set()
        with self._cond:
            if self._ws is not None:
                with contextlib.suppress(Exception):
                    self._ws.close()
                self._ws = None
            self._connected = False
            self._cond.notify_all()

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
        connected = self._connected and (self._last_msg_ts > 0.0 and (time.time() - self._last_msg_ts) <= 5.0)
        alt_val = self._rel_alt_m if self._has_rel_alt else self._amsl_alt_m
        datum: Literal["AGL_RELATIVE", "WGS84_AMSL"] = "AGL_RELATIVE" if self._has_rel_alt else "WGS84_AMSL"
        return TelemetrySnapshot(
            dock_id=site.dock_id,
            drone_id=f"ROS2_{site.drone_id}",
            state="ESTOP_HOLD" if self._estop_active else state,
            telemetry_source="ROS2_LIVE",
            altitude_datum=datum,
            dock_online=connected,
            battery_pct=self._battery_pct if connected else 0.0,
            voltage_v=self._voltage_v if connected else 0.0,
            min_cell_voltage_v=self._min_cell_voltage_v if connected else None,
            battery_current_a=self._battery_current_a if connected else 0.0,
            battery_temp_c=self._battery_temp_c if connected else None,
            wind_kmh=wind_kmh,
            wind_gust_spread_kmh=gust_spread,
            altitude_m=alt_val,
            groundspeed_mps=self._groundspeed_mps,
            lat=self._lat or site.dock_home.lat,
            lon=self._lon or site.dock_home.lon,
            heading_deg=self._heading_deg,
            gps_sats=self._gps_sats if connected else 0,
            gps_fix_type=self._gps_fix_type if connected else 0,
            hdop=self._hdop if connected else 9.9,
            vdop=self._vdop if connected else 9.9,
            link_quality_pct=self._compute_link_quality_pct_locked(),
            rc_rssi_pct=self._rc_rssi_pct,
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

    def _build_ros_path_msg(self, site: SiteProfile, plan: FlightPlan) -> dict[str, Any]:
        poses: list[dict[str, Any]] = []
        for wp in [*plan.waypoints, *plan.rth_waypoints]:
            east_m, north_m = latlon_to_enu(wp.lat, wp.lon, site.dock_home.lat, site.dock_home.lon)
            yaw_rad = math.radians(90.0 - wp.heading_deg)
            poses.append(
                {
                    "header": {"frame_id": "map"},
                    "pose": {
                        "position": {"x": round(east_m, 3), "y": round(north_m, 3), "z": round(wp.alt_m, 3)},
                        "orientation": {
                            "x": 0.0,
                            "y": 0.0,
                            "z": round(math.sin(yaw_rad * 0.5), 6),
                            "w": round(math.cos(yaw_rad * 0.5), 6),
                        },
                    },
                }
            )
        return {"header": {"frame_id": "map"}, "poses": poses}

    def execute_flight(
        self,
        site: SiteProfile,
        alarm: AlarmWebhook,
        plan: FlightPlan,
        preflight: TelemetrySnapshot,
        on_tick: TickCallback | None = None,
    ) -> tuple[TelemetrySnapshot, list[TelemetrySnapshot]]:
        with self._lock:
            if not self._connected:
                raise AdapterError(f"ROS 2 rosbridge offline at {self.bridge_url}")
            if self._estop_active:
                raise AdapterError("E-STOP active on ROS 2 bridge")
            if not self._has_rel_alt:
                raise AdapterError("Missing /mavros/global_position/rel_alt (AGL datum required)")

        if not plan.waypoints:
            raise AdapterError("Flight plan has zero waypoints")

        path_msg = self._build_ros_path_msg(site, plan)
        sent = self._send_json({"op": "publish", "topic": "/drone_ops/mission_path", "msg": path_msg})
        if not sent:
            raise AdapterError("Failed to publish nav_msgs/Path to ROS 2 rosbridge")

        self._call_service_and_wait("/drone_ops/start_mission")

        target_wp = plan.waypoints[-1]
        history: list[TelemetrySnapshot] = [preflight]
        last_key: tuple[float, float, float, int] | None = None
        deadline = time.time() + self.flight_timeout_s

        while time.time() < deadline:
            with self._cond:
                if self._estop_active:
                    raise AdapterError("E-STOP triggered mid-flight on ROS 2 bridge")
                if not self._connected:
                    raise AdapterError("ROS 2 rosbridge disconnected mid-flight")

                dist_m = haversine_m(self._lat, self._lon, target_wp.lat, target_wp.lon)
                alt_err = abs(self._rel_alt_m - target_wp.alt_m)
                arrived = dist_m <= self.arrival_radius_m and alt_err <= self.altitude_tolerance_m
                pos_key = (self._lat, self._lon, self._rel_alt_m, 1 if arrived else 0)
                snap = self._snapshot_locked(
                    site=site,
                    state="INSPECTING" if arrived else ("LAUNCHING" if self._rel_alt_m < 3.0 else "TRANSIT"),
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

        raise AdapterError(f"ROS 2 mission timed out after {self.flight_timeout_s:.1f}s before target arrival")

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
        sent = self._send_json(
            {
                "op": "publish",
                "topic": "/drone_ops/reposition_cmd",
                "msg": {
                    "target_alt_m": target_alt_m,
                    "gimbal_pitch_deg": target_gimbal_pitch_deg,
                    "camera_mode": target_camera_mode,
                },
            }
        )
        if not sent:
            raise AdapterError("Failed to publish reposition command to ROS 2 rosbridge")

        deadline = time.time() + self.reposition_timeout_s
        while time.time() < deadline:
            with self._cond:
                if self._estop_active:
                    raise AdapterError("E-STOP active during ROS 2 reposition")
                if not self._connected:
                    raise AdapterError("ROS 2 rosbridge disconnected during reposition")

                if abs(self._rel_alt_m - target_alt_m) <= self.altitude_tolerance_m:
                    snap = current.model_copy(
                        update={
                            "state": "INSPECTING",
                            "lat": self._lat or current.lat,
                            "lon": self._lon or current.lon,
                            "altitude_m": self._rel_alt_m,
                            "gimbal_pitch_deg": round(target_gimbal_pitch_deg, 1),
                            "camera_mode": target_camera_mode,
                            "battery_pct": self._battery_pct or current.battery_pct,
                            "voltage_v": self._voltage_v or current.voltage_v,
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

        raise AdapterError(f"ROS 2 reposition to {target_alt_m:.1f}m timed out after {self.reposition_timeout_s:.1f}s")

    def return_to_home(
        self,
        current: TelemetrySnapshot,
        plan: FlightPlan,
        site: SiteProfile,
        on_tick: TickCallback | None = None,
    ) -> list[TelemetrySnapshot]:
        del plan
        self._call_service_and_wait("/drone_ops/rtl")
        history: list[TelemetrySnapshot] = []
        last_key: tuple[float, float, float, str] | None = None
        deadline = time.time() + self.rth_timeout_s

        while time.time() < deadline:
            with self._cond:
                if not self._connected:
                    raise AdapterError("ROS 2 rosbridge disconnected during RTH")

                home_dist = haversine_m(self._lat, self._lon, site.dock_home.lat, site.dock_home.lon)
                landed = self._landed_state == "ON_GROUND" or (
                    not self._armed and home_dist <= self.arrival_radius_m * 2.0 and self._rel_alt_m <= 1.5
                )
                state_now: Literal["RTH", "LANDED"] = "LANDED" if landed else "RTH"
                pos_key = (self._lat, self._lon, self._rel_alt_m, state_now)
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

        raise AdapterError(f"ROS 2 RTH landing timed out after {self.rth_timeout_s:.1f}s")

    def emergency_stop(self) -> dict[str, Any]:
        with self._lock:
            self._estop_active = True
        self._send_json(
            {
                "op": "call_service",
                "service": "/drone_ops/estop",
                "type": "std_srvs/srv/Trigger",
                "args": {},
            }
        )
        return {
            "adapter": self.name,
            "estop_active": True,
            "service_called": "/drone_ops/estop",
            "fts_notice": "Software C2 E-STOP does not replace an independent RF hardware Flight Termination System (FTS)",
        }

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._estop_active = False
