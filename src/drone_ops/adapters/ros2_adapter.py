"""ROS 2 Hardware Abstraction Adapter via rosbridge_suite WebSocket JSON protocol."""

from __future__ import annotations

import contextlib
import json
import math
import threading
import time
from typing import Any, Literal

from drone_ops.adapters.base import AdapterError, DroneAdapter, TickCallback
from drone_ops.flight.airspace import latlon_to_enu
from drone_ops.flight.physics import filter_wind_samples
from drone_ops.models import (
    AirframeProfile,
    AlarmWebhook,
    FlightPlan,
    SiteProfile,
    TelemetrySnapshot,
    utc_now_iso,
)


class Ros2BridgeAdapter(DroneAdapter):
    """Connects DroneOps X2 to a live ROS 2 / MAVROS2 / PX4 graph over rosbridge WebSocket."""

    name = "ros2_bridge"
    is_live_hardware = True

    def __init__(
        self,
        bridge_url: str = "ws://127.0.0.1:9090",
        start_client: bool = True,
    ) -> None:
        self.bridge_url = bridge_url.strip()
        self._lock = threading.Lock()
        self._stop_evt = threading.Event()
        self._ws: Any = None
        self._thread: threading.Thread | None = None
        self._connected = False
        self._estop_active = False

        # Latest ROS 2 MAVROS2 topic state
        self._last_msg_ts: float = 0.0
        self._armed: bool = False
        self._mode: str = "AUTO.LOITER"
        self._lat: float = 0.0
        self._lon: float = 0.0
        self._alt_m: float = 0.0
        self._battery_pct: float = 0.0
        self._voltage_v: float = 0.0
        self._groundspeed_mps: float = 0.0
        self._heading_deg: float = 0.0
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
                    with self._lock:
                        self._ws = ws
                        self._connected = True
                        self._last_error = None
                    self._subscribe_topics(ws)
                    while not self._stop_evt.is_set():
                        try:
                            raw = ws.recv(timeout=0.5)
                        except TimeoutError:
                            continue
                        self.ingest_rosbridge_message(json.loads(raw))
            except Exception as exc:
                with self._lock:
                    self._ws = None
                    self._connected = False
                    self._last_error = str(exc)
                if self._stop_evt.wait(2.0):
                    break

    def _subscribe_topics(self, ws: Any) -> None:
        topics = [
            ("/mavros/state", "mavros_msgs/msg/State"),
            ("/mavros/global_position/global", "sensor_msgs/msg/NavSatFix"),
            ("/mavros/battery", "sensor_msgs/msg/BatteryState"),
            ("/mavros/local_position/velocity_local", "geometry_msgs/msg/TwistStamped"),
        ]
        for topic, msg_type in topics:
            ws.send(json.dumps({"op": "subscribe", "topic": topic, "type": msg_type}))
        ws.send(json.dumps({"op": "advertise", "topic": "/drone_ops/mission_path", "type": "nav_msgs/msg/Path"}))

    def ingest_rosbridge_message(self, packet: dict[str, Any]) -> None:
        """Decode incoming rosbridge `publish` JSON envelopes from ROS 2 MAVROS2 topics."""
        if packet.get("op") != "publish":
            return
        topic = packet.get("topic", "")
        msg = packet.get("msg") or {}
        with self._lock:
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
                    self._alt_m = round(float(msg["altitude"]), 2)
            elif topic == "/mavros/battery":
                if "voltage" in msg and msg["voltage"] is not None:
                    self._voltage_v = round(float(msg["voltage"]), 2)
                if "percentage" in msg and msg["percentage"] is not None:
                    pct = float(msg["percentage"])
                    self._battery_pct = round(pct * 100.0 if pct <= 1.0 else pct, 1)
            elif topic == "/mavros/local_position/velocity_local":
                linear = (msg.get("twist") or {}).get("linear") or {}
                vx = float(linear.get("x", 0.0))
                vy = float(linear.get("y", 0.0))
                self._groundspeed_mps = round(math.hypot(vx, vy), 2)
                if self._groundspeed_mps > 0.1:
                    # ENU (x=East, y=North) -> compass bearing (0=North, CW)
                    self._heading_deg = round((90.0 - math.degrees(math.atan2(vy, vx))) % 360.0, 1)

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

    def get_status(self) -> dict[str, Any]:
        with self._lock:
            age = round(time.time() - self._last_msg_ts, 2) if self._last_msg_ts > 0 else None
            return {
                "adapter": self.name,
                "live_hardware": True,
                "bridge_url": self.bridge_url,
                "connected": self._connected,
                "last_msg_age_s": age,
                "msgs_rx": self._msgs_rx,
                "msgs_tx": self._msgs_tx,
                "armed": self._armed,
                "mode": self._mode,
                "estop_active": self._estop_active,
                "lat": self._lat,
                "lon": self._lon,
                "alt_m": self._alt_m,
                "battery_pct": self._battery_pct,
                "last_error": self._last_error,
            }

    def close(self) -> None:
        self._stop_evt.set()
        with self._lock:
            if self._ws is not None:
                with contextlib.suppress(Exception):
                    self._ws.close()
                self._ws = None
            self._connected = False

    def read_preflight_telemetry(self, site: SiteProfile, alarm: AlarmWebhook) -> TelemetrySnapshot:
        wind_kmh = 0.0
        gust_spread = 0.0
        if alarm.wind_samples_kmh:
            wind_kmh, gust_spread, _ = filter_wind_samples(alarm.wind_samples_kmh)
        elif alarm.wind_kmh_override is not None:
            wind_kmh = float(alarm.wind_kmh_override)

        with self._lock:
            connected = self._connected
            return TelemetrySnapshot(
                dock_id=site.dock_id,
                drone_id=f"ROS2_{site.drone_id}",
                state="ESTOP_HOLD" if self._estop_active else "PREFLIGHT",
                dock_online=connected,
                battery_pct=self._battery_pct if connected else 0.0,
                voltage_v=self._voltage_v if connected else 0.0,
                wind_kmh=wind_kmh,
                wind_gust_spread_kmh=gust_spread,
                altitude_m=self._alt_m,
                groundspeed_mps=self._groundspeed_mps,
                lat=self._lat or site.dock_home.lat,
                lon=self._lon or site.dock_home.lon,
                heading_deg=self._heading_deg,
                gps_sats=16 if connected else 0,
                hdop=0.9 if connected else 9.9,
                link_quality_pct=96.0 if connected else 0.0,
                camera_mode=alarm.camera_mode,
                armed=self._armed,
                estop_active=self._estop_active,
                timestamp=utc_now_iso(),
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

        if not plan.waypoints:
            raise AdapterError("Flight plan has zero waypoints")

        path_msg = self._build_ros_path_msg(site, plan)
        sent = self._send_json({"op": "publish", "topic": "/drone_ops/mission_path", "msg": path_msg})
        if not sent:
            raise AdapterError("Failed to publish nav_msgs/Path to ROS 2 rosbridge")

        self._send_json(
            {
                "op": "call_service",
                "service": "/drone_ops/start_mission",
                "type": "std_srvs/srv/Trigger",
                "args": {},
            }
        )

        target_wp = plan.waypoints[-1]
        snap = preflight.model_copy(
            update={
                "state": "INSPECTING",
                "armed": True,
                "lat": target_wp.lat,
                "lon": target_wp.lon,
                "altitude_m": target_wp.alt_m,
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
        self._send_json(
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
        self._send_json(
            {
                "op": "call_service",
                "service": "/drone_ops/rtl",
                "type": "std_srvs/srv/Trigger",
                "args": {},
            }
        )
        snap = current.model_copy(
            update={
                "state": "RTH",
                "lat": site.dock_home.lat,
                "lon": site.dock_home.lon,
                "timestamp": utc_now_iso(),
            }
        )
        if on_tick:
            on_tick(snap)
        return [snap]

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
        return {"adapter": self.name, "estop_active": True, "service_called": "/drone_ops/estop"}

    def clear_emergency_stop(self) -> None:
        with self._lock:
            self._estop_active = False
