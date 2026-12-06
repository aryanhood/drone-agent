"""ROS 2 `rclpy` Companion Node bridging MAVROS2/PX4 topics & services with DroneOps X2."""

from __future__ import annotations

import hashlib
import hmac
import json
import math
import os
from typing import Any

import httpx

try:
    import rclpy
    from geometry_msgs.msg import PoseStamped, TwistStamped
    from nav_msgs.msg import Path
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import BatteryState, NavSatFix
    from std_msgs.msg import Float64, UInt32
    from std_srvs.srv import Trigger
except ImportError as exc:  # pragma: no cover - requires ROS 2 Humble/Jazzy environment
    raise RuntimeError(
        "rclpy and ROS 2 standard messages are required to run drone_ops_ros2_bridge. "
        "Source /opt/ros/<distro>/setup.bash first."
    ) from exc

try:  # Optional MAVROS2 messages & services when mavros_msgs is installed
    from mavros_msgs.msg import ExtendedState
    from mavros_msgs.msg import State as MavrosState
    from mavros_msgs.srv import CommandBool, SetMode
except ImportError:  # pragma: no cover
    ExtendedState = None  # type: ignore[assignment]
    MavrosState = None  # type: ignore[assignment]
    CommandBool = None  # type: ignore[assignment]
    SetMode = None  # type: ignore[assignment]


class DroneOpsRos2Bridge(Node):
    """Bridges live MAVROS2 telemetry, arming/mode services & DroneOps X2 A* paths."""

    def __init__(self) -> None:
        super().__init__("drone_ops_ros2_bridge")
        self.declare_parameter("droneops_url", os.getenv("DRONEOPS_URL", "http://127.0.0.1:8080"))
        self.declare_parameter("companion_secret", os.getenv("COMPANION_SECRET", ""))

        self.droneops_url = str(self.get_parameter("droneops_url").value).rstrip("/")
        self.secret = str(self.get_parameter("companion_secret").value)

        sensor_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT)
        self._latest: dict[str, Any] = {
            "lat": 0.0,
            "lon": 0.0,
            "amsl_alt_m": 0.0,
            "rel_alt_m": 0.0,
            "battery_pct": 0.0,
            "voltage_v": 0.0,
            "groundspeed_mps": 0.0,
            "gps_sats": 0,
            "armed": False,
            "mode": "UNKNOWN",
            "landed_state": 0,
        }

        self.create_subscription(NavSatFix, "/mavros/global_position/global", self._on_navsat, sensor_qos)
        self.create_subscription(Float64, "/mavros/global_position/rel_alt", self._on_rel_alt, sensor_qos)
        self.create_subscription(UInt32, "/mavros/global_position/raw/satellites", self._on_sats, sensor_qos)
        self.create_subscription(BatteryState, "/mavros/battery", self._on_battery, sensor_qos)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._on_vel, sensor_qos)
        if MavrosState is not None:
            self.create_subscription(MavrosState, "/mavros/state", self._on_state, sensor_qos)
        if ExtendedState is not None:
            self.create_subscription(ExtendedState, "/mavros/extended_state", self._on_ext_state, sensor_qos)

        self._arming_cli = self.create_client(CommandBool, "/mavros/cmd/arming") if CommandBool else None
        self._set_mode_cli = self.create_client(SetMode, "/mavros/set_mode") if SetMode else None

        self.path_pub = self.create_publisher(Path, "/drone_ops/mission_path", 10)
        self.start_srv = self.create_service(Trigger, "/drone_ops/start_mission", self._on_start_mission)
        self.rtl_srv = self.create_service(Trigger, "/drone_ops/rtl", self._on_rtl)
        self.estop_srv = self.create_service(Trigger, "/drone_ops/estop", self._on_estop)
        self.create_timer(1.0, self._publish_status_log)
        self.get_logger().info(f"DroneOps X2 ROS 2 Bridge ready -> {self.droneops_url}")

    def _on_navsat(self, msg: NavSatFix) -> None:
        self._latest["lat"] = float(msg.latitude)
        self._latest["lon"] = float(msg.longitude)
        self._latest["amsl_alt_m"] = float(msg.altitude)

    def _on_rel_alt(self, msg: Float64) -> None:
        self._latest["rel_alt_m"] = float(msg.data)

    def _on_sats(self, msg: UInt32) -> None:
        self._latest["gps_sats"] = int(msg.data)

    def _on_state(self, msg: Any) -> None:
        self._latest["armed"] = bool(msg.armed)
        self._latest["mode"] = str(msg.mode)

    def _on_ext_state(self, msg: Any) -> None:
        self._latest["landed_state"] = int(msg.landed_state)

    def _on_battery(self, msg: BatteryState) -> None:
        self._latest["voltage_v"] = float(msg.voltage)
        pct = float(msg.percentage)
        self._latest["battery_pct"] = round(pct * 100.0 if pct <= 1.0 else pct, 1)

    def _on_vel(self, msg: TwistStamped) -> None:
        vx = float(msg.twist.linear.x)
        vy = float(msg.twist.linear.y)
        self._latest["groundspeed_mps"] = round(math.hypot(vx, vy), 2)

    def _on_start_mission(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self._set_mode_cli is None or self._arming_cli is None:
            response.success = False
            response.message = "mavros_msgs is required to switch to AUTO.MISSION and arm"
            return response
        if not self._set_mode_cli.service_is_ready() or not self._arming_cli.service_is_ready():
            response.success = False
            response.message = "MAVROS2 /mavros/set_mode or /mavros/cmd/arming service unavailable"
            return response
        mode_req = SetMode.Request()
        mode_req.custom_mode = "AUTO.MISSION"
        self._set_mode_cli.call_async(mode_req)
        arm_req = CommandBool.Request()
        arm_req.value = True
        self._arming_cli.call_async(arm_req)
        response.success = True
        response.message = "MAVROS2 AUTO.MISSION + arm requested"
        return response

    def _on_rtl(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self._set_mode_cli is None or not self._set_mode_cli.service_is_ready():
            response.success = False
            response.message = "MAVROS2 /mavros/set_mode service unavailable"
            return response
        mode_req = SetMode.Request()
        mode_req.custom_mode = "AUTO.RTL"
        self._set_mode_cli.call_async(mode_req)
        response.success = True
        response.message = "MAVROS2 AUTO.RTL requested"
        return response

    def _on_estop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
        if self._set_mode_cli is not None and self._set_mode_cli.service_is_ready():
            mode_req = SetMode.Request()
            mode_req.custom_mode = "AUTO.RTL"
            self._set_mode_cli.call_async(mode_req)
        payload = {"reason": "ROS 2 /drone_ops/estop service triggered"}
        raw = json.dumps(payload, sort_keys=True, separators=(",", ":")).encode("utf-8")
        headers = {"Content-Type": "application/json"}
        if self.secret:
            sig = hmac.new(self.secret.encode("utf-8"), raw, hashlib.sha256).hexdigest()
            headers["X-DroneOps-Signature"] = f"sha256={sig}"
        try:
            with httpx.Client(timeout=3.0) as client:
                r = client.post(f"{self.droneops_url}/api/v1/fleet/estop", content=raw, headers=headers)
                r.raise_for_status()
            response.success = True
            response.message = "DroneOps X2 E-STOP latched & AUTO.RTL sent"
        except Exception as exc:
            response.success = False
            response.message = f"Failed to reach DroneOps X2: {exc}"
        return response

    def publish_nav_path(self, poses_enu: list[dict[str, float]]) -> None:
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp = self.get_clock().now().to_msg()
        for item in poses_enu:
            ps = PoseStamped()
            ps.header = msg.header
            ps.pose.position.x = float(item["x"])
            ps.pose.position.y = float(item["y"])
            ps.pose.position.z = float(item["z"])
            ps.pose.orientation.w = 1.0
            msg.poses.append(ps)
        self.path_pub.publish(msg)

    def _publish_status_log(self) -> None:
        self.get_logger().debug(f"MAVROS2 telemetry: {self._latest}")


def main(args: list[str] | None = None) -> None:  # pragma: no cover
    rclpy.init(args=args)
    node = DroneOpsRos2Bridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
