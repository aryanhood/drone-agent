"""ROS 2 `rclpy` Companion Node bridging MAVROS2/PX4 topics with DroneOps X2."""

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
    from std_srvs.srv import Trigger
except ImportError as exc:  # pragma: no cover - requires ROS 2 Humble/Jazzy environment
    raise RuntimeError(
        "rclpy and ROS 2 standard messages are required to run drone_ops_ros2_bridge. "
        "Source /opt/ros/<distro>/setup.bash first."
    ) from exc


class DroneOpsRos2Bridge(Node):
    """Bridges live MAVROS2 telemetry & DroneOps X2 A* collision-free paths."""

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
            "alt_m": 0.0,
            "battery_pct": 0.0,
            "voltage_v": 0.0,
            "groundspeed_mps": 0.0,
            "heading_deg": 0.0,
        }

        self.create_subscription(NavSatFix, "/mavros/global_position/global", self._on_navsat, sensor_qos)
        self.create_subscription(BatteryState, "/mavros/battery", self._on_battery, sensor_qos)
        self.create_subscription(TwistStamped, "/mavros/local_position/velocity_local", self._on_vel, sensor_qos)

        self.path_pub = self.create_publisher(Path, "/drone_ops/mission_path", 10)
        self.estop_srv = self.create_service(Trigger, "/drone_ops/estop", self._on_estop)
        self.create_timer(1.0, self._publish_status_log)
        self.get_logger().info(f"DroneOps X2 ROS 2 Bridge ready -> {self.droneops_url}")

    def _on_navsat(self, msg: NavSatFix) -> None:
        self._latest["lat"] = float(msg.latitude)
        self._latest["lon"] = float(msg.longitude)
        self._latest["alt_m"] = float(msg.altitude)

    def _on_battery(self, msg: BatteryState) -> None:
        self._latest["voltage_v"] = float(msg.voltage)
        pct = float(msg.percentage)
        self._latest["battery_pct"] = round(pct * 100.0 if pct <= 1.0 else pct, 1)

    def _on_vel(self, msg: TwistStamped) -> None:
        vx = float(msg.twist.linear.x)
        vy = float(msg.twist.linear.y)
        self._latest["groundspeed_mps"] = round(math.hypot(vx, vy), 2)

    def _on_estop(self, request: Trigger.Request, response: Trigger.Response) -> Trigger.Response:
        del request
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
            response.message = "DroneOps X2 E-STOP latched"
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
