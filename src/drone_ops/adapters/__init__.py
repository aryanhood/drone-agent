"""Hardware Abstraction Layer (HAL) for autonomous drones, MAVLink v2, HTTP companions, and cameras."""

from drone_ops.adapters.base import AdapterError, DroneAdapter
from drone_ops.adapters.camera import CameraManager
from drone_ops.adapters.digital_twin import DigitalTwinAdapter
from drone_ops.adapters.http_companion import HttpCompanionAdapter
from drone_ops.adapters.mavlink_adapter import MavlinkAdapter

__all__ = [
    "AdapterError",
    "CameraManager",
    "DigitalTwinAdapter",
    "DroneAdapter",
    "HttpCompanionAdapter",
    "MavlinkAdapter",
]
