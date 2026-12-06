from setuptools import find_packages, setup

package_name = "drone_ops_ros2_bridge"

setup(
    name=package_name,
    version="2.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", "httpx"],
    zip_safe=True,
    maintainer="DroneOps X2 Engineering",
    maintainer_email="engineering@droneops-x2.local",
    description="ROS 2 rclpy bridge between MAVROS2/PX4 and DroneOps X2.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "drone_ops_bridge = drone_ops_ros2_bridge.bridge_node:main",
        ],
    },
)
