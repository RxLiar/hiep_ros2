"""Fleet Server in the Fleet domain (default 20).

    ros2 launch agv_fleet_domains fleet_server_domain20.launch.py fleet_domain:=20 static_peers:=192.168.1.21,192.168.1.22

``static_peers`` (optional) lists the robot computers; it is only needed when multicast discovery is blocked
(the robots normally list the SERVER's address instead, which is enough on its own).
"""
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    SetEnvironmentVariable,
    UnsetEnvironmentVariable,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from agv_fleet_domains.bridge_config import normalize_peers


def _setup(context, *args, **kwargs):
    value = lambda name: LaunchConfiguration(name).perform(context)  # noqa: E731
    peers = normalize_peers(value("static_peers"))
    actions = [
        SetEnvironmentVariable("ROS_DOMAIN_ID", value("fleet_domain")),
        SetEnvironmentVariable("ROS_AUTOMATIC_DISCOVERY_RANGE", "SUBNET"),
        SetEnvironmentVariable("RMW_IMPLEMENTATION", "rmw_fastrtps_cpp"),
        UnsetEnvironmentVariable("ROS_LOCALHOST_ONLY"),
    ]
    if peers:
        actions.append(SetEnvironmentVariable("ROS_STATIC_PEERS", peers))
    actions.append(
        Node(
            package="agv_fleet",
            executable="fleet_server",
            name="fleet_server",
            output="screen",
            parameters=[{
                "snapshot_hz": float(value("snapshot_hz")),
                "warning_timeout_sec": float(value("warning_timeout_sec")),
                "offline_timeout_sec": float(value("offline_timeout_sec")),
            }],
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("fleet_domain", default_value="20", description="ROS_DOMAIN_ID of the Fleet network."),
        DeclareLaunchArgument("snapshot_hz", default_value="5.0"),
        DeclareLaunchArgument("warning_timeout_sec", default_value="1.5"),
        DeclareLaunchArgument("offline_timeout_sec", default_value="3.0"),
        DeclareLaunchArgument("static_peers", default_value="",
                              description="Optional robot computers (comma separated) for unicast discovery."),
        OpaqueFunction(function=_setup),
    ])
