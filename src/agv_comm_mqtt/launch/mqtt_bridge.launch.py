import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("agv_comm_mqtt"), "config", "mqtt_bridge.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        Node(
            package="agv_comm_mqtt",
            executable="mqtt_bridge_node",
            name="agv_comm_mqtt",
            output="screen",
            parameters=[cfg, {"robot_id": LaunchConfiguration("robot")}],
        ),
    ])