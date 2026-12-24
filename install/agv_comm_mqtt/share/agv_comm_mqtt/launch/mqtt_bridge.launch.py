import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("agv_comm_mqtt"), "config", "mqtt_bridge.yaml")
    hmi = os.path.expanduser("~/.agv_hmi/node_params.yaml")         # 5.0: địa chỉ ACS đặt trong HMI -> Cài đặt
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        Node(
            package="agv_comm_mqtt",
            executable="mqtt_bridge_node",
            name="agv_comm_mqtt",
            output="screen",
            parameters=[cfg] + ([hmi] if os.path.isfile(hmi) else []) + [{"robot_id": LaunchConfiguration("robot")}],
        ),
    ])