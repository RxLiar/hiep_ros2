import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("agv_bms_can"), "config", "bms_can.yaml")
    with open(cfg, encoding="utf-8") as f:
        profile = str(yaml.safe_load(f)["agv_bms_can"]["ros__parameters"].get("protocol_profile", "tabos"))
    return LaunchDescription([
        DeclareLaunchArgument("sim_mode", default_value="false"),
        Node(
            package="agv_bms_can",
            executable="tabos_bms_node" if profile == "tabos" else "bms_can_node",
            name="agv_bms_can",
            output="screen",
            respawn=True,
            respawn_delay=3.0,
            parameters=[cfg, {"sim_mode": ParameterValue(LaunchConfiguration("sim_mode"), value_type=bool)}],
        ),
    ])
