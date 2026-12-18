import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("agv_bms_can"), "config", "bms_can.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("sim_mode", default_value="false"),
        Node(
            package="agv_bms_can",
            executable="bms_can_node",
            name="agv_bms_can",
            output="screen",
            parameters=[cfg, {"sim_mode": ParameterValue(LaunchConfiguration("sim_mode"), value_type=bool)}],
        ),
    ])
