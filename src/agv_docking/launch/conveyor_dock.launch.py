"""ros2 launch agv_docking conveyor_dock.launch.py [sim:=true] [params:=...]"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    default = os.path.join(get_package_share_directory("agv_docking"), "config", "conveyor_dock.yaml")
    return LaunchDescription([
        DeclareLaunchArgument("params", default_value=default),
        DeclareLaunchArgument("sim", default_value="false", description="true: không cần mặt băng tải/PIO (đi theo odom)"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(package="agv_docking", executable="conveyor_dock_node", name="conveyor_dock", output="screen",
             parameters=[LaunchConfiguration("params"),
                         {"sim_mode": ParameterValue(LaunchConfiguration("sim"), value_type=bool),
                          "use_sim_time": ParameterValue(LaunchConfiguration("use_sim_time"), value_type=bool)}]),
    ])
