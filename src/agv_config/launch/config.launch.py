"""Publish /agv/config_info for one robot.   ros2 launch agv_config config.launch.py robot:=BUSAN_AMR_01"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="BUSAN_AMR_01"),
        Node(package="agv_config", executable="config_info_node", name="config_info", output="screen",
             parameters=[{"robot": LaunchConfiguration("robot")}]),
    ])
