"""5.2.0: chỉ mở phần lái bằng tay cầm.   ros2 launch agv_control gamepad.launch.py"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([Node(package="agv_control", executable="gamepad_teleop_node", name="gamepad_teleop", output="screen")])
