"""Cầu nối driver KEYA. 4.33: nạp thêm ~/.agv/generated/<robot>/hardware.yaml (trước đây sinh ra nhưng không ai đọc)."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(ctx):
    arg = lambda n: LaunchConfiguration(n).perform(ctx).strip()  # noqa: E731
    params = [os.path.join(get_package_share_directory("hiep_robot2"), "config", "keya_hardware.yaml")]
    gen = os.path.expanduser(f"~/.agv/generated/{arg('robot')}/hardware.yaml")
    if os.path.exists(gen):
        params.append(gen)
    over = {"cmd_vel_topic": arg("cmd_vel_topic")}
    if arg("serial_port"):
        over["serial_port"] = arg("serial_port")
    if arg("transport"):
        over["transport"] = arg("transport")
    return [
        LogInfo(msg=f"[keya] tham số robot: {gen if len(params) > 1 else 'CHƯA CÓ, hãy chạy agv_config generate ' + arg('robot')}"),
        Node(package="hiep_robot2", executable="keya_driver_bridge_node", name="keya_driver_bridge", output="screen",
             parameters=params + [over]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("cmd_vel_topic", default_value="/cmd_vel", description="Velocity command topic the bridge listens to"),
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        DeclareLaunchArgument("serial_port", default_value="", description="trống = theo file cấu hình"),
        DeclareLaunchArgument("transport", default_value="", description="rs485 | rs232, trống = theo file cấu hình"),
        OpaqueFunction(function=_setup),
    ])
