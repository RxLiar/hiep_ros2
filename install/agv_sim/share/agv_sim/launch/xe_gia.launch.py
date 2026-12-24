"""Chạy CẢ phần mềm xe (Nav2, safety, mode_manager, docking, executive) với xe giả nhẹ, không cần Gazebo hay phần cứng.

    ros2 run agv_config agv_config generate TBD_AMR_01_RSA        # sau mỗi lần đổi agv_config
    ros2 launch agv_sim xe_gia.launch.py                          # kèm RViz
    ros2 run agv_sim check_drive                                  # chạy bài kiểm tra, in bảng ĐẠT / KHÔNG
    ros2 launch agv_sim xe_gia.launch.py mqtt:=true               # nối ACS (broker lấy trong agv_comm_mqtt/config)

Dùng đúng file cấu hình của xe thật (~/.agv/generated/<robot>), chỉ thay KEYA + lidar bằng fake_robot.
"""
import os

from ament_index_python.packages import get_package_share_directory as share
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node


def _inc(pkg, f, cond=None, **a):
    return GroupAction(scoped=True, condition=cond, actions=[IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share(pkg), "launch", f)), launch_arguments=a.items())])


def _setup(ctx):
    robot = L("robot").perform(ctx)
    nav = os.path.expanduser(f"~/.agv/generated/{robot}/nav2_params.yaml")
    if not os.path.exists(nav) or "/cmd_vel_auto" not in open(nav, encoding="utf-8").read():
        return [LogInfo(msg=f"\n\n  THIẾU hoặc CŨ: {nav}\n  Chạy trước:  ros2 run agv_config agv_config generate {robot}\n\n")]
    keya = L("keya").perform(ctx).lower() in ("1", "true", "yes")
    kd = [Node(package="hiep_robot2", executable="keya_driver_bridge_node", name="keya_driver_bridge", output="screen",
               parameters=[os.path.join(share("hiep_robot2"), "config", "keya_hardware.yaml"),
                           os.path.expanduser(f"~/.agv/generated/{robot}/hardware.yaml"),
                           {"serial_port": "/tmp/keya_gia", "gear_ratio": 10.0, "cmd_vel_topic": "/cmd_vel_safe"}])] if keya else []
    return kd + [
        Node(package="agv_sim", executable="fake_robot", name="fake_robot", output="screen",
             parameters=[{"x": float(L("x").perform(ctx)), "y": float(L("y").perform(ctx)), "yaw": float(L("yaw").perform(ctx)), "keya": keya}]),
        _inc("agv_control", "control.launch.py", robot=robot),
        _inc("hiep_robot2", "safety_monitor.launch.py", robot=robot, require_plc_online="false"),
        _inc("mec_mobile_navigation", "navigation.launch.py", use_sim_time="false", rviz=L("rviz"), safety="false",
             nav_params_file=nav, map=os.path.join(share("agv_sim"), "maps", "tram_bang_tai.yaml")),
        Node(package="hiep_robot2", executable="localization_monitor_node", name="localization_monitor", output="screen"),
        _inc("agv_docking", "conveyor_dock.launch.py"),
        Node(package="agv_executive", executable="executive_node", name="agv_executive", output="screen",
             parameters=[{"robot_id": robot, "state_dir": "~/.agv/executive_sim"}]),
        _inc("agv_comm_mqtt", "mqtt_bridge.launch.py", cond=IfCondition(L("mqtt")), robot=robot),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("mqtt", default_value="false"),
        DeclareLaunchArgument("keya", default_value="false", description="true: chạy node KEYA thật với driver giả (hộp số 1:10)"),
        DeclareLaunchArgument("x", default_value="0.0"), DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        OpaqueFunction(function=_setup),
    ])
