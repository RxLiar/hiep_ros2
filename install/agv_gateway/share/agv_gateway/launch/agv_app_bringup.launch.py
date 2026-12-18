"""Khởi chạy toàn bộ stack cho App Android HMI trong 1 lệnh duy nhất."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution


def _include(pkg: str, launch_file: str, args: dict, condition=None):
    path = os.path.join(get_package_share_directory(pkg), "launch", launch_file)
    return GroupAction(
        scoped=True,
        condition=condition,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(path),
                launch_arguments=args.items(),
            )
        ],
    )


def generate_launch_description():
    robot = LaunchConfiguration("robot")
    use_sim_time = LaunchConfiguration("use_sim_time")
    with_hardware = LaunchConfiguration("with_hardware")
    hardware_profile = LaunchConfiguration("hardware_profile")
    with_nav = LaunchConfiguration("with_nav")
    nav_safety = LaunchConfiguration("nav_safety")
    require_plc_online = LaunchConfiguration("require_plc_online")
    rviz = LaunchConfiguration("rviz")

    generated_nav2_params = PathJoinSubstitution([
        EnvironmentVariable("HOME"), ".agv", "generated", robot, "nav2_params.yaml"
    ])

    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="BUSAN_AMR_01_RSA"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("with_hardware", default_value="false"),
        DeclareLaunchArgument("hardware_profile", default_value="real"),
        DeclareLaunchArgument("with_nav", default_value="false"),
        DeclareLaunchArgument("nav_safety", default_value="false"),
        DeclareLaunchArgument("require_plc_online", default_value="false"),
        DeclareLaunchArgument("rviz", default_value="false"),

        # 4 gói lõi bắt buộc cho App Android HMI
        _include("agv_config", "config.launch.py", {"robot": robot}),
        _include("agv_diagnostics", "diagnostics.launch.py", {"robot": robot, "use_sim_time": use_sim_time}),
        _include("agv_control", "control.launch.py", {"robot": robot, "use_sim_time": use_sim_time}),
        _include("agv_gateway", "gateway.launch.py", {"robot": robot, "use_sim_time": use_sim_time}),

        # Tùy chọn: phần cứng xe thật (KEYA/ESP32 + PLC + safety_monitor)
        _include(
            "hiep_robot2",
            "agv_hardware.launch.py",
            {"profile": hardware_profile},
            condition=IfCondition(with_hardware),
        ),

        # Tùy chọn: bản đồ /map + định vị + Nav2 (nạp nav2_params.yaml đã sinh từ agv_config)
        _include(
            "mec_mobile_navigation",
            "navigation.launch.py",
            {
                "use_sim_time": use_sim_time,
                "rviz": rviz,
                "safety": nav_safety,
                "require_plc_online": require_plc_online,
                "nav_params_file": generated_nav2_params,
            },
            condition=IfCondition(with_nav),
        ),
    ])
