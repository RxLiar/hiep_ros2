"""Khởi chạy phần cứng Thái Bình Dương AMRA: KEYA + Mega2560 PLC (RS232) + Safety Monitor + Forklift."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

_TRUE = ("1", "true", "yes", "on")


def _setup(context, *args, **kwargs):
    share = get_package_share_directory("hiep_robot2")
    robot = LaunchConfiguration("robot").perform(context).strip()
    use_plc = LaunchConfiguration("plc").perform(context).strip().lower() in _TRUE
    use_safety = LaunchConfiguration("safety").perform(context).strip().lower() in _TRUE
    use_keya = LaunchConfiguration("keya").perform(context).strip().lower() in _TRUE
    sim_mode = LaunchConfiguration("sim_mode").perform(context).strip().lower() in _TRUE
    forklift = LaunchConfiguration("forklift").perform(context).strip().lower()

    def include(name, **launch_arguments):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, "launch", name)),
            launch_arguments=launch_arguments.items(),
        )

    actions = [
        LogInfo(
            msg=f"[hiep_robot2] robot={robot}: keya={use_keya and not sim_mode}, "
                f"plc_rs232={use_plc} (sim={sim_mode}), safety={use_safety}, forklift={forklift}"
        )
    ]

    if use_keya and not sim_mode:
        actions.append(include("keya_hardware.launch.py", robot=robot, cmd_vel_topic="/cmd_vel_safe" if use_safety else "/cmd_vel"))

    if use_safety:
        actions.append(include("safety_monitor.launch.py", robot=robot, require_plc_online="false" if sim_mode else "true"))

    if use_plc:
        actions.append(Node(
            package="hiep_robot2",
            executable="mega2560_plc_bridge_node",
            name="mega2560_plc_bridge",
            output="screen",
            parameters=[os.path.join(share, "config", "mega2560_plc.yaml"), {"sim_mode": sim_mode}],
        ))

    if forklift in _TRUE or forklift == "plc":
        actions.append(include("forklift.launch.py", backend="plc" if (forklift == "plc" and not sim_mode) else "sim"))

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        DeclareLaunchArgument("keya", default_value="true"),
        DeclareLaunchArgument("plc", default_value="true"),
        DeclareLaunchArgument("safety", default_value="true"),
        DeclareLaunchArgument("forklift", default_value="false"),
        DeclareLaunchArgument("sim_mode", default_value="false"),
        OpaqueFunction(function=_setup),
    ])