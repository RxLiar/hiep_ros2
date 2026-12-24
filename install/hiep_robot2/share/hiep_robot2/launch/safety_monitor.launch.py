import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    pkg = get_package_share_directory("hiep_robot2")
    robot = LaunchConfiguration("robot").perform(context).strip()
    req_plc = LaunchConfiguration("require_plc_online").perform(context).strip().lower() in ("1", "true", "yes")
    gen_cfg = os.path.expanduser(f"~/.agv/generated/{robot}/safety_monitor.yaml")
    params_file = gen_cfg if os.path.exists(gen_cfg) else os.path.join(pkg, "config", "safety_monitor.yaml")
    return [
        Node(
            package="hiep_robot2",
            executable="safety_monitor_node",
            name="safety_monitor",
            output="screen",
            parameters=[params_file, {"require_plc_online": req_plc}],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        DeclareLaunchArgument("require_plc_online", default_value="true"),
        OpaqueFunction(function=_setup),
    ])