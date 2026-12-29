"""5.5.3 — phần mềm nhận việc cho máy phát triển (Gazebo hoặc xe giả + HMI): mode_manager, agv_executive, chương trình vào giá.

    ros2 launch agv_executive nhan_viec_acs.launch.py robot:=TBD_AMR_01_RSA use_sim_time:=true

Mở TRƯỚC khi HMI mở Nav2, vì HMI chọn đường lệnh tốc độ theo việc có mode_manager hay không.
Chương trình nối ACS do HMI tự mở. Xe thật dùng robot_edge_bringup.launch.py, không dùng tệp này.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

HMI_PARAMS = os.path.expanduser("~/.agv_hmi/node_params.yaml")


def _inc(pkg, name, **args):
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(get_package_share_directory(pkg), "launch", name)), launch_arguments=args.items())


def generate_launch_description():
    robot, sim_time = LaunchConfiguration("robot"), LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        DeclareLaunchArgument("use_sim_time", default_value="true", description="true khi chạy Gazebo"),
        _inc("agv_control", "control.launch.py", robot=robot, use_sim_time=sim_time, gamepad="false"),      # tay cầm: HMI tự mở
        _inc("agv_docking", "conveyor_dock.launch.py", use_sim_time=sim_time),
        Node(package="agv_executive", executable="executive_node", name="agv_executive", output="screen",
             parameters=[{"use_sim_time": ParameterValue(sim_time, value_type=bool)}] + ([HMI_PARAMS] if os.path.isfile(HMI_PARAMS) else [])),
    ])
