#!/usr/bin/env python3

import os

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():

    pkg_description = get_package_share_directory('mec_mobile_description')
    pkg_gazebo      = get_package_share_directory('mec_mobile_gazebo')
    pkg_navigation  = get_package_share_directory('mec_mobile_navigation')

    gazebo_resource_path = os.path.dirname(os.path.dirname(pkg_description))
    os.environ["GZ_SIM_RESOURCE_PATH"] = (
        os.environ.get("GZ_SIM_RESOURCE_PATH", "")
        + os.pathsep + gazebo_resource_path
    )

    rviz_arg  = DeclareLaunchArgument('rviz',  default_value='true')
    world_arg = DeclareLaunchArgument('world', default_value='world.sdf')
    safety_arg = DeclareLaunchArgument(
        'safety', default_value='true',
        description='Chay safety_monitor: /cmd_vel -> /cmd_vel_safe -> Gazebo')
    merger_arg = DeclareLaunchArgument(
        'merger', default_value='false',
        description='Chay laser_merger tai day (de false neu navigation/mapping launch da chay no)')
    require_plc_arg = DeclareLaunchArgument(
        'require_plc_online', default_value='false',
        description='Yeu cau PLC Mega2560 online (false cho mo phong Gazebo)')

    urdf_file = os.path.join(
        pkg_description, 'urdf', 'robots', 'robot_3d_agv.urdf.xacro'
    )

    bridge_config = os.path.join(
        pkg_navigation, 'config', 'gz_bridge.yaml'
    )

    # ==================================================
    # WORLD - khoi dong dau tien
    # ==================================================
    world_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_gazebo, 'launch', 'world.launch.py')
        ),
        launch_arguments={'world': LaunchConfiguration('world')}.items()
    )

    # ==================================================
    # BRIDGE - khoi dong sau world de co /clock
    # ==================================================
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '--ros-args', '-p',
            f'config_file:={bridge_config}'
        ],
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    # ==================================================
    # ROBOT STATE PUBLISHER - doi /clock san sang
    # ==================================================
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(
                Command(['xacro ', urdf_file]),
                value_type=str
            ),
            'use_sim_time': True,
            'publish_frequency': 50.0,
        }]
    )

    # ==================================================
    # SPAWN ROBOT
    # ==================================================
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-name', 'my_robot',
            '-topic', 'robot_description',
            '-x', LaunchConfiguration('x'),          # 4.32: đặt xe theo từng world
            '-y', LaunchConfiguration('y'),
            '-z', '0.05',
            '-Y', LaunchConfiguration('yaw')
        ],
        output='screen'
    )

    # ==================================================
    # SAFETY MONITOR  (/cmd_vel -> /cmd_vel_safe)
    # Gazebo chi nghe /cmd_vel_safe (xem gz_bridge.yaml), nen node nay
    # PHAI chay thi robot moi di chuyen. Mac dinh tat require_plc_online cho mo phong.
    # ==================================================
    pkg_hiep = get_package_share_directory('hiep_robot2')
    safety_monitor = Node(
        package='hiep_robot2',
        executable='safety_monitor_node',
        name='safety_monitor',
        output='screen',
        parameters=[
            os.path.join(pkg_hiep, 'config', 'safety_monitor.yaml'),
            {
                'use_sim_time': True,
                'require_plc_online': ParameterValue(
                    LaunchConfiguration('require_plc_online'), value_type=bool
                ),
            },
        ],
        condition=IfCondition(LaunchConfiguration('safety'))
    )

    laser_merger_opt = Node(
        package='mec_mobile_navigation',
        executable='laser_merger_node.py',
        name='laser_merger',
        output='screen',
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('merger'))
    )

    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='3.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        rviz_arg,
        world_arg,
        safety_arg,
        merger_arg,
        require_plc_arg,

        world_launch,
        bridge,
        robot_state_publisher,
        spawn_robot,
        laser_merger_opt,
        safety_monitor,
    ])
