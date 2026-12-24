"""
navigation.launch.py — mec_mobile_navigation v4.2.8

Fix:
  - Them launch argument 'map'.
  - Them launch argument 'require_plc_online' (mac dinh false cho mo phong, truyen true tren xe that).
  - Doi ten tham so thanh 'nav_params_file' va boc localization_launch / navigation_launch trong
    GroupAction(scoped=True) de tranh localization_launch ghi de LaunchConfiguration('params_file')
    cua navigation_launch thanh amcl_localization_ekf.yaml.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    pkg_mec_mobile_navigation = get_package_share_directory(
        'mec_mobile_navigation'
    )

    default_map_path = os.path.join(
        pkg_mec_mobile_navigation,
        'maps',
        'my_map.yaml'
    )

    default_nav_params_path = os.path.join(
        pkg_mec_mobile_navigation,
        'config',
        'navigation_diff.yaml'      # 4.23: Nav2 cho xe vi sai (bản cũ: navigation_ekf.yaml)
    )

    rviz_launch_arg = DeclareLaunchArgument(
        'rviz',
        default_value='true',
        description='Open RViz'
    )

    rviz_config_arg = DeclareLaunchArgument(
        'rviz_config',
        default_value='navigation_amcl.rviz',
        description='RViz config file'
    )

    sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Flag to enable use_sim_time'
    )

    safety_arg = DeclareLaunchArgument(
        'safety',
        default_value='true',
        description='Run hiep_robot2 safety_monitor (/cmd_vel -> /cmd_vel_safe)'
    )

    require_plc_arg = DeclareLaunchArgument(
        'require_plc_online',
        default_value='false',
        description='Require Mega2560 PLC online (false for Gazebo sim, true on real AGV)'
    )

    nav_params_file_arg = DeclareLaunchArgument(
        'nav_params_file',
        default_value=default_nav_params_path,
        description='Full path to Nav2 parameters YAML (default: navigation_diff.yaml; cũ: navigation_ekf.yaml)'
    )

    map_arg = DeclareLaunchArgument(
        'map',
        default_value=default_map_path,
        description='Full path to map yaml file for Nav2 map_server/AMCL'
    )

    safety_monitor = Node(
        package='hiep_robot2',
        executable='safety_monitor_node',
        name='safety_monitor',
        output='screen',
        parameters=[
            os.path.join(
                get_package_share_directory('hiep_robot2'),
                'config', 'safety_monitor.yaml'
            ),
            {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool
                ),
                'require_plc_online': ParameterValue(
                    LaunchConfiguration('require_plc_online'), value_type=bool
                ),
            },
        ],
        condition=IfCondition(LaunchConfiguration('safety')),
    )

    nav2_localization_launch_path = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'localization_launch.py'
    )

    nav2_navigation_launch_path = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'launch',
        'navigation_launch.py'
    )

    ekf_config_path = os.path.join(
        pkg_mec_mobile_navigation,
        'config',
        'ekf.yaml'
    )

    localization_params_path = os.path.join(
        pkg_mec_mobile_navigation,
        'config',
        'amcl_localization_ekf.yaml'
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[
            ekf_config_path,
            {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)},
        ]
    )

    # 4.32: xe thật không có Gazebo nên trước đây không ai phát TF base_footprint -> lidar: laser_merger không ra /scan.
    robot_tf_arg = DeclareLaunchArgument(
        'robot_tf', default_value='auto',
        description='robot_state_publisher: auto = chạy khi use_sim_time:=false (mô phỏng đã có sẵn) | true | false'
    )
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': ParameterValue(Command(['xacro ', os.path.join(
                get_package_share_directory('mec_mobile_description'), 'urdf', 'robots', 'robot_3d_agv.urdf.xacro')]),
                value_type=str),
            'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        }],
        condition=IfCondition(PythonExpression([
            "'", LaunchConfiguration('robot_tf'), "'.lower() == 'true' or ('", LaunchConfiguration('robot_tf'),
            "'.lower() == 'auto' and '", LaunchConfiguration('use_sim_time'), "'.lower() == 'false')"]))
    )

    laser_merger = Node(
        package='mec_mobile_navigation',
        executable='laser_merger_node.py',
        name='laser_merger',
        output='screen',
        parameters=[
            {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)},
        ]
    )

    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d',
            PathJoinSubstitution([
                pkg_mec_mobile_navigation,
                'rviz',
                LaunchConfiguration('rviz_config'),
            ]),
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
        parameters=[
            {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)},
        ]
    )

    # Boc trong GroupAction(scoped=True) de launch_arguments ('params_file') khong bi ro ri
    # tu localization_launch sang navigation_launch.
    localization_launch = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_localization_launch_path),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'params_file': localization_params_path,
                    'map': LaunchConfiguration('map'),
                }.items()
            )
        ]
    )

    navigation_launch = GroupAction(
        scoped=True,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(nav2_navigation_launch_path),
                launch_arguments={
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'params_file': LaunchConfiguration('nav_params_file'),
                }.items()
            )
        ]
    )

    ld = LaunchDescription()
    ld.add_action(rviz_launch_arg)
    ld.add_action(rviz_config_arg)
    ld.add_action(sim_time_arg)
    ld.add_action(map_arg)
    ld.add_action(safety_arg)
    ld.add_action(require_plc_arg)
    ld.add_action(nav_params_file_arg)
    ld.add_action(robot_tf_arg)
    ld.add_action(robot_state_publisher)
    ld.add_action(laser_merger)
    ld.add_action(ekf_node)
    ld.add_action(rviz_node)
    ld.add_action(localization_launch)
    ld.add_action(navigation_launch)
    ld.add_action(safety_monitor)
    return ld
