"""Launch khởi chạy duy nhất toàn bộ Tầng 2 (Robot Edge — ROS 2 Jazzy) cho Thái Bình Dương AMRA.

Ví dụ chạy bench kiểm thử (không cần cắm phần cứng thật):
  ros2 launch agv_executive robot_edge_bringup.launch.py robot:=TBD_AMR_01_RSA sim_mode:=true

Ví dụ chạy xe thật đầy đủ (KEYA + Mega2560 PLC RS232 + BMS CAN + Safety + MQTT TLS + Nav2):
  ros2 launch agv_executive robot_edge_bringup.launch.py robot:=TBD_AMR_01_RSA sim_mode:=false with_hardware:=true with_nav:=true
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import EnvironmentVariable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


HMI_PARAMS = os.path.expanduser("~/.agv_hmi/node_params.yaml")      # 5.0: tham số kỹ sư đổi trong HMI -> Cài đặt, nạp sau cùng


def _inc(pkg: str, lf: str, args: dict, condition=None):
    return GroupAction(
        scoped=True,
        condition=condition,
        actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(get_package_share_directory(pkg), "launch", lf)
                ),
                launch_arguments=args.items(),
            )
        ],
    )


def generate_launch_description():
    robot = LaunchConfiguration("robot")
    sim_mode = LaunchConfiguration("sim_mode")
    use_sim_time = LaunchConfiguration("use_sim_time")
    with_hardware = LaunchConfiguration("with_hardware")
    with_nav = LaunchConfiguration("with_nav")
    with_opcua = LaunchConfiguration("with_opcua")
    with_mqtt = LaunchConfiguration("with_mqtt")
    with_gateway = LaunchConfiguration("with_gateway")
    forklift = LaunchConfiguration("forklift")
    rviz = LaunchConfiguration("rviz")

    generated_nav2_params = PathJoinSubstitution([
        EnvironmentVariable("HOME"), ".agv", "generated", robot, "nav2_params.yaml"
    ])

    return LaunchDescription([
        DeclareLaunchArgument("robot", default_value="TBD_AMR_01_RSA"),
        DeclareLaunchArgument("sim_mode", default_value="false"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("with_hardware", default_value="true", description="KEYA + Mega2560 PLC RS232 + Safety Monitor"),
        DeclareLaunchArgument("with_nav", default_value="false", description="Khởi chạy EKF + AMCL + laser_merger + Nav2"),
        DeclareLaunchArgument("with_opcua", default_value="true", description="Khởi chạy adapter băng tải Mitsubishi OPC UA + PIO"),
        DeclareLaunchArgument("with_mqtt", default_value="true", description="Khởi chạy cầu nối MQTT 5.0 TLS tới ACS"),
        DeclareLaunchArgument("with_gateway", default_value="true", description="Cổng bảo trì cục bộ HTTPS :8080"),
        DeclareLaunchArgument("forklift", default_value="false", description="false | true (sim) | plc"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("with_docking", default_value="true",
                              description="4.23: node docking băng tải (agv_docking) — chỉ chạy khi có lệnh DOCK"),

        # 1. Cụm lõi cấu hình, chẩn đoán & phân xử chế độ / quyền ACS_AUTO vs LOCAL_HMI
        _inc("agv_config", "config.launch.py", {"robot": robot}),
        _inc("agv_diagnostics", "diagnostics.launch.py", {"robot": robot, "use_sim_time": use_sim_time}),
        _inc("agv_control", "control.launch.py", {"robot": robot, "use_sim_time": use_sim_time}),

        # 2. Phần cứng xe: BMS CAN (SocketCAN can0) + KEYA + Mega2560 PLC RS232 + Safety Monitor (đã bỏ ESP32 & agv_plc_rs232)
        _inc("agv_bms_can", "bms_can.launch.py", {"sim_mode": sim_mode}),
        _inc(
            "hiep_robot2",
            "agv_hardware.launch.py",
            {
                "robot": robot,
                "plc": "true",
                "safety": "true",
                "forklift": forklift,
                "sim_mode": sim_mode,
            },
            condition=IfCondition(with_hardware),
        ),

        # 3. Băng tải công nghiệp (Mitsubishi OPC UA + PIO)
        _inc(
            "agv_conveyor_opcua",
            "conveyor_opcua.launch.py",
            {"sim_mode": sim_mode},
            condition=IfCondition(with_opcua),
        ),

        # 4. Giao tiếp Tầng 1 (MQTT TLS 8883) + Cổng bảo trì cục bộ (agv_gateway)
        _inc(
            "agv_comm_mqtt",
            "mqtt_bridge.launch.py",
            {"robot": robot},
            condition=IfCondition(with_mqtt),
        ),
        _inc(
            "agv_gateway",
            "gateway.launch.py",
            {"robot": robot, "use_sim_time": use_sim_time},
            condition=IfCondition(with_gateway),
        ),

        # 5. Điều hướng Nav2 (tắt safety tại đây vì agv_hardware.launch.py đã chạy safety_monitor, tránh trùng node)
        _inc(
            "mec_mobile_navigation",
            "navigation.launch.py",
            {
                "use_sim_time": use_sim_time,
                "rviz": rviz,
                "safety": "false",
                "nav_params_file": generated_nav2_params,
            },
            condition=IfCondition(with_nav),
        ),

        # 5a. 4.25: giám sát chất lượng định vị (scan khớp map + hiệp phương sai AMCL) -> /localization/quality
        Node(
            package="hiep_robot2",
            executable="localization_monitor_node",
            name="localization_monitor",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
            condition=IfCondition(with_nav),
        ),

        # 5b. 4.23: docking chính xác vào băng tải (thụ động tới khi executive gửi DOCK_CONVEYOR)
        _inc(
            "agv_docking",
            "conveyor_dock.launch.py",
            {"sim": LaunchConfiguration("sim_mode"), "use_sim_time": use_sim_time},
            condition=IfCondition(LaunchConfiguration("with_docking")),
        ),

        # 6. Bộ thực thi nhiệm vụ agv_executive
        Node(
            package="agv_executive",
            executable="executive_node",
            name="agv_executive",
            output="screen",
            parameters=[
                {"sim_mode": ParameterValue(sim_mode, value_type=bool)},
            ] + ([HMI_PARAMS] if os.path.isfile(HMI_PARAMS) else []),
        ),
    ])