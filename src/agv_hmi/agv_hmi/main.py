"""
main.py — AMR Pacific Autonomous Robot HMI

Adds Fleet Monitor wiring while keeping ROS alive across user switching.
"""
import os
import signal
import sys

from PyQt6.QtCore import QTimer
from PyQt6.QtGui import QIcon
from PyQt6.QtWidgets import QApplication

from agv_hmi.core import prefs
from agv_hmi.ros.map_saver import MapSaver
from agv_hmi.ros.nav_client import NavClient
from agv_hmi.ros.ros_node import RosInterface
from agv_hmi.ui.login_dialog import LoginDialog
from agv_hmi.ui.main_window import MainWindow
from agv_hmi.ui.theme_manager import ThemeManager
from agv_hmi.ui.i18n import T  # 4.26: chuỗi tiếng Việt -> bản dịch theo câu gốc


def _safe_connect(signal_owner, signal_name: str, slot):
    sig = getattr(signal_owner, signal_name, None)
    if sig is None:
        print(f"[HMI] Warning: RosInterface thiếu signal '{signal_name}'")
        return False
    try:
        sig.connect(slot)
        return True
    except Exception as exc:
        print(f"[HMI] Không connect được signal '{signal_name}': {exc}")
        return False


class Session:
    """Giữ ROS sống xuyên suốt các lần đổi operator/engineer."""

    def __init__(self, app: QApplication, theme_mgr: ThemeManager):
        self.app = app
        self.theme_mgr = theme_mgr
        self.ros: RosInterface | None = None
        self.nav_client: NavClient | None = None
        self.map_saver: MapSaver | None = None
        self.window: MainWindow | None = None
        self._shutdown_done = False

    def _ensure_ros(self):
        if self._shutdown_done or self.ros is not None:
            return
        self.ros = RosInterface(args=sys.argv)
        self.nav_client = NavClient(self.ros.node)
        self.map_saver = MapSaver(self.ros.node)

    def _build_window(self, role: str, level: str | None = None, user: str = "") -> MainWindow:
        if self.ros is None or self.nav_client is None or self.map_saver is None:
            raise RuntimeError(T("ROS interface chưa được khởi tạo"))

        window = MainWindow(role=role, theme_mgr=self.theme_mgr, level=level, user=user)
        window.nav_client = self.nav_client
        window.nav_runtime_fn = self.ros.nav_runtime_args            # 4.32
        window.safety_count_fn = self.ros.safety_monitors            # 5.1
        window._mapping.time_args_fn = self.ros.time_args
        window.map_saver = self.map_saver
        window.set_conveyor_cmd_callback(self.ros.publish_conveyor_cmd)
        window.set_fleet_map_context_callback(self.ros.publish_fleet_map_context)

        ros = self.ros
        window._settings.node.attach(ros)                                        # 5.0: tham số node đặt trong Cài đặt
        try:                                             # 4.24.2: tốc độ lưu trên HMI -> Nav2 (tự áp lại khi Nav2 lên)
            from agv_hmi.ui.speed_control import SpeedController
            from agv_hmi.core.speed_config import config_robot_id
            SpeedController.instance().attach_ros(ros, config_robot_id())
        except Exception as exc:
            print(f"[HMI] Warning: không bật được điều khiển tốc độ: {exc}")
        _safe_connect(ros, "pose_signal", window.on_pose_update)
        _safe_connect(ros, "mapping_pose_signal", window.on_mapping_pose_update)
        _safe_connect(ros, "odom_signal", window.on_odom_update)
        _safe_connect(ros, "odom_twist_signal", window.on_odom_twist_update)
        _safe_connect(ros, "map_signal", window.on_map_update)
        _safe_connect(ros, "scan_signal", window.on_scan_update)
        _safe_connect(ros, "robot_status_signal", window.on_robot_status_update)
        _safe_connect(ros, "battery_state_signal", window.on_battery_state)      # 4.30
        _safe_connect(ros, "bms_state_signal", window.on_bms_state)              # 4.30
        _safe_connect(ros, "connection_signal", window.on_connection_update)
        _safe_connect(ros, "agv_moving_signal", window.on_agv_status_update)
        _safe_connect(ros, "conveyor_cargo_signal", window.on_conveyor_cargo_update)
        _safe_connect(ros, "sensor_signal", window.on_sensor_update)
        _safe_connect(ros, "bumper_signal", window.on_bumper_update)
        _safe_connect(ros, "topic_stats_signal", window.on_topic_stats)
        _safe_connect(ros, "amcl_cov_signal", window.on_amcl_cov)
        _safe_connect(ros, "rosout_signal", window.on_rosout)
        _safe_connect(ros, "cmd_vel_signal", window.on_cmd_vel)
        _safe_connect(ros, "joy_signal", window.on_joy)
        _safe_connect(ros, "safety_state_signal", window.on_safety_state)
        _safe_connect(ros, "gamepad_signal", window.on_gamepad)                  # 5.2
        _safe_connect(ros, "safety_points_signal", window.on_safety_points)
        _safe_connect(ros, "scan_raw_signal", window.on_scan_raw)
        _safe_connect(ros, "forklift_status_signal", window.on_forklift_status)
        _safe_connect(ros, "plc_connection_signal", window.on_plc_connection_update)
        _safe_connect(ros, "emergency_stop_signal", window.on_estop_update)
        _safe_connect(ros, "driver_status_signal", window.on_driver_status_update)
        _safe_connect(ros, "motor_enable_result_signal", window.on_motor_enable_result)
        _safe_connect(ros, "path_signal", window.on_nav_path_update)
        _safe_connect(ros, "nav2_status_signal", window.on_nav2_status_update)
        _safe_connect(ros, "fleet_snapshot_signal", window.on_fleet_snapshot_update)
        # 4.13: agv_executive (bộ điều phối mission trên robot)
        _safe_connect(ros, "exec_mode_signal", window.on_exec_mode)
        _safe_connect(ros, "mode_result_signal", window.on_mode_result)          # 5.1.2
        _safe_connect(ros, "exec_mission_signal", window.on_exec_mission)
        _safe_connect(ros, "exec_ack_signal", window.on_exec_ack)
        _safe_connect(ros, "acs_link_signal", window.on_acs_link)
        _safe_connect(ros, "standalone_status_signal", window.on_standalone_status)
        _safe_connect(ros, "charge_status_signal", window.on_charge_status)
        _safe_connect(ros, "plc_io_signal", window.on_plc_io)
        _safe_connect(ros, "acs_route_ack_signal", window.on_acs_route_ack)     # 4.19
        _safe_connect(ros, "dock_status_signal", window.on_dock_status)         # 4.23
        _safe_connect(ros, "loc_quality_signal", window.on_loc_quality)         # 4.25
        _safe_connect(ros, "acs_graph_signal", window.on_acs_graph)             # 4.19
        _safe_connect(ros, "acs_share_signal", window.acs_share.on_status)      # 5.5.4
        _safe_connect(ros, "nav_map_signal", window.live_map.on_probe)           # 5.5.4, 5.5.5
        _safe_connect(ros, "map_context_signal", window.live_map.on_context)     # 5.5.5
        if hasattr(ros, "publish_command_reply"):                                # 5.5.4: nối chiều trả lời trước, bản tin latched tới là trả lời được ngay
            window.acs_commands.reply_out.connect(ros.publish_command_reply)
        _safe_connect(ros, "acs_commands_signal", window.acs_commands.on_view)

        _safe_connect(ros, "plc_state_signal", window.on_plc_state)              # 4.29
        _safe_connect(ros, "plc_cmd_result_signal", window.on_plc_cmd_result)    # 4.29
        if hasattr(ros, "publish_plc_stop_all"):
            window.plc_stop_all_signal.connect(ros.publish_plc_stop_all)
            window.plc_test_signal.connect(ros.publish_conveyor_cmd)

        window.velocity_signal.connect(ros.publish_velocity)
        if hasattr(ros, "request_mode"):
            window.mode_request_signal.connect(ros.request_mode)
        if hasattr(ros, "publish_gamepad_config"):                                # 5.2
            window.gamepad_config_signal.connect(ros.publish_gamepad_config)
            window.gamepad_hold_signal.connect(ros.publish_gamepad_hold)
        window.motor_enable_signal.connect(ros.set_motor_enable)
        window.soft_estop_signal.connect(ros.soft_estop)
        window.safety_config_signal.connect(ros.publish_safety_config)
        if hasattr(ros, "publish_robot_model"):                                  # 4.26
            window.robot_model_signal.connect(ros.publish_robot_model)
            window.incident_signal.connect(ros.publish_incident)
        if hasattr(ros, "publish_motion_profile"):                               # 4.27
            window.motion_profile_signal.connect(ros.publish_motion_profile)
            QTimer.singleShot(1500, window.publish_motion_profile)
        window.safety_override_signal.connect(ros.publish_safety_override)
        window.fleet_robot_id_signal.connect(ros.set_fleet_robot_id)
        window.forklift_cmd_signal.connect(ros.publish_forklift_command)
        window.exec_order_signal.connect(ros.publish_hmi_order)
        window.exec_action_signal.connect(ros.publish_hmi_action_json)
        window.standalone_program_signal.connect(ros.publish_standalone_program)
        window.standalone_ctl_signal.connect(ros.publish_standalone_ctl_json)
        window.charge_config_signal.connect(ros.publish_charge_config)
        window.charge_stations_signal.connect(ros.publish_charge_stations)
        window.charge_ctl_signal.connect(ros.publish_charge_ctl)
        if hasattr(ros, "publish_acs_route_proposal"):
            window.acs_proposal_signal.connect(ros.publish_acs_route_proposal)   # 4.19
        if hasattr(ros, "publish_acs_map_share"):
            window.acs_share.map_out.connect(ros.publish_acs_map_share)         # 5.5.4
        if hasattr(ros, "publish_dock_command"):
            window.dock_cmd_signal.connect(ros.publish_dock_command)            # 4.23
        window.light_mask_signal.connect(ros.publish_light_mask)
        window.pose_estimate_signal.connect(ros.publish_initial_pose)
        window.switch_user_signal.connect(self._on_switch_user)
        window.battery_prog.enable(ros.battery_readers)                           # 5.4.1: chưa ai mở node đọc pin thì HMI mở
        if hasattr(ros, "dock_readers"):
            window.dock_prog.enable(ros.dock_readers)                             # 5.5: chỉ mở khi có việc cần
        if hasattr(ros, "acs_readers"):
            window.control.jobs.enable(ros.modes_readers, ros.exec_readers)       # 5.5.6: chưa ai mở phần nhận việc thì HMI mở
            window.control.nav_kind = ros.nav_kind; window.control.sim = lambda: ros._clock_publishers() > 0
            ros.jobs_coming = window.control.jobs.coming
            window.acs_prog.enable(ros.acs_readers); window.modes_alive_fn = ros._has_mux      # 5.5.3: chưa ai mở chương trình nối ACS thì HMI mở
        window.gamepad_prog.enable()                                              # 5.2.1: chưa ai mở chương trình tay cầm thì HMI mở
        return window

    def _on_switch_user(self):
        if self._shutdown_done:
            return
        old_window, self.window = self.window, None
        if old_window is not None:
            old_window.close()
            old_window.deleteLater()
        QTimer.singleShot(0, self.start_login)

    def start_login(self):
        if self._shutdown_done:
            return
        self._ensure_ros()
        if self.ros is None:
            self.app.quit()
            return
        login = LoginDialog()
        result = login.exec()
        if result != LoginDialog.DialogCode.Accepted:
            self.app.quit()
            return
        self.window = self._build_window(login.result_role(), login.result_level(), login.result_user())
        self.window.showFullScreen() if prefs.get("ui_fullscreen") else self.window.show()

    def shutdown(self):
        if self._shutdown_done:
            return
        self._shutdown_done = True
        window, self.window = self.window, None
        ros, self.ros = self.ros, None
        self.nav_client = None
        self.map_saver = None
        if window is not None:
            try:
                window.shutdown_processes()
            except Exception as exc:
                print(f"[HMI] Window shutdown failed: {exc}")
        if ros is not None:
            try:
                ros.shutdown()
            except Exception as exc:
                print(f"[HMI] ROS shutdown failed: {exc}")


def main():
    app = QApplication(sys.argv)
    app.setApplicationName("agv-hmi")                    # 5.1.2: thành WM_CLASS trên X11, phải trùng StartupWMClass trong agv-hmi.desktop
    app.setApplicationDisplayName("AGV HMI")
    app.setDesktopFileName("agv-hmi")                    # 4.34: khớp agv-hmi.desktop để thanh tác vụ hiện đúng icon
    app.setWindowIcon(QIcon(os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "agv-hmi-256.png")))
    app.setQuitOnLastWindowClosed(False)

    signal.signal(signal.SIGINT, lambda *_: app.quit())
    signal.signal(signal.SIGTERM, lambda *_: app.quit())
    signal_tick = QTimer(app)
    signal_tick.setInterval(200)
    signal_tick.timeout.connect(lambda: None)
    signal_tick.start()

    theme_mgr = ThemeManager(app)
    theme_mgr.apply_initial()
    session = Session(app, theme_mgr)
    app.aboutToQuit.connect(session.shutdown)
    QTimer.singleShot(0, session.start_login)

    exit_code = app.exec()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
