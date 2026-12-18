#!/usr/bin/env python3
"""safety_monitor_node - lidar + PLC hardware interlock gate between /cmd_vel and motor bridge.

    /cmd_vel (Nav2, HMI joystick, ...)  ->  [ safety_monitor ]  ->  /cmd_vel_safe  ->  KEYA / ESP32 bridge

* Reads the robot profile (size, lidar pose, stop / slow zones) from the HMI's
  robot_profile.json at start-up and live from /safety_config (JSON, latched).
* Points of /scan inside the SLOW rectangle limit the speed, points inside the
  STOP rectangle block motion towards them. Returns from the robot's own body
  are ignored.
* One merged scan (mode "merged") or TWO lidars (mode "dual").
* PLC hardware interlocks (higher priority than LiDAR override):
    - /emergency_stop (Bool): hard stop on True.
    - /stop_button (Bool): hard stop on True.
    - /bumper_states (String JSON {"side":"left"|"right","triggered":bool}): hard stop while
      triggered plus ``bumper_hold_s`` release hold.
    - /plc_connection_status (String "online"|"offline"): hard stop when offline or stale
      (> ``plc_timeout_s``) if ``require_plc_online`` is True OR once PLC has been seen online
      (when ``stop_if_plc_lost_after_seen`` is True).
* Engineer override (/safety_override) only bypasses LiDAR zones — it NEVER bypasses
  physical E-stop, stop button, bumper, or PLC-offline interlocks.

This is a SOFTWARE layer. It does not replace a safety-rated lidar / PLC e-stop.
"""
import json
import math
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String

from hiep_robot2.safety_logic import (
    BypassManager, Debouncer, OverrideManager, Profile, cap_speed, classify, gate, load_active_profile,
    scan_to_base_points, state_name)

COSTMAP_NODES = ("/local_costmap/local_costmap", "/global_costmap/global_costmap")


class SafetyMonitorNode(Node):
    def __init__(self) -> None:
        super().__init__("safety_monitor")
        self.declare_parameter("profile_file", "~/.agv_hmi/robot_profile.json")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("input_topic", "/cmd_vel")
        self.declare_parameter("output_topic", "/cmd_vel_safe")
        self.declare_parameter("config_topic", "/safety_config")
        self.declare_parameter("bypass_topic", "/safety_bypass")
        self.declare_parameter("override_topic", "/safety_override")
        self.declare_parameter("points_topic", "/safety_points")
        self.declare_parameter("rate_hz", 30.0)
        self.declare_parameter("scan_timeout_s", 0.5)
        self.declare_parameter("cmd_timeout_s", 0.5)
        self.declare_parameter("hold_s", 0.3)
        self.declare_parameter("block_rotation_in_stop", True)
        self.declare_parameter("apply_nav2_footprint", True)
        self.declare_parameter("use_tf", True)
        self.declare_parameter("base_frame", "base_footprint")

        # PLC hardware interlock parameters.
        self.declare_parameter("bumper_topic", "/bumper_states")
        self.declare_parameter("estop_topic", "/emergency_stop")
        self.declare_parameter("stop_button_topic", "/stop_button")
        self.declare_parameter("plc_connection_topic", "/plc_connection_status")
        # Default False in code for test/model compatibility; enable True in safety_monitor.yaml on real AGVs.
        self.declare_parameter("require_plc_online", False)
        self.declare_parameter("stop_if_plc_lost_after_seen", True)
        self.declare_parameter("plc_timeout_s", 2.5)
        self.declare_parameter("bumper_hold_s", 0.5)

        gp = lambda n: self.get_parameter(n).value
        self.profile: Profile = load_active_profile(str(gp("profile_file")))
        self.scan_timeout = float(gp("scan_timeout_s"))
        self.cmd_timeout = float(gp("cmd_timeout_s"))
        self.block_rot = bool(gp("block_rotation_in_stop"))
        self.apply_footprint = bool(gp("apply_nav2_footprint"))
        self.base_frame = str(gp("base_frame"))
        self.input_topic, self.output_topic = str(gp("input_topic")), str(gp("output_topic"))

        self.require_plc_online = bool(gp("require_plc_online"))
        self.stop_if_plc_lost_after_seen = bool(gp("stop_if_plc_lost_after_seen"))
        self.plc_timeout_s = max(0.5, float(gp("plc_timeout_s")))
        self.bumper_hold_s = max(0.0, float(gp("bumper_hold_s")))

        self._tf_buffer = None
        self._tf_error = None
        if bool(gp("use_tf")):
            try:
                from tf2_ros import Buffer, TransformListener
                self._tf_buffer = Buffer()
                self._tf_listener = TransformListener(self._tf_buffer, self)
            except Exception as exc:
                self._tf_error = f"tf2 unavailable: {exc}"
        self._scan_frame = ""
        self._pose_info = (self.profile.lidar_x_m, self.profile.lidar_y_m, self.profile.lidar_yaw_deg, "profile")
        self._cmd_in = (0.0, 0.0)
        self._cmd_out = (0.0, 0.0)
        self._out_subs = 0
        self._direct_consumers = []
        self.debounce = Debouncer(float(gp("hold_s")))
        self.bypass = BypassManager()
        self._last_scan = None
        self._bypass_seen = False
        self.override = OverrideManager()
        self._scans = {}
        self._lidar_meta = {}
        self._scan_subs = {}
        self._tf_err_by = {}
        self._merged_topic = str(gp("scan_topic"))

        # PLC interlock runtime state.
        self._estop_active = False
        self._stop_button_active = False
        self._bumper = {"left": False, "right": False}
        self._bumper_hold_until = 0.0
        self._plc_seen = False
        self._plc_online = False
        self._plc_last_t = None
        self._last_interlock = None

        self._cmd = (0.0, 0.0)
        self._cmd_t = 0.0
        self._flags = {"stop_front": False, "stop_rear": False, "stop_side": False,
                       "slow_front": False, "slow_rear": False, "slow_side": False}
        self._nearest = None
        self._counts = {}
        self._applied_fp = {}

        latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST, depth=5)
        self._sensor_qos = sensor
        self._sync_scan_subs()
        self.create_subscription(Twist, str(gp("input_topic")), self._cmd_cb, 10)
        self.create_subscription(String, str(gp("config_topic")), self._config_cb, latched)
        self.create_subscription(String, str(gp("bypass_topic")), self._bypass_cb, 10)
        self.create_subscription(String, str(gp("override_topic")), self._override_cb, 10)

        if str(gp("bumper_topic")).strip():
            self.create_subscription(String, str(gp("bumper_topic")).strip(), self._bumper_cb, 10)
        if str(gp("estop_topic")).strip():
            self.create_subscription(Bool, str(gp("estop_topic")).strip(), self._estop_cb, 10)
        if str(gp("stop_button_topic")).strip():
            self.create_subscription(Bool, str(gp("stop_button_topic")).strip(), self._stop_button_cb, 10)
        if str(gp("plc_connection_topic")).strip():
            self.create_subscription(String, str(gp("plc_connection_topic")).strip(), self._plc_connection_cb, 10)

        self.out_pub = self.create_publisher(Twist, str(gp("output_topic")), 10)
        self.state_pub = self.create_publisher(String, "/safety_state", 10)
        self.points_pub = self.create_publisher(String, str(gp("points_topic")), 1)
        self.profile_pub = self.create_publisher(String, "/robot_profile", latched)
        self._fp_clients = {n: self.create_client(SetParameters, f"{n}/set_parameters") for n in COSTMAP_NODES}

        self.create_timer(1.0 / max(5.0, float(gp("rate_hz"))), self._tick)
        self.create_timer(0.1, self._publish_state)
        self.create_timer(0.2, self._publish_points)
        self.create_timer(3.0, self._apply_nav2_footprint)
        self.create_timer(1.0, self._refresh_graph)
        self._publish_profile()
        self.get_logger().info(
            f"Safety monitor ready: {gp('input_topic')} -> {gp('output_topic')}, profile='{self.profile.name}' "
            f"{self.profile.length_m:.2f}x{self.profile.width_m:.2f} m, enabled={self.profile.safety_enabled}, "
            f"require_plc_online={self.require_plc_online}")

    # -- inputs ---------------------------------------------------------------
    def _cmd_cb(self, msg: Twist) -> None:
        self._cmd = (float(msg.linear.x), float(msg.angular.z))
        self._cmd_t = time.monotonic()

    def _config_cb(self, msg: String) -> None:
        try:
            new = Profile.from_dict(json.loads(msg.data))
        except ValueError:
            self.get_logger().warning("Ignoring invalid /safety_config JSON")
            return
        self.profile = new
        self._applied_fp = {}
        self._sync_scan_subs()
        self._publish_profile()
        self.get_logger().info(
            f"Profile updated: '{new.name}' {new.length_m:.2f}x{new.width_m:.2f} m, "
            f"stop={new.stop}, slow={new.slow}, enabled={new.safety_enabled}")

    def _bypass_cb(self, msg: String) -> None:
        try:
            self.bypass.update(time.monotonic(), json.loads(msg.data))
        except ValueError:
            self.get_logger().warning("Ignoring invalid /safety_bypass JSON")

    def _override_cb(self, msg: String) -> None:
        try:
            req = json.loads(msg.data)
        except ValueError:
            self.get_logger().warning("Ignoring invalid /safety_override JSON")
            return
        was = self.override.is_active(time.monotonic())
        self.override.update(time.monotonic(), req)
        now_on = self.override.is_active(time.monotonic())
        if now_on != was:
            self.get_logger().warning("Safety zones OVERRIDDEN by the HMI (teleop)" if now_on
                                      else "Safety zones active again (override ended)")

    # -- PLC interlock inputs -------------------------------------------------
    def _bumper_cb(self, msg: String) -> None:
        try:
            data = json.loads(msg.data)
            side = str(data.get("side", "")).strip().lower()
            triggered = bool(data.get("triggered", False))
        except Exception:
            self.get_logger().warning("Ignoring invalid /bumper_states JSON")
            return
        if side not in ("left", "right"):
            return
        was_any = any(self._bumper.values())
        self._bumper[side] = triggered
        now = time.monotonic()
        if triggered:
            self._bumper_hold_until = now + self.bumper_hold_s
            if not was_any:
                self.get_logger().warning(f"Bumper triggered ({side}): motion blocked")
        elif was_any and not any(self._bumper.values()):
            self._bumper_hold_until = max(self._bumper_hold_until, now + self.bumper_hold_s)
            self.get_logger().info("Bumpers cleared")

    def _estop_cb(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active != self._estop_active:
            self._estop_active = active
            if active:
                self.get_logger().warning("PLC Emergency Stop active: /cmd_vel_safe forced to zero")
            else:
                self.get_logger().info("PLC Emergency Stop cleared")

    def _stop_button_cb(self, msg: Bool) -> None:
        active = bool(msg.data)
        if active != self._stop_button_active:
            self._stop_button_active = active
            if active:
                self.get_logger().warning("PLC physical STOP button active: /cmd_vel_safe forced to zero")
            else:
                self.get_logger().info("PLC physical STOP button cleared")

    def _plc_connection_cb(self, msg: String) -> None:
        state = str(msg.data or "").strip().lower()
        now = time.monotonic()
        self._plc_last_t = now
        online = (state == "online")
        if online:
            self._plc_seen = True
        if online != self._plc_online:
            self._plc_online = online
            if online:
                self.get_logger().info("PLC connection online")
            else:
                self.get_logger().warning("PLC connection offline")

    def _plc_age(self, now: float) -> float:
        return float("inf") if self._plc_last_t is None else (now - self._plc_last_t)

    def _plc_is_online(self, now: float) -> bool:
        return self._plc_online and self._plc_age(now) <= self.plc_timeout_s

    def _hardware_interlock_reason(self, now: float):
        """Return active hardware interlock reason (cannot be bypassed by LiDAR override)."""
        if self._estop_active:
            return "estop"
        if self._stop_button_active:
            return "stop_button"
        if any(self._bumper.values()) or now < self._bumper_hold_until:
            return "bumper"
        enforce_plc = self.require_plc_online or (self.stop_if_plc_lost_after_seen and self._plc_seen)
        if enforce_plc and not self._plc_is_online(now):
            return "plc_offline"
        return None

    # -- lidar subscriptions --------------------------------------------------
    def _active_idx(self):
        return sorted(self.profile.lidar_topics(self._merged_topic))

    def _sync_scan_subs(self) -> None:
        want = self.profile.lidar_topics(self._merged_topic)
        for idx in list(self._scan_subs):
            topic, sub = self._scan_subs[idx]
            if want.get(idx) != topic:
                try:
                    self.destroy_subscription(sub)
                except Exception:
                    pass
                del self._scan_subs[idx]
                self._scans.pop(idx, None)
                self._lidar_meta.pop(idx, None)
        for idx, topic in want.items():
            if idx not in self._scan_subs:
                cb = self._scan_cb if idx == 0 else self._scan2_cb
                self._scan_subs[idx] = (topic, self.create_subscription(LaserScan, topic, cb, self._sensor_qos))
        self._last_scan = None

    @staticmethod
    def _counts_of(res) -> dict:
        return {"stop_front": res.stop_front, "stop_rear": res.stop_rear, "stop_side": res.stop_side,
                "slow_front": res.slow_front, "slow_rear": res.slow_rear, "slow_side": res.slow_side}

    def _scan_pose(self, frame: str, idx: int = 0):
        if self._tf_buffer is not None:
            if frame == self.base_frame:
                return 0.0, 0.0, 0.0, "same_frame"
            try:
                tf = self._tf_buffer.lookup_transform(self.base_frame, frame, Time())
                t, q = tf.transform.translation, tf.transform.rotation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                self._tf_err_by[idx] = None
                self._tf_error = next((e for e in self._tf_err_by.values() if e), None)
                return float(t.x), float(t.y), yaw, "tf"
            except Exception as exc:
                self._tf_err_by[idx] = str(exc)[:140]
                self._tf_error = self._tf_err_by[idx]
        x, y, yaw = self.profile.lidar_pose(idx)
        return x, y, yaw, "profile"

    def _refresh_graph(self) -> None:
        try:
            infos = self.get_subscriptions_info_by_topic(self.input_topic)
            self._direct_consumers = sorted({i.node_name for i in infos if i.node_name != "safety_monitor"})
        except Exception:
            self._direct_consumers = None
        try:
            self._out_subs = int(self.out_pub.get_subscription_count())
        except Exception:
            self._out_subs = None

    def _scan_cb(self, msg: LaserScan) -> None:
        self._on_scan(0, msg)

    def _scan2_cb(self, msg: LaserScan) -> None:
        self._on_scan(1, msg)

    def _on_scan(self, idx: int, msg: LaserScan) -> None:
        now = time.monotonic()
        frame = str(msg.header.frame_id)
        x, y, yaw, source = self._scan_pose(frame, idx)
        pts = scan_to_base_points(msg.ranges, msg.angle_min, msg.angle_increment,
                                  msg.range_min, msg.range_max, self.profile, pose=(x, y, yaw))
        self._scans[idx] = (now, pts)
        self._lidar_meta[idx] = {"frame": frame, "source": source,
                                 "pose": [round(x, 3), round(y, 3), round(math.degrees(yaw), 1)]}
        if idx == 0:
            self._scan_frame = frame
            self._pose_info = (round(x, 3), round(y, 3), round(math.degrees(yaw), 1), source)
        self._rebuild_points(now)
        res = classify(self._last_scan, self.profile, ignore_rects=self.bypass.rects(now))
        counts = self._counts_of(res)
        self._counts = counts
        self._flags = self.debounce.update(now, counts, self.profile.min_points)
        self._nearest = res

    def _rebuild_points(self, now: float) -> None:
        parts = [it[1] for idx in self._active_idx()
                 for it in [self._scans.get(idx)] if it is not None and now - it[0] <= self.scan_timeout]
        self._last_scan = np.concatenate(parts) if parts else None

    # -- output ---------------------------------------------------------------
    def _lidar_ages(self):
        now = time.monotonic()
        return [float("inf") if self._scans.get(i) is None else now - self._scans[i][0] for i in self._active_idx()]

    def _scan_age(self) -> float:
        return max(self._lidar_ages())

    def _scan_age_min(self) -> float:
        return min(self._lidar_ages())

    def _mode(self) -> str:
        now = time.monotonic()
        interlock = self._hardware_interlock_reason(now)
        if interlock is not None:
            return interlock
        if not self.profile.safety_enabled:
            return "disabled"
        if self.override.is_active(now):
            return "override"
        if self.profile.require_scan and self._scan_age() > self.scan_timeout:
            return "no_scan"
        return state_name(self._flags)

    def _reclassify(self) -> None:
        now = time.monotonic()
        self._rebuild_points(now)
        if self._last_scan is None:
            return
        res = classify(self._last_scan, self.profile, ignore_rects=self.bypass.rects(now))
        counts = self._counts_of(res)
        self._counts = counts
        self._nearest = res
        if self.bypass.rects(now):
            self.debounce = Debouncer(self.debounce.hold_s) if not self._bypass_seen else self.debounce
        self._bypass_seen = bool(self.bypass.rects(now))
        self._flags = self.debounce.update(now, counts, self.profile.min_points)

    def _tick(self) -> None:
        now = time.monotonic()
        self._reclassify()
        lin, ang = self._cmd
        if now - self._cmd_t > self.cmd_timeout:
            lin, ang = 0.0, 0.0
        self._cmd_in = (lin, ang)

        interlock = self._hardware_interlock_reason(now)
        if interlock != self._last_interlock:
            self._last_interlock = interlock
            if interlock is not None:
                self.get_logger().warning(f"Hardware safety interlock engaged: {interlock}")
            else:
                self.get_logger().info("Hardware safety interlock cleared")

        mode = self._mode()
        if interlock is not None or mode in ("estop", "stop_button", "bumper", "plc_offline", "no_scan"):
            lin, ang = 0.0, 0.0
        elif mode not in ("disabled", "override"):
            flags = self._flags if self._scan_age_min() <= self.scan_timeout else {}
            lin, ang = gate(lin, ang, flags, self.profile, self.block_rot)
            lin, ang = cap_speed(lin, ang, self.bypass.speed_caps(now))

        out = Twist()
        out.linear.x, out.angular.z = float(lin), float(ang)
        self._cmd_out = (float(lin), float(ang))
        self.out_pub.publish(out)

    def _publish_state(self) -> None:
        now = time.monotonic()
        near = self._nearest
        age = self._scan_age()
        plc_age = self._plc_age(now)
        interlock = self._hardware_interlock_reason(now)
        state = {
            "state": self._mode(),
            "profile": self.profile.name,
            "nearest_m": None if near is None or near.nearest_m is None else round(near.nearest_m, 3),
            "nearest_xy": None if near is None or near.nearest_xy is None else [round(v, 3) for v in near.nearest_xy],
            "counts": self._counts,
            "scan_age_s": None if math.isinf(age) else round(age, 2),
            "enabled": self.profile.safety_enabled,
            "bypass": sorted(self.bypass.active(now).keys()),
            # --- PLC hardware interlock diagnostics ---
            "interlock_reason": interlock,
            "estop": self._estop_active,
            "stop_button": self._stop_button_active,
            "bumper": dict(self._bumper),
            "plc_online": self._plc_is_online(now),
            "plc_age_s": None if math.isinf(plc_age) else round(plc_age, 2),
            "require_plc_online": self.require_plc_online,
            # --- chain diagnostics ---
            "profile_sig": self.profile.signature(),
            "cmd_in": [round(self._cmd_in[0], 3), round(self._cmd_in[1], 3)],
            "cmd_out": [round(self._cmd_out[0], 3), round(self._cmd_out[1], 3)],
            "scan_frame": self._scan_frame,
            "pose_source": self._pose_info[3],
            "lidar_pose": [self._pose_info[0], self._pose_info[1], self._pose_info[2]],
            "tf_error": self._tf_error,
            "base_frame": self.base_frame,
            "input_topic": self.input_topic,
            "output_topic": self.output_topic,
            "out_subscribers": self._out_subs,
            "direct_consumers": self._direct_consumers,
            "override": self.override.active(now),
            "lidar_mode": self.profile.lidar_mode,
            "lidars": self._lidar_report(),
        }
        self.state_pub.publish(String(data=json.dumps(state)))

    def _lidar_report(self) -> list:
        now = time.monotonic()
        topics = self.profile.lidar_topics(self._merged_topic)
        out = []
        for idx in self._active_idx():
            it, meta = self._scans.get(idx), self._lidar_meta.get(idx, {})
            out.append({"idx": idx, "topic": topics[idx], "frame": meta.get("frame", ""),
                        "age_s": None if it is None else round(now - it[0], 2),
                        "pose_source": meta.get("source"), "pose": meta.get("pose")})
        return out

    def _publish_points(self) -> None:
        now = time.monotonic()
        flat, counts = [], []
        for idx in range(2):
            it = self._scans.get(idx) if idx in self._active_idx() else None
            if it is None or now - it[0] > self.scan_timeout or len(it[1]) == 0:
                counts.append(0)
                continue
            pts = it[1]
            pts = pts[:: max(1, int(math.ceil(len(pts) / 700.0)))]
            counts.append(int(len(pts)))
            flat.extend(np.round(pts, 2).ravel().tolist())
        self.points_pub.publish(String(data=json.dumps({"n": counts, "pts": flat})))

    def _publish_profile(self) -> None:
        self.profile_pub.publish(String(data=json.dumps(self.profile.to_dict())))

    # -- Nav2 footprint -------------------------------------------------------
    def _apply_nav2_footprint(self) -> None:
        if not self.apply_footprint:
            return
        fp = self.profile.nav2_footprint()
        for name, cli in self._fp_clients.items():
            if self._applied_fp.get(name) == fp or not cli.service_is_ready():
                continue
            req = SetParameters.Request()
            req.parameters = [Parameter(name="footprint", value=ParameterValue(
                type=ParameterType.PARAMETER_STRING, string_value=fp))]
            fut = cli.call_async(req)
            fut.add_done_callback(lambda f, n=name, v=fp: self._footprint_done(n, v, f))

    def _footprint_done(self, name: str, fp: str, fut) -> None:
        try:
            res = fut.result().results[0]
        except Exception as exc:
            self.get_logger().warning(f"Footprint update on {name} failed: {exc}")
            return
        if res.successful:
            self._applied_fp[name] = fp
            self.get_logger().info(f"Nav2 footprint on {name} set to {fp}")
        else:
            self.get_logger().warning(f"{name} rejected footprint: {res.reason}")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = SafetyMonitorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
