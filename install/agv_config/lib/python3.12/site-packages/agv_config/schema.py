"""schema.py - every key of agv_config, with type, range and unit.

This is the ONE place to read when a value is rejected. Unknown keys are errors (a typo such as `obot:` must not
silently fall back to a default). Units are part of the key name (`_m`, `_mps`, `_rps`, `_pct`, `_s`, `_deg`).
"""
from __future__ import annotations

import difflib
import math
import re
from dataclasses import dataclass

SCHEMA_VERSION = 1
ROBOT_ID_RE = r"^[A-Z][A-Z0-9_]{2,31}$"
TOPIC_RE = r"^/[A-Za-z0-9_/]+$"


class _Required:
    def __repr__(self):
        return "REQUIRED"


REQUIRED = _Required()


@dataclass(frozen=True)
class F:
    """One leaf of the configuration."""
    type: str                      # "float" | "int" | "bool" | "str"
    lo: float | None = None
    hi: float | None = None
    default: object = REQUIRED     # REQUIRED, a value, or None = "not set, derived later"
    unit: str = ""
    choices: tuple = ()
    pattern: str = ""
    doc: str = ""


def _lidar(x: float, yaw: float, topic: str) -> dict:
    return {
        "enabled": F("bool", default=True, doc="the lidar is fitted and used"),
        "required_for_safety": F("bool", default=True, doc="losing it must block the robot (fail safe)"),
        "topic": F("str", default=topic, pattern=r"^/[A-Za-z0-9_/]+$"),
        "x_m": F("float", -5.0, 5.0, default=x, unit="m", doc="position in the base frame, x forward"),
        "y_m": F("float", -2.0, 2.0, default=0.0, unit="m"),
        "yaw_deg": F("float", -180.0, 180.0, default=yaw, unit="deg", doc="where 0 deg of its scan points"),
    }


def _comm(path: str) -> dict:
    return {"enabled": F("bool", default=False), "config": F("str", default=path, doc="connection file of the adapter")}


SCHEMA: dict = {
    "schema_version": F("int", SCHEMA_VERSION, SCHEMA_VERSION, doc="layout of this file"),
    "config_version": F("str", pattern=r"^\d+\.\d+\.\d+$", doc="semver of THIS configuration"),
    "model": F("str", pattern=r"^[A-Z][A-Z0-9_]{2,31}$", doc="product line"),
    "robot": {
        "name": F("str", pattern=ROBOT_ID_RE, doc="robot id, equals the file name in robots/"),
        "length_m": F("float", 0.3, 6.0, unit="m"),
        "width_m": F("float", 0.2, 3.0, unit="m"),
        "center_x_m": F("float", -2.0, 2.0, default=0.0, unit="m", doc="body centre relative to base frame"),
        "wheel_diameter_m": F("float", 0.05, 0.6, unit="m"),
        "wheel_separation_m": F("float", 0.1, 2.0, unit="m", doc="distance between the two drive wheels"),
        "footprint_margin_m": F("float", 0.0, 0.5, default=0.05, unit="m", doc="Nav2 footprint = body + this margin"),
        "base_frame": F("str", default="base_footprint", pattern=r"^[a-z][a-z0-9_]*$"),
    },
    "hardware": {
        "driver": F("str", default="keya", choices=("keya", "esp32", "sim"), doc="which motor driver is fitted"),
    },
    "drive": {      # 4.33: motor + hộp số. Trước đây phải sửa tay trong keya_hardware.yaml của từng xe
        "gear_ratio": F("float", 0.0, 200.0, default=0.0, doc="motor turns per wheel turn; 0 = not known yet, motors stay locked"),
        "rated_motor_rpm": F("float", 100.0, 6000.0, default=1500.0, unit="rpm", doc="driver parameter 0002 / 0032 (100 % command)"),
        "encoder_counts_per_rev": F("float", 4.0, 1000000.0, default=10000.0, doc="counts per motor turn after x4"),
        "left_reversed": F("bool", default=False, doc="positive command turns the left wheel backwards"),
        "right_reversed": F("bool", default=False, doc="positive command turns the right wheel backwards"),
    },
    "motion": {
        "max_linear_velocity_mps": F("float", 0.05, 3.0, unit="m/s"),
        "cruise_velocity_mps": F("float", 0.05, 3.0, default=None, unit="m/s", doc="Nav2 desired speed, default = max"),
        "max_reverse_velocity_mps": F("float", 0.02, 3.0, default=0.5, unit="m/s"),
        "max_angular_velocity_rps": F("float", 0.05, 3.0, unit="rad/s"),
        "max_acceleration_mps2": F("float", 0.02, 3.0, unit="m/s^2"),
        "max_deceleration_mps2": F("float", 0.02, 3.0, unit="m/s^2", doc="physical braking, drives the safety zones"),
        "max_angular_acceleration_rps2": F("float", 0.05, 6.0, default=1.0, unit="rad/s^2"),
    },
    "sensors": {
        "front_lidar": _lidar(0.9, 0.0, "/front_lidar/scan"),
        "rear_lidar": _lidar(-0.9, 180.0, "/rear_lidar/scan"),
        "camera": {"enabled": F("bool", default=False)},
        "imu": {"enabled": F("bool", default=False)},
    },
    "navigation": {
        "controller_frequency_hz": F("float", 1.0, 100.0, unit="Hz"),
        "xy_goal_tolerance_m": F("float", 0.01, 1.0, unit="m"),
        "yaw_goal_tolerance_rad": F("float", 0.01, 1.0, unit="rad"),
    },
    "battery": {
        "nominal_voltage_v": F("float", 6.0, 120.0, unit="V"),
        "chemistry": F("str", default="lifepo4", choices=("lifepo4", "ncm"), doc="cell type, for the voltage fallback"),
        "low_threshold_pct": F("float", 1.0, 100.0, unit="%"),
        "critical_threshold_pct": F("float", 1.0, 100.0, unit="%"),
    },
    "safety": {
        "zones_from_motion": F("bool", default=True, doc="slow/stop zones are computed from `motion`, not typed in"),
        "reaction_time_s": F("float", 0.05, 2.0, default=0.3, unit="s", doc="detection + processing + brake delay"),
        "margin_m": F("float", 0.0, 1.0, default=0.15, unit="m", doc="distance kept to a person after stopping"),
        "slow_speed_mps": F("float", 0.02, 1.0, default=0.15, unit="m/s", doc="speed inside the slow zone"),
        "slow_angular_rps": F("float", 0.05, 1.0, default=0.30, unit="rad/s"),
        "side_stop_m": F("float", 0.0, 1.0, default=0.10, unit="m"),
        "side_slow_m": F("float", 0.0, 2.0, default=0.40, unit="m"),
        "require_scan": F("bool", default=True, doc="no scan = no motion"),
        "min_points": F("int", 1, 50, default=3),
        # 4.25: tốc độ theo khoảng trống (safety_monitor speed_guard)
        "speed_guard": F("bool", default=True, doc="limit speed by the free distance ahead/behind (v²/2a + v·t + margin)"),
        "guard_range_m": F("float", 0.5, 10.0, default=3.0, unit="m",
                           doc="distance at which the lidar reliably sees legs / fork tips; sets the speed ceiling"),
        "guard_slow_extra_m": F("float", 0.0, 3.0, default=0.60, unit="m",
                                doc="with speed_guard: static slow zone = stop zone + this (the guard scales speed beyond)"),
        "lidar_mode": F("str", default="merged", choices=("merged", "dual"),
                        doc="merged = one /scan already in the base frame, dual = two lidars each with its own topic"),
        "manual_zones": {                      # used only when zones_from_motion is false
            "stop_front_m": F("float", 0.0, 3.0, default=0.25, unit="m"),
            "stop_rear_m": F("float", 0.0, 3.0, default=0.25, unit="m"),
            "stop_left_m": F("float", 0.0, 3.0, default=0.10, unit="m"),
            "stop_right_m": F("float", 0.0, 3.0, default=0.10, unit="m"),
            "slow_front_m": F("float", 0.0, 3.0, default=1.00, unit="m"),
            "slow_rear_m": F("float", 0.0, 3.0, default=0.60, unit="m"),
            "slow_left_m": F("float", 0.0, 3.0, default=0.40, unit="m"),
            "slow_right_m": F("float", 0.0, 3.0, default=0.40, unit="m"),
        },
    },
    "topics": {
        "cmd_vel_nav": F("str", default="/cmd_vel_auto", pattern=TOPIC_RE,
                         doc="Nav2 output when control.use_cmd_vel_mux (NOT /cmd_vel_nav: Nav2 Jazzy dùng tên đó cho lệnh thô)"),
        "cmd_vel_fork": F("str", default="/cmd_vel_fork", pattern=TOPIC_RE, doc="forklift/docking output into mode_manager"),
        "cmd_vel_teleop": F("str", default="/cmd_vel_teleop", pattern=TOPIC_RE, doc="teleop client (gateway/HMI) output"),
        "cmd_vel_out": F("str", default="/cmd_vel", pattern=TOPIC_RE, doc="output of the mux = input of safety_monitor"),
        "odom": F("str", default="/odometry/filtered", pattern=TOPIC_RE),
        "battery": F("str", default="/battery_state", pattern=TOPIC_RE, doc="sensor_msgs/BatteryState from the BMS adapter"),
        "estop_hw": F("str", default="/agv/estop_hw", pattern=TOPIC_RE, doc="std_msgs/Bool, true = hardware E-stop pressed"),
        "amcl_pose": F("str", default="/amcl_pose", pattern=TOPIC_RE),
        "wheel_state": F("str", default="/agv/wheel_state", pattern=TOPIC_RE, doc="agv_interfaces/WheelState from the motor adapter"),
        "imu": F("str", default="/imu", pattern=TOPIC_RE),
    },
    "control": {
        "use_cmd_vel_mux": F("bool", default=False, doc="true: Nav2 and teleop go through mode_manager; false: as before"),
        "nav_timeout_s": F("float", 0.1, 5.0, default=0.5, unit="s"),
        "teleop_timeout_s": F("float", 0.1, 5.0, default=0.3, unit="s"),
        "rate_hz": F("float", 5.0, 100.0, default=30.0, unit="Hz", doc="rate of the mux output"),
        "teleop_heartbeat_required": F("bool", default=False, doc="a silent teleop client raises E016 (needs a gateway that sends keep-alives)"),
    },
    "diagnostics": {
        "db_path": F("str", default="~/.agv/errors.db", doc="persistent error history (SQLite)"),
        "lidar_timeout_s": F("float", 0.2, 10.0, default=1.0, unit="s"),
        "startup_grace_s": F("float", 1.0, 120.0, default=10.0, unit="s", doc="a sensor that never publishes is an error after this"),
        "localization_sigma_max_m": F("float", 0.05, 5.0, default=0.5, unit="m", doc="AMCL position sigma above this raises E003"),
        "overcurrent_a": F("float", 0.0, 500.0, default=0.0, unit="A", doc="0 = off until the motor limit is known (E010)"),
        "battery_comm_timeout_s": F("float", 1.0, 60.0, default=5.0, unit="s"),
        "battery_hysteresis_pct": F("float", 0.0, 10.0, default=2.0, unit="%"),
    },
    "gateway": {
        "host": F("str", default="0.0.0.0", doc="address the web/HMI gateway listens on"),
        "port": F("int", 1024, 65535, default=8080),
        "tls_cert": F("str", default="", doc="PEM file (RSA-2048); with tls_key it turns HTTPS on"),
        "tls_key": F("str", default=""),
        "tls_ca_cert": F("str", default="", doc="Root CA PEM for optional mTLS tablet verification"),
        "tls_require_client_cert": F("bool", default=False, doc="true: require client RSA-2048 certificate (mTLS)"),
        "token_ttl_s": F("float", 60.0, 86400.0, default=3600.0, unit="s", doc="how long a login lasts"),
        "users_file": F("str", default="~/.agv/gateway/users.json"),
        "secret_file": F("str", default="~/.agv/gateway/secret.key"),
        "jwt_alg": F("str", default="RS256", choices=("RS256", "HS256"), doc="JWT signing algorithm (RS256 = RSA-2048)"),
        "jwt_private_key": F("str", default="~/.agv/gateway/jwt_rsa_private.pem"),
        "jwt_public_key": F("str", default="~/.agv/gateway/jwt_rsa_public.pem"),
        "audit_path": F("str", default="~/.agv/gateway/audit.jsonl"),
        "allow_origins": F("str", default="", doc="comma separated origins allowed by CORS (empty = same origin only)"),
        "lease_timeout_s": F("float", 0.5, 10.0, default=1.5, unit="s", doc="a driver silent this long loses the control"),
        "stream_hz": F("float", 0.5, 20.0, default=5.0, unit="Hz"),
    },
    "comm": {
        "mqtt": _comm("config/comm/mqtt/mqtt.yaml"),
        "opcua": _comm("config/comm/opcua/opcua.yaml"),
        "can": _comm("config/comm/can/can.yaml"),
        "gateway": _comm("config/comm/gateway/gateway.yaml"),
        "plc_rs232": _comm("config/comm/plc_rs232/plc_rs232.yaml"),
        "bms": _comm("config/comm/bms/bms.yaml"),
    },
}

# What an operator / the HMI may override at run time (everything else needs a new file in Git).
OVERRIDABLE_PREFIXES = ("safety.", "battery.", "navigation.", "motion.")


def _coerce(path: str, spec: F, value, errors: list[str]):
    """Check one value; return the cleaned value or None after appending an error."""
    unit = f" {spec.unit}" if spec.unit else ""
    if spec.type == "bool":
        if not isinstance(value, bool):
            errors.append(f"{path}: phải là true/false, nhận {value!r}")
            return None
        return value
    if spec.type == "str":
        if not isinstance(value, str):
            errors.append(f"{path}: phải là chuỗi, nhận {value!r}")
            return None
        if spec.choices and value not in spec.choices:
            errors.append(f"{path}: {value!r} không hợp lệ, chọn một trong {list(spec.choices)}")
            return None
        if spec.pattern and not re.match(spec.pattern, value):
            errors.append(f"{path}: {value!r} sai định dạng (cần khớp {spec.pattern})")
            return None
        return value
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        errors.append(f"{path}: phải là số{unit}, nhận {value!r}")
        return None
    if spec.type == "int":
        if isinstance(value, float) and not value.is_integer():
            errors.append(f"{path}: phải là số nguyên, nhận {value!r}")
            return None
        value = int(value)
    else:
        value = float(value)
        if not math.isfinite(value):
            errors.append(f"{path}: phải là số hữu hạn")
            return None
    if (spec.lo is not None and value < spec.lo) or (spec.hi is not None and value > spec.hi):
        errors.append(f"{path}: {value}{unit} ngoài khoảng cho phép [{spec.lo}, {spec.hi}]{unit}")
        return None
    return value


def _walk(schema: dict, data, path: str, errors: list[str]) -> dict:
    out: dict = {}
    if data is None:
        data = {}
    if not isinstance(data, dict):
        errors.append(f"{path or 'cấu hình'}: phải là một nhóm (mapping), nhận {type(data).__name__}")
        return out
    for key in data:
        if key not in schema:
            hint = difflib.get_close_matches(str(key), list(schema), n=1)
            where = f"{path}.{key}" if path else str(key)
            errors.append(f"{where}: khóa lạ" + (f", ý bạn là '{hint[0]}'?" if hint else ""))
    for key, spec in schema.items():
        where = f"{path}.{key}" if path else key
        if isinstance(spec, dict):
            out[key] = _walk(spec, data.get(key), where, errors)
        elif key in data:
            val = _coerce(where, spec, data[key], errors)
            if val is not None:
                out[key] = val
        elif spec.default is REQUIRED:
            errors.append(f"{where}: thiếu khóa bắt buộc" + (f" ({spec.doc})" if spec.doc else ""))
        else:
            out[key] = spec.default
    return out


def validate(raw: dict) -> tuple[dict, list[str], list[str]]:
    """Return (resolved data with defaults, errors, warnings). Errors make the configuration unusable."""
    errors: list[str] = []
    data = _walk(SCHEMA, raw, "", errors)
    warnings: list[str] = []
    if not errors:
        _cross_checks(data, errors, warnings)
    return data, errors, warnings


def _cross_checks(c: dict, errors: list[str], warnings: list[str]) -> None:
    m, s, b, r, sen = c["motion"], c["safety"], c["battery"], c["robot"], c["sensors"]
    if m["cruise_velocity_mps"] is not None and m["cruise_velocity_mps"] > m["max_linear_velocity_mps"]:
        errors.append("motion.cruise_velocity_mps không được lớn hơn max_linear_velocity_mps")
    if b["critical_threshold_pct"] >= b["low_threshold_pct"]:
        errors.append("battery.critical_threshold_pct phải nhỏ hơn low_threshold_pct")
    if s["slow_speed_mps"] > m["max_linear_velocity_mps"]:
        errors.append("safety.slow_speed_mps không được lớn hơn max_linear_velocity_mps")
    for name in ("front_lidar", "rear_lidar"):
        lid = sen[name]
        if lid["required_for_safety"] and not lid["enabled"]:
            errors.append(f"sensors.{name}: required_for_safety=true nhưng enabled=false (lidar bắt buộc phải có)")
    lidars_on = [n for n in ("front_lidar", "rear_lidar") if sen[n]["enabled"]]
    if s["lidar_mode"] == "dual" and len(lidars_on) < 2:
        errors.append("safety.lidar_mode=dual cần cả front_lidar và rear_lidar enabled=true")
    if s["require_scan"] and not lidars_on:
        errors.append("safety.require_scan=true nhưng không có lidar nào enabled")
    dr = c["drive"]
    if c["hardware"]["driver"] == "keya":
        if dr["gear_ratio"] <= 0.0:
            warnings.append("drive.gear_ratio chưa khai báo: node KEYA sẽ không cho bật motor")
        else:
            top = dr["rated_motor_rpm"] / dr["gear_ratio"] / 60.0 * 3.14159265 * r["wheel_diameter_m"]
            cruise = m["cruise_velocity_mps"] or m["max_linear_velocity_mps"]
            if cruise > 0.98 * top:
                errors.append(f"motion.cruise_velocity_mps = {cruise:g} m/s nhưng motor {dr['rated_motor_rpm']:g} rpm qua hộp số "
                              f"1:{dr['gear_ratio']:g} chỉ đạt {top:.2f} m/s")
            elif m["max_linear_velocity_mps"] > 0.98 * top:
                warnings.append(f"motion.max_linear_velocity_mps = {m['max_linear_velocity_mps']:g} m/s vượt khả năng của motor + hộp số "
                                f"({top:.2f} m/s): node KEYA sẽ tự giới hạn")
    if r["wheel_separation_m"] > r["width_m"]:
        warnings.append("robot.wheel_separation_m lớn hơn width_m: bánh chủ động nằm ngoài thân xe, kiểm tra lại số đo")
    if s["side_slow_m"] < s["side_stop_m"]:
        errors.append("safety.side_slow_m phải lớn hơn hoặc bằng side_stop_m")
    if not s["zones_from_motion"]:
        mz = s["manual_zones"]
        for side in ("front", "rear", "left", "right"):
            if mz[f"slow_{side}_m"] < mz[f"stop_{side}_m"]:
                errors.append(f"safety.manual_zones: slow_{side}_m phải lớn hơn hoặc bằng stop_{side}_m")
        warnings.append("safety.zones_from_motion=false: vùng safety nhập tay, không tự đổi theo tốc độ và giảm tốc")
    t, ctl = c["topics"], c["control"]
    if ctl["use_cmd_vel_mux"]:
        if t["cmd_vel_nav"] == t["cmd_vel_out"] or t["cmd_vel_teleop"] == t["cmd_vel_out"]:
            errors.append("topics: cmd_vel_nav/cmd_vel_teleop không được trùng cmd_vel_out (mux sẽ tự nghe chính nó)")
        if t["cmd_vel_nav"].strip("/") in ("cmd_vel_nav", "cmd_vel_smoothed"):
            errors.append("topics.cmd_vel_nav không được là /cmd_vel_nav hoặc /cmd_vel_smoothed: Nav2 Jazzy dùng hai tên này bên trong "
                          "(controller -> smoother -> collision_monitor). Lệnh ra quay lại đầu vào, xe tự chạy tiếp sau khi tới đích. "
                          "Dùng /cmd_vel_auto")
        if t["cmd_vel_nav"] == t["cmd_vel_teleop"]:
            errors.append("topics: cmd_vel_nav và cmd_vel_teleop phải khác nhau")
    if c["comm"]["gateway"]["enabled"] and not ctl["use_cmd_vel_mux"]:
        warnings.append("comm.gateway.enabled=true nhưng control.use_cmd_vel_mux=false: lệnh lái tay từ web sẽ không tới robot "
                        "(gateway phát /cmd_vel_teleop, chỉ mode_manager nghe topic này)")
    if c["diagnostics"]["lidar_timeout_s"] < 0.5 and s["require_scan"]:
        warnings.append("diagnostics.lidar_timeout_s < 0.5 s: một lần rớt vài gói lidar có thể báo lỗi E001 oan")
    if m["max_deceleration_mps2"] > 1.5:
        warnings.append("motion.max_deceleration_mps2 > 1.5 m/s^2: xe nặng thường không phanh được gấp như vậy, kiểm tra lại")
