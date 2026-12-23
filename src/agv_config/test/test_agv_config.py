"""Tests of agv_config (no ROS needed):  python3 test/test_agv_config.py   or   pytest test/"""
import copy
import json
import math
import os
import shutil
import sys
import tempfile

import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
sys.path.insert(0, PKG)
from agv_config import cli, derive, loader, schema            # noqa: E402
from agv_config.generators import generate_all                # noqa: E402

REAL_CONFIG = os.path.join(PKG, "config")

NAV2_FIXTURE = """
controller_server:
  ros__parameters:
    controller_frequency: 10.0
    general_goal_checker:
      xy_goal_tolerance: 0.5
      yaw_goal_tolerance: 0.5
    FollowPath:
      desired_linear_vel: 0.5
      max_angular_accel: 2.0
local_costmap:
  local_costmap:
    ros__parameters:
      footprint: "[[0.1, 0.1], [0.1, -0.1], [-0.1, -0.1], [-0.1, 0.1]]"
      footprint_padding: 0.05
global_costmap:
  global_costmap:
    ros__parameters:
      footprint: "[[0.1, 0.1], [0.1, -0.1], [-0.1, -0.1], [-0.1, 0.1]]"
velocity_smoother:
  ros__parameters:
    max_velocity: [0.5, 0.0, 0.5]
    min_velocity: [-0.2, 0.0, -0.5]
    max_accel: [1.0, 0.0, 1.0]
    max_decel: [-1.0, 0.0, -1.0]
behavior_server:
  ros__parameters:
    max_rotational_vel: 1.0
    rotational_acc_lim: 3.2
"""


def tmp_root():
    d = tempfile.mkdtemp()
    shutil.copytree(REAL_CONFIG, os.path.join(d, "config"))
    return os.path.join(d, "config")


def raw_model():
    return yaml.safe_load(open(os.path.join(REAL_CONFIG, "models", "busan_amr.yaml"), encoding="utf-8")) | {"robot": {
        **yaml.safe_load(open(os.path.join(REAL_CONFIG, "models", "busan_amr.yaml")))["robot"], "name": "BUSAN_AMR_01"}}


# ---------------------------------------------------------------- schema
def test_the_shipped_model_is_valid():
    data, errors, warnings = schema.validate(raw_model())
    assert errors == [], errors


def test_typo_in_a_key_is_an_error_with_a_hint():
    raw = raw_model()
    raw["obot"] = raw.pop("robot")
    _, errors, _ = schema.validate(raw)
    assert any("obot" in e and "robot" in e for e in errors), errors
    assert any("robot" in e and "thiếu" in e for e in errors), "the missing group is reported too"


def test_ranges_types_and_units_are_checked():
    raw = raw_model()
    raw["motion"]["max_linear_velocity_mps"] = 9
    raw["robot"]["length_m"] = "1.8m"
    raw["safety"]["min_points"] = 2.5
    raw["sensors"]["imu"]["enabled"] = "yes"
    _, errors, _ = schema.validate(raw)
    text = "\n".join(errors)
    assert "max_linear_velocity_mps" in text and "length_m" in text and "min_points" in text and "imu.enabled" in text


def test_cross_checks():
    def errs(mutate):
        raw = raw_model(); mutate(raw); return "\n".join(schema.validate(raw)[1])
    assert "critical" in errs(lambda r: r["battery"].update(critical_threshold_pct=30, low_threshold_pct=20))
    assert "cruise" in errs(lambda r: r["motion"].update(cruise_velocity_mps=2.0))
    assert "required_for_safety" in errs(lambda r: r["sensors"]["rear_lidar"].update(enabled=False))
    assert "dual" in errs(lambda r: (r["sensors"]["rear_lidar"].update(enabled=False, required_for_safety=False),
                                      r["safety"].update(lidar_mode="dual")))
    assert "slow_speed" in errs(lambda r: r["safety"].update(slow_speed_mps=1.0, ) or r["motion"].update(max_linear_velocity_mps=0.5))


# ---------------------------------------------------------------- loader
def test_three_layers_and_hash():
    root = tmp_root()
    a = loader.resolve("BUSAN_AMR_01", root)
    assert a.data["robot"]["name"] == "BUSAN_AMR_01" and a.data["hardware"]["driver"] == "keya"
    b = loader.resolve("BUSAN_AMR_SIM", root)
    assert b.data["hardware"]["driver"] == "sim" and b.config_hash != a.config_hash
    assert loader.resolve("BUSAN_AMR_01", root).config_hash == a.config_hash, "the hash is stable"
    assert len(a.config_hash) == 64 and a.short_hash == a.config_hash[:12]
    over = os.path.join(root, "overrides.yaml")
    open(over, "w").write("battery:\n  low_threshold_pct: 25\n")
    c = loader.resolve("BUSAN_AMR_01", root, over)
    assert c.data["battery"]["low_threshold_pct"] == 25 and c.config_hash != a.config_hash
    assert len(c.sources) == 3


def test_overrides_may_not_touch_hardware_geometry_or_sensors():
    root = tmp_root()
    over = os.path.join(root, "overrides.yaml")
    open(over, "w").write("robot:\n  length_m: 3.0\nsensors:\n  rear_lidar:\n    enabled: false\nsafety:\n  margin_m: 0.2\n")
    try:
        loader.resolve("BUSAN_AMR_01", root, over)
        raise AssertionError("must be refused")
    except loader.ConfigError as exc:
        text = "\n".join(exc.errors)
        assert "robot.length_m" in text and "sensors.rear_lidar.enabled" in text and "safety.margin_m" not in text


def test_errors_are_reported_all_at_once():
    root = tmp_root()
    path = os.path.join(root, "robots", "BUSAN_AMR_01.yaml")
    open(path, "w").write("model: BUSAN_AMR\nrobot:\n  name: BUSAN_AMR_09\n  length_m: 99\nmotion:\n  max_deceleration_mps2: 0\n")
    try:
        loader.resolve("BUSAN_AMR_01", root)
        raise AssertionError("must fail")
    except loader.ConfigError as exc:
        text = "\n".join(exc.errors)
        assert "khác tên file" in text and "length_m" in text and "max_deceleration_mps2" in text, exc.errors


def test_missing_files_have_clear_messages():
    root = tmp_root()
    for name, body, needle in (("NOPE_ROBOT", None, "không thấy file"), ("BAD_ONE", "robot: {}\n", "thiếu 'model:'"),
                               ("BAD_TWO", "model: UNKNOWN_MODEL\n", "không thấy file")):
        if body is not None:
            open(os.path.join(root, "robots", f"{name}.yaml"), "w").write(body)
        try:
            loader.resolve(name, root)
            raise AssertionError(name)
        except loader.ConfigError as exc:
            assert needle in exc.errors[0], exc.errors


def test_verify_detects_a_changed_file():
    root = tmp_root()
    r = loader.resolve("BUSAN_AMR_01", root)
    assert loader.verify(r.config_hash, "BUSAN_AMR_01", root)
    open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write("motion:\n  max_linear_velocity_mps: 0.9\n")
    assert not loader.verify(r.config_hash, "BUSAN_AMR_01", root)


# ---------------------------------------------------------------- derived values
def test_footprint_equals_the_one_in_navigation_yaml_today():
    r = loader.resolve("BUSAN_AMR_01", REAL_CONFIG)
    assert r.derived["footprint"] == [[0.95, 0.4], [0.95, -0.4], [-0.95, -0.4], [-0.95, 0.4]]


def test_stopping_distance_numbers_of_the_design_document():
    assert round(derive.stopping_distance_m(1.0, 0.3, 0.3, 0.3), 2) == 2.27
    assert round(derive.stopping_distance_m(2.0, 0.3, 0.3, 0.3), 2) == 7.57


def test_zones_follow_the_motion_limits():
    # công thức vùng TĨNH cũ (khi tắt speed_guard)
    raw0 = raw_model(); raw0["safety"]["speed_guard"] = False
    data0, errors0, _ = schema.validate(raw0)
    assert not errors0
    z = derive.derive(data0)["zones"]
    assert 0.2 <= z["stop"]["front"] <= 0.3, "close to the 0.25 m used today"
    assert 2.0 <= z["slow"]["front"] <= 2.3 and z["slow"]["rear"] < z["slow"]["front"]
    assert z["stop"]["left"] == 0.1 and z["slow"]["left"] == 0.4
    raw = raw_model(); raw["safety"]["speed_guard"] = False; raw["motion"]["max_deceleration_mps2"] = 0.6
    data, errors, _ = schema.validate(raw)
    assert not errors
    assert derive.derive(data)["zones"]["slow"]["front"] < z["slow"]["front"], "better brakes -> smaller zone"


def test_speed_guard_zones_and_ceiling_425():
    r = loader.resolve("BUSAN_AMR_01", REAL_CONFIG)
    d = r.derived
    assert d["speed_guard"]["enabled"] and d["speed_guard"]["decel_mps2"] == 0.3
    assert abs(d["zones"]["slow"]["front"] - (d["zones"]["stop"]["front"] + 0.6)) < 2e-3, "vùng chậm tĩnh = đệm"
    assert d["speed_ceiling_mps"] == 1.0, "BUSAN: max 1.0 < trần 1.22"
    assert 1.2 < loader.resolve("TBD_AMR_01_RSA", REAL_CONFIG).derived["speed_ceiling_mps"] < 1.23, "TBD: 0.3 m/s², tầm 3 m"
    raw = raw_model(); raw["motion"].update(max_linear_velocity_mps=2.0, max_deceleration_mps2=1.0)
    data, errors, _ = schema.validate(raw)
    assert not errors and derive.derive(data)["speed_ceiling_mps"] == 2.0


def test_a_zone_that_cannot_be_shown_is_clamped_and_explained():
    raw = raw_model(); raw["motion"].update(max_linear_velocity_mps=2.0, cruise_velocity_mps=1.0)
    raw["safety"]["speed_guard"] = False
    data, errors, _ = schema.validate(raw)
    d = derive.derive(data)
    assert d["zones"]["slow"]["front"] == derive.ZONE_LIMIT_M and d["notes"] and "3.0" in d["notes"][0]


def test_manual_zones_when_not_derived():
    raw = raw_model(); raw["safety"]["zones_from_motion"] = False
    data, errors, warnings = schema.validate(raw)
    assert not errors and any("nhập tay" in w for w in warnings)
    assert derive.derive(data)["zones"]["slow"]["front"] == 1.0


# ---------------------------------------------------------------- generators (the acceptance test of phase 1)
def _gen(root, robot="BUSAN_AMR_01"):
    out = tempfile.mkdtemp()
    base = os.path.join(out, "nav2_base.yaml"); open(base, "w").write(NAV2_FIXTURE)
    r = loader.resolve(robot, root)
    return r, generate_all(r, os.path.join(out, "gen"), nav2_base=base, safety_base=None), os.path.join(out, "gen")


def test_all_files_are_generated_with_a_manifest():
    r, m, out = _gen(REAL_CONFIG)
    for f in ("nav2_params.yaml", "robot_profile.json", "safety_monitor.yaml", "hardware.yaml", "agv_params.xacro",
              "xacro_args.txt", "resolved_config.yaml", "manifest.json"):
        assert os.path.exists(os.path.join(out, f)), f
    man = json.load(open(os.path.join(out, "manifest.json")))
    assert man["config_hash"] == r.config_hash and man["robot"] == "BUSAN_AMR_01" and "nav2_params.yaml" in man["files"]
    assert m["report"]["nav2"]["skipped"] == [], m["report"]["nav2"]
    assert open(os.path.join(out, "nav2_params.yaml")).read().startswith("# GENERATED")


def test_change_the_length_in_ONE_place_and_everything_follows():
    root = tmp_root()
    r1, _, out1 = _gen(root)
    path = os.path.join(root, "robots", "BUSAN_AMR_01.yaml")
    open(path, "a").write("  length_m: 2.4\n")                 # the only edit
    r2, m2, out2 = _gen(root)
    nav = yaml.safe_load(open(os.path.join(out2, "nav2_params.yaml")))
    fp = yaml.safe_load(nav["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"])
    assert fp[0][0] == 1.25 and fp[2][0] == -1.25, fp           # Nav2 footprint (2.4/2 + 0.05)
    assert nav["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"] == \
        nav["local_costmap"]["local_costmap"]["ros__parameters"]["footprint"]
    prof = json.load(open(os.path.join(out2, "robot_profile.json")))["profiles"]["BUSAN_AMR_01"]
    assert prof["length_m"] == 2.4                               # safety_monitor + HMI profile
    assert "length:=2.4" in open(os.path.join(out2, "xacro_args.txt")).read()          # URDF
    assert 'name="agv_length" value="2.4"' in open(os.path.join(out2, "agv_params.xacro")).read()
    assert r1.config_hash != r2.config_hash
    assert prof["slow"] == json.load(open(os.path.join(out1, "robot_profile.json")))["profiles"]["BUSAN_AMR_01"]["slow"], \
        "the zones are measured from the body edge, so they do not change with the length"


def test_slower_brakes_make_every_output_follow():
    root = tmp_root()
    path = os.path.join(root, "robots", "BUSAN_AMR_01.yaml")
    open(path, "a").write("motion:\n  max_deceleration_mps2: 0.5\n  max_acceleration_mps2: 0.5\n")
    r, _, out = _gen(root)
    nav = yaml.safe_load(open(os.path.join(out, "nav2_params.yaml")))
    assert nav["velocity_smoother"]["ros__parameters"]["max_decel"] == [-0.5, 0.0, -1.0]
    assert nav["velocity_smoother"]["ros__parameters"]["max_accel"] == [0.5, 0.0, 1.0]
    prof = json.load(open(os.path.join(out, "robot_profile.json")))["profiles"]["BUSAN_AMR_01"]
    assert prof["slow"]["front"] == r.derived["zones"]["slow"]["front"] < 2.0


def test_nav2_values_come_from_the_config_and_unknown_keys_are_reported_not_invented():
    root = tmp_root()
    out = tempfile.mkdtemp()
    base = os.path.join(out, "b.yaml"); open(base, "w").write("controller_server:\n  ros__parameters:\n    controller_frequency: 5.0\n")
    m = generate_all(loader.resolve("BUSAN_AMR_01", root), os.path.join(out, "g"), nav2_base=base, safety_base=None)
    nav = yaml.safe_load(open(os.path.join(out, "g", "nav2_params.yaml")))
    assert nav["controller_server"]["ros__parameters"] == {"controller_frequency": 20.0}, "nothing was invented"
    assert "velocity_smoother/ros__parameters/max_velocity" in m["report"]["nav2"]["skipped"]


def test_driver_parameters_and_sim():
    _, _, out = _gen(REAL_CONFIG)
    hw = yaml.safe_load(open(os.path.join(out, "hardware.yaml")))["keya_driver_bridge"]["ros__parameters"]
    assert hw["wheel_radius"] == 0.1 and hw["wheel_separation"] == 0.5 and hw["max_wheel_speed"] == 1.2
    _, _, out2 = _gen(REAL_CONFIG, "BUSAN_AMR_SIM")
    assert not os.path.exists(os.path.join(out2, "hardware.yaml")), "Gazebo owns the wheels in simulation"


def test_generated_profile_has_the_two_lidars_for_the_safety_node():
    _, _, out = _gen(REAL_CONFIG)
    p = json.load(open(os.path.join(out, "robot_profile.json")))["profiles"]["BUSAN_AMR_01"]
    assert p["lidar2_yaw_deg"] == 180.0 and p["lidar1_topic"] == "/front_lidar/scan" and p["lidar_mode"] == "merged"


# ---------------------------------------------------------------- command line
def test_cli():
    root = tmp_root()
    assert cli.main(["--config-root", root, "validate", "BUSAN_AMR_01"]) == 0
    assert cli.main(["--config-root", root, "validate", "NO_SUCH_ROBOT"]) == 1
    assert cli.main(["--config-root", root, "list"]) == 0
    assert cli.main(["--config-root", root, "diff", "BUSAN_AMR_01", "BUSAN_AMR_SIM"]) == 0
    out = tempfile.mkdtemp()
    base = os.path.join(out, "n.yaml"); open(base, "w").write(NAV2_FIXTURE)
    assert cli.main(["--config-root", root, "generate", "BUSAN_AMR_01", "--out", os.path.join(out, "g"), "--nav2-base", base]) == 0
    assert os.path.exists(os.path.join(out, "g", "manifest.json"))


# ---------------------------------------------------------------- phase 2: diagnostics / control files
def _gen_mux(root=None):
    root = root or REAL_CONFIG
    out = tempfile.mkdtemp()
    base = os.path.join(out, "nav2_base.yaml"); open(base, "w").write(NAV2_FIXTURE + "collision_monitor:\n  ros__parameters:\n    cmd_vel_out_topic: cmd_vel\n")
    r = loader.resolve("BUSAN_AMR_SIM_MUX", root)
    return r, generate_all(r, os.path.join(out, "g"), nav2_base=base, safety_base=None), os.path.join(out, "g")


def test_phase2_files_are_generated():
    r, m, out = _gen_mux()
    for f in ("watchdogs.yaml", "comm_rules.yaml", "error_manager.yaml", "comm_health.yaml", "battery_monitor.yaml", "mode_manager.yaml"):
        assert os.path.exists(os.path.join(out, f)) and f in m["files"], f


def test_watchdogs_follow_the_sensors_and_the_mux():
    _, _, out = _gen_mux()
    w = yaml.safe_load(open(os.path.join(out, "watchdogs.yaml")))["watchdogs"]
    by = {x["name"]: x for x in w}
    assert by["front_lidar"]["code"] == "E001" and by["rear_lidar"]["code"] == "E002" and by["front_lidar"]["topic"] == "/front_lidar/scan"
    assert by["mode_manager"]["code"] == "E019" and by["safety_monitor"]["topic"] == "/safety_state"
    _, _, out2 = _gen(REAL_CONFIG)                                                   # mux off: no E019 watchdogs
    names = [x["name"] for x in yaml.safe_load(open(os.path.join(out2, "watchdogs.yaml")))["watchdogs"]]
    assert "mode_manager" not in names and "front_lidar" in names
    root = tmp_root()
    open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write(
        "sensors:\n  rear_lidar:\n    enabled: false\n    required_for_safety: false\nsafety:\n  lidar_mode: merged\n")
    _, _, out3 = _gen(root)
    names = [x["name"] for x in yaml.safe_load(open(os.path.join(out3, "watchdogs.yaml")))["watchdogs"]]
    assert "rear_lidar" not in names, "a lidar that is not fitted is not watched"


def test_nav2_publishes_to_the_mux_only_when_the_mux_is_on():
    _, _, out = _gen_mux()
    nav = yaml.safe_load(open(os.path.join(out, "nav2_params.yaml")))
    assert nav["collision_monitor"]["ros__parameters"]["cmd_vel_out_topic"] == "/cmd_vel_auto"
    _, _, out2 = _gen(REAL_CONFIG)
    nav2 = yaml.safe_load(open(os.path.join(out2, "nav2_params.yaml")))
    assert "collision_monitor" not in nav2, "mux off: nothing about the collision monitor is touched"


def test_mode_manager_parameters_come_from_motion_and_topics():
    r, _, out = _gen_mux()
    p = yaml.safe_load(open(os.path.join(out, "mode_manager.yaml")))["mode_manager"]["ros__parameters"]
    assert p["max_linear_mps"] == 1.0 and p["max_reverse_mps"] == 0.5 and p["max_angular_rps"] == 0.8
    assert (p["nav_topic"], p["teleop_topic"], p["out_topic"]) == ("/cmd_vel_auto", "/cmd_vel_teleop", "/cmd_vel")
    bm = yaml.safe_load(open(os.path.join(out, "battery_monitor.yaml")))["battery_monitor"]["ros__parameters"]
    assert bm["low_pct"] == 20 and bm["critical_pct"] == 10 and bm["nominal_voltage_v"] == 25.6
    em = yaml.safe_load(open(os.path.join(out, "error_manager.yaml")))["error_manager"]["ros__parameters"]
    assert em["watchdogs_file"] == os.path.join(out, "watchdogs.yaml") and em["log_path"] == "~/.agv/errors.db"


def test_mux_topic_must_not_be_a_nav2_internal_topic():
    """4.32: collision_monitor phát ra /cmd_vel_nav là phát ngược vào đầu vào của velocity_smoother -> xe không dừng ở đích."""
    for bad in ("/cmd_vel_nav", "/cmd_vel_smoothed"):
        root = tmp_root()
        open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write(
            f"control:\n  use_cmd_vel_mux: true\ntopics:\n  cmd_vel_nav: {bad}\n")
        try:
            loader.resolve("BUSAN_AMR_01", root); raise AssertionError(bad)
        except loader.ConfigError as exc:
            assert "Nav2" in "\n".join(exc.errors)


def test_gear_ratio_reaches_the_keya_node_and_limits_speed():
    """4.33: tỉ số truyền khai báo một chỗ; tốc độ chạy vượt khả năng motor + hộp số thì từ chối."""
    def res(extra):
        root = tmp_root()
        open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write(extra)
        return loader.resolve("BUSAN_AMR_01", root)
    from agv_config.generators import drivers
    r = res("drive: {gear_ratio: 10, right_reversed: true}\nmotion: {cruise_velocity_mps: 0.8}\n")
    p = yaml.safe_load(drivers.build(r))["keya_driver_bridge"]["ros__parameters"]
    assert p["gear_ratio"] == 10 and p["motor2_command_sign"] == p["motor2_encoder_sign"] == -1.0 and p["motor1_command_sign"] == 1.0
    assert "gear_ratio" not in yaml.safe_load(drivers.build(res("")))["keya_driver_bridge"]["ros__parameters"]
    try:
        res("drive: {gear_ratio: 25}\nmotion: {cruise_velocity_mps: 0.8}\n"); raise AssertionError("1:25 không chạy nổi 0,8 m/s")
    except loader.ConfigError as exc:
        assert "hộp số" in "\n".join(exc.errors)


def test_lidar_pose_matches_the_robot_model():
    """4.33: vị trí lidar trong cấu hình phải khớp URDF đang dùng (trước trái, sau phải)."""
    import re
    urdf = os.path.join(os.path.dirname(PKG), "mec_mobile_description", "urdf", "robots", "robot_3d_agv.urdf.xacro")
    if not os.path.exists(urdf):
        urdf = os.path.join(os.path.dirname(os.path.dirname(PKG)), "src", "mec_mobile_description", "urdf", "robots", "robot_3d_agv.urdf.xacro")
    if not os.path.exists(urdf):
        return
    text, sen = open(urdf, encoding="utf-8").read(), loader.resolve("TBD_AMR_01_RSA", REAL_CONFIG).data["sensors"]
    for name in ("front_lidar", "rear_lidar"):
        blk = text[text.index(f'lidar_name="{name}"'):][:300]
        g = lambda k: float(re.search(rf'\b{k}="([-0-9.]+)"', blk).group(1))
        assert abs(g("x") - sen[name]["x_m"]) < 0.005 and abs(g("y") - sen[name]["y_m"]) < 0.005
        assert abs(math.remainder(g("yaw") - math.radians(sen[name]["yaw_deg"]), 2 * math.pi)) < 0.02


def test_mux_topics_must_not_loop():
    root = tmp_root()
    open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write("control:\n  use_cmd_vel_mux: true\ntopics:\n  cmd_vel_nav: /cmd_vel\n")
    try:
        loader.resolve("BUSAN_AMR_01", root); raise AssertionError
    except loader.ConfigError as exc:
        assert "cmd_vel_out" in "\n".join(exc.errors)


def test_comm_rules_follow_the_enabled_adapters():
    root = tmp_root()
    open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write("comm:\n  mqtt: {enabled: true}\n  can: {enabled: true}\n")
    _, _, out = _gen(root)
    c = yaml.safe_load(open(os.path.join(out, "comm_rules.yaml")))
    assert {(x["link"], x["code"]) for x in c["rules"]} == {("mqtt", "E015"), ("can:keya", "E009"), ("can:bus*", "E011")}
    assert set(c["expected_links"]) == {"mqtt", "can:keya"}
    _, _, out2 = _gen(REAL_CONFIG)
    assert yaml.safe_load(open(os.path.join(out2, "comm_rules.yaml")))["rules"] == []


def test_generated_files_are_accepted_by_the_nodes_that_read_them():
    """Cross-package check: every generated key is declared by its node, and the rule files load in the cores."""
    root = os.path.dirname(os.path.dirname(PKG))
    diag, ctl = os.path.join(root, "src", "agv_diagnostics"), os.path.join(root, "src", "agv_control")
    if not (os.path.isdir(diag) and os.path.isdir(ctl)):
        return                                                    # the sibling packages are not next to this one
    sys.path[:0] = [diag, ctl, os.path.join(diag, "test")]
    import mock_ros as R
    R.install()
    from rclpy.node import Node
    from agv_diagnostics import battery_monitor_node, comm_health_node, comm_core, error_manager_node, watchdog_core
    from agv_control import mode_manager_node
    _, _, out = _gen(REAL_CONFIG)
    open(os.path.join(out, "x"), "w").close()
    for fname, node_key, builder in (("error_manager.yaml", "error_manager", error_manager_node),
                                     ("comm_health.yaml", "comm_health", comm_health_node),
                                     ("battery_monitor.yaml", "battery_monitor", battery_monitor_node),
                                     ("mode_manager.yaml", "mode_manager", mode_manager_node)):
        params = yaml.safe_load(open(os.path.join(out, fname)))[node_key]["ros__parameters"]
        Node.sim_time, Node.overrides = 0.0, params
        node = builder.build_node_class()()
        unknown = set(params) - set(node.params)
        assert not unknown, f"{fname}: the node {node_key} does not declare {sorted(unknown)}"
    watchdog_core.rules_from_list(yaml.safe_load(open(os.path.join(out, "watchdogs.yaml")))["watchdogs"])
    cfg = yaml.safe_load(open(os.path.join(out, "comm_rules.yaml")))
    comm_core.rules_from_list(cfg["rules"])



# ---------------------------------------------------------------- phase 3: gateway
def test_gateway_yaml_follows_the_motion_limits_and_the_config():
    r, _, out = _gen_mux()
    g = yaml.safe_load(open(os.path.join(out, "gateway.yaml")))["agv_gateway"]["ros__parameters"]
    m = yaml.safe_load(open(os.path.join(out, "mode_manager.yaml")))["mode_manager"]["ros__parameters"]
    assert (g["max_linear_mps"], g["max_reverse_mps"], g["max_angular_rps"]) == (m["max_linear_mps"], m["max_reverse_mps"], m["max_angular_rps"]), \
        "the gateway clamps with the same limits as the mode manager"
    assert g["teleop_topic"] == m["teleop_topic"] == "/cmd_vel_teleop", "what the gateway publishes is what the mux listens to"
    assert g["robot_name"] == "BUSAN_AMR_SIM_MUX" and g["port"] == 8080 and g["allow_origins"] == [""] and g["teleop_timeout_s"] == m["teleop_timeout_s"]


def test_gateway_options_are_validated_and_the_missing_mux_is_flagged():
    root = tmp_root()
    open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "a").write("gateway:\n  port: 80\n  allow_origins: 'http://a, http://b'\n")
    try:
        loader.resolve("BUSAN_AMR_01", root); raise AssertionError("port 80 is below 1024")
    except loader.ConfigError as exc:
        assert "gateway.port" in "\n".join(exc.errors)
    open(os.path.join(root, "robots", "BUSAN_AMR_01.yaml"), "w").write(
        "model: BUSAN_AMR\nconfig_version: 0.1.0\ncomm:\n  gateway: {enabled: true}\ngateway:\n  allow_origins: 'http://a, http://b'\n")
    r = loader.resolve("BUSAN_AMR_01", root)
    assert any("use_cmd_vel_mux" in w for w in r.warnings), "gateway without the mux: the web joystick would drive nothing"
    _, _, out = _gen(root)
    g = yaml.safe_load(open(os.path.join(out, "gateway.yaml")))["agv_gateway"]["ros__parameters"]
    assert g["allow_origins"] == ["http://a", "http://b"]


def test_gateway_yaml_is_accepted_by_the_gateway_node():
    root = os.path.dirname(os.path.dirname(PKG))
    gw = os.path.join(root, "src", "agv_gateway")
    if not os.path.isdir(gw):
        return
    sys.path.insert(0, gw)
    try:
        from agv_gateway.gateway_node import DEFAULTS
    except ImportError:
        return                                                       # fastapi is not installed on this machine
    _, _, out = _gen_mux()
    params = yaml.safe_load(open(os.path.join(out, "gateway.yaml")))["agv_gateway"]["ros__parameters"]
    assert not set(params) - set(DEFAULTS), sorted(set(params) - set(DEFAULTS))
    assert not set(DEFAULTS) - set(params), "every parameter of the node is set by the config: " + str(sorted(set(DEFAULTS) - set(params)))


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                # noqa: BLE001
                failed += 1; print("FAIL", name, "->", repr(exc)[:300])
    sys.exit(1 if failed else 0)


