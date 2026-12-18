"""RosBridge with a fake rclpy: topics in, state out, commands out, services called.   python3 test/test_ros_bridge.py"""
import json
import math
import os
import sys
import tempfile
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import mock_ros as R                                                          # noqa: E402
R.install()
from rclpy.node import Node                                                   # noqa: E402
from agv_gateway import pngmap                                                # noqa: E402
from agv_gateway.ros_bridge import RosBridge                                  # noqa: E402


def make(**kw):
    Node.sim_time, Node.service_handlers = 0.0, {}
    node = Node("agv_gateway")
    return node, RosBridge(node, robot="BUSAN_AMR_01", **kw)


def err(code, cls=1, state=0, blocks=3, detail="", source="watchdog"):
    return R.ErrorEvent(code=code, error_class=cls, state=state, blocks=blocks, detail=detail, source=source, occurrences=1)


def test_without_a_mode_manager_the_bridge_says_so():
    node, b = make()
    s = b.snapshot()
    assert not b.connected() and s["mode"]["name"] == "UNKNOWN" and s["mode"]["value"] == -1 and "mode_manager" in s["mode"]["reason"]
    assert s["pose"] is None and s["battery"] == {"percent": None, "voltage": None} and s["safety"]["state"] is None and s["map_version"] == ""
    node.subs["/agv/mode"](R.ModeState(mode=1, requested_mode=1, transition_allowed=True, blocking_errors=[]))
    s = b.snapshot()
    assert b.connected() and s["mode"]["name"] == "MANUAL" and s["mode"]["transition_allowed"] is True
    node.subs["/agv/mode"](R.ModeState(mode=3, requested_mode=0, transition_allowed=True, blocking_errors=["E001"], reason="x"))
    s = b.snapshot()
    assert s["mode"]["name"] == "FAULT" and s["mode"]["requested"] == "AUTO" and s["mode"]["blocking"] == ["E001"]
    b._mode_at = time.monotonic() - 10
    s = b.snapshot()
    assert not b.connected() and s["mode"]["name"] == "UNKNOWN" and "không phản hồi" in s["mode"]["reason"], "the mode manager went silent"


def test_errors_events_comm_config():
    node, b = make()
    node.subs["/agv/errors/active"](R.ActiveErrors(errors=[err("E001", detail="lidar silent"), err("E009", 1, 3, 3)]))
    s = b.snapshot()
    assert s["errors"]["count"] == 2 and s["errors"]["active"][0]["code"] == "E001" and s["errors"]["active"][0]["class_name"] == "stop"
    assert s["errors"]["active"][1]["state"] == 3 and s["errors"]["active"][0]["blocks"] == 3
    node.subs["/agv/errors/event"](err("E001", detail="first"))
    node.subs["/agv/errors/event"](err("E004", 0, 0, 0, "second"))
    last, evs = b.events_since(0)
    assert last == 2 and [e["code"] for e in evs] == ["E001", "E004"] and evs[0]["id"] == 1 and evs[0]["error_class"] == 1
    assert b.events_since(1)[1][0]["code"] == "E004" and b.events_since(2) == (2, [])
    node.subs["/agv/comm/health"](R.CommHealth(links=[R.CommLink(name="can:keya", protocol="can", state=3, last_rx_age_s=-1.0, last_error_code="E009")]))
    assert b.snapshot()["comm"][0]["name"] == "can:keya" and b.snapshot()["comm"][0]["state"] == 3
    node.subs["/agv/config_info"](R.ConfigInfo(model="BUSAN_AMR", robot_name="BUSAN_AMR_01", config_version="0.1.0", config_hash="abc123", sources_verified=False))
    c = b.snapshot()["config"]
    assert c["config_hash"] == "abc123" and c["verified"] is False and b.snapshot()["robot"] == "BUSAN_AMR_01"
    # the snapshot is a copy: changing it never changes the bridge
    snap = b.snapshot(); snap["errors"]["active"].clear(); snap["comm"].clear()
    assert b.snapshot()["errors"]["count"] == 2 and len(b.snapshot()["comm"]) == 1


def test_battery_safety_odometry_pose():
    node, b = make()
    node.subs["/agv/battery"](R.BatteryState(voltage=25.4, percentage=0.823))
    assert b.snapshot()["battery"] == {"percent": 82.3, "voltage": 25.4}
    node.subs["/agv/battery"](R.BatteryState())                                       # NaN = unknown, never an invented 0
    assert b.snapshot()["battery"] == {"percent": None, "voltage": None}
    node.subs["/safety_state"](R.String(data="not json"))
    assert b.snapshot()["safety"]["state"] is None
    node.subs["/safety_state"](R.String(data=json.dumps({"state": "slow", "override": ["hmi"], "override_denied": False, "nearest_m": 0.9})))
    assert b.snapshot()["safety"] == {"state": "slow", "override": ["hmi"], "override_denied": False, "nearest_m": 0.9}
    node.subs["/safety_state"](R.String(data=json.dumps({"state": "ok", "nearest_m": None})))
    assert b.snapshot()["safety"]["nearest_m"] is None
    b._safety_at = time.monotonic() - 10
    assert b.snapshot()["safety"]["state"] is None, "a safety node that went silent is not shown as ok"
    o = R.Odometry(); o.twist.twist.linear.x, o.twist.twist.angular.z = 0.4567, -0.1234
    node.subs["/odometry/filtered"](o)
    assert b.snapshot()["speed"] == {"linear": 0.457, "angular": -0.123}
    pose = R.PoseWithCovarianceStamped(); pose.header.frame_id = "map"
    pose.pose.pose.position.x, pose.pose.pose.position.y = 1.5, -2.25
    theta = 1.0; pose.pose.pose.orientation.z, pose.pose.pose.orientation.w = math.sin(theta / 2), math.cos(theta / 2)
    node.subs["/amcl_pose"](pose)
    p = b.snapshot()["pose"]
    assert (p["x"], p["y"], p["frame"]) == (1.5, -2.25, "map") and abs(p["yaw"] - 1.0) < 1e-3


def test_map_becomes_a_png_once_per_change():
    node, b = make()
    assert b.map_png() is None
    g = R.OccupancyGrid(); g.info.width, g.info.height, g.info.resolution = 4, 3, 0.05
    g.info.origin.position.x, g.info.origin.position.y = -1.0, -0.5
    g.data = [0, 100, -1, 50] * 3
    node.subs["/map"](g)
    png, meta = b.map_png()
    assert png[:8] == b"\x89PNG\r\n\x1a\n" and pngmap.decode_png_gray(png)[:2] == (4, 3)
    assert (meta["resolution"], meta["origin_x"], meta["origin_y"], meta["width"], meta["height"]) == (0.05, -1.0, -0.5, 4, 3)
    v1 = meta["version"]; assert b.snapshot()["map_version"] == v1
    node.subs["/map"](g)
    assert b.map_png()[0] is png, "the same map is not converted again"
    g.data = [100] * 12
    node.subs["/map"](g)
    assert b.map_png()[1]["version"] != v1 and b.snapshot()["map_version"] == b.map_png()[1]["version"]
    bad = R.OccupancyGrid(); bad.info.width, bad.info.height = 4, 3; bad.data = [0, 0]
    node.subs["/map"](bad)
    assert b.map_png()[1]["version"] != v1 and any("map" in line for _, line in node.get_logger().lines), "a bad map is ignored with a warning"


def test_commands_to_the_robot():
    node, b = make(teleop_topic="/cmd_vel_teleop")
    b.publish_teleop(0.5, -0.2)
    t = node.pubs["/cmd_vel_teleop"].sent[-1]
    assert (t.linear.x, t.angular.z) == (0.5, -0.2)
    b.publish_override(True)
    assert json.loads(node.pubs["/safety_override"].sent[-1].data) == {"id": "gateway_teleop", "active": True, "ttl": 1.0}
    seen = {}
    def mode_handler(req):
        seen["mode"] = (req.mode, req.requested_by)
        res = R.SetMode.Response(); res.accepted, res.reason = req.mode != 0, "" if req.mode != 0 else "robot đang chuyển động"
        return res
    Node.service_handlers["/agv/mode/set"] = mode_handler
    node2, b2 = make()
    Node.service_handlers["/agv/mode/set"] = mode_handler
    b2._mode_cli.handler = mode_handler
    assert b2.set_mode(1, "operator:an") == (True, "") and seen["mode"] == (1, "operator:an")
    assert b2.set_mode(0, "operator:an") == (False, "robot đang chuyển động")


def test_services_that_are_not_running_are_reported_not_ignored():
    node, b = make()
    ok, why = b.set_mode(0, "operator:an"); assert not ok and "mode_manager" in why
    ok, why = b.soft_estop(True, "operator:an"); assert not ok and "E-stop cứng" in why, "the user must know the soft E-stop did NOT work"
    ok, why = b.ack_error("E001", "operator:an"); assert not ok and "error_manager" in why
    got = {}
    def estop(req):
        got["estop"] = (req.engage, req.requested_by); r = R.SoftEstop.Response(); r.accepted = True; return r
    def ack(req):
        got["ack"] = (req.code, req.operator_name); r = R.AcknowledgeError.Response(); r.accepted, r.reason = False, "cần reset tại xe"; return r
    b._estop_cli.handler, b._ack_cli.handler = estop, ack
    assert b.soft_estop(True, "viewer:vera") == (True, "") and got["estop"] == (True, "viewer:vera")
    assert b.ack_error("E005", "operator:an") == (False, "cần reset tại xe") and got["ack"] == ("E005", "operator:an")


def test_catalog_and_history_come_from_agv_diagnostics_when_it_is_there():
    diag = os.path.join(os.path.dirname(os.path.dirname(HERE)), "agv_diagnostics")
    if not os.path.isdir(diag):
        return
    sys.path.insert(0, diag)
    from agv_diagnostics.catalog import load_catalog
    from agv_diagnostics.error_core import Event
    from agv_diagnostics.error_log import ErrorLog
    log = ErrorLog(os.path.join(tempfile.mkdtemp(), "e.db"))
    log.record(Event(0, "E001", 1, 0, 3, "watchdog", "lidar silent", "", 1, {"config_hash": "h"}))
    node, b = make(catalog=load_catalog(), error_log=log)
    e = b.catalog_entry("E001", "en")
    assert e["name"] == "Front LiDAR communication lost" and e["class"] == "stop" and e["fix"] and e["blocks"] == ["auto", "manual"]
    assert b.catalog_entry("E001", "ko")["name"] != e["name"] and b.catalog_entry("E999", "vi") is None
    rows = b.recent_errors(10)
    assert rows[0]["code"] == "E001" and rows[0]["detail"] == "lidar silent" and rows[0]["ts_iso"].startswith("20")
    assert make()[1].recent_errors(5) == [] and make()[1].catalog_entry("E001", "vi") is None


if __name__ == "__main__":
    failed = 0
    for name, fn in list(globals().items()):
        if name.startswith("test_") and callable(fn):
            try:
                fn(); print("ok  ", name)
            except Exception as exc:                                  # noqa: BLE001
                import traceback; failed += 1; print("FAIL", name, "->", repr(exc)[:400]); traceback.print_exc(limit=4)
    sys.exit(1 if failed else 0)
