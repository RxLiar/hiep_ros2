import json, os, sys, types
HERE = os.path.dirname(__file__)
sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, os.path.join(HERE, "../../agv_executive/test"))
from agv_comm_mqtt.acs_link_core import AcsLinkTracker


def test_tracker_rules():
    t = AcsLinkTracker(timeout_s=15)
    assert t.status(0)["reason"] == "broker_down" and t.status(0)["state"] == "lost"
    t.on_broker(True, 10)
    assert t.status(11) == {"state": "online", "reason": "ok_no_hb_expected", "broker": True, "hb_age_s": None}
    t.on_heartbeat(12); assert t.status(20)["state"] == "online" and t.status(20)["hb_age_s"] == 8.0
    s = t.status(40); assert s["state"] == "lost" and s["reason"] == "hb_timeout"   # broker còn nhưng ACS im lặng
    t.on_broker(False, 41); t.on_broker(True, 50)
    assert t.status(51)["state"] == "lost"                                         # nối lại broker vẫn phải có heartbeat mới
    t.on_heartbeat(52); assert t.status(53)["state"] == "online"


def test_tracker_required_mode():
    t = AcsLinkTracker(timeout_s=10, required=True)
    t.on_broker(True, 0)
    assert t.status(5)["state"] == "online" and t.status(5)["reason"] == "waiting_first_hb"
    assert t.status(11) == {"state": "lost", "reason": "hb_missing", "broker": True, "hb_age_s": None}


def _install_mocks():
    import mock_exec_ros as M
    M.install()
    make = M.make
    sys.modules["geometry_msgs.msg"].PoseWithCovarianceStamped = make("PWCS")
    sys.modules["geometry_msgs.msg"].Twist = make("Twist")
    sys.modules["nav_msgs"] = types.ModuleType("nav_msgs"); sys.modules["nav_msgs.msg"] = types.ModuleType("nav_msgs.msg")
    sys.modules["nav_msgs.msg"].Odometry = make("Odometry")
    sys.modules["sensor_msgs"] = types.ModuleType("sensor_msgs"); sys.modules["sensor_msgs.msg"] = types.ModuleType("sensor_msgs.msg")
    sys.modules["sensor_msgs.msg"].BatteryState = make("BatteryState", dict(POWER_SUPPLY_STATUS_CHARGING=1))
    cl = make("CommLink", dict(STATE_UNKNOWN=0, STATE_CONNECTED=1, STATE_DEGRADED=2, STATE_DISCONNECTED=3),
              name="", protocol="", state=0, last_rx_age_s=-1.0, rx_count=0, tx_count=0, error_count=0, latency_ms=-1.0,
              last_error_code="", detail="")
    ev = make("ErrorEvent", dict(CLASS_WARNING=0, CLASS_STOP=1, CLASS_SAFETY=2, STATE_WAITING_ACK=3))
    msgmod = sys.modules["agv_interfaces.msg"]
    for n, c in (("ActiveErrors", make("ActiveErrors")), ("CommLink", cl), ("ConfigInfo", make("ConfigInfo")),
                 ("ErrorEvent", ev), ("PioState", make("PioState")), ("PlcIoState", make("PlcIoState"))):
        setattr(msgmod, n, c)
    msgmod.ModeState = make("ModeState", dict(MODE_AUTO=0, MODE_MANUAL=1, MODE_MAINTENANCE=2, MODE_FAULT=3, MODE_ESTOP=4,
                                              AUTHORITY_NONE=0, AUTHORITY_LOCAL_HMI=1, AUTHORITY_ACS_AUTO=2), mode=1, dispatch_authority=1)
    return M


class FakeClient:
    def __init__(self): self.published = []
    def publish(self, topic, payload, qos=0, retain=False): self.published.append((topic, payload, qos))
    def subscribe(self, subs): self.subs = subs


def test_bridge_publishes_acs_link_and_forwards_history():
    M = _install_mocks()
    from agv_comm_mqtt import mqtt_bridge_node as B
    import time as _t
    clock = {"t": 100.0}
    B.time = types.SimpleNamespace(monotonic=lambda: clock["t"], time=_t.time)
    M.Node.overrides = {"robot_id": "R1", "acs_heartbeat_timeout_s": 15.0}
    B.MqttBridgeNode._setup_mqtt = lambda self, *a, **k: None           # không mở socket
    n = B.MqttBridgeNode()
    n._client = FakeClient()
    link = lambda: json.loads(n.pubs["/agv/acs/link"].sent[-1].data)
    comm = lambda: n.pubs["/agv/comm/link"].sent[-1]

    n._publish_health(); assert link()["state"] == "lost" and comm().state == 3 and comm().last_error_code == "E015"
    n._mqtt_connected = True; n._on_mqtt_connect(n._client, None, None, 0)
    n._publish_health(); assert link()["state"] == "online" and comm().state == 1 and comm().last_error_code == ""
    assert (n.topic_acs_hb, 0) in n._client.subs
    msg = types.SimpleNamespace(topic=n.topic_acs_hb, payload=b"{}")
    clock["t"] += 5; n._on_mqtt_message(None, None, msg)
    clock["t"] += 10; n._publish_health(); assert link()["state"] == "online"
    clock["t"] += 10; n._publish_health()
    assert link()["state"] == "lost" and link()["reason"] == "hb_timeout"          # broker còn, ACS im lặng
    assert comm().state == 3 and comm().last_error_code == "E015"
    assert n.pubs["/agv/heartbeat/agv_comm_mqtt"].sent[-1].state == 1                 # DEGRADED
    assert n.pubs["/agv/acs/order_raw"].sent == []                                    # heartbeat không bị chuyển thành order
    # lịch sử order được đẩy lên ACS (khi đổi và mỗi lần nối lại)
    hist = json.dumps({"robot_id": "R1", "orders": [{"order_id": "A9", "state": "COMPLETED"}]})
    n._client.published.clear()
    n.subs["/agv/mission/history"](M.String(data=hist))
    assert n._client.published == [(f"acs/v1/R1/history", hist, 1)]
    n._client.published.clear(); n._on_mqtt_connect(n._client, None, None, 0)
    assert any(t == "acs/v1/R1/history" for t, _, _ in n._client.published)
    # trạng thái tự chủ đi kèm state gửi ACS
    n.subs["/agv/standalone/status"](M.String(data=json.dumps({"failover": "AUTONOMOUS", "running": True})))
    n._client.published.clear(); n._publish_state()
    st = json.loads(n._client.published[0][1]); assert st["autonomy"]["failover"] == "AUTONOMOUS"


if __name__ == "__main__":
    for name, fn in list(globals().items()):
        if name.startswith("test_"):
            fn(); print("ok  ", name)
