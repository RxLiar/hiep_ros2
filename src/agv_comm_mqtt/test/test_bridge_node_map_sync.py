"""4.18 — hook đồng bộ map trong MqttBridgeNode, chạy với rclpy/paho GIẢ (không cần ROS, không cần broker).

Kiểm: subscribe thêm topic map khi nối broker, catalog retained, chuyển tin maps/* sang RobotMapSync,
state.pose.map_id lấy từ /fleet/map_context (thay cho param cố định), thêm floor_id khi ACS đã gán tầng.
"""
import copy
import importlib
import json
import sys
import tempfile
import types
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
sys.path.insert(0, str(HERE.parent.parent / "agv_fleet"))


def _make(_n, _consts=None, /, **fields):
    def __init__(self, **kw):
        for k, d in fields.items():
            setattr(self, k, d() if callable(d) else copy.copy(d))
        for k, v in kw.items():
            setattr(self, k, v)
    return type(_n, (), {"__init__": __init__, **(_consts or {})})


class _Obj:
    def __init__(self, **kw):
        self.__dict__.update(kw)


class _Pub:
    def __init__(self):
        self.sent = []

    def publish(self, m):
        self.sent.append(m)


class _Logger:
    def __getattr__(self, n):
        return lambda *a, **k: None


class _Node:
    overrides = {}

    def __init__(self, name):
        self.params, self.subs, self.pubs, self.timers = {}, {}, {}, []

    def declare_parameter(self, n, d=None):
        self.params[n] = _Node.overrides.get(n, d)

    def get_parameter(self, n):
        return _Obj(value=self.params[n])

    def create_subscription(self, t, topic, cb, qos):
        self.subs[topic] = cb

    def create_publisher(self, t, topic, qos):
        self.pubs[topic] = _Pub()
        return self.pubs[topic]

    def create_timer(self, p, cb):
        self.timers.append((p, cb))

    def get_logger(self):
        return _Logger()

    def get_clock(self):
        return _Obj(now=lambda: _Obj(to_msg=lambda: None))

    def destroy_node(self):
        pass


class FakeMqttClient:
    instances = []

    def __init__(self, *a, **k):
        self.published, self.subscribed = [], []
        FakeMqttClient.instances.append(self)

    def publish(self, topic, payload, qos=0, retain=False):
        self.published.append((topic, payload, qos, retain))

    def subscribe(self, subs):
        self.subscribed += list(subs)

    def __getattr__(self, n):                 # tls_set, will_set, connect_async, loop_start, ...
        return lambda *a, **k: None


def install_fakes():
    def mod(name, **attrs):
        m = types.ModuleType(name)
        m.__dict__.update(attrs)
        sys.modules[name] = m
        return m
    String = _make("String", data="")
    mod("rclpy", init=lambda *a, **k: None, spin=lambda *a, **k: None, shutdown=lambda *a, **k: None, ok=lambda: True)
    mod("rclpy.node", Node=_Node)
    mod("rclpy.qos", QoSProfile=lambda **k: _Obj(**k), ReliabilityPolicy=_Obj(RELIABLE=1),
        DurabilityPolicy=_Obj(TRANSIENT_LOCAL=1))
    mod("std_msgs")
    mod("std_msgs.msg", String=String)
    pos = _make("Pos", x=0.0, y=0.0, z=0.0)
    quat = _make("Quat", x=0.0, y=0.0, z=0.0, w=1.0)
    pose_in = _make("PoseIn", position=pos, orientation=quat)
    mod("geometry_msgs")
    mod("geometry_msgs.msg", Twist=_make("Twist"),
        PoseWithCovarianceStamped=_make("PWCS", pose=_make("PoseCov", pose=pose_in)))
    mod("nav_msgs")
    mod("nav_msgs.msg", Odometry=_make("Odometry"))
    mod("sensor_msgs")
    mod("sensor_msgs.msg", BatteryState=_make("BatteryState", {"POWER_SUPPLY_STATUS_CHARGING": 1}))
    consts = dict(MODE_AUTO=0, MODE_MANUAL=1, MODE_MAINTENANCE=2, MODE_FAULT=3, MODE_ESTOP=4,
                  AUTHORITY_NONE=0, AUTHORITY_LOCAL_HMI=1, AUTHORITY_ACS_AUTO=2,
                  STATE_IDLE=0, STATE_EXECUTING=1, STATE_PAUSED=2, STATE_WAITING_TRANSFER=3, STATE_CHARGING=4,
                  STATE_COMPLETED=5, STATE_FAILED=6, STATE_CANCELLED=7, STATE_WAITING_CONFIRM=8,
                  CLASS_WARNING=0, CLASS_STOP=1, CLASS_SAFETY=2, STATE_WAITING_ACK=1,
                  STATE_CONNECTED=1, STATE_DISCONNECTED=0, STATE_OK=0, STATE_DEGRADED=1)
    msgs = {n: _make(n, consts) for n in ("ActiveErrors", "CommLink", "ConfigInfo", "ErrorEvent", "Heartbeat",
                                          "MissionState", "ModeState", "PioState", "PlcIoState")}
    mod("agv_interfaces")
    mod("agv_interfaces.msg", **msgs)
    paho = mod("paho")
    client_mod = mod("paho.mqtt.client", Client=FakeMqttClient, MQTTv5=5,
                     CallbackAPIVersion=_Obj(VERSION2=2))
    mqtt = mod("paho.mqtt", client=client_mod)
    paho.mqtt = mqtt
    return String


_FAKED = ("rclpy", "rclpy.node", "rclpy.qos", "std_msgs", "std_msgs.msg", "geometry_msgs", "geometry_msgs.msg",
          "nav_msgs", "nav_msgs.msg", "sensor_msgs", "sensor_msgs.msg", "agv_interfaces", "agv_interfaces.msg",
          "paho", "paho.mqtt", "paho.mqtt.client", "agv_comm_mqtt.mqtt_bridge_node")
String = None
mbn = None


def _forget_bridge_module():
    sys.modules.pop("agv_comm_mqtt.mqtt_bridge_node", None)
    pkg = sys.modules.get("agv_comm_mqtt")
    if pkg is not None and hasattr(pkg, "mqtt_bridge_node"):
        delattr(pkg, "mqtt_bridge_node")


def make_map(root: Path, map_id: str):
    d = root / map_id
    d.mkdir(parents=True)
    (d / "map.pgm").write_bytes(b"P5\n4 3\n255\n" + bytes(range(12)))
    (d / "active.yaml").write_text("image: map.pgm\nresolution: 0.05\norigin: [0, 0, 0]\n")


class BridgeNodeMapSyncTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # cài module giả và import node trong phạm vi lớp test; trả lại sys.modules sau đó (không ảnh hưởng test khác)
        global String, mbn
        cls._saved = {k: sys.modules.get(k) for k in _FAKED}
        _forget_bridge_module()
        String = install_fakes()
        mbn = importlib.import_module("agv_comm_mqtt.mqtt_bridge_node")

    @classmethod
    def tearDownClass(cls):
        _forget_bridge_module()                 # lần import sau (test khác) dựng lại node với module giả của nó
        cls._saved.pop("agv_comm_mqtt.mqtt_bridge_node", None)
        for k, v in cls._saved.items():
            if v is None:
                sys.modules.pop(k, None)
            else:
                sys.modules[k] = v

    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        root = Path(self.tmp.name) / "fleet_maps"
        make_map(root, "AGV001_20261219_KHO-A")
        _Node.overrides = {"robot_id": "TBD_AMR_01_RSA", "fleet_map_root": str(root),
                           "map_library_dir": str(Path(self.tmp.name) / "maps"), "use_tls": False,
                           "acs_outbox_path": str(Path(self.tmp.name) / "outbox.json"),
                           "acs_graph_dir": str(Path(self.tmp.name) / "acs_graph")}
        FakeMqttClient.instances.clear()
        self.node = mbn.MqttBridgeNode()
        self.client = FakeMqttClient.instances[-1]

    def tearDown(self):
        self.tmp.cleanup()

    def _connect(self):
        self.node._on_mqtt_connect(self.client, None, None, 0)

    def _pub(self, topic):
        return [(json.loads(p), r) for t, p, _q, r in self.client.published if t == topic]

    def test_subscribes_map_topics_and_publishes_catalog(self):
        self._connect()
        subs = dict(self.client.subscribed)
        for t in ("acs/v1/TBD_AMR_01_RSA/order", "acs/v1/TBD_AMR_01_RSA/maps/request",
                  "acs/v1/TBD_AMR_01_RSA/maps/down", "acs/v1/fleet/maps/catalog"):
            self.assertIn(t, subs)
        cat, retained = self._pub("acs/v1/TBD_AMR_01_RSA/maps/catalog")[-1]
        self.assertTrue(retained)
        self.assertEqual(cat["maps"][0]["map_id"], "AGV001_20261219_KHO-A")
        self.assertTrue(any(p > 0.05 and p <= 0.1 for p, _cb in self.node.timers), "timer 0,1 s cho map sync")

    def test_map_request_routed_and_uploaded_by_timer(self):
        self._connect()
        self.node._on_mqtt_message(self.client, None, _Obj(
            topic="acs/v1/TBD_AMR_01_RSA/maps/request",
            payload=json.dumps({"request_id": "UP-1", "map_id": "AGV001_20261219_KHO-A"}).encode()))
        self.node._map_sync.tick()
        ups = self._pub("acs/v1/TBD_AMR_01_RSA/maps/up")
        self.assertEqual(ups[0][0]["request_id"], "UP-1")
        self.assertFalse(self.node.order_pub.sent, "tin map không được lọt sang order")

    def test_pose_map_id_from_map_context_and_floor(self):
        self._connect()
        self.node._publish_state()
        st = self._pub("acs/v1/TBD_AMR_01_RSA/state")[-1][0]
        self.assertEqual(st["pose"]["map_id"], "factory_main", "chưa có context => param cũ")
        self.node.subs["/fleet/map_context"](String(data=json.dumps(
            {"robot_id": "AGV001", "map_id": "AGV001_20261219_KHO-A", "map_version": 1})))
        self.node._map_sync.handle("acs/v1/fleet/maps/catalog", json.dumps({
            "schema": "agv_fleet_map_catalog_v1", "latest": "", "maps": [{
                "map_id": "AGV001_20261219_KHO-A", "bundle_sha256": "a" * 64, "bundle_size": 10, "chunks": 1,
                "targets": ["OTHER"], "floor": {"floor_id": "F2", "level": 2, "name": "Tầng 2"}}]}))
        self.node._publish_state()
        st = self._pub("acs/v1/TBD_AMR_01_RSA/state")[-1][0]
        self.assertEqual(st["pose"]["map_id"], "AGV001_20261219_KHO-A")
        self.assertEqual((st["pose"]["floor_id"], st["pose"]["floor_level"]), ("F2", 2))
        cat = self._pub("acs/v1/TBD_AMR_01_RSA/maps/catalog")[-1][0]
        self.assertEqual(cat["active_map_id"], "AGV001_20261219_KHO-A")

    def test_map_context_for_other_fleet_robot_ignored_when_filter_set(self):
        self.node._fleet_robot_id = "AGV001"
        self.node.subs["/fleet/map_context"](String(data=json.dumps({"robot_id": "AGV002", "map_id": "M00002"})))
        self.assertEqual(self.node._current_map_id(), "factory_main")

    def test_route_proposal_ack_and_graph_hooks(self):
        self._connect()
        subs = dict(self.client.subscribed)
        for t in ("acs/v1/TBD_AMR_01_RSA/routes/ack", "acs/v1/fleet/graph", "acs/v1/fleet/graph/maps/+"):
            self.assertIn(t, subs)
        self.node.subs["/agv/acs/route_proposal"](String(data=json.dumps({
            "map_id": "AGV001_20261219_KHO-A", "visits": [{"x": 0, "y": 0, "type": "work", "node": "n1"}]})))
        p = self._pub("acs/v1/TBD_AMR_01_RSA/routes/proposal")[-1][0]
        self.assertEqual(p["robot_id"], "TBD_AMR_01_RSA")
        self.node._on_mqtt_message(self.client, None, _Obj(topic="acs/v1/TBD_AMR_01_RSA/routes/ack", payload=json.dumps(
            {"schema": "acs_route_ack_v1", "proposal_id": p["proposal_id"], "status": "merged"}).encode()))
        self.assertEqual(json.loads(self.node.route_ack_pub.sent[-1].data)["status"], "merged")
        self.node._on_mqtt_message(self.client, None, _Obj(topic="acs/v1/fleet/graph", payload=json.dumps(
            {"schema": "acs_graph_index_v1", "version": 4, "maps": {}}).encode()))
        self.assertEqual(json.loads(self.node.graph_pub.sent[-1].data)["version"], 4)
        self.node._publish_state()
        self.assertEqual(self._pub("acs/v1/TBD_AMR_01_RSA/state")[-1][0]["graph_version"], 4)
        self.assertFalse(self.node.order_pub.sent)
        # đề xuất sai => HMI nhận ack 'invalid' ngay
        self.node.subs["/agv/acs/route_proposal"](String(data="not json"))
        self.assertEqual(json.loads(self.node.route_ack_pub.sent[-1].data)["status"], "invalid")

    def test_map_sync_disabled(self):
        _Node.overrides["map_sync_enabled"] = False
        node = mbn.MqttBridgeNode()
        client = FakeMqttClient.instances[-1]
        node._on_mqtt_connect(client, None, None, 0)
        self.assertNotIn("acs/v1/TBD_AMR_01_RSA/maps/request", dict(client.subscribed))
        node._on_mqtt_message(client, None, _Obj(topic="acs/v1/TBD_AMR_01_RSA/order", payload=b"{}"))
        self.assertEqual(len(node.order_pub.sent), 1)


if __name__ == "__main__":
    unittest.main()


class BridgeFactsheetIncident426(BridgeNodeMapSyncTests):
    """4.26: model xe -> acs/v1/<robot>/factsheet (retained, gửi lại khi nối lại); sự cố người vận hành."""

    def test_factsheet_retained_and_resent_on_reconnect(self):
        self._connect()
        String = sys.modules["std_msgs.msg"].String
        self.node.subs["/agv/robot_model"](String(data=json.dumps({"model": "M2", "transfer": {"devices": []}})))
        pub = self._pub("acs/v1/TBD_AMR_01_RSA/factsheet")
        self.assertTrue(pub and pub[-1][1] is True)
        self.assertEqual(pub[-1][0]["model"], "M2")
        self.assertEqual(pub[-1][0]["robot_id"], "TBD_AMR_01_RSA")
        n = len(pub)
        self.node._on_mqtt_connect(self.client, None, None, 0)
        self.assertEqual(len(self._pub("acs/v1/TBD_AMR_01_RSA/factsheet")), n + 1)
        self.node.subs["/agv/robot_model"](String(data="not json"))
        self.assertEqual(len(self._pub("acs/v1/TBD_AMR_01_RSA/factsheet")), n + 1)

    def test_operator_incident(self):
        self._connect()
        String = sys.modules["std_msgs.msg"].String
        self.node._mission = {"order_id": "J-7", "current_station": "ST3"}
        self.node.subs["/agv/hmi/incident"](String(data=json.dumps({"reason": "cargo_jam", "note": "kẹt"})))
        inc = self._pub("acs/v1/TBD_AMR_01_RSA/incident")
        self.assertEqual(inc[-1][0]["order_id"], "J-7")
        self.assertEqual(inc[-1][0]["station"], "ST3")
        self.assertFalse(inc[-1][1])
        self.node.subs["/agv/hmi/incident"](String(data=json.dumps({"note": "thiếu lý do"})))
        self.assertEqual(len(self._pub("acs/v1/TBD_AMR_01_RSA/incident")), 1)
