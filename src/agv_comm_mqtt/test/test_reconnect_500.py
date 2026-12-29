"""5.0: đổi địa chỉ ACS từ HMI khi cầu MQTT đang chạy (rclpy / paho giả của test_bridge_node_map_sync)."""
import sys
import types

import test_bridge_node_map_sync as B


def _p(**k):
    return [types.SimpleNamespace(name=a, value=b) for a, b in k.items()]


def test_change_host_reconnects_once_with_new_values(monkeypatch, tmp_path):
    C = B.BridgeNodeMapSyncTests
    C.setUpClass()
    try:
        msg = types.ModuleType("rcl_interfaces.msg")
        msg.SetParametersResult = lambda successful=True, reason="": types.SimpleNamespace(successful=successful, reason=reason)
        monkeypatch.setitem(sys.modules, "rcl_interfaces", types.ModuleType("rcl_interfaces"))
        monkeypatch.setitem(sys.modules, "rcl_interfaces.msg", msg)
        monkeypatch.setattr(B._Node, "overrides", {"fleet_map_root": str(tmp_path / "f"), "map_library_dir": str(tmp_path / "m"),
                                                   "acs_outbox_path": str(tmp_path / "o.json"), "acs_graph_dir": str(tmp_path / "g")})
        n = B.mbn.MqttBridgeNode()
        old, k = n._client, len(B.FakeMqttClient.instances)
        assert not n._on_set_params(_p(broker_port=0)).successful and n._reconnect_at is None
        assert n._on_set_params(_p(state_rate_hz=2.0)).successful and n._reconnect_at is None, "tham số khác không làm rớt mạng"
        assert n._on_set_params(_p(broker_host="10.0.0.9", broker_port=1883, use_tls=False)).successful
        n.params.update(broker_host="10.0.0.9", broker_port=1883, use_tls=False)
        n._reconnect_tick(); assert n._client is old, "chờ giá trị mới được ghi xong"
        n._reconnect_at = 0.0
        n._reconnect_tick(); n._reconnect_tick()
        assert (n.broker_host, n.broker_port, n.use_tls) == ("10.0.0.9", 1883, False)
        assert len(B.FakeMqttClient.instances) == k + 1 and n._client is not old and old.on_message is None
    finally:
        C.tearDownClass()


def test_clean_stop_says_offline(monkeypatch, tmp_path):
    """5.5.3: tắt êm thì broker không gửi lời báo mất, nên phải tự báo OFFLINE, nếu không ACS cứ tưởng xe còn nối."""
    import json
    C = B.BridgeNodeMapSyncTests
    C.setUpClass()
    try:
        monkeypatch.setattr(B._Node, "overrides", {"fleet_map_root": str(tmp_path / "f"), "map_library_dir": str(tmp_path / "m"), "acs_outbox_path": str(tmp_path / "o.json"), "acs_graph_dir": str(tmp_path / "g")})
        monkeypatch.setattr(B._Node, "destroy_node", lambda s: True, raising=False)
        n = B.mbn.MqttBridgeNode(); sent, order = [], []
        n._client.publish = lambda t, p, **k: sent.append((t, json.loads(p), k)) or types.SimpleNamespace(wait_for_publish=lambda s: order.append("đợi"))
        n._client.disconnect = lambda: order.append("ngắt"); n._client.loop_stop = lambda: order.append("dừng")
        n._mqtt_connected = True; n.destroy_node()
        assert sent[-1][0] == n.topic_conn and sent[-1][1]["connection_state"] == "OFFLINE" and sent[-1][2]["retain"] and order == ["đợi", "ngắt", "dừng"]
    finally:
        C.tearDownClass()
