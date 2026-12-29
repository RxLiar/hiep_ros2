"""5.5.3 — HMI tự mở chương trình nối ACS; nút Kiểm tra phân biệt cổng MQTT với cổng màn hình ACS."""
import json, os, socket, sys, threading
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import pytest
from agv_hmi.core import acs_proc as AP, net_test, node_params as NP, prefs
from test_battery_430 import qapp  # noqa: F401
from test_zz_battery_541 import P


@pytest.fixture(autouse=True)
def nha(tmp_path, monkeypatch):
    monkeypatch.setattr(NP, "FILE", str(tmp_path / "node_params.yaml")); monkeypatch.setattr(prefs, "PREFS_FILE", str(tmp_path / "prefs.json")); prefs._load().pop("acs_on", None)
    yield
    prefs._load().pop("acs_on", None)


def prog(tmp_path, on, find=lambda n: 1):
    t, n, made = [0.0], [0], []
    b = AP.AcsProgram(params=lambda: "/mq.yaml", log=str(tmp_path / "acs.log"), on=lambda: on[0], clock=lambda: t[0], popen=lambda a, **k: made.append(P(a, **k)) or made[-1], find=find)
    b.enable(lambda: n[0]); return b, t, n, made


def test_opens_only_when_wanted(tmp_path):
    on = [False]; b, t, n, made = prog(tmp_path, on); t[0] = 60; b.tick(); assert not made and b.problem == ""
    NP.save(NP.MQTT, {"broker_host": "127.0.0.1", "broker_port": 8883}); on[0] = True; b.want(); t[0] = 61; b.tick(); a = made[0].args
    assert made[0].env["AGV_ACS_CHILD"] == "1" and a.index("/mq.yaml") < a.index(NP.FILE) and a[-1] == f"robot_id:={AP.robot_id()}" and "agv_comm_mqtt.mqtt_bridge_node" in a
    n[0] = 2; b.tick(); assert not b.running(), "bringup đã mở thì HMI nhường: hai bản cùng mã xe sẽ đá nhau khỏi máy chủ"
    n[0] = 0; t[0] = 80; b.tick(); assert b.running(); on[0] = False; b.tick(); assert not b.running() and made[-1].rc == 0


def test_says_what_is_missing(tmp_path):
    b, t, _n, made = prog(tmp_path, [True], find=lambda n: None if n.startswith("paho") else 1); t[0] = 9; b.tick(); assert b.problem == "paho" and not made
    assert "python3-paho-mqtt" in AP.note(True, "paho", None, "", False, False)[2]
    assert AP.note(False, "", None, "", False, False)[1] == "off" and AP.note(True, "", None, "", False, False)[1] == "info"
    assert AP.note(True, "", "online", "ok", False, True)[3] == "warn" and AP.note(True, "", "online", "ok", True, True)[2] == ""
    assert AP.note(True, "", "lost", "hb_timeout", True, True)[2] != AP.note(True, "", "lost", "broker_down", True, True)[2]


def test_default_follows_saved_address():
    assert not AP.enabled(); NP.save(NP.MQTT, {"broker_host": "10.0.0.5"}); assert AP.enabled(); prefs.set("acs_on", False); assert not AP.enabled()


def may(reply):
    s = socket.create_server(("127.0.0.1", 0)); got = []
    def run():
        c, _ = s.accept(); got.append(c.recv(300)); c.sendall(reply) if reply else None; c.close()
    threading.Thread(target=run, daemon=True).start(); return s.getsockname()[1], got


def test_check_button_speaks_mqtt():
    p, got = may(b"\x20\x02\x00\x00"); ok, _ = net_test.try_link("127.0.0.1", p, False, user="xe", pwd="mk"); assert ok and got[0][:1] == b"\x10" and b"MQTT" in got[0] and b"xe" in got[0]
    p, _ = may(b"HTTP/1.1 400 Bad Request\r\n"); ok, msg = net_test.try_link("127.0.0.1", p, False); assert not ok and "8883" in msg and str(p) in msg
    p, _ = may(b""); assert not net_test.try_link("127.0.0.1", p, False)[0]
    p, _ = may(b"\x20\x02\x00\x05"); ok, msg = net_test.try_link("127.0.0.1", p, False); assert not ok and "MQTT" in msg and "8883" not in msg


def test_live_data_before_the_page_is_opened(qapp):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer"); w.show(); w._settings.isVisible = lambda: True; w._settings.set_live(acs=None); w._acs_watch(); w._retranslate_all(); w.close()


def test_window(qapp):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    w = MainWindow(role="engineer"); w.show(); s = w._settings; w._sidebar.switch(4) if hasattr(w._sidebar, "switch") else None; s.open("net"); qapp.processEvents()
    assert not s._acs_on.isChecked(); w._acs_watch(); s._tick(); seen = []
    s.node.set = lambda n, v: seen.append(NP.save(n, v)); s._test_acs = lambda: None
    s._a["broker_host"].setText("127.0.0.1"); s._a["broker_port"].setValue(8883); s._save_acs(); assert seen and AP.enabled() and s._acs_on.isChecked()
    w.on_acs_link(json.dumps({"state": "online", "reason": "ok"})); w._acs_watch(); assert w._settings._live["acs_note"][3] == "warn", "nối được nhưng chưa có phần mềm nhận việc thì phải nói"
    w._acs_seen -= 60; w._acs_watch(); assert w._settings._live["acs"] is None, "chương trình nối tắt hẳn thì không giữ nhãn cũ"
    s._acs_on.setChecked(False); assert not AP.enabled(); w.close()


# ---------------------------------------------------------------- IP nhà máy cấp
from agv_hmi.core import net_cfg as NC


class Nm:
    """nmcli giả: nhớ cấu hình, `hong` = các địa chỉ nối không lên."""
    def __init__(s, hong=()): s.v = dict(zip(NC.PROPS, ("auto", "", "", ""))); s.hong, s.log = hong, []

    def __call__(s, *a, **k):
        s.log.append(a)
        if a[:3] == ("-t", "-f", "DEVICE,TYPE,STATE"): return "lo:loopback:connected (externally)\nwlan0:wifi:disconnected\ndocker0:bridge:connected\nenp3s0:ethernet:connected\nenp4s0:ethernet:unavailable\n"
        if "GENERAL.CON-UUID" in a: return "u-1\n"
        if "IP4.ADDRESS" in a: return "192.168.1.51/24\n"
        if a[0] == "-g": return s.v[a[1]] + "\n"
        if a[:2] == ("connection", "modify"): s.v = dict(zip(a[3::2], a[4::2])); return ""
        if "up" in a and s.v["ipv4.addresses"] in s.hong: raise NC.NetError("Timeout expired")
        return ""


def test_static_address_and_way_back():
    nm = Nm(hong=("10.9.9.9/24",)); assert [c["dev"] for c in NC.cards(nm)] == ["enp3s0", "enp4s0", "wlan0"] and NC.cards(nm)[0]["ip"] == "192.168.1.51/24" and not NC.cards(nm)[1]["plugged"]
    old = NC.apply("enp3s0", {"auto": False, "ip": " 10.20.30.51 ", "prefix": 24, "gateway": "10.20.30.1", "dns": "10.20.30.2, 8.8.8.8"}, nm)
    assert old["auto"] and nm.v == {"ipv4.method": "manual", "ipv4.addresses": "10.20.30.51/24", "ipv4.gateway": "10.20.30.1", "ipv4.dns": "10.20.30.2 8.8.8.8"}
    assert NC.read("enp3s0", nm) == {"auto": False, "ip": "10.20.30.51", "prefix": 24, "gateway": "10.20.30.1", "dns": "10.20.30.2 8.8.8.8"}
    with pytest.raises(NC.NetError): NC.apply("enp3s0", {"auto": False, "ip": "10.9.9.9", "prefix": 24}, nm)
    assert nm.v["ipv4.addresses"] == "10.20.30.51/24", "nối không lên thì trả về địa chỉ đang dùng"
    NC.apply("enp3s0", old, nm); assert nm.v["ipv4.method"] == "auto"


@pytest.mark.parametrize("c", [dict(ip="10.0.0.0", prefix=24), dict(ip="10.0.0.255", prefix=24), dict(ip="x", prefix=24), dict(ip="127.0.0.1", prefix=8), dict(ip="10.0.0.5", prefix=24, gateway="10.0.1.1"), dict(ip="10.0.0.5", prefix=24, gateway="10.0.0.5"), dict(ip="10.0.0.5", prefix=24, dns="abc")])
def test_bad_addresses(c):
    with pytest.raises(NC.NetError): NC.check(c)


def test_same_net():
    c = NC.check(dict(ip="10.0.0.5", prefix=24)); assert NC.same_net(c, "10.0.0.9") and NC.same_net(c, "10.0.1.9") is False and NC.same_net(c, "acs.lan") is None and NC.same_net({"auto": True}, "10.0.0.9") is None
    assert NC.split(r"Mang\:A:ethernet:connected") == ["Mang:A", "ethernet", "connected"]


def test_ip_page_goes_back_by_itself(qapp, monkeypatch):  # noqa: F811
    import time
    from PyQt6.QtWidgets import QMessageBox
    from agv_hmi.ui.main_window import MainWindow
    nm = Nm(); monkeypatch.setattr(NC, "cards", lambda: [{"dev": "enp3s0", "kind": "ethernet", "up": True, "plugged": True, "ip": nm.v["ipv4.addresses"]}]); r, a = NC.read, NC.apply
    monkeypatch.setattr(NC, "read", lambda d, *_: r(d, nm)); monkeypatch.setattr(NC, "apply", lambda d, c: a(d, c, nm)); monkeypatch.setattr(QMessageBox, "question", lambda *x, **k: QMessageBox.StandardButton.Yes)
    def wait(f, t=3):
        e = time.time() + t
        while time.time() < e and not f(): qapp.processEvents(); time.sleep(.01)
        return f()
    w = MainWindow(role="engineer"); w.show(); s = w._settings; s.show(); s.open("net"); assert wait(lambda: s._ip_dev.value() == "enp3s0" and s._ip_save.isEnabled()); wait(lambda: False, .2)
    s._ip_auto.setChecked(False); s._ip_f["ip"].setText("10.20.30.0"); s._save_ip(); assert s._ip_old is None and "10.20.30.0" in s._ip_msg.text()
    s._ip_f["ip"].setText("10.20.30.51"); s.busy_fn = lambda: True; s._save_ip(); assert nm.v["ipv4.method"] == "auto", "đang chạy nhiệm vụ thì không đổi"
    s.busy_fn = lambda: False; s._save_ip(); assert wait(lambda: s._ip_old is not None) and nm.v["ipv4.addresses"] == "10.20.30.51/24" and not s._ip_keep.isHidden()
    s._ip_left = 0; s._ip_tick(); assert wait(lambda: s._ip_old is None) and nm.v["ipv4.method"] == "auto", "không bấm Giữ lại thì về địa chỉ cũ"
    s._ip_auto.setChecked(False); s._ip_f["ip"].setText("10.20.30.52"); wait(lambda: False, .2); s._ip_auto.setChecked(False); s._ip_f["ip"].setText("10.20.30.52"); s._save_ip(); assert wait(lambda: s._ip_old is not None); s._ip_ok(); wait(lambda: False, .3); assert nm.v["ipv4.addresses"] == "10.20.30.52/24" and not s._ip_timer.isActive()
    w.close()
