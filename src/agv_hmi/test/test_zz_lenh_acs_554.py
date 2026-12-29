"""5.5.4 — lệnh ACS hiện trên HMI, đồng ý / không đồng ý, checksum hai chiều, không khoá nút dừng."""
import json, os, sys, time
os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path[:0] = [os.path.join(HERE, ".."), HERE]
import pytest
from agv_hmi.core import msg_check as MC, node_params as NP
from agv_hmi.ui import acs_command as C
from test_battery_430 import qapp  # noqa: F401


def cmd(aid, kind="SET_AUTHORITY", st="RECEIVED", age=0, **p):
    return {"action_id": aid, "type": kind, "params": p, "who": "engineer:an", "status": st, "by": "", "reason": "", "verified": True, "at": time.time() - age, "ttl": 60}


def view(recent, left=60):
    return json.dumps(MC.seal({"consent": "ask", "pending": [{**c, "left_s": left} for c in recent if c["status"] in ("RECEIVED", "SHOWN")], "recent": recent}), ensure_ascii=False)


@pytest.fixture
def win(qapp, tmp_path, monkeypatch):  # noqa: F811
    from agv_hmi.ui.main_window import MainWindow
    monkeypatch.setattr(NP, "FILE", str(tmp_path / "node_params.yaml"))
    w = MainWindow(role="engineer", user="amr"); w.resize(1200, 800); w.show(); w.out, w.said = [], []
    w.acs_commands.reply_out.connect(lambda t: w.out.append(json.loads(t))); w._toasts.show_toast = lambda *a, **k: w.said.append(a[0])
    yield w
    w.close()


def test_shows_asks_answers_and_reports(win):
    a, k = win.acs_commands, win.acs_commands.card; c = cmd("A1", authority="ACS_AUTO"); a.on_view(view([c]))
    assert k.isVisible() and k.title.text() == "Giao quyền điều phối cho ACS" and "an" in k.head.text() and "60" in k.note.text() and not win.isModal() and win.isEnabled()
    assert k.y() > 60, "khung không che thanh có nút DỪNG"
    assert MC.verify(win.out[0]) is True and (win.out[0]["answer"], win.out[0]["by"]) == ("seen", "amr")
    a.on_view(view([{**c, "status": "SHOWN"}])); assert len(win.out) == 1
    k.yes.click(); k.no.click(); assert [o["answer"] for o in win.out] == ["seen", "accept"]                # bấm một lần là khoá
    a._sent -= 2; a._tick(); assert win.out[-1]["answer"] == "accept"                                     # cầu chưa ghi nhận: gửi lại
    a.on_view(view([{**c, "status": "ACCEPTED"}])); assert not k.yes.isVisible()
    a.on_view(view([{**c, "status": "DONE"}])); assert "đã báo lại ACS" in k.text.text(); a._hide_at = 0.001; a._tick(); assert not k.isVisible()
    n = len(win.out); a.on_view(view([{**c, "status": "DONE"}])); assert not k.isVisible() and len(win.out) == n


def test_reject_fail_next_and_damaged(win):
    a, k = win.acs_commands, win.acs_commands.card
    bad = json.loads(view([cmd("X", "SET_MODE", mode="MANUAL")])); bad["pending"][0]["params"] = {"mode": "AUTO"}; a.on_view(json.dumps(bad)); assert not k.isVisible()
    c, d = cmd("A1", "SET_MODE", mode="AUTO"), cmd("A2", authority="ACS_AUTO"); a.on_view(view([d, c])); first = a._cur["action_id"]
    k.no.click(); assert win.out[-1]["answer"] == "reject" and win.out[-1]["action_id"] == first
    a.on_view(view([{**x, "status": "REJECTED"} if x["action_id"] == first else x for x in (d, c)])); assert a._cur["action_id"] != first and k.yes.isVisible()      # lệnh kế tiếp hiện ngay
    a.answer("accept"); cur = a._cur; a.on_view(view([{**cur, "status": "FAILED", "reason": "robot đang chuyển động: dừng hẳn trước khi đổi chế độ"}])); assert "chuyển động" in k.text.text()
    win._retranslate_all()


def test_timeout_and_other_commands_are_told(win):
    a, k = win.acs_commands, win.acs_commands.card
    a.on_view(view([cmd("OLD", "PAUSE", "DELIVERED", age=300)])); assert not win.said                         # HMI mở sau: không báo lại lệnh cũ
    a.on_view(view([cmd("S1", "SOFT_ESTOP", "DONE"), cmd("OLD", "PAUSE", "DELIVERED", age=300)])); assert win.said == ["Lệnh từ ACS: Dừng khẩn (an)"] and not k.isVisible()
    c = cmd("A1", authority="ACS_AUTO"); a.on_view(view([c], left=1)); a._until -= 4; a._tick(); a._tick(); assert not k.isVisible() and [o["answer"] for o in win.out] == ["seen"]
    s = win._settings; s.open("net"); win._sidebar.switch(6); s.set_live(acs_cmds=json.loads(view([{**c, "status": "EXPIRED"}]))); assert "Hết giờ" in s._cmd_list.text()
    s._consent.setCurrentIndex(1); s._param_set(NP.MQTT, "command_consent", s._consent.value()); assert NP.get(NP.MQTT, "command_consent") == "auto"


def test_same_check_code_as_bridge():
    p = os.path.join(HERE, "..", "..", "agv_comm_mqtt", "agv_comm_mqtt", "msg_check.py")
    if not os.path.exists(p): pytest.skip("không có agv_comm_mqtt cạnh đây")
    assert open(p, encoding="utf-8").read() == open(MC.__file__, encoding="utf-8").read()
