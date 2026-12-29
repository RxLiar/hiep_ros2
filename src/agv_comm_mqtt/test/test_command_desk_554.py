"""5.5.4: lệnh ACS: hỏi người ở xe, báo lại, không làm hai lần, checksum hỏng thì không làm (trừ dừng khẩn)."""
from agv_comm_mqtt import msg_check as MC
from agv_comm_mqtt.command_desk import CommandDesk


class Rig:
    def __init__(self, consent="ask"):
        self.t, self.st, self.fwd, self.acks = [0.0], {"mode": "MANUAL", "authority": "LOCAL_HMI"}, [], []
        self.d = CommandDesk("R1", self.fwd.append, self.acks.append, consent=consent, state=lambda: self.st, clock=lambda: self.t[0])

    def cmd(self, aid, kind="SET_AUTHORITY", seal=True, **p):
        m = {"action_id": aid, "action_type": kind, "requested_by": "engineer:an", "params": p, "ttl_s": 30}
        return MC.seal(m) if seal else m

    def reply(self, aid, a, **k):
        return self.d.on_reply(MC.seal({"action_id": aid, "answer": a, "by": "amr", **k}))

    @property
    def last(self):
        assert MC.verify(self.acks[-1]) is True
        return self.acks[-1]["status"]


def test_asks_then_runs_once_and_reports_real_result():
    r = Rig(); c = r.cmd("A1", authority="ACS_AUTO")
    assert r.d.on_command(c) and r.last == "RECEIVED" and not r.fwd and r.acks[-1]["command_checksum"] == c["checksum"]
    v = r.d.view(); assert MC.verify(v) and v["pending"][0]["params"] == {"authority": "ACS_AUTO"} and v["pending"][0]["left_s"] == 30
    r.reply("A1", "seen"); assert r.last == "SHOWN"
    r.d.on_command(c); assert r.last == "SHOWN" and not r.fwd                 # ACS gửi lại: chỉ trả tình trạng
    assert r.reply("A1", "accept") and r.last == "ACCEPTED" and len(r.fwd) == 1 and "checksum" not in r.fwd[0]
    r.d.on_command(c); assert len(r.fwd) == 1 and not r.reply("A1", "reject")
    r.st["authority"] = "ACS_AUTO"; r.d.tick(); assert r.last == "DONE" and r.acks[-1]["by"] == "amr"
    r.d.on_command(c); assert r.last == "DONE" and len(r.fwd) == 1
    r.d.on_command(r.cmd("A2", authority="ACS_AUTO")); assert r.last == "DONE" and r.acks[-1]["reason"] == "already"


def test_reject_expire_supersede_fail():
    r = Rig()
    r.d.on_command(r.cmd("A1", "SET_MODE", mode="AUTO")); r.reply("A1", "reject", reason="đang sửa xe"); assert r.last == "REJECTED" and r.acks[-1]["reason"] == "đang sửa xe" and not r.fwd
    r.d.on_command(r.cmd("A2", "SET_MODE", mode="AUTO")); r.d.on_command(r.cmd("A3", "SET_MODE", mode="MAINTENANCE"))
    assert [(a["action_id"], a["status"]) for a in r.acks[-2:]] == [("A2", "SUPERSEDED"), ("A3", "RECEIVED")]
    r.t[0] = 31; r.d.tick(); assert r.last == "EXPIRED" and not r.reply("A3", "accept") and not r.fwd
    r.d.on_command(r.cmd("A4", "SET_MODE", mode="AUTO")); r.reply("A4", "accept"); r.d.on_result({"action_id": "A4", "ok": False, "reason": "đang dừng khẩn"}); assert r.last == "FAILED" and r.acks[-1]["reason"] == "đang dừng khẩn"
    r.d.on_command(r.cmd("A5", "SET_MODE", mode="AUTO")); r.reply("A5", "accept"); r.t[0] = 45; r.d.tick(); assert r.last == "FAILED" and r.acks[-1]["reason"] == "no_result"


def test_bad_checksum():
    r = Rig()
    r.d.on_command({**r.cmd("A1", authority="LOCAL_HMI"), "params": {"authority": "ACS_AUTO"}}); assert r.last == "BAD_CHECKSUM" and not r.fwd and not r.d.view()["pending"]
    r.d.on_command(r.cmd("A1", authority="ACS_AUTO")); assert r.last == "RECEIVED"       # bản gửi lại nguyên vẹn thì nhận
    assert not r.d.on_reply({"action_id": "A1", "answer": "accept"}) and not r.d.on_reply({**MC.seal({"action_id": "A1", "answer": "reject"}), "answer": "accept"}) and not r.fwd
    r.d.on_command({**r.cmd("S1", "SOFT_ESTOP"), "requested_by": "x"}); assert r.fwd[-1]["action_type"] == "SOFT_ESTOP" and r.acks[-1]["verified"] is False       # dừng khẩn vẫn làm
    assert r.d.on_command({**r.cmd("Q", "SPEED_ADVICE", v=1), "params": {}}) and len(r.fwd) == 1 and not r.d.on_command(r.cmd("Q", "SPEED_ADVICE", v=1))


def test_other_commands_auto_and_old_acs():
    r = Rig(); r.d.on_command(r.cmd("P1", "PAUSE")); assert r.last == "DELIVERED" and len(r.fwd) == 1
    r.d.on_command(r.cmd("S1", "SOFT_ESTOP")); assert r.last == "ACCEPTED"; r.st["mode"] = "ESTOP"; r.d.tick(); assert r.last == "DONE"
    r.st["mode"] = "MANUAL"; r.d.on_command(r.cmd("O1", seal=False, authority="ACS_AUTO")); assert r.last == "RECEIVED" and r.acks[-1]["verified"] is False       # ACS cũ: vẫn hỏi
    assert not r.d.on_command({"action_type": "PAUSE"})
    a = Rig("auto"); a.d.on_command(a.cmd("A1", authority="ACS_AUTO")); assert len(a.fwd) == 1 and a.last == "ACCEPTED"
    for i in range(200): a.d.on_command(a.cmd(f"X{i}", "PAUSE"))
    assert len(a.d.items) <= 60 and len(a.d.view()["recent"]) == 20


def test_checksum_is_canonical():
    a = MC.seal({"b": 1.0, "a": {"y": "Tầng", "x": [1, 2.5]}}); assert MC.verify(dict(reversed(list(a.items())))) and MC.verify({"a": 1}) is None and MC.verify({**a, "b": 2}) is False


def test_operator_at_the_robot_outranks_acs_556():
    from agv_comm_mqtt.command_desk import CommandDesk
    from agv_comm_mqtt import msg_check as MC
    st, ran, acks = {"mode": "AUTO", "authority": "LOCAL_HMI", "own": False, "paused_by_hmi": False}, [], []
    d = CommandDesk("R", ran.append, acks.append, consent="auto", state=lambda: st)
    go = lambda k, a: (d.on_command(MC.seal({"action_id": a, "action_type": k, "params": {}})), acks[-1]["status"], acks[-1]["reason"])[1:]
    assert go("CANCEL", "1") == go("RESUME", "2") == go("GO_CHARGE", "3") == ("FAILED", "local_control") and not ran
    assert go("PAUSE", "4")[0] == "DELIVERED" and go("SOFT_ESTOP", "5")[0] == "ACCEPTED" and len(ran) == 2          # dừng thì luôn được
    st["own"] = True; assert go("CANCEL", "6")[0] == "DELIVERED"                                                    # việc còn dở của chính ACS
    st.update(authority="ACS_AUTO", paused_by_hmi=True); assert go("RESUME", "7") == ("FAILED", "held_local")
