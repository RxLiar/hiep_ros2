"""5.2.0 — tay cầm PS5: luật L1 / R1 / R2, mất sóng, đọc evdev, node.   python3 -m pytest test/test_gamepad.py"""
import json, math, os, sys, time
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.dirname(HERE)); sys.path.insert(0, HERE)
import mock_ros as R
R.install()
import pytest
from agv_control import gamepad_core as C, gamepad_dev as D, gamepad_teleop_node as N
from fake_pad import FakePad
DT = 1 / 30


def pad(**k): return C.Pad(**{**dict(present=True, beat=True, age=0.0, epoch=1), **k})


def go(t, p, r=None, s=1.0):
    o = None
    for _ in range(round(s / DT)): o = t.step(p, r or C.Robot(mode=C.MANUAL), DT)
    return o


def fresh(**cfg):
    t = C.Teleop(cfg); go(t, pad(), s=.1); return t


# ── luật lái ──
def test_needs_l1():
    o = go(fresh(), pad(ly=1, r1=True)); assert o.lin == 0 and not o.driving and not o.publish


def test_l1_normal_l1_r1_fast():
    t = fresh(); o = go(t, pad(l1=True, ly=1), s=3); assert o.lin == pytest.approx(.5) and not o.fast
    o = go(t, pad(l1=True, r1=True, ly=1), s=3); assert o.lin == pytest.approx(1.0) and o.fast
    o = go(t, pad(l1=True, ly=1), s=3); assert o.lin == pytest.approx(.5), "thả R1 về tốc độ thường"


def test_direction():
    assert go(fresh(), pad(l1=True, rx=1)).ang < 0 < go(fresh(), pad(l1=True, rx=-1)).ang, "gạt phải = quay phải"
    assert go(fresh(), pad(l1=True, ly=-1)).lin < 0
    assert go(fresh(steer="left"), pad(l1=True, lx=1)).ang < 0 and go(fresh(), pad(l1=True, lx=1)).ang == 0


def test_r2_brake_wins_and_is_analog():
    t = fresh(); go(t, pad(l1=True, r1=True, ly=1), s=3)
    o = go(t, pad(l1=True, r1=True, ly=1, r2=.25), s=2); assert .4 < o.lin < .6 and not o.brake
    o = go(t, pad(l1=True, r1=True, ly=1, r2=1.0), s=.5); assert o.lin == 0 and o.brake and o.stop
    o = go(t, pad(r2=1.0), s=.1); assert o.brake, "phanh không cần L1"


def test_brake_time_from_full_speed():
    t = fresh(); go(t, pad(l1=True, r1=True, ly=1), s=3); n = 0
    while t.step(pad(l1=True, ly=1, r2=1), C.Robot(mode=1), DT).lin > 0: n += 1
    assert n * DT < .45


def test_release_l1_stops_and_asks_safety_to_halt():
    t = fresh(); go(t, pad(l1=True, ly=1), s=2); o = t.step(pad(ly=1), C.Robot(mode=1), DT); assert o.stop and not o.driving
    o = go(t, pad(ly=1), s=.5); assert o.lin == 0 and o.stop
    o = go(t, pad(ly=1), s=3); assert not o.stop and not o.publish, "đứng yên thì thôi gửi, trả đường lệnh cho HMI"


def test_release_after_centering_stick_still_halts():
    t = fresh(); go(t, pad(l1=True, ly=1), s=2); go(t, pad(l1=True), s=.2); assert t.step(pad(), C.Robot(mode=1), DT).stop
    t = fresh(); go(t, pad(l1=True), s=1); assert not t.step(pad(), C.Robot(mode=1), DT).stop, "chưa lái gì thì không phanh"


def test_link_loss_stops_even_with_buttons_stuck():
    t = fresh(); p = pad(l1=True, r1=True, ly=1); go(t, p, s=2); p.age = .3
    o = t.step(p, C.Robot(mode=1), DT); assert o.lin == 0 and o.stop and o.publish and o.why == "lost"
    p.age = 0; o = go(t, p); assert o.lin == 0 and o.why == "rearm", "sóng về mà L1 vẫn giữ: chưa được chạy"
    go(t, pad(), s=.1); assert go(t, p).lin > 0


def test_plugged_with_l1_held_must_release_first():
    t = C.Teleop(); assert go(t, pad(l1=True, ly=1)).lin == 0
    t = fresh(); go(t, pad(l1=True, ly=1)); assert go(t, pad(l1=True, ly=1, epoch=2)).lin == 0


def test_plain_usb_pad_fast_and_pauses_when_stick_frozen():
    t = fresh(); q = dict(beat=False, l1=True, r1=True, ly=1); assert go(t, pad(**q), s=3).lin == pytest.approx(1.0)
    o = t.step(pad(**q, age=3.1), C.Robot(mode=1), DT); assert o.why == "silent" and o.stop and not o.driving
    assert go(t, pad(**q, age=3.5)).lin == 0; o = go(t, pad(**q)); assert o.lin > 0, "nhích cần là đi tiếp, không phải thả L1"
    t = fresh(wired=True); assert go(t, pad(**q, age=60), s=3).lin == pytest.approx(1.0), "có dây: giữ bao lâu cũng được"
    assert go(fresh(wired=True), pad(**q, bt=True, age=2)).lin == 0, "Bluetooth không nhịp: có bật Có dây cũng vẫn giới hạn"
    o = go(fresh(), pad(beat=False, age=600)); assert o.why == "", "để yên không bấm gì thì không báo"


def test_microntek_scan_and_buttons(tmp_path):
    f = FakePad(str(tmp_path)).plug_joy(); d = D.scan(f.sys, f.dev); assert len(d) == 1 and d[0]["supported"] and d[0]["layout"] == "joy" and d[0]["model"] == "Microntek USB Joystick"
    r = f.reader().start()
    try:
        assert wait(lambda: r.get().present); p = r.get(); assert not p.l1 and p.r2 == 0 and abs(p.ly) < .02 and abs(p.rx) < .02 and not p.beat
        f.l1(1); f.r1(1); f.fwd(1); f.turn(1); f.r2(1); assert wait(lambda: r.get().r2 == 1); p = r.get(); assert p.l1 and p.r1 and p.ly == 1 and p.rx == 1
        f.axis(D.ABS_RZ, 0); f.r2(0); assert wait(lambda: r.get().r2 == 0), "Rz là cần phải lên xuống, không phải phanh"
        f.l1(0); f.r1(0); r.swap = True; assert wait(lambda: r.get().epoch == 2, 4); f.key(0x126, 1); assert wait(lambda: r.get().l1); f.key(0x125, 1); assert wait(lambda: r.get().r2 == 1)
    finally:
        r.stop(); f.unplug()


def test_auto_takeover_then_drive():
    t = fresh(); o = go(t, pad(l1=True, ly=1), C.Robot(mode=C.AUTO)); assert o.want_manual and o.lin == 0 and o.why == "mode"
    assert go(t, pad(l1=True, ly=1), C.Robot(mode=C.MANUAL)).lin > 0
    assert not go(fresh(), pad(l1=True), C.Robot(mode=C.AUTO)).want_manual, "chạm L1 không đẩy cần: không cướp lái"
    o = go(fresh(), pad(r2=1), C.Robot(mode=C.AUTO)); assert o.want_manual and o.stop, "phanh khi đang tự chạy: dừng và giữ ở lái tay"


@pytest.mark.parametrize("r,why", [(C.Robot(1, 3), "transfer"), (C.Robot(0, 8), "transfer"), (C.Robot(0, 4), "charging"), (C.Robot(1, 0, "transfer"), "transfer")])
def test_busy_refuses(r, why):
    o = go(fresh(), pad(l1=True, ly=1), r); assert o.lin == 0 and o.why == why and not o.want_manual
    o = go(fresh(), pad(r2=1), r); assert o.stop and not o.want_manual, "phanh vẫn ăn"


def test_estop_needs_rearm():
    t = fresh(); p = pad(l1=True, ly=1); go(t, p); assert go(t, p, C.Robot(4)).lin == 0; assert go(t, p).lin == 0
    go(t, pad(), s=.1); assert go(t, p).lin > 0


def test_config():
    c = C.clean_config({"v_normal": 9, "v_fast": .2, "w_fast": float("nan"), "steer": "x", "enabled": 1}); assert c["v_normal"] == 1.0 and c["v_fast"] == 1.0 and c["w_fast"] == .8 and c["steer"] == "right" and c["enabled"] is True
    assert go(fresh(enabled=False), pad(l1=True, ly=1)).lin == 0 and go(fresh(enabled=False), pad(l1=True, ly=1)).why == "off"


def test_random_never_moves_without_l1_or_over_limit():
    import random
    g = random.Random(3); t = C.Teleop(); p = pad()
    for _ in range(40000):
        if g.random() < .1: p.l1 = g.random() < .7
        if g.random() < .1: p.r1 = g.random() < .5
        if g.random() < .1: p.r2 = g.choice([0, 0, 0, .3, 1])
        if g.random() < .1: p.ly, p.rx = g.uniform(-1, 1), g.uniform(-1, 1)
        if g.random() < .02: p.age = g.choice([0, 0, 0, 1])
        if g.random() < .01: p.epoch += 1
        v0 = abs(t.v); m = C.Robot(g.choice([1] * 9 + [0, 3, 4]) if g.random() < .1 else 1); o = t.step(p, m, DT)
        assert abs(o.lin) <= 1.0 + 1e-9 and abs(o.ang) <= .8 + 1e-9
        if not p.l1 or p.age or p.r2 == 1 or m.mode != 1: assert abs(o.lin) <= v0 and not (o.driving and p.r2 < 1 and not p.l1)
        if abs(o.lin) > v0: assert p.l1 and not p.age and p.r2 < .5 and m.mode == 1


# ── đọc thiết bị ──
def wait(f, s=3.0):
    t = time.monotonic()
    while time.monotonic() - t < s:
        if f(): return True
        time.sleep(.01)
    return False


def test_scan_picks_dualsense(tmp_path):
    f = FakePad(str(tmp_path)).plug(); d = D.scan(f.sys, f.dev); f.unplug()
    assert len(d) == 1 and d[0]["model"] == "DualSense (PS5)" and d[0]["bus"] == "usb" and d[0]["node"].endswith("event21") and d[0]["beat"].endswith("event22") and d[0]["supported"]


def test_scan_refuses_sony_on_generic_driver(tmp_path):
    f = FakePad(str(tmp_path), sensors=False).plug(); d = D.scan(f.sys, f.dev); r = f.reader().start(); time.sleep(.2); assert not d[0]["supported"] and not r.get().present and r.problem == "driver"; r.stop(); f.unplug()


def test_reader_events_dropped_unplug_replug(tmp_path):
    f = FakePad(str(tmp_path)); f.keys.add(D.BTN_TL); f.plug(); r = f.reader().start()
    try:
        assert wait(lambda: r.get().present) and wait(lambda: r.get().l1), "đang giữ L1 từ trước khi cắm: đọc đúng"
        f.fwd(1); f.turn(-1); f.r2(1); f.r1(True); assert wait(lambda: r.get().r1); p = r.get()
        assert p.ly == 1 and p.rx == -1 and p.r2 == 1 and p.beat and p.age < .1 and p.epoch == 1
        time.sleep(.6); assert r.get().age < .1, "không bấm gì vẫn còn nhịp"
        f.keys.discard(D.BTN_TL); f._w(21, [(0, D.SYN_DROPPED, 0), (0, 0, 0)]); assert wait(lambda: not r.get().l1), "kernel bỏ sự kiện: đọc lại trạng thái"
        f.beating = False; time.sleep(.4); assert r.get().present and r.get().age > .25, "Bluetooth đứt: nút còn nguyên nhưng nhịp mất"
        f.beating = True; f.unplug(); assert wait(lambda: not r.get().present, 1) and r.get().r2 == 0
        f.plug(); assert wait(lambda: r.get().present) and r.get().epoch == 2
    finally:
        r.stop(); f.unplug()


# ── node ──
class Reader:
    problem = ""; dev = {"model": "DualSense (PS5)", "bus": "usb", "uniq": ""}
    def __init__(s): s.p = pad()
    def get(s): return s.p
    def stop(s): pass


@pytest.fixture
def node(monkeypatch, tmp_path):
    clk = [100.0]; monkeypatch.setattr(N.time, "monotonic", lambda: clk[0]); calls = []
    class Fut:
        def __init__(s, r): s.r = r
        def result(s): return s.r
        def add_done_callback(s, f): f(s)
    class Cli:
        ok, ans = True, (True, "")
        def service_is_ready(s): return s.ok
        def call_async(s, q): calls.append((q.mode, q.requested_by)); return Fut(R._Obj(accepted=s.ans[0], reason=s.ans[1]))
    cli = Cli(); R.Node.create_client = lambda s, *a: cli; R.Node.subs_n = 1; R.Node.count_subscribers = lambda s, t: 1; R.Node.count_publishers = lambda s, t: R.Node.subs_n if t == "/agv/mode" else 0; R.Node.overrides = {"config_file": str(tmp_path / "g.json")}
    sys.modules["agv_interfaces.srv"].SetMode.Request = lambda: R._Obj(mode=0, requested_by="")
    n = N.build_node_class()(Reader()); n.calls, n.cli_, n.f = calls, cli, tmp_path / "g.json"
    def run(s=1.0, mode=1, mission=0):
        for _ in range(round(s * 30)):
            clk[0] += 1 / 30; n._on_mode(R.ModeState(mode=mode)); n._on_mission(R.MissionState(state=mission)); n.tick()
    n.run = run; yield n; R.Node.overrides = {}


def last(n, topic): return n.pubs[topic].sent[-1]


def test_node_drive_brake_release(node):
    n = node; n.run(.3); assert not n.pubs["/cmd_vel_teleop"].sent and not n.pubs["/safety_brake"].sent, "không ai lái: không gửi gì"
    n.reader.p = pad(l1=True, ly=1); n.run(2); assert last(n, "/cmd_vel_teleop").linear.x == pytest.approx(.5) and not n.pubs["/cmd_vel"].sent
    b = json.loads(last(n, "/safety_brake").data); assert b["active"] is False and b["lease"] > 0 and json.loads(last(n, "/safety_escape").data)["id"] == "gamepad"
    n.reader.p = pad(l1=True, ly=1, r2=1); n.run(.5); assert last(n, "/cmd_vel_teleop").linear.x == 0 and json.loads(last(n, "/safety_brake").data)["active"]
    n.reader.p = pad(); n.run(4); b = json.loads(last(n, "/safety_brake").data); assert not b["active"] and b["lease"] == 0; k = len(n.pubs["/cmd_vel_teleop"].sent); n.run(1); assert len(n.pubs["/cmd_vel_teleop"].sent) == k


def test_node_without_mux_uses_cmd_vel(node):
    R.Node.subs_n = 0; node.run(.6); node.reader.p = pad(l1=True, ly=1); node.run(1); assert node.pubs["/cmd_vel"].sent and not node.pubs["/cmd_vel_teleop"].sent


def test_node_takeover_and_refusal(node):
    n = node; n.run(.2, mode=0); n.reader.p = pad(l1=True, ly=1); n.run(1, mode=0); assert n.calls and set(n.calls) == {(1, "hmi:gamepad")} and len(n.calls) <= 3
    n.cli_.ans = (False, "lỗi X"); n.run(1, mode=0); s = json.loads(last(n, "/agv/gamepad/state").data); assert s["why"] == "mode" and s["detail"] == "lỗi X" and s["driving"]


def test_node_config_saved_and_hold(node):
    n = node; n._on_cfg(R.String(data='{"v_normal":0.3,"enabled":true}')); assert json.load(open(n.f))["v_normal"] == .3 and N.load_cfg(str(n.f))["v_normal"] == .3; n._on_cfg(R.String(data="hỏng"))
    n.run(.2); n.reader.p = pad(l1=True, ly=1); n._on_hold(R.String(data='{"why":"transfer"}')); n.run(1); assert json.loads(last(n, "/agv/gamepad/state").data)["why"] == "transfer"
    n.run(2); assert last(n, "/cmd_vel_teleop").linear.x > 0, "HMI thôi báo bận: lái lại được"


def test_halt_ends_as_soon_as_robot_is_still():
    """5.2.1: thả L1 xong xe đã đứng thì nhả phanh, HMI lái / chạy tiếp được ngay."""
    t = fresh(); go(t, pad(l1=True, ly=1), s=2); r = C.Robot(mode=1); assert t.step(pad(), r, DT).stop; assert go(t, pad(), r, .5).stop
    r.still = True; assert not t.step(pad(), r, DT).stop and t.step(pad(r2=1), r, DT).stop, "đang bóp R2 thì vẫn giữ phanh"


def test_node_takes_still_from_cmd_vel_safe(node):
    n = node; T = R.Twist; n.run(.2); n.reader.p = pad(l1=True, ly=1); n.run(1); n.reader.p = pad(); n.run(.4); assert json.loads(last(n, "/safety_brake").data)["active"]
    n._on_out(T()); n.run(.2); assert not json.loads(last(n, "/safety_brake").data)["active"]
