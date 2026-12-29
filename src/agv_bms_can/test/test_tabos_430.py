"""4.30.0 — pin Tabos: ví dụ trong tài liệu, pin giả qua CAN và qua cổng serial thật (pty), nhiễu, mất liên lạc, node.

Pin giả viết riêng theo tài liệu (không dùng lại bộ mã hoá của chương trình). Không thay cho thử với pin thật."""
import math, os, random, socket, struct, sys, threading, time, types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [os.path.join(HERE, "..")]
from agv_bms_can import tabos_link as L, tabos_protocol as tp

BAT = dict(v=2612, i=-1534, st=0, ttf=0xFFFF, tte=212, soc=83, soh=99, rc=4980, ae=12850, t=274, cyc=37)


# ── pin giả ──────────────────────────────────────────────────────────────────────────────
class CanBattery:
    """Socket giả: nhận khung hỏi, xếp khung trả lời."""
    def __init__(self, addr=0, gen=2, dead=False, bat=BAT):
        self.addr, self.gen, self.dead, self.b, self.q, self.to, self.asked = addr, gen, dead, bat, [], 0.0, []

    def _put(self, *d, cid=None):
        self.q.append(struct.pack("=IB3x8s", cid if cid is not None else 0x460 + self.addr, 8, bytes(d)))

    def send(self, f):
        cid, n, d = struct.unpack("=IB3x8s", f)
        assert cid == 0x460 + self.addr and n == 8
        self.asked.append((time.monotonic(), d))
        if self.dead: return
        h, b = 0x60 + self.addr, self.b
        le = lambda x: (x & 0xFF, x >> 8 & 0xFF)
        self._put(1, 2, 3, 4, 5, 6, 7, 8, cid=0x123)                                  # thiết bị khác trên bus
        if d[0] == h and d[1] == 0:
            self._put(h, 1, *le(b["v"]), *le(b["i"]), *le(b["st"]))
            self._put(h, 2, *le(b["ttf"]), *le(b["tte"]), b["soc"], b["soh"])
            self._put(h, 3, *le(b["rc"]), *le(b["ae"]), *le(b["t"]))
        elif d[0] == h and d[1] == 0x40 and self.gen == 2:
            self._put(h, 4, *le(b["cyc"]), 0, 0, 0, 0)
        elif d[0] == 0x80:
            self._put(0x88, 1, *b"LH2560"); self._put(0x88, 2 if self.gen == 2 else 1, *b"X2CM", 7, 12)

    def settimeout(self, t): self.to = t

    def recv(self, n):
        if self.q: return self.q.pop(0)
        time.sleep(min(self.to, 0.02)); raise socket.timeout()

    def close(self): pass


class SerialBattery(threading.Thread):
    def __init__(self, noise=False, echo=False, gen=2):
        super().__init__(daemon=True)
        import tty
        self.m, s = os.openpty(); tty.setraw(s); self.port = os.ttyname(s); self._keep = s
        self.noise, self.echo, self.gen, self.on, self.asked = noise, echo, gen, True, []
        self.start()

    def run(self):
        buf = b""
        while True:
            try: buf += os.read(self.m, 64)
            except OSError: return
            while (k := buf.find(b"\xAF\xFA")) >= 0 and len(buf) >= k + 11:
                f, buf = buf[k:k + 11], buf[k + 11:]
                assert f[-2:] == b"\xAF\xA0" and f[8] == sum(f[2:8]) & 0xFF
                self.asked.append(f)
                if self.echo: os.write(self.m, f)
                if self.on: self.reply(f)

    def reply(self, f):
        if f[4] == 0xDA: cmd, d = 0xDB, b"LH2560X2CM" + bytes((7, 12))
        else:
            b, out = BAT, []
            for bit, k in enumerate(("v", "i", "soc", "st", "ttf", "tte", "t")):
                if f[6] >> bit & 1: out.append(b[k])
            for bit, k in enumerate(("soh", "rc", "ae", "cyc")):
                if f[7] >> bit & 1:
                    if k == "cyc" and self.gen == 1:
                        cmd, out = 0x1F, []; break
                    out.append(b[k])
            else: cmd = 0x03
            d = b"".join(struct.pack(">H", x & 0xFFFF) for x in out)
        body = bytes((0x60, len(d) + 3, cmd, 0x60)) + d
        fr = b"\xAF\xFA" + body + bytes((sum(body) & 0xFF,)) + b"\xAF\xA0"
        if self.noise: fr = os.urandom(3) + b"\xAF" + fr
        for i in range(0, len(fr), 5): os.write(self.m, fr[i:i + 5]); time.sleep(0.002)


def check_main(r):
    assert (r.voltage_v, r.current_a, r.soc_pct, r.soh_pct, r.status) == (26.12, -15.34, 83, 99, 0)
    assert r.time_to_full_min is None and r.time_to_empty_min == 212 and r.temperature_c == 27.4


# ── giao thức ────────────────────────────────────────────────────────────────────────────
def test_serial_examples_from_the_document():
    c = tp.SerialCodec(0)
    assert c.request((0x45, 0x00)) == bytes.fromhex("AFFA60050160 45000B AFA0")
    assert c.request_info() == bytes.fromhex("AFFA6005DA6000009FAFA0")
    p, r = tp.SerialParser(0), tp.TabosReading()
    [(cmd, data)] = p.feed(bytes.fromhex("AFFA600903604F570000010F82AFA0"))     # tài liệu in CHK 81, tính ra 82
    assert cmd == 0x03 and c.decode_status(data, (0x45, 0), r, 1.0)
    assert (r.voltage_v, r.soc_pct, r.temperature_c) == (203.11, 0, 27.1)
    assert p.feed(bytes.fromhex("AFFA600903604F570000010F81AFA0")) == [] and p.bad == 1


def test_parser_survives_noise_and_tail_bytes_in_data():
    rnd = random.Random(4); c = tp.SerialCodec(3); p = tp.SerialParser(3)
    frames, stream = [], b""
    for _ in range(300):
        d = bytes(rnd.choice((0xAF, 0xFA, 0xA0, rnd.randrange(256))) for _ in range(rnd.choice((2, 14, 20))))
        frames.append((3, d)); stream += c.build(3, d)
    got = []
    while stream: n = rnd.randrange(1, 9); got += p.feed(stream[:n]); stream = stream[n:]
    assert got == frames
    p2 = tp.SerialParser(3); n = 0
    for _ in range(300):
        n += len(p2.feed(bytes(rnd.randrange(256) for _ in range(20)) + c.build(3, b"\x01\x02")))
    assert n > 270 and len(p2.buf) < 60


def test_can_negative_and_bad_values():
    c, r = tp.CanCodec(0), tp.TabosReading()
    assert c.decode(0x460, bytes((0x60, 3, 0, 0, 0, 0, 0x9C, 0xFF)), r, 1.0) == "cap" and r.temperature_c == -10.0
    assert c.decode(0x460, bytes((0x60, 2, 0, 0, 0, 0, 200, 99)), r, 1.0) is None and r.soc_pct is None
    assert c.decode(0x460, c.request_status(), r, 1.0) is None and c.decode(0x461, bytes(8), r, 1.0) is None
    assert tp.status_flags(0b11000001) == ["over_voltage", "bmu_error", "fan_error"]


def test_charging_ignores_regenerative_braking():
    d = tp.ChargeDetector(); t = 0.0
    def run(a, s):
        nonlocal t
        for _ in range(int(s * 2)): t += 0.5; d.update(a, t)
        return d.charging
    assert not run(-10, 5) and not run(25, 2) and not run(-5, 1) and not run(25, 2)
    assert run(20, 4) and run(-3, 1) and run(20, 1) and not run(-3, 5)
    run(20, 5); assert not d.update(None, t)


# ── đường truyền ─────────────────────────────────────────────────────────────────────────
@pytest.mark.parametrize("gen,addr", [(2, 0), (1, 5)])
def test_can_link(gen, addr):
    bat = CanBattery(addr, gen); k = L.CanLink("canX", addr, sock_factory=lambda: bat)
    for _ in range(6): assert k.poll(0.05)
    check_main(k.reading); r = k.reading
    assert (r.remaining_ah, r.remaining_wh, r.part_number, r.cells, r.fw_version) == (49.8, 1285.0, "LH2560X2CM", 7, 12)
    assert r.cycles == (37 if gen == 2 else None) and not tp.sanity(r)
    assert all(d[0] != 0xF0 and d[0] != 0xAA for _, d in bat.asked), "chỉ được gửi lệnh đọc"
    bat.dead = True
    k.poll(0.05); assert not k.poll(0.05) or not k.poll(0.05); assert "không" in k.problem


def test_can_missing_interface_and_bitrate(monkeypatch):
    k = L.CanLink("can_khong_co")
    assert not k.poll() and "can_khong_co" in k.problem
    monkeypatch.setattr(L.os.path, "exists", lambda p: True)
    run = lambda flags, rate, st="ERROR-ACTIVE": lambda *a, **kw: types.SimpleNamespace(stdout=__import__("json").dumps(
        [{"flags": flags, "linkinfo": {"info_data": {"state": st, "bittiming": {"bitrate": rate}}}}]))
    assert L.can_problem("can0", run(["UP"], 500000)) == ""
    assert "250000" in L.can_problem("can0", run(["UP"], 250000)) and "ip link set" in L.can_problem("can0", run([], 500000))
    assert "bus-off" in L.can_problem("can0", run(["UP"], 500000, "BUS-OFF"))


@pytest.mark.parametrize("kw", [{}, {"noise": True}, {"echo": True}, {"gen": 1}])
def test_serial_link(kw):
    pytest.importorskip("serial")
    bat = SerialBattery(**kw); k = L.SerialLink(bat.port)
    oks = [k.poll() for _ in range(8)]
    assert all(oks), k.problem
    check_main(k.reading); r = k.reading
    assert (r.remaining_ah, r.remaining_wh, r.part_number, r.cells) == (49.8, 1285.0, "LH2560X2CM", 7)
    assert r.cycles == (None if kw.get("gen") == 1 else 37)
    bat.on = False; k.poll(0.05); k.poll(0.05); assert not k.poll(0.05) and k.problem
    bat.on = True; k.poll(); assert k.poll() or k.poll(), "có lại pin thì tự đọc tiếp"
    k.close()


def test_never_talks_to_motor_driver_port(monkeypatch, tmp_path):
    pytest.importorskip("serial")
    bat = SerialBattery(); keya = tmp_path / "keya_driver"; keya.symlink_to(bat.port)
    monkeypatch.setattr(L, "FORBIDDEN_PORTS", (str(keya),))
    k = L.SerialLink(bat.port); assert not k.poll() and "không gửi" in k.problem
    time.sleep(0.1); assert not bat.asked


# ── node ─────────────────────────────────────────────────────────────────────────────────
@pytest.fixture
def node_mod(monkeypatch):
    sys.path.insert(0, os.path.join(HERE, "..", "..", "hiep_robot2", "test"))
    strict = pytest.importorskip("strict_msg")
    if strict.load("BmsState") is None: pytest.skip("không có agv_interfaces bên cạnh")
    class Node:
        params = {}
        def __init__(s, name): s.p, s.pubs, s.timers = {}, {}, []
        def declare_parameter(s, n, v): s.p[n] = s.params.get(n, v)
        def get_parameter(s, n): return types.SimpleNamespace(value=s.p[n])
        def create_publisher(s, t, topic, q):
            box = s.pubs[topic] = []; return types.SimpleNamespace(publish=lambda m: (isinstance(m, t) or 1 / 0) and box.append(m))
        def create_timer(s, dt, f): s.timers.append(f)
        def get_logger(s): return types.SimpleNamespace(info=lambda *a: None, warning=lambda *a: None)
        def get_clock(s): return types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_msg=lambda: 0))
        def destroy_node(s): return True
    class Battery:
        POWER_SUPPLY_STATUS_CHARGING, POWER_SUPPLY_STATUS_DISCHARGING, POWER_SUPPLY_TECHNOLOGY_LION = 1, 2, 2
        def __init__(s): s.header = types.SimpleNamespace(stamp=None)
    mk = lambda n, **k: monkeypatch.setitem(sys.modules, n, types.SimpleNamespace(**k))
    mk("rclpy"); mk("rclpy.node", Node=Node); mk("sensor_msgs"); mk("sensor_msgs.msg", BatteryState=Battery)
    mk("agv_interfaces"); mk("agv_interfaces.msg", **{n: strict.load(n) for n in ("BmsState", "CommLink", "Heartbeat")})
    monkeypatch.delitem(sys.modules, "agv_bms_can.tabos_bms_node", raising=False)
    import importlib
    return importlib.import_module("agv_bms_can.tabos_bms_node"), Node


def test_node_reads_battery_and_reports_loss(node_mod, monkeypatch):
    M, Node = node_mod; bat = CanBattery(dead=True, bat=dict(BAT, i=2000))
    monkeypatch.setattr(M, "make_link", lambda *a: L.CanLink("canX", 0, sock_factory=lambda: bat))
    Node.params = {"rx_timeout_s": 1.5, "charge_hold_s": 0.4}
    n = M.TabosBmsNode(); last = lambda t: n.pubs[t][-1]
    n._publish(); assert not last("/agv/bms/state").online and math.isnan(last("/agv/bms/state").voltage_v) and not n.pubs["/battery_state"]
    bat.dead = False
    for _ in range(12): time.sleep(0.25); n._publish()
    m, b, k = last("/agv/bms/state"), last("/battery_state"), last("/agv/comm/link")
    assert m.online and m.soc_pct == 83 and m.cells == 7 and m.time_to_full_min == -1 and m.charging
    assert abs(b.percentage - 0.83) < 1e-9 and b.power_supply_status == 1 and b.voltage == 26.12 and b.charge == 49.8
    assert k.name == "bms_can0" and k.last_error_code == ""
    gaps = [b - a for (a, _), (b, _) in zip(bat.asked, bat.asked[1:])]
    assert min(gaps) > 0.45, "tài liệu yêu cầu các lần hỏi cách nhau ít nhất 0,5 s"
    bat.dead = True; time.sleep(2.6); cnt = len(n.pubs["/battery_state"]); n._publish()
    m = last("/agv/bms/state")
    assert not m.online and not m.charging and m.soc_pct == -1 and m.detail and len(n.pubs["/battery_state"]) == cnt
    assert last("/agv/comm/link").last_error_code == "E007"
    n.destroy_node(); assert not n._thread.is_alive()


def test_node_sim_mode(node_mod):
    M, Node = node_mod; Node.params = {"sim_mode": True}
    n = M.TabosBmsNode(); n._publish()
    assert n.pubs["/agv/bms/state"][-1].online and 0.8 < n.pubs["/battery_state"][-1].percentage < 0.83


def test_check_tool(tmp_path, monkeypatch, capsys):
    pytest.importorskip("serial"); monkeypatch.chdir(tmp_path)
    from agv_bms_can import tabos_check
    bat = SerialBattery()
    assert tabos_check.main(["--serial", bat.port, "--seconds", "3.4"]) == 0
    out = capsys.readouterr().out
    assert "SOC 83%" in out and "26.12 V" in out and "bình thường" in out
    log = next(tmp_path.glob("tabos_check_*.log")).read_text(encoding="utf-8")
    assert "tx af fa 60 05 01 60 7f 00" in log and " rx " in log
    assert tabos_check.main(["--can", "can_khong_co", "--seconds", "0.6"]) == 1


def test_borrow_plc_cable_only_when_asked(monkeypatch, tmp_path):
    pytest.importorskip("serial"); monkeypatch.chdir(tmp_path)
    from agv_bms_can import tabos_check
    bat = SerialBattery(); plc = tmp_path / "plc"; plc.symlink_to(bat.port); keya = tmp_path / "keya"; keya.symlink_to(bat.port)
    monkeypatch.setattr(L, "FORBIDDEN_PORTS", (str(plc),))
    k = L.SerialLink(str(plc)); assert not k.poll()
    k = L.SerialLink(str(plc), allow=(str(plc),)); assert k.poll(); k.close()
    monkeypatch.setattr(L, "FORBIDDEN_PORTS", ("/dev/agv_plc_rs232", str(keya)))
    assert tabos_check.main(["--serial", bat.port, "--dung-cap-plc", "--seconds", "0.6"]) == 1, "cổng driver động cơ luôn bị chặn"
