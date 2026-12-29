"""5.4.1 — khung thật ghi được từ pin Tabos trên máy của anh (25/12/2026), và đặt tên cổng khi đã biết cổng."""
import os, sys
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, "..")); sys.path.insert(0, HERE)
from agv_bms_can import dat_ten_cong_pin as D, tabos_protocol as tp
from test_cong_pin_4301 import plug

MAIN = "af fa 60 11 03 60 09 df 00 00 00 22 00 00 00 00 00 00 00 e0 be af a0"
CAP = "af fa 60 09 03 60 00 61 08 ff 15 23 6c af a0"
INFO = "af fa 60 0f db 00 3d 3d 4e 4f 3d 44 41 54 41 3d 07 79 75 af a0"


def test_real_frames():
    c, p, r = tp.SerialCodec(0), tp.SerialParser(0), tp.TabosReading()
    (cmd, d), = p.feed(bytes.fromhex(MAIN)); assert cmd == tp.CMD_STATUS_REPLY and c.decode_status(d, tp.ASK_MAIN, r, 1.0)
    (cmd, d), = p.feed(bytes.fromhex(CAP)); assert c.decode_status(d, tp.ASK_CAPACITY, r, 1.0)
    (cmd, d), = p.feed(bytes.fromhex(INFO)); assert cmd == tp.CMD_INFO_REPLY; c.decode_info(d, r, 1.0)
    assert (r.soc_pct, r.voltage_v, r.current_a, r.temperature_c, r.soh_pct) == (34, 25.27, 0.0, 22.4, 97)
    assert abs(r.remaining_ah - 23.03) < .01 and abs(r.remaining_wh - 541.1) < .1 and r.cells == 7
    assert r.part_number == "" and not tp.sanity(r)


def test_name_known_port(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path); plug(tmp_path, "ttyUSB0", "1-2", "067b", "23a3", "AAAA1111"); root = str(tmp_path / "tty")
    plc = tmp_path / "plc"; plc.symlink_to("/dev/ttyUSB0"); f = tmp_path / D.RULE_FILE
    assert D.by_port("/dev/ttyUSB7", root, lambda p: "") == 1 and D.by_port("/dev/ttyUSB0", root, lambda p: "im lặng") == 1 and not f.exists()
    assert D.by_port("/dev/ttyUSB0", root, lambda p: "", str(tmp_path / "khong_co")) == 0
    assert 'ATTRS{serial}=="AAAA1111"' in f.read_text(encoding="utf-8")


def test_reopens_when_cable_moved_silently(tmp_path):
    import pytest; pytest.importorskip("serial")
    from agv_bms_can import tabos_link as L
    from test_tabos_430 import SerialBattery
    old, new, port = SerialBattery(), SerialBattery(), tmp_path / "agv_bms"
    port.symlink_to(old.port); k = L.SerialLink(str(port)); assert k.poll()
    old.on = False; port.unlink(); port.symlink_to(new.port)
    assert any(k.poll(0.05) for _ in range(2 * L.REOPEN_AFTER + 4)); k.close()
