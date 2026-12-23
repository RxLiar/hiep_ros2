"""4.30.1 — đặt tên cổng RS232 của pin (sysfs giả) và cấu hình mặc định dùng serial."""
import os, sys
import pytest
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, os.path.join(HERE, ".."))
from agv_bms_can import dat_ten_cong_pin as D


def plug(base, tty, usb, vid, pid, serial=""):
    dev = base / "devices" / usb; port = dev / f"{usb}:1.0" / tty; port.mkdir(parents=True)
    for n, v in (("idVendor", vid), ("idProduct", pid), ("serial", serial)):
        if v: (dev / n).write_text(v + "\n")
    c = base / "tty" / tty; c.mkdir(parents=True); (c / "device").symlink_to(port)


@pytest.mark.parametrize("serial,expect", [("ABCD1234", 'ATTRS{serial}=="ABCD1234"'), ("", 'KERNELS=="1-4"'), ("DQEGb2A7N11", 'KERNELS=="1-4"')])
def test_rule_for_second_pl2303(tmp_path, monkeypatch, serial, expect):
    monkeypatch.chdir(tmp_path)
    plug(tmp_path, "ttyUSB0", "1-2", "1a86", "7523"); plug(tmp_path, "ttyUSB1", "1-3", "067b", "23a3", "DQEGb2A7N11")
    real = D.time.sleep; done = []
    def sleep(_):
        if len(done) == 1: plug(tmp_path, "ttyUSB2", "1-4", "067b", "23a3", serial)
        done.append(1); real(0.001)
    monkeypatch.setattr(D.time, "sleep", sleep)
    assert D.main(str(tmp_path / "tty"), lambda *_: "", 2.0) == 0
    line = (tmp_path / D.RULE_FILE).read_text(encoding="utf-8").splitlines()[1]
    assert expect in line and 'SYMLINK="agv_bms"' in line and "SYMLINK+=" not in line and line.count("==") == 4
    assert D.RULE_FILE > "99-tbd-amra.rules"


def test_nothing_plugged(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path); (tmp_path / "tty").mkdir()
    assert D.main(str(tmp_path / "tty"), lambda *_: "", 0.4) == 1 and not (tmp_path / D.RULE_FILE).exists()


def test_default_config_is_serial():
    yaml = pytest.importorskip("yaml")
    p = yaml.safe_load(open(os.path.join(HERE, "..", "config", "bms_can.yaml"), encoding="utf-8"))["agv_bms_can"]["ros__parameters"]
    assert (p["transport"], p["serial_port"], p["protocol_profile"]) == ("serial", "/dev/agv_bms", "tabos")
