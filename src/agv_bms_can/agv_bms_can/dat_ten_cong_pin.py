#!/usr/bin/env python3
"""dat_ten_cong_pin — đặt tên cố định /dev/agv_bms cho cáp USB-RS232 của pin (không cần ROS, không cần sudo để chạy).

Nhận ra cáp bằng cách rút ra cắm lại, rồi ghi file 99-z-agv-bms.rules ở thư mục hiện tại. File này chạy sau 99-tbd-amra.rules
và THAY tên, để cáp của pin không bao giờ mang tên agv_plc_rs232 hay keya_driver.

  python3 dat_ten_cong_pin.py                         rút ra, cắm lại để nhận cáp
  python3 dat_ten_cong_pin.py --cong /dev/ttyUSB0     (5.4.1) đã biết cổng: đọc thử pin, trả lời đúng mới ghi"""
from __future__ import annotations

import argparse
import os
import sys
import time

RULE_FILE = "99-z-agv-bms.rules"


def _read(path: str) -> str:
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except OSError:
        return ""


def adapters(root: str = "/sys/class/tty") -> dict[str, dict]:
    """{ttyUSB0: {vid, pid, serial, usb}}"""
    out = {}
    for tty in sorted(os.listdir(root)) if os.path.isdir(root) else []:
        if not tty.startswith(("ttyUSB", "ttyACM")):
            continue
        p = os.path.realpath(os.path.join(root, tty, "device"))
        while len(p) > 1 and not os.path.exists(os.path.join(p, "idVendor")):
            p = os.path.dirname(p)
        if len(p) > 1:
            out[tty] = {"vid": _read(p + "/idVendor"), "pid": _read(p + "/idProduct"), "serial": _read(p + "/serial"),
                        "usb": os.path.basename(p)}
    return out


def rule(a: dict, others: list[dict]) -> tuple[str, str]:
    """(dòng quy tắc, cách nhận ra). Có số sê-ri riêng thì theo sê-ri, không thì theo ổ cắm USB."""
    key = lambda d: (d["vid"], d["pid"], d["serial"])  # noqa: E731
    head = f'SUBSYSTEM=="tty", ATTRS{{idVendor}}=="{a["vid"]}", ATTRS{{idProduct}}=="{a["pid"]}", '
    safe = a["serial"] and all(c.isalnum() or c in "-_." for c in a["serial"]) and len(a["serial"]) > 4
    if safe and all(key(a) != key(o) for o in others):
        return head + f'ATTRS{{serial}}=="{a["serial"]}", SYMLINK="agv_bms", MODE="0666"', "sê-ri"
    return head + f'KERNELS=="{a["usb"]}", SYMLINK="agv_bms", MODE="0666"', "ổ cắm"


def main(root: str = "/sys/class/tty", ask=input, wait_s: float = 30.0) -> int:
    ask("RÚT cáp USB của pin ra khỏi máy tính (giữ nguyên cáp PLC và KEYA), rồi bấm Enter... ")
    time.sleep(min(1.0, wait_s))
    before = adapters(root)
    print("Đang có:", ", ".join(f"{t} ({a['vid']}:{a['pid']})" for t, a in before.items()) or "không cáp nào")
    print(f"Giờ CẮM cáp của pin vào (chờ {wait_s:g} giây)...")
    known, new, end = {a["usb"] for a in before.values()}, {}, time.monotonic() + wait_s
    while not new and time.monotonic() < end:
        time.sleep(0.3)
        new = {t: a for t, a in adapters(root).items() if a["usb"] not in known}
    if len(new) != 1:
        print("Không nhận ra đúng một cáp mới. Thử lại, và chỉ cắm mỗi cáp của pin.\nĐã biết cổng của pin thì chạy: python3 dat_ten_cong_pin.py --cong /dev/ttyUSB0")
        return 1
    (tty, a), = new.items()
    return save(tty, a, list(before.values()))


def save(tty: str, a: dict, others: list[dict]) -> int:
    text, how = rule(a, others)
    with open(RULE_FILE, "w", encoding="utf-8") as f:
        f.write(f"# Cáp RS232 / RS485 của pin Tabos (4.30.1), nhận theo {how}. Phải đứng sau 99-tbd-amra.rules.\n{text}\n")
    print(f"Cáp của pin: {tty}, {a['vid']}:{a['pid']}, sê-ri '{a['serial'] or 'không có'}'.")
    if how == "ổ cắm":
        print("Cáp không có số sê-ri riêng: từ nay phải luôn cắm vào ĐÚNG ổ USB này.")
    print(f"""Đã ghi {os.path.abspath(RULE_FILE)}. Chạy tiếp:
  sudo cp {RULE_FILE} /etc/udev/rules.d/
  sudo udevadm control --reload-rules && sudo udevadm trigger --subsystem-match=tty
  ls -l /dev/agv_bms /dev/agv_plc_rs232 /dev/keya_driver     # ba tên phải trỏ tới ba cổng KHÁC nhau""")
    return 0


def answers(port: str, polls: int = 8) -> str:
    """Đọc thử pin. Trả về "" khi pin trả lời, không thì lý do."""
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
    from agv_bms_can.tabos_link import SerialLink
    link = SerialLink(port, 0, None, ("/dev/agv_plc_rs232",))
    try:
        for _ in range(polls):
            if link.poll():
                r = link.reading
                print(f"Pin trả lời ở {port}: {r.soc_pct}%, {r.voltage_v:.2f} V.")
                return ""
            time.sleep(0.5)
        return link.problem or "pin không trả lời"
    finally:
        link.close()


def by_port(port: str, root: str = "/sys/class/tty", check=answers, plc: str = "/dev/agv_plc_rs232") -> int:
    tty, found = os.path.basename(os.path.realpath(port)), adapters(root)
    if tty not in found:
        print(f"Không có cáp USB nào ở {port}. Đang có: {', '.join(found) or 'không cáp nào'}")
        return 1
    if why := check(port):
        print(f"Chưa đặt tên: {why}")
        return 1
    if os.path.exists(plc) and os.path.basename(os.path.realpath(plc)) == tty:
        print("Lưu ý: cáp này đang mang tên cáp PLC. Từ nay nó là cáp của pin; bo PLC cần một cáp khác.")
    return save(tty, found[tty], [a for t, a in found.items() if t != tty])


def cli() -> int:
    ap = argparse.ArgumentParser(description="Đặt tên cố định /dev/agv_bms cho cáp của pin")
    ap.add_argument("--cong", metavar="/dev/ttyUSB0", help="cổng đang nối với pin (đã đọc được bằng tabos_check)")
    a = ap.parse_args()
    return by_port(a.cong) if a.cong else main()


if __name__ == "__main__":
    sys.exit(cli())
