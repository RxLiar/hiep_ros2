#!/usr/bin/env python3
"""dat_ten_cong_pin — đặt tên cố định /dev/agv_bms cho cáp USB-RS232 của pin (không cần ROS, không cần sudo để chạy).

Nhận ra cáp bằng cách rút ra cắm lại, rồi ghi file 99-z-agv-bms.rules ở thư mục hiện tại. File này chạy sau 99-tbd-amra.rules
và THAY tên, để cáp của pin không bao giờ mang tên agv_plc_rs232 hay keya_driver."""
from __future__ import annotations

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
        print("Không nhận ra đúng một cáp mới. Thử lại, và chỉ cắm mỗi cáp của pin.")
        return 1
    (tty, a), = new.items()
    text, how = rule(a, list(before.values()))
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


if __name__ == "__main__":
    sys.exit(main())
