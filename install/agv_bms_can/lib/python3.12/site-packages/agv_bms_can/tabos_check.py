#!/usr/bin/env python3
"""tabos_check — thử đọc pin Tabos lần đầu, KHÔNG cần ROS. Chỉ gửi lệnh đọc, không đổi cài đặt của pin.

  python3 tabos_check.py --can can0
  python3 tabos_check.py --serial /dev/ttyUSB1
  python3 tabos_check.py --serial /dev/agv_plc_rs232 --dung-cap-plc     (mượn cáp của PLC, đã rút khỏi bo PLC)
Dừng agv_bms_can trước khi chạy. Mọi khung thô được ghi vào tabos_check_<giờ>.log để gửi lại khi số liệu lạ.
"""
from __future__ import annotations

import argparse
import os
import sys
import time

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from agv_bms_can import tabos_protocol as tp  # noqa: E402
from agv_bms_can.tabos_link import make_link  # noqa: E402

FLAG_VI = dict(zip(tp.STATUS_BITS, ("quá áp", "thấp áp", "quá dòng sạc", "quá dòng xả", "quá nóng", "quá lạnh", "lỗi BMU", "lỗi quạt")))


def line(r: tp.TabosReading) -> str:
    f = lambda v, u, p=1: "—" if v is None else f"{v:.{p}f}{u}"  # noqa: E731
    return (f"SOC {f(r.soc_pct, '%', 0)}  {f(r.voltage_v, ' V', 2)}  {f(r.current_a, ' A', 2)}  {f(r.temperature_c, ' °C')}  "
            f"còn {f(r.remaining_ah, ' Ah')} / {f(r.remaining_wh, ' Wh', 0)}  SOH {f(r.soh_pct, '%', 0)}  chu kỳ {f(r.cycles, '', 0)}  "
            f"trạng thái {', '.join(FLAG_VI[k] for k in tp.status_flags(r.status)) or 'bình thường'}")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description="Thử đọc pin Tabos LH (model có COM)")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--can", metavar="can0", help="giao diện SocketCAN, 500 kbps")
    g.add_argument("--serial", metavar="/dev/ttyUSB1", help="cổng RS232 / RS485, 19200 8N1")
    ap.add_argument("--address", type=int, default=0, help="số công tắc xoay của BMU, 0–15 (mặc định 0)")
    ap.add_argument("--dung-cap-plc", action="store_true",
                    help="mượn cáp USB-RS232 của PLC (đã rút khỏi bo PLC và cắm sang pin)")
    ap.add_argument("--seconds", type=float, default=30.0)
    a = ap.parse_args(argv)
    path = f"tabos_check_{time.strftime('%Y%m%d_%H%M%S')}.log"
    log = open(path, "w", encoding="utf-8")
    t0 = time.monotonic()

    def raw(direction, data):
        log.write(f"{time.monotonic() - t0:9.3f} {direction} {data.hex(' ')}\n")
    try:
        link = make_link("can" if a.can else "serial", a.can or "can0", a.serial or "", a.address, raw,
                         ("/dev/agv_plc_rs232",) if a.dung_cap_plc else ())
    except ValueError as exc:
        print(exc)
        return 2
    good = n = 0
    last_problem = None
    print(f"Đọc pin qua {a.can or a.serial}, địa chỉ {a.address}, {a.seconds:g} giây. Ctrl+C để dừng.")
    try:
        while time.monotonic() - t0 < a.seconds:
            t = time.monotonic()
            ok = link.poll()
            if link._n % 2 or link.problem:                      # lượt số chính
                n += 1
                good += ok
                if ok:
                    print(time.strftime("%H:%M:%S"), line(link.reading)); log.write("# " + line(link.reading) + "\n")
                elif link.problem != last_problem:
                    print("  ✕", link.problem); log.write("# " + link.problem + "\n")
                last_problem = link.problem
            time.sleep(max(0.0, tp.MIN_PERIOD_S - (time.monotonic() - t)))
    except KeyboardInterrupt:
        print()
    finally:
        link.close()
        log.close()
    r = link.reading
    print(f"\nTrả lời đủ {good}/{n} lượt, lỗi {link.errors}.")
    if r.part_number or r.cells:
        print(f"Mã hàng '{r.part_number}', {r.cells} cell, phiên bản {r.fw_version}.")
    for w in tp.sanity(r):
        print("  ⚠", w)
    print(f"Khung thô: {os.path.abspath(path)}")
    if good:
        print("Hãy so với đồng hồ đo: điện áp lệch không quá 0,2 V; dòng ÂM khi xe chạy, DƯƠNG khi sạc.")
    return 0 if good and not tp.sanity(r) else 1


if __name__ == "__main__":
    sys.exit(main())
