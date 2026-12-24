"""Kiểm tay cầm, KHÔNG làm xe chạy:   ros2 run agv_control gamepad_check   (hoặc python3 -m agv_control.gamepad_check)

Hiện tay cầm nhận được, pin, nhịp sóng, từng nút, và tốc độ xe SẼ nhận nếu chương trình lái đang chạy."""
from __future__ import annotations

import sys
import time

from agv_control import gamepad_core as C
from agv_control.gamepad_dev import PadReader, battery, scan

HELP = {"permission": "Thấy tay cầm nhưng không có quyền đọc. Cài quy tắc udev (xem CHANGES_5.2.2.md), rồi rút ra cắm lại.",
        "driver": "Thấy tay cầm nhưng Linux chưa dùng đúng driver. Chạy: sudo modprobe hid-playstation, rồi rút ra cắm lại."}


def bar(v: float, n: int = 9) -> str:
    k = round((max(-1.0, min(1.0, v)) + 1) / 2 * (n - 1))
    return "[" + "".join("#" if i == k else "-" for i in range(n)) + "]"


def main() -> None:
    found = scan()
    print("Tay cầm Linux đang thấy:" if found else "Chưa thấy tay cầm nào. Cắm dây USB hoặc ghép Bluetooth, chương trình tự nhận.")
    for d in found:
        print(f"  {d['model']}  {d['bus']}  {d['node']}  pin {battery(d['uniq']) if battery(d['uniq']) is not None else '?'} %"
              f"  nhịp sóng: {'có' if d['beat'] else 'KHÔNG'}  {'' if d['supported'] else '(không hỗ trợ)'}{'' if d['readable'] else '(không có quyền đọc)'}")
    print("Bấm thử L1, R1, R2 và hai cần. Ctrl+C để thoát.\n")
    from agv_control.gamepad_teleop_node import CFG, load_cfg
    cfg = load_cfg(CFG); r, t = PadReader(), C.Teleop(cfg); r.swap = cfg["swap"]; r.start()
    print("Tay cầm USB phổ thông: đèn ANALOG phải sáng thì cần phải mới dùng được. Nút không khớp tên thì bật \"Đổi L1 R1 với L2 R2\" trong Cài đặt HMI.")
    last, told = time.monotonic(), ""
    try:
        while True:
            time.sleep(0.05); now = time.monotonic(); p = r.get(); o = t.step(p, C.Robot(mode=C.MANUAL), now - last); last = now
            if not p.present:
                m = HELP.get(r.problem, r.problem) or "Đang chờ tay cầm..."
                if m != told:
                    told = m; print("\r\033[K" + m)
                continue
            told = ""
            sys.stdout.write(f"\r\033[KL1 {'■' if p.l1 else '·'}  R1 {'■' if p.r1 else '·'}  R2 {p.r2 * 100:3.0f} %   tiến/lùi {bar(p.ly)}  quay {bar(p.lx if cfg['steer'] == 'left' else p.rx)}   "
                             f"sóng {'tốt' if p.age < C.LINK_S or not p.beat else 'MẤT'}   xe sẽ chạy {o.lin:+.2f} m/s, quay {o.ang:+.2f}"
                             f"{'  NHANH' if o.fast else ''}{'  PHANH' if o.brake else ''}{'  thả L1 rồi bấm lại' if o.why == 'rearm' else ''}{'  giữ yên quá lâu, nhích cần' if o.why == 'silent' else ''}")
            sys.stdout.flush()
    except KeyboardInterrupt:
        print()
    finally:
        r.stop()


if __name__ == "__main__":
    main()
