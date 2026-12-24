"""Kiểm driver KEYA trên bàn, không cần node ROS nào chạy (tắt node KEYA trước vì chỉ một chương trình được giữ cổng).

  ros2 run hiep_robot2 keya_check                    đọc phiên bản, điện áp, nhiệt độ, lỗi, encoder (KHÔNG làm motor quay)
  ros2 run hiep_robot2 keya_check --ti-so            đo tỉ số truyền: quay tay bánh xe đúng 1 vòng (hoặc --vong 5)
  ros2 run hiep_robot2 keya_check --quay 3           quay thử từng motor ở 3 % tốc độ định mức trong 2 s (KÊ BÁNH KHỎI ĐẤT)
Thêm --cong /dev/ttyUSB0, --kieu rs232|rs485, --id 1 khi cần. Không ghi --kieu thì tự thử cả hai.
"""
from __future__ import annotations

import argparse
import sys
import time

import serial

from . import keya_protocol as K

MAX_PCT = 10.0


class Bus:
    def __init__(self, port: str, kind: str, node_id: int) -> None:
        self.s = serial.Serial(port, 115200, timeout=0.005, write_timeout=0.1, exclusive=True)
        self.c = K.Codec(kind, node_id)
        self.kind = kind

    def ask(self, code: int, wait: float = 0.06):
        q = self.c.query(code)
        self.s.reset_input_buffer(); self.c.reset(); self.s.write(q)
        end, echo = time.monotonic() + wait, None
        while time.monotonic() < end:
            for r in self.c.feed(self.s.read(64)):
                if r.code == code:
                    if not K.is_zero(r):
                        return r
                    echo = r                     # toàn số 0: có thể là lệnh dội lại, chờ thêm xem có câu thật không
        return echo

    def drive(self, a: int, b: int, mask: int) -> None:
        self.s.write(self.c.speed(a, b, mask) if mask else self.c.disable())
        time.sleep(0.004)

    def encoder(self):
        for _ in range(5):
            r = self.ask(K.QUERY_ENCODER)
            if r:
                return K.decode_encoder(r)
        raise SystemExit("Driver không trả lời câu hỏi encoder.")

    def faults(self):
        r = self.ask(K.QUERY_FAULT)
        return K.decode_fault(r) if r else None

    def close(self) -> None:
        self.s.close()


def delta(now: int, before: int) -> int:
    d = (now - before) & 0xFFFFFFFF
    return d - (1 << 32) if d & 0x80000000 else d


def find(port: str, kinds, node_id: int):
    for kind in kinds:
        b = Bus(port, kind, node_id)
        for _ in range(4):
            r = b.ask(K.QUERY_VOLTAGE)
            if r and not K.is_zero(r):
                return b
        b.close()
    return None


def show(b: Bus) -> None:
    v, t, f, e = b.ask(K.QUERY_VOLTAGE), b.ask(K.QUERY_TEMPERATURE), b.faults(), b.encoder()
    ver = b.ask(K.QUERY_VERSION)
    print(f"  Kiểu truyền      {b.kind.upper()}" + (" (bộ chuyển có dội lệnh)" if b.c.echo_seen else ""))
    if ver:
        print(f"  Phiên bản driver {int.from_bytes(ver.data[:4], 'big')}")
    if v:
        print(f"  Điện áp          {v.data[0]} V")
        if v.data[0] < 21:
            print("    ! Thấp: pin 7 cell NCM cạn ở khoảng 21 V")
    if t:
        d, a, m = K.decode_temperature(t, b.c.rs485)
        print(f"  Nhiệt độ         driver {d} °C, motor A {a if a is not None else 'không có cảm biến'}, motor B {m if m is not None else 'không có cảm biến'}")
    if f:
        for n, c in zip("AB", f):
            bad = K.fault_text(c & ~K.COMM_BITS)          # "mất truyền thông" lúc chưa ai gửi lệnh là bình thường
            print(f"  Motor {n}          {'LỖI: ' + bad if bad else 'không lỗi'}{' (đang tắt)' if c & 1 else ' (đang bật)'}")
    print(f"  Encoder          A {e[0]}   B {e[1]}")


def ratio(b: Bus, turns: float) -> None:
    b.drive(0, 0, 0)
    e0 = b.encoder()
    print(f"\nĐánh dấu một điểm trên bánh. Quay tay MỘT bánh đúng {turns:g} vòng theo chiều xe TIẾN rồi nhấn Enter.")
    print("(Motor có phanh thì phải nhả phanh trước.)")
    input()
    d = [delta(x, y) for x, y in zip(b.encoder(), e0)]
    i = 0 if abs(d[0]) >= abs(d[1]) else 1
    if abs(d[i]) < 5000:
        print("Encoder gần như không đổi: kiểm dây encoder (đầu DB15) hoặc phanh."); return
    g = abs(d[i]) / 10000.0 / turns
    print(f"  Motor {'AB'[i]}: {d[i]:+d} xung  ->  gear_ratio ≈ {g:.2f}   (hộp số thường là số tròn: 5, 7, 10, 15, 20...)")
    print(f"  Bánh Ø 200 mm, motor 1500 rpm: nhanh nhất {K.max_wheel_speed_mps(1500, g, 0.1):.2f} m/s")
    print(f"  Chiều tiến cho số đếm {'TĂNG' if d[i] > 0 else 'GIẢM -> đặt ' + ('left' if i == 0 else 'right') + '_reversed: true'}"
          "  (nếu motor A là bánh trái, B là bánh phải)")


def spin(b: Bus, pct: float, secs: float, yes: bool) -> None:
    pct = max(-MAX_PCT, min(MAX_PCT, pct))
    f = b.faults()
    if f and any(K.real_faults(c) & ~K.COMM_BITS for c in f):
        print("Driver đang báo lỗi, không quay thử."); return
    if not yes and input(f"\nBÁNH ĐÃ KÊ KHỎI ĐẤT, không ai chạm vào bánh, E-stop trong tầm tay? Gõ CO để quay từng motor ở {pct:g} %: ").strip().upper() != "CO":
        print("Đã huỷ."); return
    try:
        for i, name in enumerate("AB"):
            e0, t0, rpm = b.encoder(), time.monotonic(), 0
            c = [0, 0]; c[i] = int(pct * 100)
            while time.monotonic() - t0 < secs:
                b.drive(c[0], c[1], 1 << i)
                r = b.ask(K.QUERY_SPEED, 0.02)
                rpm = K.decode_pair(r)[i] if r else rpm
            f = b.faults()
            b.drive(0, 0, 0)
            d = [delta(x, y) for x, y in zip(b.encoder(), e0)]
            want = pct / 100 * 1500
            print(f"  Motor {name}: lệnh {want:+.0f} rpm, đo {rpm:+d} rpm, encoder {d[i]:+d} xung (motor kia {d[1 - i]:+d})", end="  ")
            if f and K.real_faults(f[i]):
                print("-> LỖI:", K.fault_text(f[i]))
            elif abs(d[i]) < 100:
                print("-> KHÔNG QUAY: kiểm 0019/0020 trong phần mềm KEYA, dây U V W")
            elif d[i] * want < 0:
                print("-> encoder NGƯỢC chiều lệnh: báo tôi, đừng cho chạy tiếp")
            else:
                print("-> đạt. Nhìn bánh: nếu quay LÙI thì đặt", ("left" if i == 0 else "right") + "_reversed: true")
            time.sleep(1.0)
    finally:
        for _ in range(3):
            b.drive(0, 0, 0)


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--cong", default="/dev/keya_driver"); p.add_argument("--kieu", choices=("rs485", "rs232"))
    p.add_argument("--id", type=int, default=1); p.add_argument("--ti-so", action="store_true"); p.add_argument("--vong", type=float, default=1.0)
    p.add_argument("--quay", type=float, metavar="PHAN_TRAM"); p.add_argument("--giay", type=float, default=2.0)
    p.add_argument("--dong-y", action="store_true", help=argparse.SUPPRESS)
    o = p.parse_args()
    try:
        b = find(o.cong, (o.kieu,) if o.kieu else ("rs485", "rs232"), o.id)
    except serial.SerialException as exc:
        sys.exit(f"Không mở được {o.cong}: {exc}\nNode KEYA còn chạy không? Tên cổng đúng chưa (ls -l /dev/ttyUSB* /dev/keya_driver)?")
    if b is None:
        sys.exit("Driver không trả lời. Kiểm lần lượt:\n"
                 "  1. Đèn driver sáng, nguồn DC+ / DC- từ 18 V trở lên\n"
                 "  2. Tham số 0019 = 7 (RS485) hoặc 3 (RS232); đổi xong phải tắt nguồn bật lại\n"
                 "  3. RS485: chân 21 = A, 22 = B, 28 = S-GND, thử đảo A/B. RS232: 23 = TX, 24 = RX, 28 = S-GND\n"
                 "  4. ID driver (tham số 0018) khớp --id")
    print("Driver KEYA trả lời:"); show(b)
    if o.ti_so:
        ratio(b, o.vong)
    if o.quay is not None:
        spin(b, o.quay, max(0.5, min(5.0, o.giay)), o.dong_y)
    b.close()


if __name__ == "__main__":
    main()
