"""Driver KEYA KYDAS4402A giả trên cổng serial ảo, viết theo tài liệu KYDAS-S2A V2.3 (không dùng mã của node thật).

RS485: khung có ID + checksum, bus nửa song công (nói đè lên câu trả lời thì cả hai cùng hỏng). RS232: khung cũ.
Mất lệnh quá 1000 ms thì tự tắt và báo lỗi 16. Lệnh -10000..10000 = -tốc độ định mức..+tốc độ định mức, dốc tăng tốc theo tham số 0013.
Chạy riêng:  ros2 run agv_sim keya_gia            (cổng /tmp/keya_gia)
"""
import os
import select
import struct
import threading
import time
import tty

N = 12


class KeyaGia:
    def __init__(self, transport="rs485", node_id=1, link="/tmp/keya_gia", rated=1500.0, ramp_s=1.0, tau=0.05, echo=False):
        self.rs485, self.id, self.rated, self.ramp, self.tau, self.echo = transport == "rs485", node_id, rated, ramp_s, tau, echo
        self.cmd = [0.0, 0.0]; self.set = [0.0, 0.0]; self.rpm = [0.0, 0.0]; self.pos = [0.0, 0.0]
        self.en = [False, False]; self.fault = [0, 0]; self.volt, self.temp = 25, 34
        self.t_step = time.monotonic(); self.t_cmd = 0.0; self.collisions = self.frames = self.bad = 0; self.cut = False
        self.m, self.s = os.openpty(); tty.setraw(self.m); tty.setraw(self.s)
        self.link = link
        if os.path.islink(link):
            os.unlink(link)
        os.symlink(os.ttyname(self.s), link)
        self.lock = threading.Lock(); self.run = True
        threading.Thread(target=self._io, daemon=True).start()

    # ---- motor
    def step(self, dt):
        with self.lock:
            self.t_step = time.monotonic()
            if time.monotonic() - self.t_cmd > 1.0:
                self.en = [False, False]; self.fault = [f | 0x8000 for f in self.fault]
            for i in (0, 1):
                live = self.en[i] and not self.fault[i]
                want = self.cmd[i] / 10000.0 * self.rated if live else 0.0
                d = self.rated / self.ramp * dt * (1.0 if live else 3.0)
                self.set[i] += max(-d, min(d, want - self.set[i]))
                self.rpm[i] += (self.set[i] - self.rpm[i]) * min(1.0, dt / self.tau)
                self.pos[i] += self.rpm[i] / 60.0 * 10000.0 * dt

    def words(self):
        return [f | (0 if self.en[i] and not f else 1) for i, f in enumerate(self.fault)]

    # ---- serial
    def _read(self, wait):
        return os.read(self.m, 256) if select.select([self.m], [], [], wait)[0] else b""

    def _io(self):
        buf = b""
        while self.run:
            d = self._read(0.02)
            if self.cut:
                buf = b""; continue
            if not d:
                buf = b""; continue
            if self.echo:
                os.write(self.m, d)
            buf += d
            while len(buf) >= N:
                f, buf = buf[:N], buf[N:]
                if self.rs485 and (f[1] != self.id or sum(f[:11]) & 255 != f[11]):
                    self.bad += 1; buf = b""; break
                r = self._frame(f)
                if r is None:
                    continue
                if self.rs485:
                    late = buf or self._read(0.002)        # 1 ms xoay chiều + 1 ms truyền: ai nói lúc này là đè lên câu trả lời
                    if late:
                        self.collisions += 1; buf = b""; break
                os.write(self.m, r)

    def _frame(self, f):
        with self.lock:
            self.frames += 1
            if f[0] == 0xE0:
                en = f[2] if self.rs485 else f[1]
                a, b = struct.unpack(">ii", f[3:11] if self.rs485 else f[4:12])
                self.t_cmd = time.monotonic(); self.fault = [x & ~0xC000 for x in self.fault]
                self.en = [bool(en & 1), bool(en & 2)]; self.cmd = [a, b]
                if not en:
                    self.fault = [x & ~0x40 for x in self.fault]      # quá dòng mềm: xoá khi disable
                return None
            if f[0] != 0xED:
                return None
            q = f[2] if self.rs485 else f[1]
            i32 = lambda v: (int(v) + 2 ** 31) % 2 ** 32 - 2 ** 31  # noqa: E731
            w = self.words()
            late = min(0.05, time.monotonic() - self.t_step)          # encoder thật đếm liên tục, không theo nhịp mô phỏng
            p = {0: bytes((0x71 if self.rs485 else 0x31, 0x10)), 2: struct.pack(">hh", *(round(v) for v in self.rpm)),
                 3: struct.pack(">hh", *(round(abs(v) / 300) for v in self.rpm)), 5: bytes((self.volt,)),
                 6: struct.pack(">hhh", self.temp, -28, -27) if self.rs485 else struct.pack(">hbb", self.temp, -28, -27),
                 7: struct.pack(">HH", *w), 8: struct.pack(">ii", *(i32(v + n / 60.0 * 10000.0 * late) for v, n in zip(self.pos, self.rpm))),
                 9: struct.pack(">I", 20220313)}.get(q)
            if p is None:
                return None
            if self.rs485:
                b = bytes((0xED, self.id, q)) + p.ljust(8, b"\0")
                return b + bytes((sum(b) & 255,))
            return bytes((0xED, q)) + p.ljust(10, b"\0")

    def close(self):
        self.run = False
        if os.path.islink(self.link):
            os.unlink(self.link)


def main():
    import argparse
    a = argparse.ArgumentParser(); a.add_argument("--transport", default="rs485"); a.add_argument("--cong", default="/tmp/keya_gia")
    o, _ = a.parse_known_args()
    k = KeyaGia(o.transport, link=o.cong); print(f"KEYA giả ({o.transport}) ở {o.cong}. Ctrl+C để dừng.")
    try:
        n = 0
        while True:
            time.sleep(0.01); k.step(0.01); n += 1
            if n % 100 == 0:
                print(f"rpm {k.rpm[0]:7.0f} {k.rpm[1]:7.0f}  enable {k.en}  lỗi {k.words()}  khung {k.frames}  đè bus {k.collisions}", flush=True)
    except KeyboardInterrupt:
        k.close()


if __name__ == "__main__":
    main()
