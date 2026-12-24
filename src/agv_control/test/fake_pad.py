"""Tay cầm PS5 giả: thư mục sysfs giả + ống FIFO thay /dev/input/event*, gói tin đúng định dạng của driver hid-playstation.
Không thay cho thử trên tay cầm thật: phần ioctl và driver của Linux không được kiểm ở đây."""
import os
import threading
import time

from agv_control import gamepad_dev as D

KEY = sum(1 << b for b in (0x130, 0x131, 0x133, 0x134, 0x136, 0x137, 0x138, 0x139, 0x13a, 0x13b, 0x13c, 0x13d, 0x13e))


def words(n):
    out = []
    while n:
        out.append(f"{n & (2**64 - 1):x}"); n >>= 64
    return " ".join(reversed(out)) or "0"


class FakePad:
    def __init__(self, root, bus="0003", vendor="054c", product="0ce6", sensors=True):
        self.sys, self.dev = os.path.join(root, "sys"), os.path.join(root, "dev")
        self.abs = {D.ABS_X: 128, D.ABS_Y: 128, D.ABS_Z: 0, D.ABS_RX: 128, D.ABS_RY: 128, D.ABS_RZ: 0}
        self.keys = set(); self.sensors, self.fd, self.lock = sensors, {}, threading.Lock()
        self.beating, self.alive = True, False
        self.meta = dict(bus=bus, vendor=vendor, product=product)
        os.makedirs(self.sys, exist_ok=True); os.makedirs(self.dev, exist_ok=True)

    def _node(self, n, name, key, ab, msc):
        i = os.path.join(self.sys, f"event{n}", "device")
        for sub in ("id", "capabilities"):
            os.makedirs(os.path.join(i, sub), exist_ok=True)
        for f, t in (("name", name), ("uniq", "aa:bb:cc:dd:ee:ff"), ("phys", ""), ("id/bustype", self.meta["bus"]), ("id/vendor", self.meta["vendor"]),
                     ("id/product", self.meta["product"]), ("capabilities/key", words(key)), ("capabilities/abs", words(ab)), ("capabilities/msc", words(msc))):
            open(os.path.join(i, f), "w").write(t + "\n")
        p = os.path.join(self.dev, f"event{n}")
        if not os.path.exists(p):
            os.mkfifo(p)
        self.fd[n] = os.open(p, os.O_RDWR | os.O_NONBLOCK)

    def plug(self):
        n = "Sony Interactive Entertainment DualSense Wireless Controller"
        self._node(21, n, KEY, 0x3003f, 0)
        if self.sensors:
            self._node(22, n + " Motion Sensors", 0, 0x3f, 1 << 5)
        self._node(23, n + " Touchpad", 1 << 0x14a, 1, 0)
        self.alive = True
        threading.Thread(target=self._beat, daemon=True).start()
        return self

    def unplug(self):
        import shutil
        self.alive = False; time.sleep(0.02)
        with self.lock:
            for f in self.fd.values():
                os.close(f)
            self.fd.clear()
        shutil.rmtree(self.sys); os.makedirs(self.sys)

    def _beat(self):
        k = 0
        while self.alive:
            if self.beating and self.sensors:
                k += 1; self._w(22, [(D.EV_ABS, 0, k % 50), (D.EV_MSC, 5, k), (0, 0, 0)])
            time.sleep(0.01)

    def _w(self, n, evs):
        with self.lock:
            if n in self.fd:
                try:
                    os.write(self.fd[n], b"".join(D.EVENT.pack(0, 0, *e) for e in evs))
                except BlockingIOError:
                    pass

    def plug_joy(self):
        """Tay cầm USB phổ thông 12 nút, đúng như jstest trên máy anh: Microntek USB Joystick, trục X Y Z Rz Hat0X Hat0Y, nút Trigger..BaseBtn6."""
        self.sensors, self.joy = False, True; self.meta.update(vendor="0079", product="0006")
        self.abs.update({D.ABS_Z: 128, D.ABS_RZ: 128})
        self._node(21, "Microntek              USB Joystick          ", sum(1 << (0x120 + k) for k in range(12)), 0x30027, 1 << 4)
        self.alive = True
        return self

    # -- người bấm --
    def key(self, code, on):
        (self.keys.add if on else self.keys.discard)(code); self._w(21, [(D.EV_KEY, code, int(on)), (0, 0, 0)])

    def axis(self, code, v):
        self.abs[code] = v; self._w(21, [(D.EV_ABS, code, v), (0, 0, 0)])

    joy = False
    def l1(self, on): self.key(0x124 if self.joy else D.BTN_TL, on)
    def r1(self, on): self.key(0x125 if self.joy else D.BTN_TR, on)
    def r2(self, f): self.key(0x127, f > .5) if self.joy else self.axis(D.ABS_RZ, round(f * 255))
    def fwd(self, f): self.axis(D.ABS_Y, round(127.5 - 127.5 * f))
    def turn(self, f): self.axis(D.ABS_Z if self.joy else D.ABS_RX, round(127.5 + 127.5 * f))          # dương = gạt phải

    # -- thay cho ioctl --
    def info(self, _fd, code): return self.abs[code], 0, 255

    def state(self, _fd):
        b = bytearray(96)
        for k in self.keys:
            b[k // 8] |= 1 << (k % 8)
        return bytes(b)

    def reader(self):
        return D.PadReader(lambda: D.scan(self.sys, self.dev), self.info, self.state)
