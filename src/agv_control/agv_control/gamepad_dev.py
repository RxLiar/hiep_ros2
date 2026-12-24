"""gamepad_dev.py (5.2.0) — tìm và đọc tay cầm qua evdev của Linux. Chỉ dùng thư viện chuẩn, không phải cài thêm gói nào.

Driver hid-playstation (kernel 5.12 trở lên, có sẵn trong Ubuntu 24.04) tạo cho một tay cầm PS5 ba thiết bị: phần nút + cần,
"Motion Sensors" và "Touchpad". Phần Motion Sensors gửi MSC_TIMESTAMP theo từng gói tin của tay cầm, kể cả khi không ai bấm gì:
đó là nhịp để biết sóng còn hay mất. Phần nút chỉ gửi khi có thay đổi nên không dùng để biết sóng được.
"""
from __future__ import annotations

import errno
import fcntl
import glob
import os
import select
import struct
import threading
import time

from agv_control.gamepad_core import Pad

EV_SYN, EV_KEY, EV_ABS, EV_MSC = 0, 1, 3, 4
SYN_DROPPED = 3
ABS_X, ABS_Y, ABS_Z, ABS_RX, ABS_RY, ABS_RZ = 0, 1, 2, 3, 4, 5
BTN_SOUTH, BTN_TL, BTN_TR, BTN_TR2 = 0x130, 0x136, 0x137, 0x139
BTN_TRIGGER = 0x120
# Vị trí nút theo loại tay cầm. "std": PS5 / Xbox. "joy": tay cầm USB phổ thông 12 nút (Microntek / DragonRise 0079:0006...), Linux gọi nút
# là Trigger, ThumbBtn...; nút 5 6 7 8 in trên vỏ là L1 R1 L2 R2, cần phải nằm ở Z và Rz, L2 R2 chỉ bật hoặc tắt.
LAYOUT = {"std": {"keys": {BTN_TL: "l1", BTN_TR: "r1"}, "axes": {ABS_X: "lx", ABS_Y: "ly", ABS_RX: "rx", ABS_RZ: "r2"}},
          "joy": {"keys": {0x124: "l1", 0x125: "r1", 0x127: "r2"}, "axes": {ABS_X: "lx", ABS_Y: "ly", ABS_Z: "rx"}},
          "joy_swap": {"keys": {0x126: "l1", 0x127: "r1", 0x125: "r2"}, "axes": {ABS_X: "lx", ABS_Y: "ly", ABS_Z: "rx"}}}
EVENT = struct.Struct("llHHi")
SONY = "054c"
NAMES = {"0ce6": "DualSense (PS5)", "0df2": "DualSense Edge (PS5)", "05c4": "DualShock 4", "09cc": "DualShock 4"}


def _ioc_read(nr: int, size: int) -> int:
    return (2 << 30) | (size << 16) | (ord("E") << 8) | nr


def abs_info(fd: int, code: int):
    """(giá trị, min, max)"""
    b = fcntl.ioctl(fd, _ioc_read(0x40 + code, 24), bytes(24))
    v, lo, hi, *_ = struct.unpack("6i", b)
    return v, lo, hi


def key_state(fd: int) -> bytes:
    return fcntl.ioctl(fd, _ioc_read(0x18, 96), bytes(96))


def _txt(path: str) -> str:
    try:
        with open(path, encoding="utf-8", errors="replace") as f:
            return f.read().strip()
    except OSError:
        return ""


def _bits(text: str) -> int:
    n = 0
    for w in text.split():
        n = (n << 64) | int(w, 16)
    return n


def scan(sysdir: str = "/sys/class/input", devdir: str = "/dev/input") -> list[dict]:
    """Mọi tay cầm đang có: [{name, model, bus, node, beat, uniq, supported, readable}]. Tay cầm PS5 đứng trước."""
    devs = []
    for d in sorted(glob.glob(os.path.join(sysdir, "event*")), key=lambda s: int(s.rsplit("event", 1)[1] or 0)):
        i = os.path.join(d, "device")
        key, ab, msc = (_bits(_txt(os.path.join(i, "capabilities", k))) for k in ("key", "abs", "msc"))
        devs.append({"node": os.path.join(devdir, os.path.basename(d)), "name": _txt(i + "/name"), "uniq": _txt(i + "/uniq"), "phys": _txt(i + "/phys"),
                     "vendor": _txt(i + "/id/vendor"), "product": _txt(i + "/id/product"), "bus": _txt(i + "/id/bustype"),
                     "key": key, "abs": ab, "msc": msc})
    has = lambda n, b: bool(n >> b & 1)
    out = []
    for g in devs:
        if all(has(g["key"], BTN_TRIGGER + k) for k in range(8)) and all(has(g["abs"], a) for a in (ABS_X, ABS_Y, ABS_Z, ABS_RZ)):
            out.append({"name": g["name"], "model": " ".join(g["name"].split()), "bus": {"0003": "usb", "0005": "bluetooth"}.get(g["bus"], "khác"),
                        "node": g["node"], "beat": None, "uniq": g["uniq"], "sony": False, "supported": True, "layout": "joy", "readable": os.access(g["node"], os.R_OK)})
            continue
        if not (has(g["key"], BTN_SOUTH) and has(g["key"], BTN_TL) and has(g["key"], BTN_TR) and has(g["abs"], ABS_X) and has(g["abs"], ABS_Y)):
            continue
        sony = g["vendor"] == SONY
        beat = next((s for s in devs if s is not g and has(s["msc"], 5) and s["name"].endswith("Motion Sensors") and s["vendor"] == g["vendor"]
                     and s["product"] == g["product"] and s["uniq"] == g["uniq"] and s["phys"] == g["phys"]), None)
        # tay cầm Sony chạy bằng driver chung (hid-generic) đảo hết số nút và cần: không nhận, tránh lái nhầm
        ok = has(g["abs"], ABS_RX) and has(g["abs"], ABS_RZ) and (not sony or beat is not None)
        out.append({"name": g["name"], "model": NAMES.get(g["product"], g["name"]) if sony else g["name"], "bus": {"0003": "usb", "0005": "bluetooth"}.get(g["bus"], "khác"),
                    "node": g["node"], "beat": beat["node"] if beat else None, "uniq": g["uniq"], "sony": sony, "supported": ok, "layout": "std",
                    "readable": os.access(g["node"], os.R_OK) and (beat is None or os.access(beat["node"], os.R_OK))})
    return sorted(out, key=lambda d: (not d["supported"], not d["sony"], d["beat"] is None))


def battery(uniq: str, base: str = "/sys/class/power_supply") -> int | None:
    if not uniq:
        return None
    t = _txt(os.path.join(base, f"ps-controller-battery-{uniq.lower()}", "capacity"))
    return int(t) if t.isdigit() else None


class PadReader:
    """Luồng nền: tự tìm, mở, đọc, mở lại. get() trả trạng thái mới nhất, gọi được từ luồng khác."""

    def __init__(self, scan_fn=scan, info_fn=abs_info, keys_fn=key_state, clock=time.monotonic):
        self._scan, self._info, self._keys, self._clock = scan_fn, info_fn, keys_fn, clock
        self._lock = threading.Lock()
        self._pad = Pad()
        self._last = 0.0
        self.dev: dict | None = None
        self.swap = False             # đổi cặp L1 R1 với L2 R2 (chỉ loại "joy")
        self._lay = LAYOUT["std"]
        self.problem = ""             # "" | permission | driver
        self._run = True
        self._thr = threading.Thread(target=self._loop, daemon=True)

    def start(self):
        self._thr.start(); return self

    def stop(self):
        self._run = False; self._thr.join(1.0)

    def get(self) -> Pad:
        with self._lock:
            p = Pad(**self._pad.__dict__)
            p.age = self._clock() - self._last if p.present else 1e9
            return p

    # ------------------------------------------------------------------
    def _loop(self):
        while self._run:
            try:
                found = self._scan()
                good = next((d for d in found if d["supported"] and d["readable"]), None)
                self.problem = "" if good or not found else "permission" if any(d["supported"] for d in found) else "driver"
                if good:
                    self._session(good)
            except Exception as exc:                          # tay cầm rút giữa chừng, quyền đổi...: đóng rồi tìm lại
                self.problem = f"{type(exc).__name__}: {exc}"
            finally:
                self._gone()
            for _ in range(10):
                if self._run:
                    time.sleep(0.1)

    def _gone(self):
        with self._lock:
            self._pad = Pad(epoch=self._pad.epoch); self.dev = None

    def _session(self, d: dict):
        fds = {}
        try:
            g = os.open(d["node"], os.O_RDONLY | os.O_NONBLOCK); fds[g] = "pad"
            if d["beat"]:
                fds[os.open(d["beat"], os.O_RDONLY | os.O_NONBLOCK)] = "beat"
            swap = self.swap
            self._lay = LAYOUT["joy_swap" if swap and d["layout"] == "joy" else d["layout"]]
            rng = {c: self._info(g, c)[1:] for c in self._lay["axes"]}
            with self._lock:
                self._pad = Pad(present=True, beat=bool(d["beat"]), bt=d["bus"] == "bluetooth", epoch=self._pad.epoch + 1); self._last = self._clock(); self.dev = d
            self._resync(g, rng)
            po = select.poll(); po.register(g, select.POLLIN)
            beat, nxt = next((f for f, k in fds.items() if k == "beat"), None), 0.0
            while self._run and swap == self.swap:             # đổi cách xếp nút: mở lại từ đầu, phải thả L1
                for _fd, ev in po.poll(20):
                    if ev & (select.POLLHUP | select.POLLERR | select.POLLNVAL) and not ev & select.POLLIN:
                        return
                    if not self._read(g, g, "pad", rng):
                        return
                # nhịp tới 250 đến 800 lần mỗi giây: gom 20 ms đọc một lần cho nhẹ CPU
                if beat is not None and self._clock() >= nxt:
                    nxt = self._clock() + 0.02
                    if not self._read(g, beat, "beat", rng):
                        return
        finally:
            for fd in fds:
                os.close(fd)

    def _read(self, g: int, fd: int, kind: str, rng: dict) -> bool:
        """False = thiết bị đã mất."""
        try:
            data = os.read(fd, EVENT.size * 512)
        except OSError as exc:
            return exc.errno == errno.EAGAIN                   # còn lại (ENODEV): đã rút
        if data:
            self._feed(g, kind, data, rng)
        return bool(data)

    @staticmethod
    def _unit(v: int, lo: int, hi: int) -> float:
        return 0.0 if hi <= lo else max(-1.0, min(1.0, 2.0 * (v - lo) / (hi - lo) - 1.0))

    def _abs(self, code: int, v: int, rng: dict):
        if code not in rng:
            return
        u = self._unit(v, *rng[code]); p = self._pad
        role = self._lay["axes"][code]                         # Linux: đẩy cần lên là số nhỏ
        setattr(p, role, -u if role == "ly" else (u + 1.0) / 2.0 if role == "r2" else u)

    def _key(self, code: int, on: bool):
        role = self._lay["keys"].get(code)
        if role:
            setattr(self._pad, role, float(on) if role == "r2" else on)

    def _resync(self, fd: int, rng: dict):
        """Đọc thẳng trạng thái hiện tại (lúc mới mở, hoặc khi kernel báo đã bỏ mất sự kiện)."""
        vals = {c: self._info(fd, c)[0] for c in rng}; keys = self._keys(fd)
        down = lambda b: bool(keys[b // 8] >> (b % 8) & 1)
        with self._lock:
            for c, v in vals.items():
                self._abs(c, v, rng)
            for b in self._lay["keys"]:
                self._key(b, down(b))

    def _feed(self, g: int, kind: str, data: bytes, rng: dict):
        dropped = False
        with self._lock:
            for _s, _u, typ, code, val in EVENT.iter_unpack(data[:len(data) // EVENT.size * EVENT.size]):
                if kind == "beat":
                    if typ == EV_MSC:
                        self._last = self._clock()
                    continue
                if not self._pad.beat:
                    self._last = self._clock()
                if typ == EV_SYN and code == SYN_DROPPED:
                    dropped = True
                elif typ == EV_KEY:
                    self._key(code, val != 0)
                elif typ == EV_ABS:
                    self._abs(code, val, rng)
        if dropped:
            self._resync(g, rng)
