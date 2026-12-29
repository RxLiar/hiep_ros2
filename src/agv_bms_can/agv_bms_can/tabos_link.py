"""4.30.0 — đường truyền tới pin Tabos: SocketCAN (thư viện chuẩn, không cần python-can) hoặc cổng serial.

Mỗi lần poll() gửi MỘT câu hỏi (tài liệu: cách nhau ít nhất 0,5 s). Lượt chẵn hỏi số chính (điện áp, dòng, SOC), lượt lẻ hỏi
phần phụ (dung lượng, số chu kỳ, mã hàng). poll() trả về True khi lượt số chính gần nhất có trả lời đủ."""
from __future__ import annotations

import errno
import json
import os
import socket
import struct
import subprocess
import time

from agv_bms_can import tabos_protocol as tp

CAN_FMT = "=IB3x8s"
FORBIDDEN_PORTS = ("/dev/keya_driver", "/dev/agv_plc_rs232")     # gửi khung lạ vào driver động cơ / PLC là nguy hiểm
SLOW_EVERY = 60                                                  # số chu kỳ sạc-xả: hỏi thưa (lượt)
REOPEN_AFTER = 4                                                 # số lượt hỏi liền không trả lời thì mở lại cổng


class LinkError(Exception):
    pass


def can_problem(iface: str, run=subprocess.run) -> str:
    """Câu mô tả lỗi cấu hình giao diện CAN; rỗng = ổn hoặc không kiểm được."""
    if not os.path.exists(f"/sys/class/net/{iface}"):
        return f"không có giao diện {iface} (chưa cắm / chưa nạp driver bộ chuyển CAN)"
    try:
        d = json.loads(run(["ip", "-details", "-json", "link", "show", iface], capture_output=True, text=True, timeout=2).stdout)[0]
    except (OSError, ValueError, IndexError, subprocess.SubprocessError):
        return ""
    if "UP" not in d.get("flags", []):
        return f"{iface} đang tắt: sudo ip link set {iface} up type can bitrate {tp.CAN_BITRATE} restart-ms 100"
    data = d.get("linkinfo", {}).get("info_data", {})
    rate = data.get("bittiming", {}).get("bitrate")
    if rate and int(rate) != tp.CAN_BITRATE:
        return f"{iface} đang chạy {rate} bit/s, pin Tabos cần {tp.CAN_BITRATE}"
    if data.get("state") == "BUS-OFF":
        return f"{iface} bus-off: kiểm dây CAN-H / CAN-L và điện trở đầu cuối"
    return ""


class _Link:
    name = ""

    def __init__(self, on_raw=None):
        self.reading = tp.TabosReading()
        self.tx = self.rx = self.errors = 0
        self.problem = ""
        self.bus_off = False
        self._n = 0
        self._ok = False
        self._quiet = 0
        self._raw = on_raw or (lambda direction, data: None)

    def poll(self, wait_s: float = 0.35) -> bool:
        now0 = time.monotonic()
        try:
            self._open()
            self._exchange(wait_s)
        except (OSError, LinkError) as exc:
            self.errors += 1
            self.problem = str(exc)
            self._ok, self._n = False, 0
            self.close()
            return False
        self._n += 1
        if self._n % 2:                                          # vừa xong lượt số chính
            t = self.reading.t
            self._ok = t.get("vi", 0) >= now0 and t.get("soc", 0) >= now0
            self.problem = "" if self._ok else self._silent_reason()
            self._quiet = 0 if self._ok else self._quiet + 1
            if self._quiet >= REOPEN_AFTER and self.name == "serial":   # 5.4.1: cáp có thể đã rút cắm lại, tên cổng trỏ sang thiết bị mới
                self._quiet = 0
                self.close()
        return self._ok


class CanLink(_Link):
    name = "can"

    def __init__(self, iface: str = "can0", address: int = 0, on_raw=None, sock_factory=None):
        super().__init__(on_raw)
        self.iface, self.codec = iface, tp.CanCodec(address)
        self._factory, self._s = sock_factory or self._socketcan, None

    def _socketcan(self):
        s = None
        try:
            s = socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                         struct.pack("=II", self.codec.can_id, socket.CAN_SFF_MASK | socket.CAN_EFF_FLAG | socket.CAN_RTR_FLAG))
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_ERR_FILTER, socket.CAN_ERR_BUSOFF | socket.CAN_ERR_RESTARTED)
            s.bind((self.iface,))
        except OSError as exc:
            if s is not None:
                s.close()
            raise LinkError(can_problem(self.iface) or f"không mở được {self.iface}: {exc}") from exc
        return s

    def _open(self):
        if self._s is None:
            self._s = self._factory()

    def _send(self, data: bytes):
        self._raw("tx", data)
        try:
            self._s.send(struct.pack(CAN_FMT, self.codec.can_id, 8, data))
        except OSError as exc:
            if exc.errno == errno.ENOBUFS:                      # không ai ACK trên bus -> hàng gửi đầy
                raise LinkError("không thiết bị nào nhận khung CAN: kiểm dây, nguồn BMU, tốc độ 500 kbps") from exc
            raise LinkError(can_problem(self.iface) or str(exc)) from exc
        self.tx += 1

    def _collect(self, until: float, want: set):
        while want and (left := until - time.monotonic()) > 0:
            self._s.settimeout(left)
            try:
                cid, dlc, data = struct.unpack(CAN_FMT, self._s.recv(16))
            except (TimeoutError, socket.timeout):
                return
            if cid & socket.CAN_ERR_FLAG:
                self.errors += 1
                self.bus_off = bool(cid & socket.CAN_ERR_BUSOFF)
                continue
            self._raw("rx", data[:dlc])
            got = self.codec.decode(cid & socket.CAN_SFF_MASK, data[:dlc], self.reading, time.monotonic())
            if got:
                self.rx += 1
                self.bus_off = False
                want.discard(got)

    def _exchange(self, wait_s: float):
        end = time.monotonic() + wait_s
        if self._n % 2 == 0:
            self._send(self.codec.request_status())
            self._collect(end, {"vi", "soc", "cap"})
        elif self._ok and self._n % SLOW_EVERY == 1:
            self._send(self.codec.request_cycles())
            self._collect(end, {"cycles"})
        elif self._ok and self._n % SLOW_EVERY == 3 and "info" not in self.reading.t:
            self._send(self.codec.request_info())
            while "info" not in self.reading.t and time.monotonic() < end:
                self._collect(end, {"info"})

    def _silent_reason(self) -> str:
        return can_problem(self.iface) or "pin không trả lời: kiểm công tắc BMU (chân 1–2), dây CAN và số địa chỉ"

    def close(self):
        if self._s is not None:
            self._s.close()
            self._s = None


class SerialLink(_Link):
    name = "serial"

    def __init__(self, port: str, address: int = 0, on_raw=None, allow: tuple = ()):
        super().__init__(on_raw)
        self.forbidden = [p for p in FORBIDDEN_PORTS if p not in allow]
        self.port, self.codec, self.parser = port, tp.SerialCodec(address), tp.SerialParser(address)
        self._s = None

    def _open(self):
        if self._s is not None:
            return
        real = os.path.realpath(self.port)
        for bad in self.forbidden:
            if os.path.exists(bad) and os.path.realpath(bad) == real:
                raise LinkError(f"{self.port} chính là {bad}: không gửi lệnh pin vào cổng này")
        if not os.path.exists(self.port):
            raise LinkError(f"không có cổng {self.port}")
        try:
            import serial
        except ImportError as exc:
            raise LinkError("thiếu pyserial: sudo apt install python3-serial") from exc
        try:
            self._s = serial.Serial(self.port, tp.SERIAL_BAUD, timeout=0.02, write_timeout=0.3, exclusive=True)
        except (serial.SerialException, ValueError) as exc:
            raise LinkError(f"không mở được {self.port}: {exc}") from exc

    def _ask(self, frame: bytes, reply: int, wait_s: float):
        self._s.reset_input_buffer()
        self.parser.buf.clear()
        self._raw("tx", frame)
        self._s.write(frame)
        self.tx += 1
        end = time.monotonic() + wait_s
        while time.monotonic() < end:
            chunk = self._s.read(64)
            if not chunk:
                continue
            self._raw("rx", chunk)
            bad = self.parser.bad
            for cmd, data in self.parser.feed(chunk):            # bỏ qua tiếng vọng lệnh của chính mình (RS485)
                if cmd == reply:
                    self.rx += 1
                    return data
                if cmd == tp.CMD_ERROR:
                    return None
            self.errors += self.parser.bad - bad
        return None

    def _status(self, kind, wait_s):
        data = self._ask(self.codec.request(kind), tp.CMD_STATUS_REPLY, wait_s)
        if data is not None and not self.codec.decode_status(data, kind, self.reading, time.monotonic()):
            self.errors += 1

    def _exchange(self, wait_s: float):
        if self._n % 2 == 0:
            self._status(tp.ASK_MAIN, wait_s)
        elif not self._ok:
            return
        elif self._n % SLOW_EVERY == 3:
            self._status(tp.ASK_CYCLES, wait_s)
        elif self._n % SLOW_EVERY == 5 and "info" not in self.reading.t:
            data = self._ask(self.codec.request_info(), tp.CMD_INFO_REPLY, wait_s)
            if data is not None:
                self.codec.decode_info(data, self.reading, time.monotonic())
        else:
            self._status(tp.ASK_CAPACITY, wait_s)

    def _silent_reason(self) -> str:
        if self.parser.bad and self.parser.last_bad:
            return f"nhận dữ liệu sai mã kiểm ({self.parser.last_bad.hex(' ')}): kiểm tốc độ 19200 và công tắc kiểu cổng"
        return "pin không trả lời: kiểm công tắc BMU (chân 1–2), công tắc RS232 / RS485, dây A/B hoặc TX/RX"

    def close(self):
        if self._s is not None:
            try:
                self._s.close()
            except OSError:
                pass
            self._s = None


def make_link(transport: str, can_interface: str = "can0", serial_port: str = "/dev/agv_bms", address: int = 0, on_raw=None, allow: tuple = ()):
    t = str(transport).lower().strip()
    if t == "can":
        return CanLink(can_interface, address, on_raw)
    if t == "serial":
        return SerialLink(serial_port, address, on_raw, allow)
    raise ValueError(f"transport phải là 'can' hoặc 'serial', không phải {transport!r}")
