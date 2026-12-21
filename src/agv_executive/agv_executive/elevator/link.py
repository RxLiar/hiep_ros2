"""Giao tiếp robot ↔ thang máy (4.22, KHUNG). Thuần Python — node ROS chỉ việc nối I/O vào.

Một giao diện, nhiều bản cài. Mọi bản đều trả ``ElevatorStatus`` giống nhau để máy trạng thái (fallback.py) và
executive không cần biết thang nói chuyện bằng gì.

TODO(phần cứng): chọn bản cài theo thang thật; điền bảng bit / thanh ghi / node OPC UA theo tài liệu hãng.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Callable, Optional


@dataclass
class ElevatorStatus:
    online: bool = False         # có liên lạc với thang (PIO: thấy tín hiệu "sẵn sàng chế độ robot"/nhịp tim)
    agv_mode: bool = False       # thang đang ở chế độ robot (không nhận gọi tầng của người)
    floor: Optional[int] = None  # tầng hiện tại (số tầng của site model)
    door_open: bool = False      # cửa mở HẾT
    moving: bool = False
    fault: bool = False
    detail: str = ""


class ElevatorLink:
    """Giao diện chung. Bản cài không được chặn (non-blocking): ghi lệnh rồi đọc trạng thái ở ``poll()``."""
    kind = "base"

    def request_agv_mode(self, on: bool) -> None: raise NotImplementedError
    def call_floor(self, level: int) -> None: raise NotImplementedError
    def hold_door(self, on: bool) -> None: raise NotImplementedError
    def report_entered(self, on: bool) -> None: raise NotImplementedError     # "đã vào xong"
    def report_exited(self, on: bool) -> None: raise NotImplementedError      # "đã ra xong"
    def poll(self, now: float) -> ElevatorStatus: raise NotImplementedError


# ------------------------------------------------------------------------------------------------- PIO
# Bảng bit ĐỀ XUẤT (8 vào / 8 ra). CHỜ CHỐT với hãng thang + số bit PLC xe còn trống.
# Lưu ý: PIO hiện có của xe (mega2560_plc: TR_REQ/BUSY/COMPT) đang dành cho BĂNG TẢI — thang cần kênh PIO riêng
# (bộ PIO quang thứ hai hoặc mở rộng PLC), KHÔNG dùng chung bit với băng tải.
OUT_AGV_REQ = 1 << 0        # xin dùng thang / chế độ robot
OUT_FLOOR_SHIFT = 1         # bit 1..4: tầng cần đến (nhị phân, 1..15)
OUT_FLOOR_MASK = 0b1111 << OUT_FLOOR_SHIFT
OUT_HOLD_DOOR = 1 << 5
OUT_ENTERED = 1 << 6
OUT_EXITED = 1 << 7

IN_AGV_MODE = 1 << 0        # thang đã vào chế độ robot
IN_FLOOR_SHIFT = 1          # bit 1..4: tầng hiện tại
IN_FLOOR_MASK = 0b1111 << IN_FLOOR_SHIFT
IN_DOOR_OPEN = 1 << 5
IN_MOVING = 1 << 6
IN_FAULT = 1 << 7


class PioElevatorLink(ElevatorLink):
    """PIO 8/8 bit. ``write_mask(mask)`` gửi xuống PLC xe; ``read_mask()`` đọc bit vào (None = chưa có dữ liệu).

    TODO(phần cứng):
      * nối write_mask/read_mask vào PLC (topic mới, vd. /agv/pio/elevator_cmd và trường mới trong PlcIoState);
      * thời gian giữ tín hiệu, chống dội (debounce), nhịp tim nếu thang yêu cầu;
      * xác nhận tầng 0/hầm (số âm) mã hoá thế nào nếu toà nhà có hầm.
    """
    kind = "pio"

    def __init__(self, write_mask: Callable[[int], None], read_mask: Callable[[], Optional[int]],
                 stale_s: float = 1.0) -> None:
        self._write, self._read = write_mask, read_mask
        self._out = 0
        self.stale_s = float(stale_s)

    def _set(self, bit: int, on: bool) -> None:
        self._out = (self._out | bit) if on else (self._out & ~bit)
        self._write(self._out)

    def request_agv_mode(self, on: bool) -> None: self._set(OUT_AGV_REQ, on)
    def hold_door(self, on: bool) -> None: self._set(OUT_HOLD_DOOR, on)
    def report_entered(self, on: bool) -> None: self._set(OUT_ENTERED, on)
    def report_exited(self, on: bool) -> None: self._set(OUT_EXITED, on)

    def call_floor(self, level: int) -> None:
        if not 1 <= int(level) <= 15:
            raise ValueError("PIO 4 bit: tầng 1..15")
        self._out = (self._out & ~OUT_FLOOR_MASK) | (int(level) << OUT_FLOOR_SHIFT)
        self._write(self._out)

    @property
    def out_mask(self) -> int:
        return self._out

    def poll(self, now: float) -> ElevatorStatus:
        m = self._read()
        if m is None:
            return ElevatorStatus(online=False, detail="PIO: chưa có tín hiệu từ thang")
        fl = (m & IN_FLOOR_MASK) >> IN_FLOOR_SHIFT
        return ElevatorStatus(online=True, agv_mode=bool(m & IN_AGV_MODE), floor=fl or None,
                              door_open=bool(m & IN_DOOR_OPEN), moving=bool(m & IN_MOVING),
                              fault=bool(m & IN_FAULT), detail="pio")


class ModbusElevatorLink(ElevatorLink):
    """TODO(phần cứng): robot nói Modbus TCP trực tiếp với PLC thang (cùng bảng thanh ghi ACS 4.21 dùng,
    xem acs_traffic_control/elevator_driver.py). Lưu ý: mất Wi-Fi thì đường này thường mất theo."""
    kind = "modbus_tcp"

    def __init__(self, host: str, port: int = 502, unit: int = 1) -> None:
        self.host, self.port, self.unit = host, port, unit

    def poll(self, now: float) -> ElevatorStatus:
        return ElevatorStatus(online=False, detail="Modbus phía robot: chưa làm (4.22 chỉ có khung)")


class OpcUaElevatorLink(ElevatorLink):
    """TODO(phần cứng): OPC UA với PLC thang (thư viện asyncua; node id theo tài liệu hãng)."""
    kind = "opcua"

    def __init__(self, endpoint: str, nodes: Optional[dict] = None) -> None:
        self.endpoint, self.nodes = endpoint, dict(nodes or {})

    def poll(self, now: float) -> ElevatorStatus:
        return ElevatorStatus(online=False, detail="OPC UA phía robot: chưa làm (4.22 chỉ có khung)")
