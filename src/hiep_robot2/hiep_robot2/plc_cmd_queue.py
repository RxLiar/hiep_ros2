"""plc_cmd_queue.py (4.28.3) — hàng đợi lệnh ROS -> PLC. Không phụ thuộc ROS / serial (test được).

Quy tắc:
  * Lệnh DỪNG (STOPALL, CV mode=stop, FORK stop) không bao giờ bị bỏ, luôn ra trước, và xoá các lệnh chạy cũ hơn của
    cùng thiết bị (không để "chạy" đang xếp hàng được gửi sau "dừng").
  * Lệnh thường chỉ có giá trị trong ``max_age_s``: quá tuổi hoặc mất cổng thì bỏ, không chạy muộn khi có cổng lại.
  * Đèn tháp (LED) không phải chuyển động: chỉ giữ trạng thái mới nhất, gửi lại khi có cổng.
"""
from __future__ import annotations

from collections import deque
from dataclasses import dataclass
import threading
import time
from typing import Callable, Optional

SEQ_MASK = 0xFFFFFFFF          # firmware so sánh số thứ tự theo uint32 có tràn


def initial_sequence(epoch_s: Optional[float] = None) -> int:
    """Hạt giống theo ms: tăng 1000/s, nhanh hơn mọi nhịp gửi nên luôn vượt số cũ khi node khởi động lại."""
    return int((time.time() if epoch_s is None else epoch_s) * 1000.0) & SEQ_MASK


def advance_sequence(seq: int) -> int:
    return ((seq + 1) & SEQ_MASK) or 1


@dataclass
class PendingCommand:
    seq: int
    cmd: str
    frame: bytes
    description: str
    priority: bool = False      # True = lệnh dừng
    target: str = ""            # vd "CV1", "FORK", "AUX", "LED", "ALL"
    t_queued: float = 0.0


class PlcCommandQueue:
    def __init__(self, max_age_s: float = 1.0, max_normal: int = 32, clock: Callable[[], float] = time.monotonic,
                 on_drop: Optional[Callable[[PendingCommand, str], None]] = None) -> None:
        self.max_age_s = float(max_age_s)
        self.max_normal = int(max_normal)
        self.dropped = 0
        self._clock = clock
        self._on_drop = on_drop
        self._lock = threading.Lock()
        self._stops: deque[PendingCommand] = deque()
        self._normal: deque[PendingCommand] = deque()
        self._led: Optional[PendingCommand] = None

    def __len__(self) -> int:
        with self._lock:
            return len(self._stops) + len(self._normal) + (1 if self._led else 0)

    def _report(self, items: list[tuple[PendingCommand, str]]) -> None:
        self.dropped += len(items)
        if self._on_drop is not None:
            for it, why in items:
                self._on_drop(it, why)

    def push(self, item: PendingCommand, connected: bool = True) -> bool:
        """False = lệnh bị từ chối (mất cổng)."""
        item.t_queued = self._clock()
        out: list[tuple[PendingCommand, str]] = []
        ok = True
        with self._lock:
            if item.priority:
                hit = [c for c in self._normal if item.target == "ALL" or c.target == item.target]
                out += [(c, "bị lệnh dừng thay thế") for c in hit]
                self._normal = deque(c for c in self._normal if c not in hit)
                if not any(s.target in ("ALL", item.target) for s in self._stops):
                    if item.target == "ALL":
                        self._stops.clear()                      # STOPALL đã bao gồm mọi lệnh dừng lẻ
                    self._stops.append(item)
            elif item.cmd == "LED":
                self._led = item
            elif not connected:
                out.append((item, "mất kết nối PLC"))
                ok = False
            else:
                if item.cmd == "FORK":                           # càng: chỉ lệnh mới nhất có nghĩa (như trước)
                    self._normal = deque(c for c in self._normal if c.cmd != "FORK")
                while len(self._normal) >= self.max_normal:
                    out.append((self._normal.popleft(), "hàng đợi đầy"))
                self._normal.append(item)
        self._report(out)
        return ok

    def pop(self) -> Optional[PendingCommand]:
        out: list[tuple[PendingCommand, str]] = []
        got: Optional[PendingCommand] = None
        with self._lock:
            if self._stops:
                got = self._stops.popleft()
            else:
                now = self._clock()
                while self._normal and got is None:
                    c = self._normal.popleft()
                    if now - c.t_queued > self.max_age_s:
                        out.append((c, f"quá {self.max_age_s:g} s"))
                    else:
                        got = c
                if got is None and self._led is not None:
                    got, self._led = self._led, None
        self._report(out)
        return got

    def restore(self, item: PendingCommand) -> None:
        """Gửi chưa thành công: trả lệnh dừng / đèn về hàng đợi. Lệnh thường không được trả lại."""
        with self._lock:
            if item.priority:
                if not any(s.target in ("ALL", item.target) for s in self._stops):
                    self._stops.appendleft(item)
            elif item.cmd == "LED" and self._led is None:
                self._led = item

    def link_lost(self) -> int:
        """Mất cổng: bỏ mọi lệnh thường, giữ lệnh dừng và đèn."""
        with self._lock:
            gone = [(c, "mất kết nối PLC") for c in self._normal]
            self._normal.clear()
        self._report(gone)
        return len(gone)
