"""acs_command.py (5.5.4) — lệnh ACS gửi tới xe hiện trên HMI; lệnh đổi quyền / chế độ phải có người đồng ý.

Cầu MQTT (agv_comm_mqtt/command_desk.py) giữ lệnh và báo lại ACS; ở đây chỉ hiện và trả lời. Hai chiều đều có checksum.
Khung hỏi nằm TRONG cửa sổ, không khoá màn hình: nút DỪNG và joystick vẫn bấm được khi đang hỏi.
"""
from __future__ import annotations

import json
import time

from PyQt6.QtCore import QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import QFrame, QHBoxLayout, QVBoxLayout

from agv_hmi.core import audit_log, msg_check as MC
from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5 import theme as TH
from agv_hmi.ui.v5.widgets import Btn, Label

ASK = ("SET_AUTHORITY", "SET_MODE")


def name(c: dict) -> str:
    p = c.get("params") or {}
    if c["type"] == "SET_AUTHORITY":
        return T("Giao quyền điều phối cho ACS") if p.get("authority") == "ACS_AUTO" else T("Trả quyền điều phối cho màn hình trên xe")
    if c["type"] == "SET_MODE":
        return {"AUTO": T("Chuyển sang Tự động"), "MANUAL": T("Chuyển sang Lái tay"), "MAINTENANCE": T("Chuyển sang Bảo trì")}.get(p.get("mode"), T("Đổi chế độ"))
    return {"SOFT_ESTOP": T("Dừng khẩn"), "RELEASE_ESTOP": T("Cho chạy lại"), "PAUSE": T("Tạm dừng"), "RESUME": T("Chạy tiếp"), "CANCEL": T("Huỷ nhiệm vụ"), "GO_CHARGE": T("Về sạc"),
            "GO_HOME": T("Về chỗ đỗ"), "ACK_ERROR": T("Xoá lỗi"), "BYPASS_LANE": T("Cho đi vòng"), "CONFIRM": T("Xác nhận bước")}.get(c["type"], c["type"])


def effect(c: dict) -> str:
    p = c.get("params") or {}
    if c["type"] == "SET_AUTHORITY":
        return T("Đồng ý thì ACS giao việc cho xe, xe có thể tự chạy bất cứ lúc nào.") if p.get("authority") == "ACS_AUTO" else T("Đồng ý thì ACS ngừng giao việc, người ở xe điều khiển.")
    return {"AUTO": T("Đồng ý thì xe được phép tự chạy. Kiểm tra quanh xe trước."), "MANUAL": T("Đồng ý thì xe ngừng tự chạy, chuyển sang lái tay."), "MAINTENANCE": T("Đồng ý thì xe ngừng nhận việc để bảo trì.")}.get(p.get("mode"), "")


def result(c: dict) -> tuple[str, str]:
    """(câu, màu) cho tình trạng một lệnh."""
    return {"RECEIVED": (T("Đang chờ trả lời"), "warn"), "SHOWN": (T("Đang chờ trả lời"), "warn"), "ACCEPTED": (T("Đã đồng ý, đang làm"), "info"), "DONE": (T("Đã làm xong, đã báo lại ACS"), "ok"),
            "DELIVERED": (T("Đã nhận, đã báo lại ACS"), "ok"), "REJECTED": (T("Đã từ chối, đã báo lại ACS"), "off"), "EXPIRED": (T("Hết giờ, xe giữ nguyên"), "off"), "SUPERSEDED": (T("ACS đã gửi lệnh mới hơn"), "off"),
            "FAILED": (T("Không làm được"), "stop")}.get(c.get("status"), (str(c.get("status")), "off"))


def reason(c: dict) -> str:
    return {"": "", "isolated": T("Xe đang cô lập khỏi ACS"), "mode_manager_off": T("mode_manager chưa chạy"), "no_result": T("Xe không đổi trạng thái. Kiểm tra agv_executive đang chạy"), "already": T("Xe đang đúng như vậy"),
            "bad_value": T("Giá trị không hợp lệ")}.get(c.get("reason") or "", str(c.get("reason") or ""))


class AskCard(QFrame):
    """Khung nổi giữa phía trên cửa sổ."""
    answered = pyqtSignal(str)          # accept | reject

    def __init__(self, parent):
        super().__init__(parent); self.setObjectName("AcsAsk"); self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        v = QVBoxLayout(self); v.setContentsMargins(26, 20, 26, 20); v.setSpacing(8)
        self.head = Label("", 15, "mut"); v.addWidget(self.head)
        self.title = Label("", 25, bold=True, wrap=True); v.addWidget(self.title)
        self.text = Label("", 17, wrap=True); v.addWidget(self.text)
        self.note = Label("", 15, "mut", wrap=True); v.addWidget(self.note)
        h = QHBoxLayout(); h.setSpacing(12); h.setContentsMargins(0, 8, 0, 0)
        self.no = Btn(T("Không đồng ý"), "x", "plain", 62, 19); self.yes = Btn(T("Đồng ý"), "check", "ok", 62, 19)
        self.no.clicked.connect(lambda: self.answered.emit("reject")); self.yes.clicked.connect(lambda: self.answered.emit("accept")); h.addWidget(self.no, 1); h.addWidget(self.yes, 1); v.addLayout(h)
        TH.bus.changed.connect(self._style); self._style(); self.hide()

    def _style(self):
        try:
            TH.raw_css(self, f"#AcsAsk{{background:{TH.css('card')};border:3px solid {TH.css('blue')};border-radius:16px;}}")
        except RuntimeError:
            pass

    def place(self):
        w = min(720, self.parentWidget().width() - 40); self.setFixedWidth(w); self.layout().activate(); self.adjustSize()
        self.move((self.parentWidget().width() - w) // 2, 126); self.raise_()


class AcsCommands(QObject):
    reply_out = pyqtSignal(str)         # JSON -> /agv/hmi/command_reply

    def __init__(self, win, user: str = ""):
        super().__init__(win); self._w, self._user = win, user
        self.view: dict = {"consent": "ask", "pending": [], "recent": []}
        self.card = AskCard(win); self.card.answered.connect(self.answer)
        self._cur: dict | None = None; self._until = 0.0; self._say = ""; self._sent = 0.0; self._seen: set = set(); self._shown_other: set | None = None; self._hide_at = 0.0
        self._t = QTimer(self); self._t.setInterval(250); self._t.timeout.connect(self._tick); self._t.start()

    # từ cầu MQTT ------------------------------------------------------------------------
    def on_view(self, text: str):
        try:
            d = json.loads(text)
        except ValueError:
            return
        if not isinstance(d, dict) or MC.verify(d) is not True:
            return
        self.view = d
        byid = {c["action_id"]: c for c in d.get("recent", [])}
        if self._cur is not None:
            now = byid.get(self._cur["action_id"])
            if now is not None and now["status"] not in ("RECEIVED", "SHOWN"):
                if now["status"] != self._cur.get("status"):
                    self._finish(now)
        if self._cur is None or self._hide_at:
            nxt = next((c for c in d.get("pending", [])), None)
            if nxt is not None and (self._cur is None or nxt["action_id"] != self._cur["action_id"]):
                self._open(nxt)
        self._others(d.get("recent", []))
        self._w._settings.set_live(acs_cmds=d)

    def _others(self, recent):
        """Lệnh không cần hỏi (tạm dừng, dừng khẩn, về sạc...): báo một câu để người ở xe biết là ACS vừa ra lệnh."""
        ids = {c["action_id"] for c in recent}
        if self._shown_other is None:
            self._shown_other = ids if all(time.time() - c["at"] > 15 for c in recent) else {c["action_id"] for c in recent if time.time() - c["at"] > 15}
        for c in reversed(recent):
            if c["action_id"] not in self._shown_other and c["type"] not in ASK:
                self._w._toasts.show_toast(T("Lệnh từ ACS: {} ({})", name(c), who(c)), "warn" if c["type"] == "SOFT_ESTOP" else "info", 6000)
                audit_log.audit("acs_command", f"{c['type']} {c.get('who')}")
        self._shown_other |= ids

    # hỏi ----------------------------------------------------------------------------------
    def _open(self, c: dict):
        self._cur, self._hide_at, self._say, self._until = dict(c), 0.0, "", time.monotonic() + float(c.get("left_s", 60))
        k = self.card; k.head.setText(T("Yêu cầu từ ACS, người gửi: {}", who(c)) + (T(". ACS bản cũ, lệnh không kèm mã kiểm tra") if not c.get("verified") else "")); k.title.setText(name(c)); k.text.setText(effect(c)); k.text.set_token("ink")
        k.yes.setText(T("Đồng ý")); k.no.setText(T("Không đồng ý")); k.yes.show(); k.no.show(); k.yes.setEnabled(True); k.no.setEnabled(True); self._tick(); k.show(); k.place()
        if c["action_id"] not in self._seen:
            self._seen.add(c["action_id"]); self._send("seen")

    def _send(self, answer: str):
        self._sent = time.monotonic()
        self.reply_out.emit(json.dumps(MC.seal({"action_id": self._cur["action_id"], "answer": answer, "by": self._user}), ensure_ascii=False))

    def answer(self, a: str):
        if self._cur is None or self._say or self._hide_at:
            return
        self._say = a; self._send(a); audit_log.audit("acs_command", f"{a} {self._cur['type']} {self._cur.get('params')} {self._cur.get('who')}")
        self.card.yes.setEnabled(False); self.card.no.setEnabled(False); self.card.note.setText(T("Đang báo lại ACS…"))

    def _finish(self, c: dict):
        """Có kết quả: đổi khung thành một câu rồi tự ẩn."""
        self._cur = dict(c); text, tone = result(c); k = self.card
        k.yes.hide(); k.no.hide(); why = reason(c); k.text.setText(text + (f". {why}" if why else "")); k.text.set_token({"ok": "ok", "stop": "stop"}.get(tone, "ink")); k.note.setText(""); k.place()
        self._hide_at = 0.0 if c["status"] == "ACCEPTED" else time.monotonic() + (9.0 if tone == "stop" else 4.0)
        if c["status"] == "ACCEPTED":
            self._hide_at = time.monotonic() + 12.0             # phòng khi mất tin kết quả

    def _tick(self):
        if self._cur is None:
            return
        now = time.monotonic()
        if self._hide_at:
            if now > self._hide_at:
                self.card.hide(); self._cur = None; self._hide_at = 0.0
                self._next()
            return
        left = self._until - now
        if self._say:
            if now - self._sent > 1.5:
                self._send(self._say)                          # cầu chưa ghi nhận: gửi lại, cầu bỏ bản trùng
            if left < -5:
                self._hide_at = now
        elif left <= -2:
            self._hide_at = now                                # cầu tắt giữa chừng
        else:
            self.card.note.setText(T("Còn {} giây. Không trả lời thì xe giữ nguyên và ACS được báo là không ai trả lời.", max(0, int(left + 0.99))))

    def _next(self):
        c = next((c for c in self.view.get("pending", []) if c["action_id"] not in self._seen), None)
        if c is not None:
            self._open(c)

    def retranslate(self):
        if self._cur is not None and not self._hide_at:
            self._open({**self._cur, "left_s": self._until - time.monotonic()})


def who(c: dict) -> str:
    return str(c.get("who") or "ACS").split(":")[-1]


def recent_text(view: dict | None, n: int = 8) -> str:
    """Danh sách trong Cài đặt."""
    rows = []
    for c in ((view or {}).get("recent") or [])[:n]:
        w = reason(c); by = T("người trả lời: {}", c["by"]) if c.get("by") else ""
        rows.append(f"{time.strftime('%H:%M', time.localtime(c['at']))}  {name(c)} ({who(c)}): {result(c)[0]}" + "".join(f". {x}" for x in (by, w) if x))
    return "\n".join(rows) or T("Chưa có lệnh nào từ lúc mở chương trình nối ACS.")
