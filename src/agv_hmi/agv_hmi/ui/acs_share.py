"""acs_share.py (5.5.4) — gửi bản đồ và lộ trình lên ACS bằng một nút, theo dõi tới khi ACS duyệt.

AcsShare   : điều phối (đăng ký bản đồ, phát tin cho cầu MQTT, báo bản đồ xe đang chạy). MainWindow giữ một cái.
ShareDialog: ba dòng Kết nối / Bản đồ / Lộ trình, tự cập nhật.
"""
from __future__ import annotations

import json
import os
import time

from PyQt6.QtCore import QObject, Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import QDialog, QHBoxLayout, QVBoxLayout

from agv_hmi.core import acs_graph as AG
from agv_hmi.core import acs_proc as ACSP
from agv_hmi.core import acs_share as SH
from agv_hmi.ui import route_manager as RM
from agv_hmi.ui.i18n import T
from agv_hmi.ui.v5.widgets import Btn, Card, Label, Row


class ShareDialog(QDialog):
    def __init__(self, ctl: "AcsShare", map_id: str, map_name: str, route: dict | None, parent=None):
        super().__init__(parent); self._c, self._mid, self._route = ctl, map_id, route
        self.setWindowTitle(T("Gửi lên ACS")); self.setMinimumWidth(620); self.setAttribute(Qt.WidgetAttribute.WA_DeleteOnClose)
        v = QVBoxLayout(self); v.setContentsMargins(28, 24, 28, 22); v.setSpacing(14)
        v.addWidget(Label(T("Gửi lên ACS"), 23, bold=True))
        card = Card(); self.link = Row("wifi", T("Kết nối tới ACS")); self.map = Row("map", T("Bản đồ {}", map_name)); card.add(self.link); card.add(self.map)
        self.route = None
        if route is not None:
            self.route = Row("route", T("Lộ trình {}", route.get("name") or "")); card.add(self.route)
        v.addWidget(card)
        self.err = Label("", 15, "stop", wrap=True); self.err.hide(); v.addWidget(self.err)
        h = QHBoxLayout(); h.setSpacing(10)
        self.net = Btn(T("Cài đặt mạng"), "settings", "plain", 48); self.net.clicked.connect(lambda: (self.close(), ctl.open_net())); h.addWidget(self.net)
        h.addStretch(1)
        self.again = Btn(T("Gửi lại"), "", "plain", 48); self.again.clicked.connect(self._again); h.addWidget(self.again)
        b = Btn(T("Đóng"), "", "primary", 48); b.clicked.connect(self.close); h.addWidget(b); v.addLayout(h)
        ctl.changed.connect(self.refresh); self.refresh()

    def _again(self):
        self._c.share_route(self._route, show=False) if self._route is not None else self._c.send_map(self._mid, "")

    def refresh(self):
        st = self._c.view()
        for row, (tag, tone, say) in ((self.link, SH.link(st, ACSP.enabled())), (self.map, SH.map_state(st, self._mid)), *(((self.route, SH.route_state(st, self._route)),) if self.route else ())):
            row.set_tag(tag, tone); row.set_desc(say)
        e = {"": "", "unknown_map": T("Chưa đăng ký được bản đồ này."), "upload_disabled": T("Xe đang tắt gửi bản đồ (map_upload_enabled).")}.get(str((st or {}).get("error") or ""), str((st or {}).get("error") or ""))
        self.err.setText(e); self.err.setVisible(bool(e)); self.net.setVisible(not (st or {}).get("connected"))


WAIT_FILE = "~/.agv_hmi/acs_wait.json"


class AcsShare(QObject):
    map_out = pyqtSignal(str)           # JSON -> /agv/acs/map_share
    route_out = pyqtSignal(str)         # JSON -> /agv/acs/route_proposal
    changed = pyqtSignal()

    def __init__(self, win):
        super().__init__(win); self._w = win
        self.status: dict | None = None; self.dialog = None; self._nav_map = ""; self.nav_map_id = ""
        d = AG._read(self._wait_file(), []); self.held = [x for x in d if isinstance(x, list) and len(x) == 3] if isinstance(d, list) else []     # [loại, mã, JSON] chờ cầu MQTT mở
        self._alive_was = False
        t = QTimer(self); t.setInterval(1500); t.timeout.connect(self._tick); t.start()

    @staticmethod
    def _wait_file():
        from pathlib import Path
        return Path(os.path.expanduser(WAIT_FILE))

    def alive(self) -> bool:
        """Cầu MQTT đang chạy (nó báo /agv/acs/link mỗi giây)."""
        return self.status is not None and time.monotonic() - self._w._acs_seen <= 6.0 and self._w._acs_seen > 0

    def view(self) -> dict | None:
        """Tình trạng để hiện: cầu đã tắt thì coi là mất kết nối; thứ còn giữ ở HMI tính là chờ gửi."""
        if self.status is None and not self.held:
            return None
        st = dict(self.status or {}); st["connected"] = bool(st.get("connected")) and self.alive()
        if self.held:
            m = dict(st.get("maps") or {}); m["pending"] = [*(m.get("pending") or []), *(k for t, k, _ in self.held if t == "map")]; st["maps"] = m
            st["outbox"] = [*(st.get("outbox") or []), *({"map_id": p["map_id"], "route_id": p["route"]["id"], "route_name": p["route"]["name"]} for t, _k, x in self.held if t == "route" for p in (json.loads(x),))]
        return st

    def _emit(self, kind: str, key: str, text: str):
        if self.alive():
            (self.map_out if kind == "map" else self.route_out).emit(text); return
        self.held = [h for h in self.held if h[:2] != [kind, key]] + [[kind, key, text]]; self._save_held(); self.changed.emit()

    def _save_held(self):
        try:
            f = self._wait_file(); f.parent.mkdir(parents=True, exist_ok=True); f.write_text(json.dumps(self.held, ensure_ascii=False), encoding="utf-8")
        except OSError as exc:
            print(f"[ACS] {exc}")

    def _tick(self):
        a = self.alive()
        if a and self._alive_was and self.held:                    # sống qua hai nhịp: chỗ nhận đã nối xong
            h, self.held = self.held, []; self._save_held()
            for kind, _k, text in h:
                (self.map_out if kind == "map" else self.route_out).emit(text)
            self.changed.emit()
        elif a != self._alive_was:
            self.changed.emit()
        self._alive_was = a

    # tin từ cầu MQTT -----------------------------------------------------------------
    def on_status(self, payload: str):
        try:
            d = json.loads(payload)
        except ValueError:
            return
        if isinstance(d, dict) and d != self.status:
            self.status = d; self.changed.emit()

    # gửi -------------------------------------------------------------------------------
    def send_map(self, map_id: str, name: str):
        self._emit("map", map_id, json.dumps({"map_id": map_id, "name": name, "share_id": f"{int(time.time())}"}, ensure_ascii=False))

    def share_map(self, path: str, show: bool = True) -> str:
        """Gửi một bản đồ trong thư viện. Trả mã bản đồ, "" nếu hỏng (đã báo)."""
        try:
            rec = self._w._fleet_map_registry.ensure_registered(path, name=os.path.splitext(os.path.basename(path))[0])
        except Exception as exc:
            self._w._toasts.show_toast(T("Không đăng ký được bản đồ: {}", exc), "error", 8000); return ""
        self._start(); self.send_map(rec["map_id"], str(rec.get("name") or ""))
        if show:
            self._open(rec["map_id"], str(rec.get("name") or rec["map_id"]), None)
        return rec["map_id"]

    def share_route(self, route: dict, show: bool = True) -> bool:
        route = RM.get_route(route.get("id")) or dict(route)
        try:
            rec = self._w._ensure_route_map_record(route)
            prop = SH.proposal(route, AG.load_map(route["map_id"]).get("version", 0))
        except Exception as exc:
            self._w._toasts.show_toast(T("Không gửi được lộ trình: {}", exc), "error", 8000); return False
        self._start(); self.send_map(rec["map_id"], str(rec.get("name") or "")); self._emit("route", prop["route"]["id"], json.dumps(prop, ensure_ascii=False))
        SH.remember(prop["route"]["id"], SH.digest(prop))
        if show:
            self._open(rec["map_id"], str(rec.get("name") or rec["map_id"]), route)
        return True

    def _start(self):
        self._w.acs_prog.want(); self._w._acs_watch()          # chương trình nối ACS chưa mở thì mở ngay (chỉ khi công tắc đang bật)

    def _open(self, mid, name, route):
        self.dialog = d = ShareDialog(self, mid, name, route, self._w); d.destroyed.connect(lambda: setattr(self, "dialog", None)); d.open()

    def open_net(self):
        from agv_hmi.ui.v5.chrome import Sidebar
        self._w._sidebar.switch(Sidebar.IDX_SETTINGS); self._w._settings.open("net")

    # nhãn trên thẻ ---------------------------------------------------------------------------
    def map_tag(self, path: str) -> tuple[str, str]:
        return SH.map_state(self.view(), AG.map_id_for_yaml(path, self._w._fleet_map_registry))[:2] if self.status is not None or self.held else ("", "off")

    def route_tag(self, route: dict) -> tuple[str, str]:
        return SH.route_state(self.view(), route)[:2] if self.status is not None or self.held else ("", "off")

    # bản đồ Nav2 đang chạy -> ACS biết xe đang ở bản đồ nào, không đợi tới lúc chạy lộ trình ----
    def on_nav_map(self, path: str):
        """path: tệp yaml của map_server đang chạy; "" = map_server đã tắt."""
        if path == self._nav_map:
            return
        self._nav_map = path
        if not path or not os.path.isfile(os.path.expanduser(path)):
            return
        try:
            rec = self._w._fleet_map_registry.ensure_registered(path, name=os.path.splitext(os.path.basename(path))[0])
        except Exception as exc:
            print(f"[ACS] không đăng ký được bản đồ đang chạy: {exc}"); return
        self.nav_map_id = rec["map_id"]
        ctx, cb = getattr(self._w, "_fleet_ctx_payload", None) or {}, self._w._fleet_map_context_cb
        if cb is not None and ctx.get("map_id") != rec["map_id"]:                      # đang chạy lộ trình trên đúng bản đồ này thì đã báo rồi
            cb({"map_id": rec["map_id"], "map_version": int(rec.get("map_version", 1)), "map_checksum": str(rec.get("checksum", "")), "map_path": str(rec["active_yaml"]),
                "route_id": "", "route_name": "", "waypoint_current": 0, "waypoint_total": 0, "route_path": [], "frame_id": "map"})
