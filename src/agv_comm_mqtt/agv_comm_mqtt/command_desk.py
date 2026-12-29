"""Lệnh của ACS phía xe (5.5.4) — thuần Python, test được không cần ROS.

  ACS --instant_actions {action_id, checksum, ttl_s, ack: true}--> [đây] --/agv/acs/instant_action_raw--> executive
  ACS <--instant_actions/ack {action_id, status, by, reason, checksum}-- [đây] <--/agv/acs/action_result-- executive
                                                                          [đây] <--> HMI (/agv/acs/commands, /agv/hmi/command_reply)

* SET_AUTHORITY, SET_MODE: hỏi người ở xe (trừ khi đặt consent = "auto"). Không ai trả lời trong ttl_s thì KHÔNG làm.
* Lệnh dừng khẩn không bao giờ hỏi, và vẫn làm kể cả khi checksum hỏng (làm rồi mới báo lại).
* ACS gửi lại cùng action_id khi chưa thấy trả lời: ở đây không làm lại lần hai, chỉ trả lại tình trạng mới nhất.

Tình trạng: RECEIVED -> SHOWN -> ACCEPTED -> DONE | FAILED;  REJECTED | EXPIRED | SUPERSEDED | BAD_CHECKSUM;  DELIVERED (lệnh không có gì để đối chiếu)
"""
from __future__ import annotations

import functools
import json
import threading
import time
from collections import OrderedDict
from typing import Any, Callable, Optional

from agv_comm_mqtt import msg_check as MC

ASK = {"SET_AUTHORITY": "authority", "SET_MODE": "mode"}
STOPS = {"SOFT_ESTOP"}
CHECKED = {**ASK, "SOFT_ESTOP": "", "RELEASE_ESTOP": ""}            # có kết quả đối chiếu được
# 5.5.6: quyền đang ở xe thì ACS không can thiệp vào việc đang làm (vẫn dừng, tạm dừng được). Executive cũng chặn y như vậy
NEED_ACS = {"RESUME", "CANCEL", "CONFIRM", "BYPASS_LANE", "RETRY_STEP", "SKIP_STEP", "GO_HOME", "GO_CHARGE"}
QUIET = {"SPEED_ADVICE"}                                             # lời nhắc giao thông vài lần mỗi giây: không báo, không ghi
FINAL = {"DONE", "FAILED", "REJECTED", "EXPIRED", "SUPERSEDED", "BAD_CHECKSUM", "DELIVERED"}
KEEP = 60


def _locked(f):
    @functools.wraps(f)
    def g(self, *a, **k):
        with self._lock:                                         # luồng MQTT và luồng ROS cùng gọi vào
            return f(self, *a, **k)
    return g


class CommandDesk:
    def __init__(self, robot_id: str, forward: Callable[[dict], None], ack: Callable[[dict], None], changed: Callable[[], None] = lambda: None, *,
                 consent: str = "ask", state: Callable[[], dict] = dict, clock: Callable[[], float] = time.monotonic, wall: Callable[[], float] = time.time,
                 result_s: float = 6.0) -> None:
        self._lock = threading.RLock()
        self.robot_id, self._forward, self._ack, self._changed = robot_id, forward, ack, changed
        self.consent, self._state, self._clock, self._wall, self.result_s = consent, state, clock, wall, float(result_s)
        self.items: "OrderedDict[str, dict[str, Any]]" = OrderedDict()

    # ------------------------------------------------------------------ từ ACS
    @_locked
    def on_command(self, msg: dict[str, Any]) -> bool:
        """True = đã giữ / xử lý ở đây; False = lệnh kiểu cũ hoặc không cần báo lại: chuyển thẳng cho executive."""
        kind = str(msg.get("action_type", "")).upper().strip()
        ok = MC.verify(msg)
        if kind in QUIET:
            return ok is False                                   # hỏng thì bỏ, ACS gửi cái mới ngay
        aid = str(msg.get("action_id", ""))[:64]
        old = self.items.get(aid) if aid else None
        if old is not None and ok is not False:
            self._tell(old)                                      # ACS hỏi lại: trả tình trạng, không làm lần hai
            return True
        if ok is False:
            if kind in STOPS:
                it = self._add(aid or f"BAD-{self._wall():.3f}", kind, msg, False); self._run(it)
                return True
            self._ack(MC.seal({**self._head(aid, kind), "status": "BAD_CHECKSUM", "by": "", "reason": "checksum"}))
            return True
        if not aid:
            return False
        it = self._add(aid, kind, msg, bool(ok))
        if kind in ASK and self._reached(it):
            self._set(it, "DONE", "already")                     # xe đang đúng như vậy rồi: không hỏi
        elif kind in ASK and self.consent != "auto":
            for x in self.items.values():
                if x is not it and x["type"] == kind and x["status"] in ("RECEIVED", "SHOWN"):
                    self._set(x, "SUPERSEDED")
            self._set(it, "RECEIVED")
        elif (why := self._held(kind)):
            self._set(it, "FAILED", why)
        else:
            self._run(it)
        return True

    def _held(self, kind: str) -> str:
        """Lý do người ở xe đang giữ, "" = làm được. state: authority, own (việc dở là của ACS), paused_by_hmi."""
        st = self._state()
        if kind in NEED_ACS and st.get("authority") == "LOCAL_HMI" and not (kind == "CANCEL" and st.get("own")):
            return "local_control"
        return "held_local" if kind == "RESUME" and st.get("paused_by_hmi") else ""

    def _head(self, aid: str, kind: str) -> dict:
        return {"schema": "acs_action_ack_v1", "robot_id": self.robot_id, "action_id": aid, "action_type": kind, "at": round(self._wall(), 3)}

    def _add(self, aid, kind, msg, ok) -> dict:
        try:
            ttl = max(5.0, min(600.0, float(msg.get("ttl_s", 60.0))))
        except (TypeError, ValueError):
            ttl = 60.0
        it = {"action_id": aid, "type": kind, "params": msg.get("params") if isinstance(msg.get("params"), dict) else {}, "who": str(msg.get("requested_by", ""))[:60],
              "status": "", "by": "", "reason": "", "verified": ok, "at": self._wall(), "until": self._clock() + ttl, "ttl": ttl, "msg": msg, "ran": None}
        self.items[aid] = it
        while len(self.items) > KEEP:
            k = next((k for k, v in self.items.items() if v["status"] in FINAL), next(iter(self.items)))
            del self.items[k]
        return it

    # ------------------------------------------------------------------ từ HMI
    @_locked
    def on_reply(self, msg: dict[str, Any]) -> bool:
        """{"action_id", "answer": "seen"|"accept"|"reject", "by"}; checksum bắt buộc."""
        if MC.verify(msg) is not True:
            return False
        it, a = self.items.get(str(msg.get("action_id", ""))), msg.get("answer")
        if it is None or it["status"] not in ("RECEIVED", "SHOWN"):
            return False
        by = str(msg.get("by", ""))[:60]
        if a == "seen":
            if it["status"] == "RECEIVED":
                self._set(it, "SHOWN")
        elif self._clock() > it["until"]:
            self._set(it, "EXPIRED")
        elif a == "accept":
            it["by"] = by; self._run(it)
        elif a == "reject":
            it["by"] = by; self._set(it, "REJECTED", str(msg.get("reason", ""))[:160])
        else:
            return False
        return True

    # ------------------------------------------------------------------ làm và đối chiếu
    def _run(self, it: dict) -> None:
        it["ran"] = self._clock()
        self._forward({**{k: v for k, v in it["msg"].items() if k != MC.KEY}, "params": it["params"]})
        self._set(it, "ACCEPTED" if it["type"] in CHECKED else "DELIVERED")

    @_locked
    def on_result(self, msg: dict[str, Any]) -> None:
        """executive trả lời của mode_manager: {"action_id", "ok", "reason"}."""
        it = self.items.get(str(msg.get("action_id", "")))
        if it is not None and it["status"] == "ACCEPTED" and msg.get("ok") is False:
            self._set(it, "FAILED", str(msg.get("reason", ""))[:160])

    def _reached(self, it: dict) -> bool:
        st, key = self._state(), ASK.get(it["type"])
        if key:
            return str(it["params"].get(key, "")).upper() == st.get(key)
        return (st.get("mode") == "ESTOP") == (it["type"] == "SOFT_ESTOP")

    @_locked
    def tick(self) -> None:
        now = self._clock()
        for it in list(self.items.values()):
            if it["status"] in ("RECEIVED", "SHOWN") and now > it["until"]:
                self._set(it, "EXPIRED")
            elif it["status"] == "ACCEPTED":
                if self._reached(it):
                    self._set(it, "DONE")
                elif now - it["ran"] > self.result_s:
                    self._set(it, "FAILED", "no_result")

    def _set(self, it: dict, status: str, reason: str = "") -> None:
        it["status"], it["reason"] = status, reason
        self._tell(it)
        self._changed()

    def _tell(self, it: dict) -> None:
        self._ack(MC.seal({**self._head(it["action_id"], it["type"]), "status": it["status"], "by": it["by"], "reason": it["reason"], "verified": it["verified"],
                           "command_checksum": str(it["msg"].get(MC.KEY, ""))}))

    @_locked
    def view(self) -> dict:
        """Cho HMI (latched, có checksum)."""
        now = self._clock()
        row = lambda i: {k: i[k] for k in ("action_id", "type", "params", "who", "status", "by", "reason", "verified", "at", "ttl")}     # noqa: E731
        return MC.seal({"consent": self.consent, "pending": [{**row(i), "left_s": round(max(0.0, i["until"] - now), 1)} for i in self.items.values() if i["status"] in ("RECEIVED", "SHOWN")],
                        "recent": [row(i) for i in list(self.items.values())[-20:]][::-1]})


def load(text: str) -> Optional[dict]:
    try:
        d = json.loads(text)
    except ValueError:
        return None
    return d if isinstance(d, dict) else None
