"""Chính sách quyền điều phối cho HMI (Pha A) — thuần Python.

Nguyên tắc: khóa Start cục bộ chỉ khi ACS đang THỰC SỰ điều phối (quyền ACS_AUTO và ACS còn sống, chưa bị cô lập).
Khi ACS mất / bị cô lập mà quyền vẫn dính ở ACS_AUTO, HMI không được bị khóa — chỉ cần một cú bấm "Lấy quyền local".
"""
from __future__ import annotations

from typing import Optional

LOCAL, ACS = "LOCAL_HMI", "ACS_AUTO"

# kết quả cổng Start
OK = ""
BLOCKED_ACS_ACTIVE = "gate_acs_active"        # ACS đang điều phối
NEED_TAKE_LOCAL = "gate_take_local"           # quyền còn ở ACS nhưng ACS đã mất: bấm Lấy quyền local
NEED_AUTO_MODE = "gate_need_auto"             # executive đang chạy nhưng robot chưa ở AUTO


def start_gate(*, exec_alive: bool, authority: Optional[str], acs: Optional[str], isolated: bool = False,
               mode: Optional[str] = None) -> tuple[bool, str]:
    """(được phép bắt đầu mission cục bộ?, lý do). exec_alive=False: chưa có executive -> hành vi cũ (cho phép)."""
    if not exec_alive:
        return True, OK
    if authority == ACS:
        if not isolated and acs == "online":
            return False, BLOCKED_ACS_ACTIVE
        return False, NEED_TAKE_LOCAL
    return True, OK


def use_executive(*, setting: str, exec_alive: bool, authority: Optional[str], mode: Optional[str]) -> bool:
    """Mission cục bộ chạy qua executive hay bộ chạy cũ trong HMI?
    setting: off | auto | on.  auto = chỉ khi executive sống, quyền LOCAL và robot ở AUTO (executive từ chối khi không AUTO)."""
    if setting == "off" or not exec_alive:
        return False
    if setting == "on":
        return True
    return authority == LOCAL and mode == "AUTO"


def banner_state(*, exec_alive: bool, authority: Optional[str], mode: Optional[str], acs: Optional[str],
                 status: Optional[dict], busy: bool = False) -> dict:
    """Mô hình hiển thị cho banner: level, key văn bản, và các nút cần hiện."""
    status = status or {}
    isolated = bool(status.get("isolated"))
    fo = str(status.get("failover", ""))
    btn = {"take_local": False, "isolate": False, "unisolate": False, "handback": False, "set_auto": False, "give_acs": False}
    if not exec_alive:
        return {"visible": False, "level": "none", "key": "", "buttons": btn}
    if isolated:
        btn["unisolate"] = True
        btn["set_auto"] = authority == LOCAL and mode == "MANUAL"
        return {"visible": True, "level": "error", "key": "bn_isolated", "buttons": btn}
    if fo == "AUTONOMOUS":
        key = "bn_autonomous_running" if status.get("running") else "bn_autonomous"
        btn["isolate"] = True
        return {"visible": True, "level": "warn", "key": key, "buttons": btn}
    if fo == "RESTORING":
        btn["handback"] = bool(status.get("handback_ready"))
        btn["isolate"] = True
        return {"visible": True, "level": "info", "key": "bn_restoring", "buttons": btn}
    if authority == ACS:
        btn["set_auto"] = mode == "MANUAL"                            # 5.1.2: vừa lái tay xong, trả xe về cho ACS
        if acs == "online":
            btn["take_local"] = True
            btn["isolate"] = True
            return {"visible": True, "level": "info", "key": "bn_acs_active", "buttons": btn}
        btn["take_local"] = True
        btn["isolate"] = True
        return {"visible": True, "level": "warn", "key": "bn_acs_lost_authority_acs", "buttons": btn}
    if acs == "lost" and authority == LOCAL:
        return {"visible": True, "level": "warn", "key": "bn_acs_lost_local", "buttons": {**btn, "isolate": True}}
    if authority == LOCAL and mode == "MANUAL":
        btn["set_auto"] = True
        btn["give_acs"] = acs == "online" and not busy
        return {"visible": True, "level": "info", "key": "bn_local_manual", "buttons": btn}
    if acs == "online" and authority == LOCAL and not busy:                    # 5.5.6: ACS nối được mà không giao việc được thì phải nói vì sao
        btn["give_acs"] = True
        return {"visible": True, "level": "ok", "key": "bn_local_acs", "buttons": btn}
    btn["isolate"] = acs is not None
    return {"visible": authority == LOCAL and acs == "lost", "level": "ok", "key": "bn_local", "buttons": btn}
