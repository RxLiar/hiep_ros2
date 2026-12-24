"""operator_view.py (4.26) — bảng NGƯỜI VẬN HÀNH trên HMI robot: từ trạng thái executive (/agv/mission/state)
ra dòng trạng thái chữ lớn + nút nào bấm được. Thuần Python (test được); chữ qua tr() để đa ngôn ngữ.

Nút (gửi executive với source LOCAL_HMI; 4.26 executive nhận cả khi quyền đang là ACS_AUTO):
  confirm  khi xe chờ xác nhận bốc/dỡ hàng tay
  pause    khi xe đang chạy / đang chuyển hàng
  resume   khi xe đang tạm dừng (executive chỉ nhận nếu HMI hoặc lớp an toàn đã dừng — không mở lệnh dừng của ACS)
  report   luôn được (báo sự cố lên ACS)
"""
from __future__ import annotations

from agv_hmi.core import exec_mirror as EM

# lý do báo sự cố — khoá khớp REPORT_REASONS của ACS (acs_ops/jobs.py)
REPORT_REASONS = ("cargo_jam", "wrong_station", "blocked", "robot_fault", "safety", "other")

_COLOR = {"ok": "#3FB950", "busy": "#58A6FF", "wait": "#E3B341", "bad": "#F85149", "idle": "#8B949E"}


def view(ms: dict | None, tr, loc_state: str | None = None, link_ok: bool | None = None) -> dict:
    """ms: dict từ RosInterface.exec_mission_signal (state số, order_id, station, step, total, detail, source)."""
    ms = ms or {}
    st = int(ms.get("state", EM.IDLE)) if ms else None
    oid = ms.get("order_id") or ""
    src = ms.get("source") or ""
    station = ms.get("station") or ""
    step, total = int(ms.get("step", 0)), int(ms.get("total", 0))
    detail = ms.get("detail") or ""
    if st is None:
        head, tone = tr("op_no_exec"), "idle"
    elif st == EM.EXECUTING:
        head, tone = tr("op_running", station or "…"), "busy"
    elif st == EM.WAITING_TRANSFER:
        head, tone = tr("op_transfer", station or "…"), "busy"
    elif st == EM.CONFIRM:
        prompt = detail.split("confirm:", 1)[-1].strip() if "confirm:" in detail else detail
        head, tone = tr("op_confirm_wait", prompt or station), "wait"
    elif st == EM.PAUSED:
        head, tone = tr("op_paused"), "wait"
    elif st == EM.FAILED:
        head, tone = tr("op_failed", ms.get("error_code") or "?"), "bad"
    elif st == EM.CHARGING:
        head, tone = tr("op_charging"), "busy"
    elif st == EM.COMPLETED:
        head, tone = tr("op_done"), "ok"
    elif st == EM.CANCELLED:
        head, tone = tr("op_cancelled"), "idle"
    else:
        head, tone = tr("op_idle"), "idle"
    sub = []
    if oid:
        sub.append(tr("op_order", oid, src or "—"))
    if total:
        sub.append(tr("op_step", step + 1, total))
    if detail and st not in (EM.CONFIRM,):
        sub.append(detail)
    warn = []
    if loc_state == "lost":
        warn.append(tr("op_loc_lost"))
    elif loc_state == "degraded":
        warn.append(tr("op_loc_degraded"))
    if link_ok is False:
        warn.append(tr("op_acs_off"))
    by = detail.lower()
    can_resume = st == EM.PAUSED and not ("by acs" in by)
    return {
        "headline": head, "color": _COLOR[tone], "sub": " · ".join(sub), "warn": " · ".join(warn),
        "buttons": {"confirm": st == EM.CONFIRM,
                    "pause": st in (EM.EXECUTING, EM.WAITING_TRANSFER),
                    "resume": can_resume,
                    "report": True},
        "resume_hint": tr("op_resume_acs") if st == EM.PAUSED and not can_resume else "",
    }
