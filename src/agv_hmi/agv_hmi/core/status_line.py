"""Một câu trạng thái duy nhất trên thanh đầu trang (5.0) và việc người vận hành cần làm. Thuần Python, test được.

``view(s)`` nhận dict trạng thái, trả {"tone","icon","text","todo","hint","key"}. Thứ tự ưu tiên: dừng khẩn > bumper > kẹt > mất định vị >
vật cản > chờ xác nhận > tạm dừng > lỗi > đang chạy > sạc > sẵn sàng.
"""
from __future__ import annotations

from agv_hmi.ui.i18n import T

READY, RUN, WARN, HALT, OFF = "ready", "run", "warn", "halt", "off"


def _v(key, tone, icon, text, todo="", hint=""):
    return {"key": key, "tone": tone, "icon": icon, "text": text, "todo": todo, "hint": hint}


def _pct(g) -> str:
    """Pin bây giờ và mức coi là đầy, chỉ khi biết."""
    p, f = g("pct"), g("full")
    return "" if p is None else T("Pin {}%, đầy ở {}%", int(p), int(f)) if f else T("Pin {}%", int(p))


def view(s: dict) -> dict:
    g = s.get
    if g("estop"):
        return _v("estop", HALT, "octagon-x", T("Dừng khẩn cấp"), T("Xoay nút đỏ để nhả"), T("Kiểm tra quanh xe không có người, rồi bật lại motor."))
    if g("bumper"):
        side = T("bên trái") if g("bumper") == "left" else T("bên phải")
        return _v("bumper", HALT, "octagon-x", T("Xe chạm vật {}", side), T("Kéo vật ra khỏi thân xe"), T("Xe chỉ chạy lại khi cạnh xe không còn bị chạm."))
    if g("soft_stop") == "acs":                              # 5.5.6
        return _v("soft", HALT, "octagon-x", T("Đang dừng khẩn"), T("Giữ nút Bật motor để cho chạy lại"), T("Kiểm tra quanh xe không có người trước khi cho chạy lại."))
    if g("soft_stop"):
        return _v("soft", HALT, "octagon-x", T("Đã dừng xe"), T("Bật lại motor để chạy tiếp"), T("Bạn vừa bấm DỪNG. Nhiệm vụ cũ đã huỷ."))
    if not g("ros", True):
        return _v("off", OFF, "wifi-off", T("Chưa kết nối với xe"), T("Đợi xe khởi động"), T("Nếu quá 2 phút, gọi kỹ thuật."))
    if g("override"):
        return _v("override", WARN, "shield-alert", T("Đang tắt vùng an toàn"), T("Chỉ dùng khi lái tay"), T("Bật lại vùng an toàn trên cần lái."))
    if g("fault"):
        return _v("fault", HALT, "triangle-alert", str(g("fault")), T("Gọi kỹ thuật"), T("Không tự sửa khi chưa có người của kỹ thuật."))
    if g("driver_lost"):
        return _v("driver", HALT, "plug-zap", T("Không có tín hiệu từ driver motor"), T("Gọi kỹ thuật"), T("Không tự sửa khi chưa có người của kỹ thuật."))
    if g("pad") == "brake":
        return _v("padbrake", WARN, "octagon-x", T("Đang phanh bằng tay cầm"), T("Thả R2 để nhả phanh"))
    if g("charge_fault"):
        return _v("chgfault", HALT, "battery-warning", T("Không vào sạc được"), T("Kiểm tra trạm sạc và đầu tiếp xúc"), T("Xong thì bấm Thử lại ở dải báo phía trên."))
    run = bool(g("mission"))
    if run and g("stuck"):
        return _v("stuck", WARN, "triangle-alert", T("Xe bị kẹt ở {}", g("target") or "?"), T("Dọn đường rồi bấm Thử lại"), T("Hoặc bỏ qua điểm này."))
    if g("loc") == "lost":
        return _v("loc", WARN, "map-pin-off", T("Xe không biết đang ở đâu"), T("Đặt lại vị trí trên bản đồ"), T("Chạm đúng chỗ xe đang đứng, rồi kéo theo hướng đầu xe."))
    if g("safety") == "no_scan":
        return _v("noscan", HALT, "scan-line", T("Mất tín hiệu lidar"), T("Gọi kỹ thuật"), T("Xe không chạy khi không nhìn thấy xung quanh."))
    if g("safety") == "stop" or g("blocked"):
        d = g("near")
        return _v("block", WARN, "triangle-alert", T("Có vật chắn đường"), T("Dời vật cản ra khỏi đường xe"),
                  T("Xe tự chạy tiếp khi đường trống.") if run or g("exec_run") else (T("Vật gần nhất cách {:.1f} m.", d) if d is not None else ""))
    if g("pad") == "drive":
        return _v("manual", RUN, "gamepad-2", T("Đang lái bằng tay cầm"), T("Thả L1 là xe dừng"))
    if g("confirm"):
        return _v("confirm", WARN, "hand", T("Chờ bạn xác nhận"), str(g("confirm")) if g("confirm") is not True else T("Xong việc thì bấm Xác nhận"))
    if g("paused"):
        return _v("paused", WARN, "pause", T("Đang tạm dừng"), T("Bấm Chạy tiếp khi sẵn sàng"), g("paused_by") or "")
    if g("to_charge"):
        t, n = g("target"), g("parked")
        return _v("tocharge", RUN, "battery-charging", T("Đang về trạm sạc {}", t) if t else T("Đang về trạm sạc"), _pct(g),
                  T("Sạc đầy xe tự chạy tiếp: {}", n) if n else "")
    if g("charging") and not run and not g("exec_run"):
        n = g("parked")
        return _v("charge", RUN, "battery-charging", T("Đang sạc"), _pct(g), T("Sạc đầy xe tự chạy tiếp: {}", n) if n else "")
    if run or g("exec_run"):
        t = g("target")
        if g("transfer"):
            return _v("transfer", RUN, "package", T("Đang chuyển khay ở {}", t) if t else T("Đang chuyển khay"))
        return _v("run", RUN, "navigation", T("Đang tới {}", t) if t else T("Đang chạy"))
    if abs(g("speed") or 0.0) > 0.03 and not g("coast"):
        return _v("manual", RUN, "gamepad-2", T("Đang lái tay"))
    if g("motor") is False:
        return _v("motor", OFF, "power", T("Motor đang tắt"), T("Giữ nút Bật motor 1 giây"), T("Kiểm tra quanh xe không có người trước khi bật."))
    return _v("ready", READY, "circle-check", T("Sẵn sàng"))
