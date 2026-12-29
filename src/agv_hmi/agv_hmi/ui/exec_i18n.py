"""exec_i18n.py - chuỗi cho banner quyền điều phối, thông báo executive và nhóm Tự chủ (4.13)."""
from agv_hmi.ui.i18n import _S
from agv_hmi.ui.i18n_ko_426 import ko_for as _ko_for   # 4.26.1: tiếng Hàn


def _add(key, vi, en, ko=None, ja=None, zh=None):
    _S[key] = {"vi": vi, "en": en, "ko": ko or _ko_for(key, en), "ja": ja or en, "zh": zh or en}


# banner
_add("bn_acs_active", "ACS đang điều phối xe này.", "ACS is dispatching this robot.")
_add("bn_acs_lost_authority_acs", "Mất liên lạc ACS nhưng quyền vẫn ở ACS. Bấm «Lấy quyền về xe» để điều khiển.",
     "ACS link lost but authority is still ACS — press “Take local control”.")
_add("bn_acs_lost_local", "Mất liên lạc ACS — robot đang ở quyền local.", "ACS link lost — robot is under local control.")
_add("bn_autonomous", "TỰ CHỦ: mất ACS — robot chạy theo quyền local.", "AUTONOMOUS: ACS lost — robot runs under local control.")
_add("bn_autonomous_running", "TỰ CHỦ: mất ACS — đang chạy chương trình «{}» (đã {} vòng).",
     "AUTONOMOUS: ACS lost — running program “{}” ({} cycles done).")
_add("bn_restoring", "ACS đã trở lại — chờ robot rảnh để trả quyền cho ACS.", "ACS is back — waiting for the robot to be idle before handing control back.")
_add("bn_isolated", "ACS ĐANG BỊ CÔ LẬP — robot bỏ qua mọi đơn và lệnh từ ACS.", "ACS ISOLATED — the robot ignores all ACS orders and commands.")
_add("bn_local_manual", "Xe đang ở chế độ lái tay.",
     "The robot is in manual mode.")
_add("bn_local", "Quyền: Local", "Authority: Local")
_add("bn_local_acs", "Xe chạy theo lệnh tại xe. ACS chưa giao việc được.", "The robot follows commands given here. ACS cannot assign jobs yet.",
     "차량이 현장 명령에 따라 운행합니다. ACS는 아직 작업을 줄 수 없습니다.", "車両は現場の指示で動作中です。ACSはまだ作業を割り当てられません。", "车辆按现场指令运行，ACS 暂时不能派任务。")
_add("bn_btn_give_acs", "Giao cho ACS", "Hand over to ACS", "ACS에 넘기기", "ACSに渡す", "交给 ACS")
_add("bn_btn_take_local", "Lấy quyền về xe", "Take local control")
_add("bn_btn_isolate", "Cô lập ACS", "Isolate ACS")
_add("bn_btn_unisolate", "Bỏ cô lập", "End isolation")
_add("bn_btn_handback", "Trả quyền cho ACS", "Hand back to ACS")
_add("bn_btn_set_auto", "Chuyển tự động", "Switch to AUTO")
_add("bn_iso_confirm", "Cô lập ACS?\n\nRobot sẽ bỏ qua MỌI đơn và lệnh từ ACS và không tự trả quyền cho ACS cho đến khi bạn bỏ cô lập.",
     "Isolate ACS?\n\nThe robot will ignore ALL ACS orders and commands and will not hand control back until you end the isolation.")
_add("bn_mission_monitor", "{} · {} · bước {}/{} · {}", "{} · {} · step {}/{} · {}")

# cổng Start / thông báo mission
_add("gate_acs_active", "ACS đang điều phối xe. Bấm «Lấy quyền về xe» rồi chạy lại.",
     "ACS is dispatching — local Start is blocked. Press “Take local control” if needed.")
_add("gate_take_local", "Quyền vẫn ở ACS. Bấm «Lấy quyền về xe» rồi chạy lại.", "Authority is still ACS. Press “Take local control”, then Start again.")
_add("exec_sending", "Đang gửi nhiệm vụ cho bộ điều phối…", "Sending the mission to the executive…")
_add("exec_rejected", "Bộ điều phối từ chối nhiệm vụ: {}", "The executive rejected the mission: {}")
_add("exec_restored", "Robot khôi phục nhiệm vụ sau khi khởi động lại — kiểm tra vị trí rồi bấm Tiếp tục.",
     "The robot restored its mission after a restart — check its position, then press Resume.")
_add("exec_cancelled", "Nhiệm vụ đã bị huỷ: {}", "Mission cancelled: {}")
_add("exec_fallback", "Bộ điều phối không phản hồi — dùng bộ chạy cục bộ.", "The executive did not answer — using the local runner.")

# nhóm Tự chủ trong trang Navigation
_add("aut_group", "TỰ CHỦ KHI MẤT ACS", "AUTONOMY WHEN ACS IS LOST")
_add("aut_hint", "Khi mất ACS đủ lâu và robot rảnh, robot tự chạy chương trình này (giảm tốc, lặp lại) thay vì đứng yên. Chỉ nên dùng tuyến an toàn cục bộ.",
     "When ACS stays lost and the robot is idle, it runs this program on its own (reduced speed, repeating) instead of standing still. Use only locally safe routes.")
_add("aut_route", "Lộ trình chương trình", "Program route")
_add("aut_none", "— chưa chọn —", "— none —")
_add("aut_loop", "Lặp liên tục", "Repeat")
_add("aut_speed", "Tốc độ (%)", "Speed (%)")
_add("aut_interval", "Nghỉ giữa các vòng (s)", "Pause between cycles (s)")
_add("aut_sync", "Đồng bộ xuống robot", "Send to robot")
_add("aut_test", "Chạy thử", "Test run")
_add("aut_stop", "Dừng", "Stop")
_add("aut_clear", "Xoá chương trình", "Clear program")
_add("aut_status_none", "Robot chưa có chương trình tự chủ.", "The robot has no autonomy program yet.")
_add("aut_status", "{} · ACS: {} · chương trình «{}» · {} vòng", "{} · ACS: {} · program “{}” · {} cycles")
_add("aut_synced", "Đã gửi chương trình «{}» cho robot.", "Program “{}” sent to the robot.")
_add("aut_pick_route", "Chọn một lộ trình trước.", "Pick a route first.")
_add("aut_no_exec", "Chưa kết nối bộ điều phối (agv_executive).", "Executive (agv_executive) is not connected.")
