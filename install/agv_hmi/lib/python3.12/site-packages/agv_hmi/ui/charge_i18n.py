"""charge_i18n.py - chuỗi cho tự về sạc (4.17.0). Cột: vi, en (ko/ja/zh dùng bản en)."""
from agv_hmi.ui.i18n import _S
from agv_hmi.ui.i18n_ko_426 import ko_for as _ko_for   # 4.26.1: tiếng Hàn


def _add(key, vi, en, ko=None, ja=None, zh=None):
    _S[key] = {"vi": vi, "en": en, "ko": ko or _ko_for(key, en), "ja": ja or en, "zh": zh or en}


# Cài đặt
_add("cs_title", "Tự về sạc khi pin yếu", "Auto-return to charge")
_add("cs_enable", "Bật tự về trạm sạc khi pin yếu", "Return to the charger automatically on low battery")
_add("cs_low", "Bắt đầu về sạc khi pin ≤", "Start returning to charge at ≤")
_add("cs_emg", "Khẩn cấp (bỏ việc, về sạc ngay) khi pin ≤", "Emergency (drop the job, charge now) at ≤")
_add("cs_full", "Sạc đầy (quay lại làm việc) khi pin ≥", "Charged (back to work) at ≥")
_add("cs_mission", "Nhiệm vụ đang dở khi pin yếu", "Unfinished mission on low battery")
_add("cs_mp_finish_waypoint", "Hoàn tất điểm hiện tại rồi bỏ phần còn lại", "Finish the current waypoint, then drop the rest")
_add("cs_mp_finish_route", "Chạy hết cả lộ trình rồi mới về sạc", "Run the whole route, then go charge")
_add("cs_resume", "Sau khi sạc đầy", "After a full charge")
_add("cs_rp_resume", "Tự chạy lại nhiệm vụ đã bỏ", "Resume the mission that was dropped")
_add("cs_rp_idle", "Về trạng thái rảnh, chờ lệnh", "Stay idle and wait for orders")
_add("cs_contact_title", "Tín hiệu tiếp xúc trạm sạc (PLC IO Mega2560)", "Charger contact signal (PLC IO Mega2560)")
_add("cs_contact_src", "Nguồn tín hiệu", "Signal source")
_add("cs_src_none", "Không dùng — chỉ dựa vào dòng sạc của BMS", "Not used — BMS charge current only")
_add("cs_src_sensor_mask", "PLC sensor_mask (bit 0–15)", "PLC sensor_mask (bits 0–15)")
_add("cs_src_pio_in", "PLC pio_in_mask (bit 0–7)", "PLC pio_in_mask (bits 0–7)")
_add("cs_bit", "Bit số", "Bit number")
_add("cs_active_high", "Mức cao (1) = đã tiếp xúc", "High level (1) = contact made")
_add("cs_live", "Tiếp xúc hiện tại", "Contact now")
_add("cs_live_on", "ĐÃ TIẾP XÚC", "CONTACT")
_add("cs_live_off", "chưa tiếp xúc", "no contact")
_add("cs_live_na", "chưa cấu hình hoặc chưa có dữ liệu PLC", "not configured or no PLC data")
_add("cs_bits_sensor", "sensor_mask (16 bit)", "sensor_mask (16 bits)")
_add("cs_bits_pio", "pio_in_mask (8 bit)", "pio_in_mask (8 bits)")
_add("cs_hint_contact",
     "Firmware Mega2560 hiện chưa có đầu vào riêng cho tiếp xúc trạm sạc. Khi đã đấu dây và nạp firmware mới, "
     "chọn nguồn + bit ở đây; ô màu bên dưới hiện từng bit PLC theo thời gian thực để đối chiếu (bit được chọn có viền).",
     "The Mega2560 firmware has no dedicated charger-contact input yet. Once it is wired and the new firmware is flashed, "
     "pick the source and bit here; the squares below show every PLC bit live so you can check it (the selected bit is outlined).")
_add("cs_apply", "Áp dụng cho robot", "Apply to robot")
_add("cs_applied", "Đã gửi cấu hình xuống robot.", "Configuration sent to the robot.")
_add("cs_robot_cfg", "Robot đang dùng: bắt đầu ≤{}% · khẩn cấp ≤{}% · đầy ≥{}% · {} · sau sạc: {}",
     "Robot is using: start ≤{}% · emergency ≤{}% · full ≥{}% · {} · after charge: {}")
_add("cs_no_robot", "Chưa nhận được trạng thái sạc từ robot (agv_executive chưa chạy hoặc là bản cũ).",
     "No charge status from the robot yet (agv_executive not running or an older version).")
_add("cs_readonly", "Chỉ kỹ sư được thay đổi các thông số sạc.", "Only the engineer can change the charging settings.")
_add("cs_w_emergency_adjusted", "Ngưỡng khẩn cấp phải nhỏ hơn ngưỡng bắt đầu về sạc — đã tự chỉnh.",
     "The emergency level must be below the start level — adjusted automatically.")
_add("cs_w_full_adjusted", "Ngưỡng sạc đầy phải cao hơn ngưỡng bắt đầu ít nhất 5% — đã tự chỉnh.",
     "The full level must be at least 5% above the start level — adjusted automatically.")
_add("cs_w_emergency_below_e302",
     "Ngưỡng khẩn cấp thấp hơn 10% (mức nguy kịch E302): robot có thể bị chặn chế độ AUTO trước khi kịp về sạc.",
     "Emergency level is below 10% (critical E302): the robot may be blocked from AUTO before it can reach the charger.")

# Banner
_add("bc_btn_cancel", "Huỷ", "Cancel")
_add("bc_btn_reset", "Thử lại", "Retry")
_add("bc_pending_wp", "🔋 Pin {}% — sẽ hoàn tất điểm hiện tại rồi về trạm sạc",
     "🔋 Battery {}% — will finish the current waypoint, then go to the charger")
_add("bc_pending_route", "🔋 Pin {}% — sẽ chạy hết lộ trình rồi về trạm sạc",
     "🔋 Battery {}% — will finish the route, then go to the charger")
_add("bc_going", "🔋 Pin yếu {}% — đang về trạm sạc {}", "🔋 Low battery {}% — heading to charger {}")
_add("bc_going_emg", "🪫 PIN KHẨN CẤP {}% — đã bỏ nhiệm vụ, đang về trạm sạc {} (giảm tốc)",
     "🪫 BATTERY EMERGENCY {}% — mission dropped, heading to charger {} (slowed down)")
_add("bc_charging", "⚡ Đang sạc — pin {}% (đầy ở {}%)", "⚡ Charging — battery {}% (full at {}%)")
_add("bc_charging_nocontact", "⚠ Đã vào trạm nhưng chưa thấy tiếp xúc sạc — pin {}% (đầy ở {}%)",
     "⚠ At the charger but no contact detected — battery {}% (full at {}%)")
_add("bc_fault", "⛔ Không vào sạc được (pin {}%). Kiểm tra trạm sạc / tiếp xúc rồi bấm Thử lại",
     "⛔ Could not start charging (battery {}%). Check the charger / contacts, then press Retry")
_add("bc_suppressed", "🔋 Pin {}% còn thấp — đã huỷ tự về sạc. Bấm Thử lại để bật lại",
     "🔋 Battery {}% is still low — auto-charge was cancelled. Press Retry to re-enable")
_add("bc_blocked_not_auto", "🔋 Pin {}% thấp nhưng robot không ở chế độ AUTO — không tự về sạc được",
     "🔋 Battery {}% is low but the robot is not in AUTO — it cannot go charge by itself")
_add("bc_blocked_no_station", "🔋 Pin {}% thấp nhưng chưa có trạm sạc nào — tạo trạm loại «Sạc» ở trang Trạm",
     "🔋 Battery {}% is low but there is no charging station — create a “Charge” station on the Stations page")
_add("bc_hold", "✅ Đã sạc xong (pin {}%) — robot rảnh chờ lệnh; chương trình tự chủ không tự chạy lại",
     "✅ Charged (battery {}%) — robot idle and waiting; the standalone program will not restart by itself")
_add("bc_charged", "✅ Đã sạc đầy — pin {}%", "✅ Fully charged — battery {}%")

_add("bc_blocked_acs", "🔋 Pin {}% đang thấp. ACS sẽ gọi xe đi sạc", "🔋 Battery {}% is low. ACS will send the robot to charge",
     "🔋 배터리 {}% 부족. ACS가 충전을 지시합니다", "🔋 残量 {}% が低下しています。ACS が充電を指示します", "🔋 电量 {}% 偏低，ACS 将安排充电")
_add("cs_hint_contact",
     "Đầu nối X20 của PLC nhận +24 V khi xe đã chạm trạm sạc (firmware 0.7.0 trở lên). Muốn dùng: chọn PLC sensor_mask, bit 8. "
     "Không chọn thì xe nhận biết đang sạc bằng dòng sạc của pin.",
     "PLC terminal X20 gets +24 V when the robot touches the charger (firmware 0.7.0 or newer). To use it, choose PLC sensor_mask, bit 8. "
     "Otherwise the robot tells it is charging from the battery current.",
     "로봇이 충전기에 닿으면 PLC X20 단자에 +24 V가 들어옵니다(펌웨어 0.7.0 이상). 사용하려면 PLC sensor_mask, 비트 8을 선택하세요. 선택하지 않으면 배터리 전류로 충전 여부를 판단합니다.",
     "充電器に接触すると PLC の X20 端子に +24 V が入ります（ファームウェア 0.7.0 以降）。使う場合は PLC sensor_mask、ビット 8 を選択します。選ばない場合はバッテリー電流で充電中かどうかを判断します。",
     "机器人接触充电器时，PLC 的 X20 端子会得到 +24 V（固件 0.7.0 及以上）。如需使用，请选择 PLC sensor_mask、位 8。不选则根据电池电流判断是否在充电。")
_add("bc_going_manual", "🔋 Pin {}%, đang về trạm sạc {}", "🔋 Battery {}%, heading to charger {}", "🔋 배터리 {}%, 충전기 {}(으)로 이동 중", "🔋 残量 {}%、充電ステーション {} へ移動中", "🔋 电量 {}%，正在前往充电站 {}")
