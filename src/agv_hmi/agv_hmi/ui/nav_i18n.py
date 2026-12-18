"""nav_i18n.py - chuỗi cho màn hình Navigation 4.13 (đăng ký thêm vào i18n._S, không sửa chuỗi cũ).

Cột: vi, en (ko/ja/zh dùng bản en nếu chưa dịch).
"""
from agv_hmi.ui.i18n import _S


def _add(key, vi, en, ko=None, ja=None, zh=None):
    _S[key] = {"vi": vi, "en": en, "ko": ko or en, "ja": ja or en, "zh": zh or en}


_add("navp_tab_route", "🧭 Lộ trình", "🧭 Route")
_add("navp_tab_robot", "🤖 Robot", "🤖 Robot")
_add("navp_map_group", "MAP", "MAP")
_add("navp_wp_group", "ĐIỂM ĐI (WAYPOINT)", "WAYPOINTS")
_add("navp_detail_group", "CHI TIẾT ĐIỂM", "POINT DETAILS")
_add("navp_robot_group", "ROBOT", "ROBOT")
_add("navp_hint_engineer",
     "Click map: thêm điểm · Click vào điểm có sẵn: chọn điểm · Chuột phải: kéo map",
     "Click map: add point · Click an existing point: select · Right-drag: pan")
_add("navp_hint_operator", "Chọn điểm trong danh sách để xem vị trí trên map.",
     "Select a point in the list to see it on the map.")
_add("navp_end_exists", "Đã có điểm kết thúc (E). Xoá E trước khi thêm điểm mới.",
     "End point (E) already exists. Delete it before adding new points.")
_add("navp_summary_empty", "Chưa có waypoint", "No waypoints yet")
_add("navp_summary", "{} điểm · ≈ {:.1f} m (đường thẳng)", "{} points · ≈ {:.1f} m (straight line)")
_add("navp_show_path", "Hiện đường đi và khoảng cách", "Show path and distances")
_add("navp_default_name", "Điểm {}", "Point {}")
_add("navp_end_name", "Điểm kết thúc", "End point")
_add("navp_seg", "{:.1f} m từ điểm trước", "{:.1f} m from previous")
_add("navp_tasks", "{} task", "{} task(s)")
_add("navp_name", "Tên điểm", "Point name")
_add("navp_name_ph", "VD: Kho A, Trạm sạc, Line 3…", "e.g. Storage A, Charger, Line 3…")
_add("navp_station", "Lấy từ station", "From station")
_add("navp_station_none", "— chọn station —", "— pick a station —")
_add("navp_station_apply", "Áp dụng", "Apply")
_add("navp_station_applied", "Đã đặt điểm tại station «{}»", "Point placed at station “{}”")
_add("navp_station_empty", "Chưa có station cho map này (tạo ở trang Stations).",
     "No stations for this map (create them on the Stations page).")
_add("navp_up", "Đưa điểm lên trước", "Move point earlier")
_add("navp_down", "Đưa điểm ra sau", "Move point later")
_add("navp_del", "Xoá điểm", "Delete point")
_add("navp_pick_wp", "— Chọn một điểm trong danh sách —", "— Select a point in the list —")
