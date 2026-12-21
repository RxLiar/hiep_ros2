"""nav_i18n.py - chuỗi cho màn hình Navigation 4.13 (đăng ký thêm vào i18n._S, không sửa chuỗi cũ).

Cột: vi, en (ko/ja/zh dùng bản en nếu chưa dịch).
"""
from agv_hmi.ui.i18n import _S
from agv_hmi.ui.i18n_ko_426 import ko_for as _ko_for   # 4.26.1: tiếng Hàn


def _add(key, vi, en, ko=None, ja=None, zh=None):
    _S[key] = {"vi": vi, "en": en, "ko": ko or _ko_for(key, en), "ja": ja or en, "zh": zh or en}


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


# ── 4.15: loại điểm + nút dùng lại ──────────────────────────────────
_add("navp_type_junction", "Nút giao", "Junction")
_add("navp_type_work", "Điểm làm việc", "Work point")
_add("navp_type_charge", "Trạm sạc", "Charging")
_add("navp_type_elevator", "Cửa thang máy", "Elevator door")
_add("navp_type_home", "Điểm chờ (Home)", "Home")
_add("navp_type_end", "Điểm kết thúc", "End point")
_add("navp_type_new", "Loại điểm sẽ thêm", "New point type")
_add("navp_type", "Loại điểm", "Point type")
_add("navp_mode_add", "➕ Thêm / đi lại", "➕ Add / revisit")
_add("navp_mode_select", "👆 Chọn điểm", "👆 Select")
_add("navp_hint_add",
     "Click chỗ trống: thêm điểm mới · Click vào điểm có sẵn: ĐI LẠI điểm đó (không tạo điểm mới) · Chuột phải: kéo map",
     "Click empty space: add a new point · Click an existing point: REVISIT it (no duplicate) · Right-drag: pan")
_add("navp_hint_select",
     "Click vào điểm trên map để chọn · Chuyển sang «Thêm / đi lại» để vẽ lộ trình",
     "Click a point on the map to select it · Switch to “Add / revisit” to draw the route")
_add("navp_revisit_btn", "↩ Đi lại điểm này", "↩ Revisit this point")
_add("navp_revisit_tip", "Thêm một lượt ghé lại nút đang chọn vào cuối lộ trình (trước điểm E)",
     "Append another visit to the selected node at the end of the route (before E)")
_add("navp_default_junction", "Nút giao {}", "Junction {}")
_add("navp_revisit_tag", "↩ lại [{}]", "↩ again [{}]")
_add("navp_same_node", "Xe đang ở nút này rồi — chọn nút khác hoặc click chỗ trống.",
     "The robot is already at this node — pick another node or empty space.")
_add("navp_revisited", "Đã thêm lượt ghé lại «{}» (không tạo điểm mới).",
     "Added a revisit of “{}” (no new point created).")
_add("navp_visits", "Ghé {} lần: {}", "Visited {}×: {}")
_add("navp_lose_tasks",
     "Nút giao chỉ để đi qua, không có task.\nĐổi sang «Nút giao» sẽ xoá {} task của nút này. Tiếp tục?",
     "A junction is pass-through and has no tasks.\nChanging to “Junction” will delete {} task(s) of this node. Continue?")
_add("navp_junction_note", "Nút giao: xe chỉ đi qua theo đường thẳng, không làm task. Vẫn có thể đặt tên.",
     "Junction: the robot just passes through on a straight line, no tasks. It can still be named.")
_add("navp_summary2", "{} lượt · {} nút ({} nút giao) · ≈ {:.1f} m (đường thẳng)",
     "{} stops · {} nodes ({} junctions) · ≈ {:.1f} m (straight line)")


# 4.23 — hướng robot tại điểm, dừng/đi qua, docking băng tải
_add("navp_heading", "Hướng robot tại điểm", "Robot heading at point")
_add("navp_heading_auto", "Tự động (theo đường đi)", "Auto (follow path)")
_add("navp_heading_fixed", "Cố định", "Fixed")
_add("navp_heading_robot", "Lấy hướng robot", "Use robot heading")
_add("navp_heading_note",
     "0° = đầu xe nhìn sang PHẢI · 90° = nhìn LÊN · góc + = quay TRÁI. "
     "Tự động: điểm đi qua nhìn theo đoạn kế, điểm dừng giữ hướng đi tới.",
     "0° = robot faces RIGHT on the map · 90° = UP · positive = turn LEFT (counter-clockwise). "
     "Auto: pass-through points face the next segment, stop points keep the arrival direction (no spin).")
_add("navp_stop", "Tại điểm này", "At this point")
_add("navp_stop_auto", "Tự động (dừng nếu có task)", "Auto (stop if it has tasks)")
_add("navp_stop_yes", "Dừng", "Stop")
_add("navp_stop_no", "Đi qua không dừng", "Pass through")
_add("navp_dock_tag", "docking", "docking")
