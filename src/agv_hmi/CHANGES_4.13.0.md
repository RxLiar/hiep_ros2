# 4.13.0 — Navigation screen: waypoint có tên, đường đi trực quan, panel chia tab

Chỉ sửa trong `agv_hmi/ui/`: `navigation_page.py`, `map_widget.py` (chỉ thêm) và file mới `nav_i18n.py`.
Không đổi: `main_window.py`, `routes_page.py`, `route_manager.py`, agv_fleet, agv_gateway, signals của NavigationPage.

## Tính năng
* **Waypoint có tên**: ô *Tên điểm* hoặc *Lấy từ station* (chọn station của trang Stations, tự đặt toạ độ điểm đúng vị trí station).
  Chưa đặt tên thì hiển thị "Điểm n". Tên hiện trên map (thẻ bên phải điểm) và trong danh sách.
* **Đường đi trực quan**: đường nét đứt nối các điểm theo thứ tự, mũi tên hướng đi, khoảng cách từng đoạn (m), tổng quãng đường
  ở đầu danh sách. Là đường thẳng tham khảo — đường thật do Nav2 lập. Bật/tắt bằng ô *Hiện đường đi và khoảng cách*.
* **Click thông minh** (Engineer): click vào điểm có sẵn (trong 0.30 m) = chọn điểm, click chỗ trống = thêm điểm mới.
  Điểm đang chọn có vòng sáng vàng trên map.
* **Sắp thứ tự**: nút ▲ ▼ đổi thứ tự điểm (task đi theo điểm, nhãn 1,2,3… tự đánh lại, điểm kết thúc E luôn ở cuối).
* **Panel chia tab**: *Lộ trình* (Map · Waypoint · Chi tiết điểm · Lưu) và *Robot* (loại robot · NAV2 · pose · vận tốc · pose estimate).
  Khối điều khiển mission (Start/Stop/Pause/Resume) ghim cuối panel, thấy ở mọi tab.

## Tương thích
* Waypoint vẫn là `{label, x, y, tasks}`; chỉ **thêm** khoá tuỳ chọn `name`, `station_id`. `label` giữ nguyên nên MainWindow,
  RoutesPage và `routes.json` cũ chạy như trước (route cũ không có `name` vẫn mở được).
* `MapWidget.set_waypoints` nhận tuple 3 phần tử (như cũ) hoặc 4 phần tử (kèm tên). Lớp đường đi mặc định TẮT nên trang Routes không đổi.
* API mới (tuỳ chọn): `MapWidget.set_route_overlay(bool)`, `MapWidget.set_selected_waypoint(idx)`, `NavigationPage.highlight_waypoint(idx)`.
* Lưu ý: trạng thái gập/mở từng nhóm trong panel Navigation được lưu theo số thứ tự nhóm, nên sau khi nâng cấp có thể
  có nhóm gập khác trước một lần.
