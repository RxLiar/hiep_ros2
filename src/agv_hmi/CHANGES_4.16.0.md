# agv_hmi 4.16.0 + agv_fleet — Lộ trình thống nhất ở Navigation / Routes / Fleet

## Vấn đề
* Routes (xem trước) chỉ vẽ chấm số: không đường nối, không tên, không loại điểm, không lượt ghé lại.
* Fleet dùng widget riêng, không bao giờ vẽ route của robot; còn hiện **đồ thị mẫu cứng** (WP_01, ST_CONV_01, R1–R3…) dù chưa có dữ liệu thật.
* Thông báo mission ghi số điểm ("Đến 3") dù điểm đã có tên.

## Một bộ vẽ chung: `ui/route_style.py`
Navigation, Routes và Fleet đều gọi cùng một hàm vẽ ⇒ cùng hình, cùng màu.

| Loại | Ký hiệu | Màu |
|------|---------|-----|
| Điểm làm việc | ● tròn | xanh dương |
| Điểm chờ (Home) | ■ vuông | xanh lá |
| Nút giao | ▲ tam giác | tím |
| Trạm sạc | ⚡ tia sét (nền tối, sét vàng cam) | vàng cam |
| Điểm kết thúc | ● tròn chữ E | đỏ |

Không còn cờ/nhà/emoji: list, combo và chú giải đều dùng **icon vẽ đúng ký hiệu trên map**.
Điểm của route cũ (chưa có loại): tròn, điểm đầu xanh lá, còn lại xanh dương, E đỏ — như trước.

Cùng một kiểu vẽ ở mọi nơi: đường nối đứt có mũi tên + khoảng cách (m); đi/về cùng cặp điểm lệch song song;
nút ghé nhiều lần = 1 ký hiệu + huy hiệu số; thẻ tên; vòng chọn trắng viền tối (thấy rõ trên nền sáng và tối).

## Routes
* Xem trước giống hệt Navigation (đường đi, tên, loại, lượt ghé lại) + chú giải ký hiệu dưới map.
* **Tiến độ trên map**: vòng xanh da trời = đang đi, cam = đang làm task, đỏ = kẹt, ✓ xanh lá + mờ = đã xong; đoạn đã đi chuyển nét liền mờ.
* Danh sách trạng thái ghi `□ 2 · Ngã 3 A (5.00, 1.00)`.
* Navigation cũng tô tiến độ khi mission chạy từ Navigation.

## Fleet
* **Bỏ đồ thị mẫu cứng.** Không có `factory_map.json` thật ⇒ không vẽ đồ thị, không hiện chú giải mẫu, ẩn Từ/Đến/Vẽ/Xóa/nút tuyến cố định
  và hiện hướng dẫn "Chưa có đồ thị làn… bấm «Nạp JSON»". Nạp JSON xong thì các nút hiện lại (và nút tuyến cố định được dựng lại).
* **Vẽ lộ trình đang chạy của từng robot** (mỗi robot một màu, tên robot tô cùng màu). Robot đang chọn: đầy đủ tên + khoảng cách; robot khác: mờ, gọn.
  Điểm đã qua có ✓, điểm đang tới có vòng. Có ô bật/tắt "Lộ trình robot". Auto-fit bao gồm cả route.
* Bảng và chi tiết robot: `3/5 · Kho B` (tên điểm đang đi tới).

## Đường dữ liệu 3a (HMI → Fleet)
HMI start route ⇒ `/fleet/map_context` mang thêm `route_path` (≤ 64 điểm: `[x, y, label, name, type, node]`) ⇒
Fleet Agent đưa vào `RobotState.route_path` ⇒ snapshot của Fleet Server ⇒ trang Fleet.
`waypoint_current` (1-based) được HMI cập nhật mỗi khi robot sang điểm mới (chỉ publish khi giá trị đổi).
* Tương thích: HMI cũ không gửi `route_path` ⇒ Fleet vẫn chạy (không vẽ route). Agent/Server cũ bỏ qua khoá lạ.
  Đổi sang route khác mà không có `route_path` ⇒ đường cũ bị xoá. Dữ liệu nhận về được làm sạch (NaN, toạ độ lố, chuỗi dài, loại lạ, >64 điểm).
* Agent không lưu `route_path` xuống đĩa; HMI publish lại khi start route.

## Thông báo mission dùng tên điểm
"→ Đến **Kho B** (5.00, 4.50)", thanh mission "điểm 3/6 · Kho B", "Gặp sự cố tại điểm Kho B", xác nhận Manual…
Điểm chưa đặt tên giữ nguyên số như cũ.

## Giới hạn nói thẳng
* Fleet chỉ vẽ route **của robot có HMI đã gửi `route_path`** (tức route chạy từ Routes có gắn map Fleet). Route chạy từ Navigation (không qua Fleet map context) và nhiệm vụ do ACS giao (order JSON) **chưa** hiện trên Fleet — phần đó cần hợp đồng ACS (mục 2 đã bàn, chưa làm).
* Quá 64 điểm thì Fleet chỉ vẽ 64 điểm đầu (robot vẫn chạy đủ).
* Fleet vẽ trên cùng toạ độ map của robot; nếu lọc nhiều map khác nhau trên một màn hình, route theo toạ độ map của từng robot.
* Chưa thử trên ROS/DDS thật; luồng agent → server được kiểm bằng rclpy giả như các test sẵn có của gói.
* Một dòng `AttributeError: 'GroupCollapser' object has no attribute 'box'` xuất hiện **một lần** trên stderr khi chạy e2e và không tái hiện sau 15+ lần chạy lại (cả 4.14 lẫn bản này) — nhiều khả năng lỗi sẵn có trong `collapsible.py` lúc dọn widget, không ảnh hưởng kết quả test.

## Test
* `agv_hmi/test/test_route_unify.py` (9): ký hiệu khác hình/màu, tuple cũ, Routes preview + tiến độ + tên, MapWidget vẽ đủ loại/trạng thái, tên trong thông báo, `compact_path` + publish tiến độ (chỉ khi đổi), Fleet không đồ thị mẫu + vẽ route nhiều robot + bật/tắt, Fleet page ẩn/hiện điều khiển đồ thị, text `3/5 · Kho B`.
* `agv_fleet/test/test_nodes_with_stubs.py` +2: `route_path` đi HMI→Agent→snapshot Server (giữ khi đổi tiến độ, xoá khi đổi route); làm sạch dữ liệu xấu.
* Hồi quy: waypoint_nodes 9, exec_pure 9, exec_e2e 9, nav_groups 7, map_editor 10, lidar 4, fleet_map_share 10, fleet_ui_share 11, net_diag 10, smoke OK; agv_fleet 37 passed.

## File thay đổi (overlay lên 4.15.0)
```
agv_hmi/agv_hmi/ui/route_style.py        (mới)  bộ vẽ + icon + chú giải dùng chung
agv_hmi/agv_hmi/core/waypoint_model.py          + compact_path
agv_hmi/agv_hmi/ui/map_widget.py                dùng route_style, + set_waypoint_status
agv_hmi/agv_hmi/ui/navigation_page.py           icon + chú giải
agv_hmi/agv_hmi/ui/routes_page.py               preview thống nhất, tiến độ, tên
agv_hmi/agv_hmi/ui/fleet_map_widget.py          bỏ đồ thị mẫu, vẽ route robot, chú giải mới
agv_hmi/agv_hmi/ui/fleet_page.py                ẩn/hiện điều khiển đồ thị, bật/tắt route, tên điểm
agv_hmi/agv_hmi/ui/main_window.py               tên điểm trong thông báo, route_path + tiến độ lên Fleet
agv_hmi/agv_hmi/ui/i18n.py                      "tại điểm {}"
agv_hmi/test/test_route_unify.py         (mới)
agv_fleet/agv_fleet/protocol.py                 RobotState.route_path + sanitize_route_path
agv_fleet/agv_fleet/fleet_agent.py              nhận route_path từ map_context
agv_fleet/test/test_nodes_with_stubs.py
```
Cần build lại **agv_hmi** (mọi máy) và **agv_fleet** (robot + máy Fleet Server). Có thể triển khai HMI trước: Fleet cũ vẫn chạy bình thường.
