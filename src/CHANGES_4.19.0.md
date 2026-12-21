# 4.19.0 — Đề xuất route từ HMI, ACS gộp thành đồ thị làn chung có phiên bản

Áp **sau 4.18.0**. Hai overlay:
* `agv_4.19.0_route_graph.zip` → giải nén đè lên `~/hiep_ros2/src` (`agv_comm_mqtt`, `agv_hmi`, một dòng `agv_fleet`)
* `tbd_amra_platform_4.19.0_route_graph.zip` → giải nén đè lên `~/tbd_amra_platform`

## Nay có gì
1. **HMI → ACS:** trang Navigation có khung **"ĐỒ THỊ CHUNG ACS"**: hiện phiên bản đồ thị ACS của map đang mở,
   bật/tắt lớp nút + làn ACS (nét đứt xanh ngọc, làn cấm chấm đỏ), **bắt điểm mới vào nút ACS** trong 0,40 m
   (điểm lấy luôn toạ độ, tên và loại của nút ACS), nút **"Đề xuất lộ trình lên ACS"** (chỉ Kỹ sư) và dòng kết quả.
2. **ACS gộp:** mọi đề xuất trên cùng một map gộp vào **bản nháp**: bắt nút, nâng loại, tự sinh **nút giao** ở chỗ
   hai làn cắt nhau (có nhóm độc quyền để khoá đường), đánh dấu làn gần trùng, xung đột loại, đề xuất dựa trên bản cũ.
   **Engineer phát hành** (`POST /api/v1/graph/publish`) ⇒ phiên bản mới; có API xem/sửa/bỏ bản nháp.
3. **ACS → robot:** đồ thị phát hành gửi retained (`acs/v1/fleet/graph` + `…/maps/<map_id>`); cầu MQTT lưu cache
   `~/.agv_hmi/acs_graph/` ⇒ HMI vẫn thấy đồ thị khi mất ACS. Kết quả trả về gắn `acs_node` cho các điểm route.
4. **Điều phối ACS dùng đồ thị thật:** sau khi phát hành, A*/khoá đường/trạm sạc chạy trên đồ thị đã gộp
   (thay đồ thị mẫu `factory_main`, vẫn dùng mẫu khi chưa phát hành bản nào). Tìm nút gần nhất theo **đúng map**
   robot đang chạy; bước order mang `yaw` của nút và `params.graph_version`.
5. **Loại điểm mới "Cửa thang máy"** (ô vuông xanh ngọc mũi tên lên/xuống, không gắn task) — chuẩn bị cho 4.21.
6. Hộp thư đề xuất lưu đĩa (`~/.agv_hmi/acs_outbox.json`): mất ACS vẫn giữ, nối lại tự gửi; ACS nhận trùng không gộp hai lần.

Chi tiết topic/payload/quy tắc: `shared_contracts/mqtt_v1/ROUTE_GRAPH_v1.md`.

## Tệp
**Robot:** `agv_comm_mqtt/acs_routes.py` (mới), `mqtt_bridge_node.py` (hook), `config/mqtt_bridge.yaml` (3 tham số);
`agv_hmi/core/acs_graph.py`, `ui/acs_route_panel.py` (mới); hook nhỏ trong `ui/navigation_page.py`, `ui/map_widget.py`
(lớp vẽ), `ui/main_window.py`, `ros/ros_node.py`, `main.py`; `core/waypoint_model.py`, `ui/route_style.py`,
`ui/nav_i18n.py` (loại cửa thang máy); `agv_fleet/protocol.py` (chấp nhận loại `elevator` trong route_path).
**ACS:** `acs_traffic_control/graph_merge.py`, `acs_core/graph_store.py` (mới); `map_graph.py` (thêm `map_id`, `yaw`,
`from_graph_dict`, `nearest_node(..., map_id)`), `integration/acs_phase3_router.py` (`apply_graph`), `fleet_engine.py`,
`mqtt_bridge.py`, `main.py`, `config.py`, `docker-compose.yml`, `.env.example`; hợp đồng `ROUTE_GRAPH_v1.md`.
Không đổi: `agv_executive`, `agv_interfaces`, firmware, giao diện web ACS (4.20).

## API mới (ACS)
| Phương thức | Đường dẫn | Quyền |
|---|---|---|
| GET | `/api/v1/graph?which=published\|draft` | viewer |
| GET | `/api/v1/graph/summary` (phiên bản, khác biệt bản nháp, 30 đề xuất gần nhất) | viewer |
| POST | `/api/v1/graph/draft/edit` `{ops:[{op:node\|edge\|delete_edge, id, set}]}` | engineer |
| POST | `/api/v1/graph/publish` | engineer |
| POST | `/api/v1/graph/discard` | engineer |

## Kiểm thử đã chạy (không phần cứng)
* ACS: `test_graph_419.py` 15 (gộp, phiên bản, MQTT, dùng cho lập lộ trình), `test_e2e_graph_419.py` 2 đầu-cuối
  (2 robot đề xuất → gộp có nút giao + cửa thang → phát hành → cache robot → HMI đọc; đề xuất lúc mất ACS gửi đúng một lần);
  pytest cả thư mục ACS: 46 đạt (40 + 2 bỏ qua khi thiếu `AGV_SRC`).
* Robot: `agv_comm_mqtt` 30, `agv_executive` 91, `agv_fleet` 37; HMI `test_acs_graph_419.py` 7 (lõi + Navigation thật
  offscreen: lớp vẽ, bắt điểm, đề xuất, ack), các test HMI 4.13–4.18 vẫn đạt (`test_route_unify` sửa để chấp nhận 6 loại điểm).
* Ảnh xem trước: `navigation_acs_dark.png`, `navigation_acs_light.png`.

## Giới hạn nói thẳng
* Chưa chạy với Mosquitto/ROS/robot thật.
* Chưa có màn hình duyệt đồ thị trên app ACS (4.20); hiện phát hành qua API (`curl`/Swagger `https://<acs>:8443/docs`).
* Gộp dựa trên hình học thuần (khoảng cách, giao cắt); không kiểm tra làn có đi xuyên tường trên map không.
* ACS không xoá nút; muốn bỏ nút sai hiện chỉ xoá được cạnh trong bản nháp (xoá nút: làm sau, cần kiểm order đang chạy).
* `acs_node` chỉ gắn vào route đang mở trong Navigation; bấm "Lưu lộ trình" để giữ lại.
* Order ACS lệch phiên bản đồ thị: robot chưa cảnh báo (executive không đổi ở bản này).
