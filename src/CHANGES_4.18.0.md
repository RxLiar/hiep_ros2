# 4.18.0 — Đồng bộ bản đồ robot ↔ ACS qua MQTT, mô hình khu/tầng trên ACS

Bản đầu tiên của chuỗi 4.18 → 4.21 (thiết kế: tài liệu "Thiết kế 4.18–4.21: ACS đa tầng, đồng bộ map và route").
Gồm hai overlay:

* `agv_4.18.0_robot_map_sync.zip` → giải nén đè lên `~/hiep_ros2/src` (chỉ đổi gói `agv_comm_mqtt`)
* `tbd_amra_platform_4.18.0_map_store.zip` → giải nén đè lên `~/tbd_amra_platform`

## Trước đây
* ACS chỉ có đồ thị mẫu `factory_main` (toạ độ giả), không có bản đồ thật nào, không có khái niệm tầng.
* Map chỉ chia sẻ được giữa các robot qua DDS `/fleet/map_*`; ACS không thấy.
* `state.pose.map_id` gửi ACS luôn là hằng `factory_main`.
* ACS chưa gửi heartbeat và chưa đọc `history` (hợp đồng 4.14 đã yêu cầu).

## Nay
1. **Robot → ACS:** robot đăng danh sách map trong kho `~/.agv_hmi/fleet_maps` (retained). ACS **tự xin** map nó chưa có
   (mỗi robot một map một lúc), ghép mảnh, kiểm sha256 + nội dung zip, lưu theo `map_id + sha256`, tạo ảnh PNG xem trước
   (cạnh dài ≤ 2048 px). Robot quét lại map ⇒ sha mới ⇒ ACS lưu thêm phiên bản, không ghi đè bản cũ.
2. **Khu/tầng trên ACS:** `site.json` gồm khu, tầng (số tầng, tên, cao độ), map gán vào tầng (kèm `tx, ty, theta` để
   dựng 3D ở 4.20), danh sách robot của tầng, thang máy (điểm dừng theo tầng, driver — dùng ở 4.21).
   Sửa bằng `PUT /api/v1/site` (quyền engineer, có kiểm phiên bản chống ghi đè lẫn nhau).
3. **ACS → robot khác:** map đã gán vào tầng được phát trong `acs/v1/fleet/maps/catalog` (retained) kèm `targets` và tầng.
   Robot thiếu map thì tự xin tải xuống, cài vào cùng kho Fleet và thư viện `~/maps/<MAP_ID>.yaml` của HMI.
   **Robot không tự đổi map cho Nav2.** Robot **không ghi đè map tự quét** của nó; trùng mã khác nội dung ⇒ báo xung đột.
4. `state.pose.map_id` = map thật (từ `/fleet/map_context` mà HMI phát khi chạy route); thêm `floor_id`, `floor_level`.
5. ACS gửi `acs/v1/server/heartbeat` mỗi 3 s và đọc `acs/v1/<robot>/history`: order kết thúc trong lúc mất liên lạc
   được chốt COMPLETED/CANCELLED/FAILED (chỉ khi đúng robot được giao), nhả khoá đường trừ nút robot đang đứng.

Chi tiết topic/payload: `shared_contracts/mqtt_v1/MAP_SYNC_v1.md`.

## Tệp
**Robot (`agv_comm_mqtt`):** `agv_comm_mqtt/map_sync_mqtt.py` (mới, thuần Python, dùng lại `agv_fleet.map_share`);
`mqtt_bridge_node.py` (hook: subscribe/chuyển tin map, timer 0,1 s, `/fleet/map_context`, `pose.map_id`/`floor_id`);
`config/mqtt_bridge.yaml` (7 tham số mới); `package.xml` (`exec_depend agv_fleet`); 2 tệp test mới.
Không đổi: `agv_hmi`, `agv_executive`, `agv_fleet`, `agv_interfaces`, firmware.

**ACS:** `acs_core/map_bundle.py`, `map_store.py`, `site_model.py` (mới); `mqtt_bridge.py` (heartbeat, topic map, history,
luồng nền 0,1 s); `main.py` (API `/api/v1/site`, `/api/v1/maps…`, snapshot thêm `site`, `map_sync`); `fleet_engine.py`
(`on_mqtt_history`); `config.py` (`ACS_DATA_DIR`, `ACS_MAP_AUTO_COLLECT`, `ACS_HEARTBEAT_PERIOD_S`);
`docker-compose.yml` (volume `acs_data:/data`); `.env.example`; `shared_contracts/mqtt_v1/MAP_SYNC_v1.md`; 3 tệp test mới.
Không đổi: giao diện web/tablet (màn tầng, 2D, 3D là việc của 4.20), `.env` của bạn (overlay không chứa `.env`).

## API mới (ACS)
| Phương thức | Đường dẫn | Quyền |
|---|---|---|
| GET | `/api/v1/site` | viewer |
| PUT | `/api/v1/site` `{site, base_version}` | engineer |
| GET | `/api/v1/maps` | viewer |
| GET | `/api/v1/maps/{map_id}/{sha256}/meta` | viewer |
| GET | `/api/v1/maps/{map_id}/{sha256}/preview.png` | viewer |
| POST | `/api/v1/maps/{map_id}/collect` `{robot_id, sha256?}` | engineer |

## Tham số mới (robot, `mqtt_bridge.yaml`)
`map_sync_enabled` (true), `map_upload_enabled` (true), `map_download_enabled` (true), `fleet_map_root` (rỗng = `~/.agv_hmi/fleet_maps`),
`map_library_dir` (rỗng = `~/maps`), `map_chunks_per_tick` (2 ⇒ ~480 KB/s), `fleet_robot_id` (rỗng = nhận mọi `/fleet/map_context`).

## Cài đặt
```fish
cd ~/hiep_ros2/src; unzip -o ~/Downloads/agv_4.18.0_robot_map_sync.zip
cd ~/hiep_ros2; colcon build --packages-select agv_comm_mqtt; source install/setup.fish
cd ~/tbd_amra_platform; unzip -o ~/Downloads/tbd_amra_platform_4.18.0_map_store.zip
cd acs_server; docker compose up -d --build acs_core
```

## Kiểm thử đã chạy (môi trường dựng, không phần cứng)
* Robot: `agv_comm_mqtt` 24 test (16 lõi đồng bộ, 5 hook trong `MqttBridgeNode` với rclpy/paho giả, 3 cũ);
  `agv_executive` 91 và `agv_fleet` 37 vẫn đạt.
* ACS: `test_map_sync_418.py` 16, `test_api_418.py` 2 (FastAPI TestClient), `test_e2e_map_sync_418.py` 4 đầu-cuối;
  test hợp đồng, giai đoạn 3, giai đoạn 4 cũ vẫn đạt (pytest cả thư mục: 29).
* Đầu-cuối: 2 robot `RobotMapSync` thật ↔ broker giả (retained, wildcard) ↔ `AcsMqttBridge` + `MapStore` + `SiteModel` thật:
  tải **map thật `my_map` (776 KB PGM, gói 8,8 KB)** từ AGV001 lên ACS, gán tầng 2, AGV002 tự tải xuống và cài; robot đứt giữa
  lúc tải lên rồi nối lại; ACS khởi động lại giữa lúc phát; hai robot cùng mã `M00001` khác map ⇒ không ghi đè, báo xung đột.

## Giới hạn nói thẳng
* **Chưa chạy với Mosquitto thật, ROS thật hay robot thật**; broker trong test là giả lập trong bộ nhớ. Cần thử trên mạng xưởng.
* `pose.map_id` chỉ đúng sau khi HMI phát `/fleet/map_context` (lúc bắt đầu route). Nạp map bằng "Dùng cho Nav" trong thư viện
  mà không chạy route thì robot vẫn báo param `map_id` cũ.
* Map phải nằm trong kho `~/.agv_hmi/fleet_maps` (map đã đăng ký mã M…/AGV…) thì robot mới gửi được; tệp `.yaml` lẻ ngoài kho thì không.
* Mã `M` + 5 số không duy nhất giữa các máy: ACS cảnh báo `id_collision` nhưng chưa có giao diện xử lý (4.20). Nên dùng mã chia sẻ `AGV…`.
* Chưa có giao diện xem kho map / thiết lập tầng (4.20); hiện chỉ qua API.
* `robot_id` MQTT (`TBD_AMR_01_RSA`) và `robot_id` Fleet (`AGV001`) vẫn là hai hệ tên; `targets` của tầng dùng `robot_id` MQTT.
* Kênh MQTT vẫn chưa ký/mTLS; broker đang `allow_anonymous true` (không đổi ở bản này).
* Không có ảnh xem trước giao diện vì bản này không đổi giao diện.
