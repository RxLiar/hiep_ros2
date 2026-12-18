# 4.12.0 — Fleet: chia sẻ map & khắc phục robot không vào được domain chung

Cần build lại **cả 3 gói**: `colcon build --packages-select agv_fleet agv_fleet_domains agv_hmi`
rồi `source install/setup.fish` (hoặc `.bash`) trên **mọi máy** (server và robot). Hai máy phải chạy cùng phiên bản.

## 1. Chia sẻ map từ máy server

**Trên máy server** (HMI mở với `ROS_DOMAIN_ID=20`, đã bấm *Bật Fleet Server*, quyền Engineer):

1. Thẻ **Fleet → 📤 Chia sẻ map…**
2. Chọn *Map nguồn* (map đã đăng ký trên máy này hoặc **Chọn file .yaml…**), *Mã AGV*, *Ngày cập nhật*, *Mô tả*.
3. HMI hiện trước **Map ID** sẽ được đặt, ví dụ `AGV001_20261126_KHO-A-TANG-1`. Bấm **Chia sẻ map này**.

**Trên mọi robot**: Fleet Agent tự tải và cài map vào `~/.agv_hmi/fleet_maps/<MAP_ID>/` — **bắt buộc, không có nút từ chối**.
Robot vào domain sau (hoặc bật lại sau khi tắt) vẫn nhận đủ map đã chia sẻ. Trạng thái hiện ở *Chi tiết AGV → Đồng bộ map*
và cột **Robot đã nhận (n/N)** trong hộp thoại chia sẻ.

* Quy tắc ID: `MÃ-AGV_YYYYMMDD_MÔ-TẢ` (mô tả bỏ dấu, viết hoa, tối đa 40 ký tự). Trùng cả ba thì tự thêm `-2`, `-3`…
  Map tạo cục bộ vẫn dùng ID cũ `M12345`; hai dạng cùng tồn tại.
* Robot **chỉ nhận và lưu** map. Việc chọn map đó để chạy (route, nav) vẫn do người vận hành quyết định — hệ thống không tự đổi map đang dùng.
* Luồng: HMI ghi `share_bundle.zip` + `manifest.json` → Fleet Server phát `/fleet/map_catalog` (giữ mẫu cuối cho robot vào sau)
  → Agent gửi `/fleet/map_request` → Server gửi `/fleet/map_chunk` (mỗi chunk 24 KB, kiểm sha256, tự hỏi lại nếu mất chunk).
* Giới hạn: bundle ≤ 64 MB, tối đa 50 map trong danh mục. Bundle chỉ chứa `active.yaml` + ảnh map; mọi file khác bị từ chối.
* **Chưa có xác thực**: máy nào trong domain Fleet cũng có thể phát danh mục map. Chỉ dùng trong mạng nội bộ tin cậy (hoặc bật SROS2).

## 2. Robot máy 2 không vào được domain chung

Không thể xác định nguyên nhân từ xa, nên có hai công cụ:

* **🩺 Kiểm tra mạng** (khung *Điều khiển Fleet*): kiểm tra card mạng/subnet, ping IP server, tường lửa ufw, rồi thử khám phá
  `fleet_server` trong domain Fleet **hai lần** — chỉ multicast, và có IP server. Kết quả cho biết multicast có bị chặn không.
* **Ô "IP máy server (unicast)"**: điền IP máy server (trên máy robot). Khi multicast bị Wi-Fi/switch chặn đây là cách sửa chuẩn
  (dùng `ROS_STATIC_PEERS`, giữ nguyên multicast song song). Có thể dùng biến `FLEET_SERVER_IP` trước khi source `env/*.fish|bash`.

Sửa kèm theo: các launch **bỏ `ROS_LOCALHOST_ONLY`** (nếu `~/.bashrc` có `export ROS_LOCALHOST_ONLY=1` thì ROS chỉ thấy trong một máy);
ô domain chỉ nhận 0–101 và 215–232 (dải 102–214 dễ trùng cổng hệ điều hành trên Linux).

Nếu máy 2 vẫn không thấy server: ping được không → tường lửa (UDP `7400+250×domain` … `+249`, domain 20 = `12400–12649`) →
cùng `rmw_fastrtps_cpp` trên cả hai máy → Fleet domain giống nhau trên cả hai máy → thử `ros2 multicast receive` / `ros2 multicast send`.

## 3. Thay đổi kỹ thuật khác

* `agv_fleet_domains`: thêm 3 topic cầu nối (`/fleet/map_catalog`, `/fleet/map_chunk`, `/fleet/map_request`); hướng server→robot ghi
  tường minh bằng `from_domain`/`to_domain` ở từng topic, **không còn dùng `reversed: true`**.
* `agv_fleet.protocol`: `map_id` chấp nhận cả `M12345` và `AGV001_20261126_MÔ-TẢ`; `RobotState` thêm
  `map_sync_state`, `map_sync_percent`, `shared_latest`, `shared_maps` (agent cũ không gửi thì để mặc định — tương thích).
* Fleet page: bọc `QScrollArea` (không còn tràn màn hình thấp); bỏ màu chữ cố định ở panel chi tiết (đọc được ở theme light).
* Test mới: `agv_fleet/test` (28), `agv_fleet_domains/test` (12), `agv_hmi/test/test_net_diag.py`, `test_fleet_map_share.py`,
  `test_fleet_ui_share.py` (23). Chạy: `python3 -m pytest test` trong từng gói (HMI: `QT_QPA_PLATFORM=offscreen`).
