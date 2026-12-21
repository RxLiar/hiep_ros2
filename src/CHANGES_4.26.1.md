# CHANGES 4.26.1 — gia tốc trong Cài đặt, panel dạng tab, sửa Nav sau Dựng Maps, Fleet monitor

Overlay robot: `agv_4.26.1_accel_nav_fleet.zip` (25 file mã + CHANGES, so với 4.26.0). Giải nén đè lên `~/hiep_ros2/src`.
ACS (`~/tbd_amra_platform`) không đổi trong bản này.

Build lại: `colcon build --packages-select agv_hmi mec_mobile_navigation`.

---

## 1. Cài đặt gia tốc / giảm tốc (trang Cài đặt → Chung)

Khung mới **"Gia tốc / giảm tốc"** có 3 ô:

| Ô | Đơn vị | Đặt vào Nav2 (`/velocity_smoother`) |
|---|---|---|
| Tăng tốc thẳng | m/s² | `max_accel[0]` |
| Giảm tốc thẳng | m/s² | `max_decel[0]` (lưu số dương, gửi số âm) |
| Gia tốc quay | rad/s² | `max_accel[2]` và `max_decel[2]` |

- Bên cạnh mỗi ô hiện thời gian và quãng đường tương ứng. Ví dụ: "0 → 0.80 m/s: 2.7 s · 1.1 m".
- **Trần** lấy từ agv_config của model xe: `motion.max_acceleration_mps2`, `max_deceleration_mps2`, `max_angular_acceleration_rps2`.
  - Model `tbd_amra` hiện ghi 0.3 / 0.3 / 1.0.
  - Muốn cho phép cao hơn: sửa model trong agv_config. Riêng giảm tốc phải là giá trị hãm đã **đo** trên xe, vì vùng an toàn cũng tính theo số này.
- Lưu chung file `~/.agv_hmi/speed_config.json` với tốc độ (4.24.2).
  - File cũ thiếu 3 trường này vẫn đọc được, lấy đúng giá trị yaml (0.3 / 0.3 / 1.0).
  - Đổi tốc độ ở panel Điều hướng / Dựng Maps **không** làm mất gia tốc, và ngược lại.
- Cùng cơ chế với tốc độ:
  - Chỉ báo ✅ khi Nav2 trả `successful`.
  - Tự đẩy lại khi Nav2 khởi động lại.
- **Chỉ kỹ sư** sửa được. Người vận hành chỉ xem.
- **Cảnh báo** (không chặn):
  - Giảm tốc lớn hơn giảm tốc hãm đo được trong hồ sơ an toàn (`speed_guard.decel_mps2`): xe sẽ trôi quá điểm dừng.
  - Tăng tốc quá chậm so với tốc độ tối đa (> 6 s để đạt): đoạn ngắn không bao giờ đạt tốc độ tối đa.
- **Joystick** trên HMI dùng cùng gia tốc.
  - Joystick gửi `/cmd_vel` thẳng, không qua velocity_smoother, nên HMI tự dốc ở 20 Hz.
  - Nhả tay: giảm dần về 0 theo giảm tốc, không phanh gắt làm xô hàng.
  - Gập joystick hoặc rời trang: dừng ngay (gửi 0).
  - Đổi chiều tiến ↔ lùi: hãm về 0 trước.
  - **Lưu ý:** nhả tay ở 0.8 m/s với giảm tốc 0.3 m/s² thì xe còn chạy thêm khoảng 2.7 s / 1.1 m. Nếu anh muốn nhả tay là dừng ngay, nói em đổi lại.
- Lớp an toàn (safety_monitor, `/cmd_vel` → `/cmd_vel_safe`) vẫn cắt tốc độ ngay khi có vật cản, không phụ thuộc các giá trị này.

**Đã kiểm chứng** (mã nguồn Nav2 Jazzy, `velocity_smoother.cpp`):
- `max_accel` / `max_decel` đổi được lúc đang chạy, khi node ở trạng thái ACTIVE.
- Mảng phải đủ 3 phần tử, accel ≥ 0, decel ≤ 0; sai thì Nav2 từ chối.
- HMI luôn gửi đúng dạng này (có test).

**Chưa làm:** RPP `rotational_acc_lim` (quay tại chỗ về hướng) vẫn theo yaml (1.0). Chưa kiểm chứng tham số này đổi được lúc chạy, nên không đụng tới.

## 2. Panel phải Dựng Maps / Lộ trình dạng tab (giống Điều hướng)

- **Dựng Maps**, 3 tab:
  - "Dựng Maps": vị trí, điều khiển, tác vụ, tốc độ.
  - "✏️ Sửa map bằng tay": công cụ sửa, vùng.
  - "🗺 Hiển thị": lớp hiển thị.
- **Lộ trình**, 2 tab:
  - "▶ Chạy": nút điều khiển ở trên cùng, cảnh báo kẹt, trạng thái trực tiếp, nhiệm vụ, điểm.
  - "⚙ Cài đặt": chế độ, lặp, vận tốc, pose estimate, bumper.
  - Khi xe kẹt, panel tự nhảy sang tab có khung cảnh báo.
- Nhớ tab đang chọn (`ui_panel_tabs`). Mỗi tab tự cuộn riêng, nên thường không phải cuộn.

## 3. Lỗi: chạy route → Dựng Maps → chạy lại route thì không vào được Nav

**Nguyên nhân** (đọc mã, chưa tái hiện trên xe):
1. Vào Dựng Maps khi Nav2 vẫn đang chạy, HMI bật `mapping.launch.py`. Launch này chạy thêm **một bản ekf_filter_node và laser_merger thứ hai**, trùng tên node với bản trong `navigation.launch.py`. Hai EKF cùng phát `odom→base_link`, hai merger cùng phát scan gộp.
2. slam_toolbox phát `/map` và `map→odom`, nên AMCL và costmap của Nav2 đang chạy bị lẫn sang map SLAM.
3. Ra khỏi Dựng Maps thì SLAM dừng, nhưng Nav2 **không khởi động lại**. `_ensure_nav_running` thấy "đang chạy, cùng tham số" nên bỏ qua. Nav2 lúc này mất map, tf odom lộn xộn, nên không nhận goal được.

**Sửa:**
- `mapping.launch.py` có thêm tham số `ekf:=` và `merger:=` (mặc định `true`, chạy tay như cũ).
  - Khi Nav2 đang chạy, HMI gọi Dựng Maps với `ekf:=false merger:=false`: dùng chung ekf/merger của Nav, không chạy bản thứ hai.
  - Không tắt Nav2 khi dựng map, vì `navigation.launch` còn chứa safety_monitor. Motor đọc `/cmd_vel_safe`, tắt Nav2 là mất lớp an toàn.
- Khi Dựng Maps đã chạy lúc Nav2 bật, HMI đánh dấu Nav "bẩn". Lần chạy route / Điều hướng kế tiếp (sau khi SLAM đã dừng) thì **khởi động lại Nav2 một lần** và đặt lại phiên định vị.
- Trong lúc Dựng Maps dùng chung node của Nav, nút dừng Nav bị từ chối kèm thông báo (dừng Nav lúc đó sẽ mất ekf của SLAM).
- Không lưu "vị trí cuối" trong lúc dựng map (toạ độ SLAM ≠ toạ độ map đã lưu).

**Phát hiện thêm, chưa đổi:** `mapping.launch.py` có `use_sim_time` mặc định `True`. HMI vẫn truyền giá trị đúng, nhưng chạy tay trên xe thật phải nhớ `use_sim_time:=false`.

## 4. Fleet monitor

**Các vấn đề tìm thấy:**
1. "Nạp JSON" chỉ nạp **đồ thị làn ảo**, không bao giờ nạp ảnh map. Ảnh map chỉ hiện khi đã chọn đúng map ở ô "Map" **và** máy có file map đó (`~/.agv_hmi/fleet_maps/<map_id>/` hoặc `~/maps/<map_id>.yaml`).
2. Đồ thị ACS 4.19+ dùng `nodes` / `edges` dạng **dict theo mã**. HMI chỉ đọc dạng danh sách, nên nạp ra **0 nút** mà vẫn báo "đã nạp".
3. Khi mở trang, HMI tự nạp `factory_map.json` **mẫu** trong repo ACS. Toạ độ mẫu không khớp map thật, nên vẽ sai chỗ.
4. Chọn "Tất cả map" thì không hiện ảnh map nào, kể cả khi mọi xe cùng một map.
5. Thiếu file map trên máy thì không báo gì, chỉ là màn trống.
6. Đồ thị chung ACS mà HMI đã nhận qua MQTT (4.19, `~/.agv_hmi/acs_graph`) không được dùng ở Fleet.
7. Chọn nhầm file JSON hỏng hoặc không có nút thì **xoá mất** đồ thị đang hiển thị.

**Sửa:**
- Đọc được cả 3 dạng:
  - Danh sách (`factory_map.json`).
  - Dict theo mã (ACS 4.19+).
  - Gói `{"graph": …}` / `{"published": …}`.
- JSON lỗi hoặc không có nút: báo ❌ kèm lý do, **giữ** đồ thị cũ.
- Nạp xong báo số nút. Nếu JSON có `map_id` và máy có map đó thì tự chọn map, hiện ảnh. Nếu không, báo rõ phải làm gì.
- Bỏ tự nạp file mẫu.
- Tự vẽ đồ thị chung ACS của map đang xem. Đồ thị người dùng tự nạp vẫn được ưu tiên.
- "Tất cả map" mà mọi xe cùng một map: hiện map đó.
- Thiếu file map: dòng nhắc màu vàng trên đầu khung map.

## 5. Sửa nhỏ

- **Tiếng Hàn**: 141 khoá do `nav_i18n` / `exec_i18n` / `charge_i18n` tự đăng ký khi import trước đây hiện tiếng Anh.
  - Đã dịch đủ: trang Điều hướng, thanh quyền ACS / tự chủ, cài đặt sạc.
  - Test ngôn ngữ nay nạp mọi module giao diện trước khi kiểm, để không bỏ sót loại khoá này.
- **Trang Cài đặt**: khung trong đặt `background:transparent` không có bộ chọn, làm **mọi nút** bên trong mất màu nền (kể cả nút đổi mật khẩu). Đã thêm bộ chọn.
- **Giao diện sáng**: tên ứng dụng trên thanh tiêu đề và tiêu đề "CÀI ĐẶT" là chữ trắng cố định, gần như không đọc được. Nay theo màu giao diện.

## Kiểm thử

- Test mới:
  - `test_accel_4261.py` (9): lõi, khung Cài đặt, dốc joystick.
  - `test_fleet_4261.py` (3).
  - `test_nav_after_mapping_4261.py` (3).
  - Sửa `test_i18n_426.py`.
- agv_hmi: **153 passed**.
- agv_executive 106, agv_comm_mqtt 38, agv_docking 14: passed.
- agv_config: 30 passed, **2 failed**.
  - Hai test này (`odom_topic` trong kiểm tra tham số Nav2, và mã lỗi `bms_*` / `can:bus*` E015) **cũng hỏng y hệt trên mã gốc trước mọi bản vá**. Không do bản này. Chưa sửa.
- Cây sạch: src gốc + 4.18 … 4.26.0 + 4.26.1, chạy lại toàn bộ test (kết quả ở cuối).
- Ảnh sáng/tối: Cài đặt (gia tốc), Dựng Maps (tab, tiếng Hàn), Lộ trình (tab), Fleet (JSON + ảnh map).

## Chưa kiểm chứng (nói thẳng)

- **Chưa chạy trên xe thật, chưa chạy với ROS 2 / Nav2 thật.** Tất cả test dùng giả lập (mock ROS, launch giả).
- Luồng route → Dựng Maps → route: mới kiểm logic khởi động lại Nav2 bằng launch giả. Chưa chạy `navigation.launch` + `mapping.launch ekf:=false merger:=false` cùng lúc để xem tf và SLAM chạy đúng.
- `set_parameters` gia tốc vào velocity_smoother thật: mới đối chiếu mã nguồn Jazzy, chưa gọi trên node thật.
- Gia tốc hàng hoá chịu được: **chưa có số từ anh**. Trần vẫn là 0.3 / 0.3 m/s² của agv_config.
- Dốc joystick qua `/cmd_vel` → safety_monitor → driver: chưa đo trên xe.

### Kết quả trên cây sạch (src gốc + 4.18 … 4.26.0 + 4.26.1)

- Cây sau khi giải nén khớp từng file với bản làm việc.
- agv_hmi: 152 passed, 1 skipped.
  - Test bị bỏ qua là `test_limits_from_agv_config_model`. Với HOME trống, agv_config không tìm thấy `robots/amr_01.yaml`, nên HMI dùng trần dự phòng 0.3 / 0.3 / 1.0, cùng giá trị với model tbd_amra.
- agv_executive: 106 passed.
- agv_comm_mqtt: 38 passed.
- agv_docking: 14 passed.
- agv_config: 30 passed, 2 failed. Đây là 2 lỗi có sẵn từ mã gốc, nêu ở trên.
