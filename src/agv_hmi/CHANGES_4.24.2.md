# 4.24.2 — HMI: chỉnh tốc độ robot, lưu lại và áp dụng thật vào Nav2

Bản overlay cho `~/hiep_ros2/src`, áp **sau 4.24.1**. Chỉ sửa gói `agv_hmi`, gồm 7 tệp (3 mới, 4 sửa). Không đổi gì phía ACS, MQTT, executive hay file yaml.

## Lỗi trước bản này

Panel "Vận tốc tối đa" (tab Robot ở trang Điều hướng và trang Dựng Maps) có các lỗi sau:

- **Không lưu.** Mở lại HMI là các ô quay về 0,5 m/s và 0,8 rad/s.
- **Gửi sai tên tham số.** HMI đặt `FollowPath.max_vel_x` và `max_vel_theta`, là tên của bộ điều khiển DWB. Xe dùng Regulated Pure Pursuit (RPP), bộ này không đọc hai tham số đó, nên tốc độ khi chạy lộ trình không đổi.
- **Không đụng tới `velocity_smoother`.** Bộ này vẫn chặn trần 0,8 m/s và 0,8 rad/s.
- **Luôn báo "✅ Đã áp dụng".** HMI chạy `ros2 param set` nhưng không đọc kết quả, nên báo thành công cả khi lệnh không có tác dụng.
- **Hai trang lệch nhau.** Mỗi trang có một panel riêng, chỉnh ở trang này thì trang kia không đổi.

Phần còn chạy đúng: joystick bị giới hạn theo các giá trị đã nhập.

## Sau bản này

Panel "Vận tốc tối đa" có 4 ô:

| Ô | Tham số Nav2 được đặt |
|---|---|
| Thẳng tối đa (m/s) | `controller_server` `FollowPath.desired_linear_vel`<br>`velocity_smoother` `max_velocity[0]` |
| Lùi tối đa (m/s) | `velocity_smoother` `min_velocity[0]` (số âm) |
| Quay tối đa (rad/s) | `velocity_smoother` `max_velocity[2]` / `min_velocity[2]` |
| Quay tại chỗ (rad/s) | `controller_server` `FollowPath.rotate_to_heading_angular_vel`, không được lớn hơn Quay tối đa |

Tốc độ tối thiểu không thêm, theo ý anh.

Khi bấm **Áp dụng & lưu**:
1. **Kẹp giá trị theo giới hạn của `agv_config`** (`motion.max_*` của robot).
   - Tên robot lấy theo thứ tự: `$AGV_CONFIG_ROBOT`, rồi `config_robot_id` trong `~/.agv_hmi/config.json`, rồi `robot_id`.
   - Nếu không đọc được thì dùng 1,0 m/s / 0,5 m/s / 0,8 rad/s, là giá trị của model `tbd_amra`.
   - Giới hạn đang dùng hiện ngay dưới nút.
2. **Lưu vào `~/.agv_hmi/speed_config.json`.** Đây là file riêng, nên lưu hồ sơ ở trang Robot & An toàn không ghi đè lên nó.
3. **Gọi dịch vụ `set_parameters` của 2 node Nav2.** HMI không chờ kết quả, nên giao diện không bị đứng.
   - Chỉ báo ✅ khi Nav2 trả `successful` cho tất cả tham số.
   - Nếu không được, panel ghi node nào từ chối và vì sao, ví dụ "node chưa chạy".
4. **Tự áp dụng lại.** Mỗi 2 giây HMI kiểm tra Nav2. Khi Nav2 vừa chạy hoặc chạy lại, HMI đẩy lại giá trị đã lưu. Như vậy giá trị vẫn giữ sau khi khởi động lại xe, HMI hay Nav2.
5. **Đồng bộ hai trang.** Hai panel dùng chung một bộ điều khiển, nên chỉnh ở trang nào thì trang kia và joystick cùng cập nhật.
6. **Cảnh báo an toàn (không chặn).** Nếu vùng CHẬM trước/sau của hồ sơ an toàn ngắn hơn quãng cần để hãm từ tốc độ tối đa xuống tốc độ chậm, panel hiện cảnh báo. Công thức giống `agv_config/derive.py`, với giảm tốc 0,3 m/s² và thời gian phản ứng 0,3 s.

**Chưa bấm "Áp dụng & lưu" lần nào** (chưa có file): HMI không đẩy gì vào Nav2 và xe chạy theo yaml như trước. Các ô hiện đúng giá trị trong yaml: 0,8 / 0,3 / 0,8 / 0,6.

Đã kiểm theo mã nguồn Nav2 Jazzy:
- RPP cho đổi `desired_linear_vel` và `rotate_to_heading_angular_vel` khi đang chạy.
- `velocity_smoother` cho đổi `max_velocity` và `min_velocity` khi đang chạy, với điều kiện mảng đủ 3 phần tử, max ≥ 0 và min ≤ 0. HMI gửi đúng như vậy.

## Lưu ý

- Đổi tốc độ **có hiệu lực ngay**, kể cả khi xe đang chạy lộ trình.
- Tốc độ lùi chỉ giới hạn các lệnh đi qua Nav2. RPP đang tắt chế độ lùi (`allow_reversing: false`). Lúc docking, xe lùi theo tham số riêng của `agv_docking`, không theo ô này.
- File yaml không bị sửa. Muốn đổi giá trị mặc định cố định thì vẫn sửa model trong `agv_config`.

## Tệp

Mới:
- `agv_hmi/core/speed_config.py` (lõi, không phụ thuộc Qt/ROS)
- `agv_hmi/ui/speed_control.py`
- `test/test_speed_4242.py`

Sửa:
- `agv_hmi/ui/velocity_input.py` (viết lại, giữ API cũ)
- `agv_hmi/ros/ros_node.py` (thêm `set_node_parameters`, `node_params_ready`, `param_result_signal`)
- `agv_hmi/main.py` (thêm 1 móc nối)
- `agv_hmi/ui/i18n_extra.py`

## Đã kiểm (máy phát triển, PyQt6 offscreen, không có ROS, không có xe)

- `test_speed_4242`: 12 qua. Các test này kiểm:
  - kẹp giá trị theo giới hạn;
  - đúng tên và kiểu tham số Nav2;
  - lưu rồi đọc lại;
  - chỉ báo ✅ khi Nav2 (giả) trả lời OK, báo lỗi khi bị từ chối;
  - tự đẩy lại khi Nav2 khởi động lại;
  - hai panel đồng bộ và joystick nhận giới hạn.
- Toàn bộ test HMI qua. Riêng `test_ui_collapsible` lỗi giống hệt trên bản trước (lỗi có sẵn).
- Đã áp lên cây sạch (gốc + 4.18 → 4.24.1 + 4.24.2): giống hệt cây làm việc, test cho cùng kết quả.

## Chưa kiểm

- Phần gọi ROS thật (`rclpy`, dịch vụ `set_parameters` của `/controller_server` và `/velocity_smoother`) chưa chạy, vì máy phát triển không có ROS. Ảnh chụp dùng Nav2 giả.
- Cách kiểm trên xe:
  1. Bấm Áp dụng & lưu với Thẳng tối đa 0,5.
  2. Chạy `ros2 param get /controller_server FollowPath.desired_linear_vel` và `ros2 param get /velocity_smoother max_velocity`.
  3. Cho xe chạy một lộ trình thẳng và xem tốc độ thực.
- Nếu Nav2 chạy trong namespace (ví dụ `/agv01/controller_server`), tên node cần chỉnh. Hiện HMI đặt cố định `/controller_server` và `/velocity_smoother`, theo đúng launch hiện tại.
