# CHANGES 4.27.0 — hồ sơ gia tốc theo loại hàng (hãm êm) + bù sai số docking băng tải

Overlay robot: `agv_4.27.0_motion_dock_offset.zip`. Có 19 file so với 4.26.1, giải nén đè lên `~/hiep_ros2/src`.
ACS không đổi.

Build lại: `colcon build --packages-select hiep_robot2 agv_docking agv_hmi`

---

## 1. Hồ sơ gia tốc theo loại hàng (Cài đặt → Chung → "Gia tốc theo loại hàng")

Chốt với anh:
- Chọn hồ sơ bằng tay trong Cài đặt.
- Tăng tốc và giảm tốc có hệ số riêng.
- Giảm tốc giữ mức max tới khi dừng hẳn.

### Mỗi hồ sơ gồm

| | Mức max | Hệ số (0–1) | Thời gian tăng dần |
|---|---|---|---|
| Tăng tốc | m/s² | `accel_coef` | `accel_ramp_s` (giây) |
| Giảm tốc | m/s² | `decel_coef` | `decel_ramp_s` (giây) |
| Gia tốc quay | rad/s² | — | — |

### Công thức

Áp dụng trong mỗi lần tăng tốc hoặc giảm tốc. `t` là thời gian tính từ lúc bắt đầu tăng hoặc giảm.

`a(t) = a_max × min(1, (1 − hệ số) + t / thời gian tăng dần)`

- Hệ số 0: dùng ngay mức max, giống bản cũ.
- Hệ số 1: bắt đầu từ 0, tăng đều lên mức max.
- Giảm tốc giữ mức max cho tới lúc xe dừng hẳn. Đoạn cuối không làm mềm, để điểm dừng không lệch thêm.

### Hồ sơ có sẵn

| Hồ sơ | Hệ số tăng tốc / giảm tốc | Ghi chú |
|---|---|---|
| Không tải | 0 / 0 | |
| Hàng nhẹ | 0.3 / 0.3 | |
| Hàng cao / dễ đổ | 0.7 / 0.6 | Tăng tốc max 70 %, quay 60 % |

- Đây chỉ là **giá trị khởi đầu thận trọng**. Phải thử với hàng thật để chỉnh.
- Mức max mặc định lấy theo trần agv_config.

### Ai làm được gì

- **Kỹ sư:** sửa giá trị, đặt tên loại hàng, thêm hoặc xoá hồ sơ (tối đa 12).
- **Kỹ sư và người vận hành:** chọn hồ sơ đang dùng bằng nút "✔ Dùng hồ sơ này".

### Xem trước

Khung hiện đồ thị v(t) cho tăng tốc và giảm tốc, theo tốc độ tối đa đang cài:
- Thời gian và quãng để đạt tốc độ, và để hãm về 0.
- Quãng **trôi thêm** so với hãm đều. Trên đồ thị, nét đứt là hãm đều.

Công thức xem trước giống hệt công thức chạy trên robot (có test so khớp).

### Trạng thái

- Dòng "Nav2: …" cho biết Nav2 đã nhận gia tốc max chưa.
- Dòng "Robot (safety_monitor) đang dùng hồ sơ …" đọc từ `/safety_state`. Đây là hồ sơ robot **thật sự** đang dùng.

### Cách chạy trên robot

```
/cmd_vel (Nav2, joystick, executive) → safety_monitor: [motion_shaper → vùng an toàn, speed_guard, PLC] → /cmd_vel_safe
```

- **Vì sao không dùng Nav2:** `velocity_smoother` của Nav2 Jazzy không có giới hạn độ giật, chỉ có gia tốc cố định. Vì vậy em làm đường cong trong `hiep_robot2/motion_shaper.py`, gắn vào **trước** các cổng an toàn của safety_monitor.
- **Lớp an toàn vẫn cắt tốc độ NGAY** (vùng dừng, speed_guard, E-stop, nút STOP, bumper, mất PLC), không bị làm êm.
  - Khi hết vật cản, xe tăng tốc lại **từ tốc độ thực** theo hồ sơ, không nhảy lên tốc độ cũ.
- Áp dụng cho mọi nguồn lệnh: Nav2, joystick, lệnh tạm dừng và huỷ.
- **Joystick:** nhả tay thì xe hãm theo hồ sơ, đúng như anh muốn.
  - Dốc tăng/giảm tốc trên HMI (thêm ở 4.26.1) đã tắt, để không dốc hai lần.
- **Không áp hệ số (hãm và tăng tốc thẳng ở mức max) trong 2 trường hợp:**
  - Docking hoặc forklift đang xin bypass có giới hạn tốc độ: để bám đúng lệnh chậm.
  - **Mất nguồn lệnh** (Nav2 hoặc HMI treo, không có lệnh mới quá 0.5 s): hãm ở mức max, không trôi theo hệ số.
- Gia tốc max của hồ sơ vẫn đẩy vào `velocity_smoother` của Nav2, như 4.26.1.

### Lưu và truyền hồ sơ

- HMI lưu `~/.agv_hmi/motion_profile.json`. safety_monitor đọc file này khi khởi động.
- HMI phát topic latched `/motion_profile` khi chọn hoặc lưu hồ sơ, và một lần khi HMI khởi động.
- **Chưa có file và chưa nhận topic:** safety_monitor không định hình gì, hành vi y như trước.
- HMI 4.27 khởi động sẽ gửi hồ sơ "Không tải" (hệ số 0, max theo agv_config). Với hồ sơ này, joystick tăng và giảm đều 0.3 m/s², gần giống 4.26.1.

## 2. Bù sai số docking băng tải

### Trạng thái trước 4.27 (trả lời câu hỏi của anh)

**Đã căn được:**
- **Ngang** (khoảng cách tới mặt băng tải) và **góc**: đo bằng lidar theo mặt băng tải, sai số chấp nhận 2 cm / 0.5°.
- Đích do nút "📐 Dạy vị trí" ghi lại khi robot đứng đúng chỗ.

**Còn hạn chế:**
- **Dọc theo băng tải** (docking bên hông): nếu không dùng tấm phản quang thì chỉ dựa vào odom từ điểm chờ. Sai số dọc lúc đó bằng sai số Nav2 khi tới điểm chờ cộng sai số odom. Hồ sơ mặc định đang **tắt** phản quang (`reflector_intensity_min = -1`).
- **Không có cách chỉnh tinh:** hàng lệch 1 cm thì phải dạy lại từ đầu.
- Toàn bộ docking **mới chạy mô phỏng**, chưa chạy trên xe.

### Mới trong 4.27

Mỗi tác vụ băng tải có thêm 3 ô **bù sai số**. Vì nằm trong từng tác vụ, nhận hàng và trả hàng ở cùng một trạm có bù riêng.

| Ô | Phạm vi | Dấu |
|---|---|---|
| Dọc | ±10 cm | + = đi vào sâu hơn theo hướng vào; − = dừng sớm hơn |
| Ngang | ±5 cm | Bên hông: + = sát băng tải hơn. Đầu/đuôi: + = robot lệch sang trái |
| Góc | ±3° | + = robot quay trái thêm |

- Bù áp vào **đích** cả lúc đi vào lẫn lúc kiểm tra sai số. Đích đã dạy giữ nguyên.
- Sai số báo về sau docking được tính theo đích **đã bù**.
- Undock lùi đúng quãng đã vào (kể cả phần bù), nên robot về đúng điểm chờ.
- Danh sách tác vụ hiện thêm "· bù −1.5/+0.5 cm +0.2°".
- Luồng dữ liệu: HMI → bước `DOCK_CONVEYOR` của executive → `conveyor_dock_node`. Executive không cần sửa.

**Cách dùng:**
1. Chạy docking.
2. Đo hàng lệch bao nhiêu.
3. Nhập đúng số đó (đúng dấu) vào ô bù, bấm "Cập nhật task".

**Mô phỏng** (lidar nhiễu 1 mm, sai số chấp nhận 6 mm):

| Bù | Kết quả |
|---|---|
| Ngang +2 cm | Khoảng cách 0.80 → 0.78 m |
| Dọc +5 cm (odom) | Lùi 1.20 → 1.25 m, undock về đúng điểm chờ |
| Dọc −3 cm (có phản quang) | Dừng sớm 3 cm |
| Góc +1° | Robot nghiêng trái 1° (±0.4°) |

## Kiểm thử

- Test mới:
  - hiep_robot2: `test_motion_shaper.py` (8) và `test_motion_shaper_node.py` (3, có cả trường hợp an toàn cắt, docking, mất nguồn lệnh).
  - agv_docking: `test_dock_offset_427.py` (5).
  - agv_hmi: `test_motion_profiles_427.py` (7) và `test_dock_offset_ui_427.py` (2).
- agv_hmi **162 passed**, agv_executive 106, agv_comm_mqtt 38, agv_docking **19**.
- hiep_robot2: 11 passed (pytest).
  - Các script test cũ (safety_node, dual_override, speed_guard, loc_quality, safety_logic, safety_check, forklift) chạy OK.
  - `test_plc_v060.py` cần gói `agv_interfaces` đã build, nên không chạy được ở đây (trước 4.27 cũng vậy).
- agv_config: 2 lỗi **có sẵn từ mã gốc**, như 4.26.1.

## Chưa kiểm chứng (nói thẳng)

- **Chưa chạy trên xe thật, chưa chạy với ROS 2 thật.** safety_monitor được test bằng ROS giả lập.
- Cảm giác "êm" và quãng trôi thật phụ thuộc driver KEYA và quán tính xe + hàng. **Phải thử với từng loại hàng** để chọn hệ số.
- Bộ lọc mới có độ trễ, nên xe có thể vượt nhẹ điểm đích của Nav2 (RPP vẫn tự giảm tốc khi tới gần đích). Cần đo trên xe.
- Bù sai số docking mới kiểm bằng mô phỏng.
- **Phát hiện, chưa sửa:** `safety_monitor` được chạy ở **hai** nơi, `agv_hardware.launch.py` (safety:=true) và `navigation.launch.py` (safety:=true). Nếu cả hai cùng chạy, có hai node cùng tên cùng phát `/cmd_vel_safe`. Anh kiểm giúp cách khởi động trên xe; nếu đúng vậy thì nên tắt một bên.

### Kết quả trên cây sạch (src gốc + 4.18 … 4.26.1 + 4.27.0)

Cây sau khi giải nén khớp từng file với bản làm việc.

| Gói | Kết quả |
|---|---|
| agv_hmi | 161 passed, 1 skipped (trần agv_config với HOME trống, như 4.26.1) |
| agv_executive | 106 passed |
| agv_comm_mqtt | 38 passed |
| agv_docking | 19 passed |
| hiep_robot2 | 11 passed, cộng 8 script test OK |
| agv_config | 30 passed, 2 lỗi có sẵn từ mã gốc |
