# CHANGES 4.27.3 — Tạm dừng không dừng được xe; giao lộ: đi thẳng tới tâm rồi mới quay

Overlay robot: `agv_4.27.3_pause_junction.zip` (agv_executive + agv_hmi). Giải nén đè lên `~/hiep_ros2/src`, rồi chạy:

```
colcon build --packages-select agv_executive agv_hmi
```

## 1. Bấm Tạm dừng mà xe vẫn chạy (LỖI — đã sửa)

**Nguyên nhân 1** (do chính 4.27.2 gây ra, trong bộ chạy lộ trình của HMI):
- Khi cua sớm ở giao lộ, goal mới thay goal cũ.
- Nav2 trả kết quả "bị thay" của goal **cũ** về **sau khi** goal mới đã chạy.
- `nav_client._on_result` lúc đó xoá luôn handle của goal **đang chạy**.
- Bấm Tạm dừng sau giao lộ thì `cancel_goal()` không còn gì để huỷ, nên **xe chạy tiếp**. Đúng như anh gặp sau khi qua giao lộ 5-11-3.

**Nguyên nhân 2** (executive lẫn HMI, có từ trước):
- Nếu bấm Tạm dừng đúng lúc vừa gửi goal mà Nav2 chưa nhận (vài chục ms), lệnh huỷ không có gì để huỷ.
- Sau đó Nav2 nhận goal và xe chạy dù trạng thái đã là "Tạm dừng".
- Khi cua sớm, goal được gửi dồn dập nên dễ rơi vào khoảng này hơn.

**Sửa:**
- `agv_hmi/ros/nav_client.py`:
  - Mỗi goal có số thứ tự.
  - Kết quả của goal cũ chỉ xoá handle nếu đúng là goal đang giữ.
  - Goal được Nav2 nhận **sau** lần dừng / tạm dừng bị **huỷ ngay**.
- `agv_executive`: goal được nhận muộn mà gửi trước lần Tạm dừng / Huỷ bị huỷ ngay, kèm log cảnh báo. Khi Tiếp tục, executive gửi lại goal mới như cũ.

**Lưu ý:** Tạm dừng vẫn hãm có kiểm soát, không phanh gắt.
- Nav2 huỷ goal, rồi `velocity_smoother` (giảm tốc max) và hồ sơ gia tốc theo loại hàng (4.27.0) hãm về 0.
- Ví dụ với giảm tốc 0.3 m/s²: từ 1 m/s xe đi thêm khoảng 1.7 m; từ 2 m/s đi thêm khoảng 6.7 m.
- Muốn dừng ngắn hơn khi Tạm dừng: tăng giảm tốc max của hồ sơ, trong giới hạn hãm đo được của xe.
- Dừng khẩn (E-stop / nút STOP) vẫn cắt ngay.

## 2. Giao lộ: đi thẳng tới tâm rồi mới quay (mặc định mới)

Theo yêu cầu của anh: mỗi giao lộ là điểm xe phải đi thẳng tới, rồi mới cua theo lộ trình.

**Mặc định:**
- Xe đi tới **tâm giao lộ**, sai số 8 cm (theo `xy_goal_tolerance`).
- Quay tại chỗ **một lần** về hướng đoạn kế (hướng "tự động" của điểm giao), rồi đi tiếp.
- Không còn trượt quá góc rồi xoay vòng như trước 4.27.2 (khi đó goal đổi ở 0.6 m lúc xe còn chạy nhanh).

**Tuỳ chọn:** Lộ trình → ⚙ Cài đặt → "Qua giao lộ" → "Cua sớm, không dừng ở giao lộ".
- Đây là kiểu của 4.27.2: nhanh hơn nhưng cắt góc 0.3–0.7 m.
- Lưu ở prefs `route_junction_pass`.
- Áp dụng cho cả executive (qua order) lẫn bộ chạy dự phòng.

**Giới hạn còn lại (chưa sửa, cần chốt):**
- Giữa hai điểm, Nav2 vẫn **tự lập đường** (planner Smac2D) theo bản đồ. Ở vùng trống, đường có thể chéo, không đúng theo làn đã vẽ.
- Muốn xe luôn chạy đúng làn thẳng giữa các nút thì cần chế độ **đi theo làn**: executive gửi thẳng đường làn cho bộ điều khiển (`follow_path`), không qua planner. Đề xuất nằm trong tin nhắn trả lời.

## Kiểm thử

- Test mới:
  - agv_hmi `test_pause_nav_4273.py` (3): kết quả goal cũ không xoá goal hiện tại; goal nhận muộn sau khi dừng bị huỷ; order đúng theo mặc định và theo tuỳ chọn giao lộ.
  - agv_hmi `test_pass_through_local_4272.py`: thêm kiểm mặc định đi tới tâm và hướng quay tại giao lộ.
  - agv_executive: tạm dừng khi goal chưa được nhận.
- Các test 4.23 về cua sớm nay bật tuỳ chọn trước khi kiểm.
- Kết quả: agv_hmi **170 passed**, agv_executive **108 passed**.
- Cây sạch (src gốc + 4.18 … 4.27.2 + 4.27.3): khớp từng file với bản làm việc; agv_hmi 169 passed, 1 skipped (như các bản trước); agv_executive 108 passed.

## Chưa kiểm chứng

- **Chưa chạy trên xe, chưa chạy với Nav2 thật.** Thứ tự các phản hồi của Nav2 (kết quả goal cũ về sau goal mới) em suy ra từ cách action server làm việc; test dùng Nav2 giả.
- Quay tại chỗ ở giao lộ dùng tham số RPP hiện có: `rotate_to_heading_angular_vel`, sai số góc 0.1 rad.
