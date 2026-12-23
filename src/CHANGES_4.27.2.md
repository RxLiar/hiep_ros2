# CHANGES 4.27.2 — robot dừng xoay tại giao lộ thay vì đi qua

Overlay robot: `agv_4.27.2_junction_pass.zip`. Gồm agv_executive và agv_hmi. Giải nén đè lên `~/hiep_ros2/src`, rồi chạy:

```
colcon build --packages-select agv_executive agv_hmi
```

## Hiện tượng

Ở các điểm giao lộ (3/5/11 "Giao lộ kho D", 6/10), robot không chạy vòng qua mà dừng, xoay đầu tại chỗ rồi mới đi tiếp. Có lúc nó xoay cả vòng.

## Nguyên nhân (đọc mã + mô phỏng, chưa đo trên xe)

Điểm giao lộ không có task được đánh dấu là "đi qua" (từ 4.23). Executive gửi trước goal Nav2 **tới giao lộ**. Khi xe còn cách giao lộ **0.6 m (cố định)**, executive gửi tiếp goal tới điểm kế. Vấn đề nằm ở lúc đổi goal này:

1. **Trước khi đổi**, đường của Nav2 kết thúc ngay tại giao lộ. Điểm nhìn trước của bộ điều khiển RPP (lookahead, bằng tốc độ × 1.5 s, trong khoảng 0.5–2.5 m) không vượt qua được góc. Vì vậy xe **chưa bẻ lái** sớm. Xe còn tự giảm tốc vì tưởng sắp tới đích.
2. **Khi đổi ở 0.6 m**, đường mới đã rẽ 90°. Điểm nhìn của RPP nhảy sang nhánh mới, lệch so với hướng xe khoảng 56° ở 1 m/s. Con số này lớn hơn `rotate_to_heading_min_angle = 0.6 rad` (34°). RPP xử lý bằng cách **dừng xe và xoay tại chỗ** cho tới khi thẳng hướng.
3. **Ở 1.5–2 m/s**, đổi goal ở 0.6 m là quá muộn: xe trượt quá góc 1.6–3.4 m rồi mới xoay, có lúc xoay hai lần. Đây là hiện tượng "xoay vòng".

Thêm một yếu tố: vị trí `/amcl_pose` mà executive dùng để đo khoảng cách chỉ được phát mỗi khi xe đi khoảng 0.25 m. Nên lúc đổi goal còn trễ hơn nữa.

**Mô phỏng thô** RPP qua góc 90° (pure pursuit, rotate_to_heading 0.6 rad, lookahead theo tốc độ, tăng/giảm tốc 0.5 m/s²). Đây là mô hình đơn giản, không phải Nav2 thật:

| Tốc độ | Đổi goal ở 0.6 m (cũ) | Đổi goal theo lookahead (mới) |
|---|---|---|
| 0.8 m/s | xoay tại chỗ 3.3 s, dừng hẳn ở góc | không xoay, giữ 0.8 m/s, lệch đường tối đa 0.33 m |
| 1.0 m/s | xoay 5.0 s | không xoay, lệch 0.41 m |
| 1.5 m/s | xoay 9 lần (10 s), trượt quá góc 1.65 m | không xoay, lệch 0.61 m |
| 2.0 m/s | xoay 2 lần (13 s), trượt quá góc 3.4 m | không xoay, lệch 0.68 m |

Đổi goal theo lookahead cho kết quả giống hệt việc gửi một đường liền mạch qua giao lộ.

## Sửa

### Executive (lộ trình chạy qua executive, đường chính)

- Khoảng đổi goal tại điểm đi qua = **tốc độ × 1.5 s**, kẹp trong khoảng 0.6–2.5 m. Con số này khớp `lookahead_time` và `max_lookahead_dist` của RPP trong `navigation_diff.yaml`.
- Tốc độ lấy từ `/odom` (topic mới đăng ký, `nav_msgs`).
- Khoảng cách còn lại được bù phần xe đã đi kể từ lần `/amcl_pose` cuối, theo tốc độ odom.
- Không có odom, hoặc odom cũ quá 1 s: giữ 0.6 m như trước.
- Tham số mới: `pass_through_lookahead_time_s` (1.5), `pass_through_max_m` (2.5), `odom_topic` (`/odom`). Nếu sửa RPP trong yaml thì sửa hai tham số kia cho khớp.

### HMI, bộ chạy dự phòng (khi executive không phản hồi)

- **Trước:** bộ chạy này **không có** chế độ đi qua. Robot dừng hẳn ở **mọi** điểm, kể cả giao lộ, và xoay tới hướng điểm.
- **Bây giờ:** điểm giao không có task được đi qua theo cùng quy tắc tốc độ × 1.5 s. Khoảng cách dùng `distance_remaining` từ feedback của Nav2.
- Kết quả "bị thay" của goal cũ được bỏ qua, không bị hiểu nhầm là xe kẹt.
- Điểm có task, điểm cuối, và chế độ xác nhận tay vẫn dừng hẳn như cũ.

## Đánh đổi cần biết

- Xe **cắt góc** khi qua giao lộ. Theo mô phỏng, lệch khỏi đường 0.3–0.7 m tuỳ tốc độ.
- Nav2 vẫn tránh vật cản theo costmap. Tuy vậy, ở giao lộ hẹp hoặc có người, anh nên đặt **tốc độ thấp hơn** cho route, hoặc vùng chậm (speed_guard / vùng giảm tốc).
- Chưa làm giới hạn tốc độ tự động khi vào góc. Mô phỏng cho thấy giảm tốc ở góc làm lookahead ngắn lại, gây xoay tại chỗ trở lại. Phần này cần thử trên xe trước khi làm.
- Không đổi tham số RPP trong yaml.

## Kiểm thử

- agv_executive: test mới (khoảng đổi theo tốc độ, kẹp 0.6–2.5 m, bù AMCL bằng odom, odom cũ thì về 0.6 m). **107 passed**.
- agv_hmi: `test_pass_through_local_4272.py` (2): đổi goal trong tầm nhìn, bỏ kết quả goal cũ, điểm có task và chế độ tay vẫn dừng. **166 passed**.
- Cây sạch (src gốc + 4.18 … 4.27.1 + 4.27.2): khớp từng file với bản làm việc; agv_hmi 165 passed, 1 skipped (như các bản trước); agv_executive 107 passed.

## Chưa kiểm chứng (nói thẳng)

- **Chưa chạy trên xe, chưa chạy Nav2 thật.** Nguyên nhân rút ra từ đọc mã và mô phỏng thô. Mô phỏng không tính costmap, smoother, độ trễ thật của AMCL/driver, hay bộ hãm êm 4.27.
- Em chưa biết lúc anh chạy, route đi qua executive hay qua bộ chạy dự phòng. Cả hai đã được sửa.
- Nếu robot vẫn xoay ở giao lộ, anh gửi giúp:
  - tốc độ route lúc đó;
  - đoạn log của executive (dòng gửi goal);
  - có thể cả rosbag ngắn `/plan /cmd_vel /odom /amcl_pose`.
