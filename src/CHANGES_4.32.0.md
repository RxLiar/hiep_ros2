# 4.32.0 — Nav2 + docking + ACS chạy mượt, kiểm bằng Nav2 thật với xe giả (23/12/2026)

Mục tiêu: xong phần mềm trước khi lắp động cơ KEYA. Lần này không chỉ chạy test: tôi dựng ROS 2 Jazzy + Nav2 1.3.9 + AMCL + Mosquitto
thật, chạy đúng cấu hình TBD_AMR_01_RSA của anh, chỉ thay KEYA và hai lidar bằng xe giả.

## Lỗi nghiêm trọng đã sửa (nên cài trước khi lắp động cơ)
| Lỗi | Hậu quả | Đã sửa |
|---|---|---|
| `collision_monitor` phát ra `/cmd_vel_nav`, trùng topic Nav2 Jazzy dùng bên trong | Lệnh chạy vòng tròn, bỏ qua lớp chống va chạm. Tới đích y = 16,0 m xe vẫn trôi tới 19,3 m | Đổi đầu ra sang `/cmd_vel_auto`; `agv_config` từ chối tên cũ |
| Nhận nhiệm vụ / bấm Tiếp tục khi đang mất định vị | Xe chạy mù | Tạm dừng, báo lý do; phải đặt lại vị trí rồi mới Tiếp tục được |
| Node giám sát định vị chết ngay lần đầu định vị hồi phục | Mất hẳn cảnh báo mất định vị | Đã sửa, có test |
| KEYA chỉ phát `/wheel/odom`, còn EKF / safety / executive / docking nghe `/odom` | Xe thật không có odometry | KEYA phát thêm `/odom` |
| Mở Nav2 trên xe thật: chạy theo đồng hồ mô phỏng, không có TF của robot | Nav2 không chạy được trên xe thật | HMI và launch tự nhận xe thật / Gazebo |
| Docking phát thẳng vào `/cmd_vel` | Giành lái với `mode_manager` | Đi qua `/cmd_vel_fork` khi `mode_manager` đang chạy |

## Chạy mượt và chính xác hơn
- **Xe tăng tốc trước khúc cua** (đo được 1,16 thay vì 0,8 m/s): không còn.
- **Dừng đúng điểm**: phanh dần theo gia tốc thật; trước đây trôi quá khoảng 0,3 m.
- **Lắc trái phải sau khúc cua**: gặp khi động cơ đáp ứng chậm. Xe dừng, xoay, nhích ±25 cm rồi hết giờ. Đã chỉnh Nav2 (`min_lookahead_dist` 0,8,
  `lookahead_time` 2,0, `rotate_to_heading_min_angle` 0,9), chọn từ 6 bộ tham số đo được.
- **Vật cản đã bỏ đi mà bản đồ vẫn báo còn** ở lối đi dài: đã sửa, xe chạy tiếp sau khoảng 1,5 s.
- **Gộp hai lidar**: lệch góc 0,42°, và nghiêng khi cả hai lidar cùng thấy một mặt phẳng; đã sửa. Giữ lại cường độ phản xạ để sau này dùng gương.
- **Docking**: bù phần xe dừng lệch ở điểm chờ (trước đây sai dọc tới 7 cm vẫn báo "đạt"); lấy trung bình nhiều lần đo trước khi chốt góc;
  thử lại giữa chừng không còn lùi thừa 1 m.
- **ACS**: xe duy nhất bị rớt mạng thì trước đây không bao giờ nhận lại việc; giờ nhận lại sau 30 s.
- **Gazebo**: bánh đúng Ø 0,2 m, thêm bánh tự lựa, giới hạn quay 1,0 rad/s (trước 0,5). Sai số quay 5,5 % → 1,9 %.

## Kết quả đo (sau khi sửa)
| Bài | Xe bình thường | Xe "xấu" (*) |
|---|---|---|
| Đường dài 56 m, có cua | đạt; lệch làn 0,06 m, không dừng giữa đường | đạt; 0,06 m, không dừng |
| Vật cản trên làn rồi bỏ đi | đạt; dừng cách 0,33 m | đạt; 0,21 m |
| Tạm dừng / tiếp tục | đạt | đạt |
| Cập 4 băng tải: ngang / dọc / góc lớn nhất | 0,0 cm / 1,1 cm / 0,21° | 0,0 cm / 0,8 cm / 0,38° |

(*) Không IMU, động cơ trễ 0,3 s, tăng tốc yếu, sai khoảng cách bánh 3 %, sai bán kính 1 %, nhiễu lidar 2 cm. Trước khi sửa chỉ đạt 2/7 bài.

Cả hệ ACS + Mosquitto + cầu MQTT + xe: 2 job trọn vẹn, 207 m. Rút mạng 25 s rồi nối lại, và khởi động lại ACS lúc xe đang chở: việc vẫn xong.
(Lượt này chạy trước lần chỉnh tham số bám đường và gộp lidar cuối cùng.)

## Cài đặt
Gói robot đã gồm cả 4.31.0; gói ACS gồm cả 4.28.4 và 4.31.0. Cài thẳng lên bản đang có trên máy.
```bash
cd ~/hiep_ros2/src && unzip -o ~/Downloads/agv_4.32.0_nav_docking.zip
chmod +x mec_mobile_navigation/mec_mobile_navigation/laser_merger_node.py
cd ~/hiep_ros2 && colcon build --symlink-install && source install/setup.bash
ros2 run agv_config agv_config generate TBD_AMR_01_RSA      # BẮT BUỘC: file cũ còn topic lỗi

cd ~/tbd_amra_platform && unzip -o ~/Downloads/acs_4.32.0.zip
cd acs_server && docker compose up -d --build              # đơn hàng nằm trên volume acs_data, không mất
```

## Xem xe chạy (không cần phần cứng, không cần Gazebo)
```bash
ros2 launch agv_sim xe_gia.launch.py            # RViz + toàn bộ phần mềm xe; thêm mqtt:=true để nối ACS
ros2 run agv_sim check_drive                    # khoảng 8 phút, in bảng ĐẠT / KHÔNG
```
Gazebo, cùng nhà xưởng 4 băng tải: `spawn_robot_navigation.launch.py world:=tram_bang_tai.sdf x:=0 y:=0`, map `tram_bang_tai.yaml`.

## Khi lắp động cơ KEYA — làm theo thứ tự
1. **Kê bánh khỏi mặt đất**, thử E-stop và nút tắt motor trước.
2. Điền `gear_ratio`, `rated_speed_rpm`, số xung encoder trong `keya_hardware.yaml`.
3. **Đo vị trí hai lidar.** URDF ghi (0,9; 0,35; 45°) và (−0,9; −0,35; 225°), còn `tbd_amra.yaml` ghi (0,9; 0; 0°) và (−0,9; 0; 180°). Phải có một bên sai.
4. Cho chạy thẳng 5 m và quay 10 vòng để chỉnh bán kính bánh và khoảng cách bánh.
5. Đặt vị trí ban đầu trên HMI: giá trị ghi sẵn trong AMCL là (−3; 0; 180°).
6. Chạy chậm 0,3 m/s trước, rồi mới lên 0,8 m/s.

Lưu ý: khi `mode_manager` chạy, joystick chỉ có tác dụng ở chế độ **MANUAL**. Bố trí trạm cần ít nhất **2 m thẳng** trước và sau băng tải.

## Chưa kiểm chứng
- Xe thật, động cơ KEYA thật, lidar thật.
- Gazebo có lidar (chỉ kiểm vật lý bánh xe), world `tram_bang_tai.sdf` chưa mở trong Gazebo có giao diện.
- MQTT có TLS, ACS trong Docker.
- Cảm biến hàng chưa mô phỏng nên ACS báo `CARGO_MISMATCH` khi chạy xe giả.
- Vẫn còn từ trước 4.32 (không ảnh hưởng xe chạy): 3 test không đạt vì giá trị mong đợi đã lỗi thời (2 ở `agv_config`, 1 ở `agv_diagnostics`), và `test_plc_v060.py` lỗi vì bản tin giả thiếu `Header`.

## Đã kiểm trên cây sạch
Lấy mã đang có trên máy anh (4.31.0), giải nén gói này lên, build lại từ đầu bằng ROS 2 Jazzy: `check_drive` 7/7.
Test tự động: executive 133, docking 25, HMI 143, ACS 132, mode_manager 24, gộp lidar 5, xe giả 3: đều đạt.
Mô phỏng đội xe (ACS thật + executive thật, 20 phút): vòng 4 xe, lưới 6 xe, 72 × 40 m 20 xe: 0 va chạm, 0 lần vào nút xe khác đang giữ.
So với 4.31.0 (một lượt mỗi mặt bằng): vòng không đổi (247 s/việc); lưới 170 → 186 s/việc, có thể do xe nay phanh sớm hơn để dừng đúng điểm.
