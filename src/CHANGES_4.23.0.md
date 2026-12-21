# 4.23.0 — Di chuyển mượt hơn + docking chính xác vào băng tải

Áp **sau 4.22.0**, vào `~/hiep_ros2/src`. Overlay: `agv_4.23.0_nav_docking.zip`. Gói mới `agv_docking`.
Build lại:
```
colcon build --packages-select agv_docking agv_executive agv_hmi agv_config mec_mobile_navigation
```

## Vì sao trước đây robot giật, xoay lâu, khó vào băng tải
1. **HMI gửi mọi điểm với hướng 0.** Hướng 0 là đầu xe nhìn sang phải trên bản đồ. Vì vậy tới điểm nào robot cũng phải
   xoay về hướng đó.
2. **Mỗi điểm là một lần dừng hẳn** (giảm tốc từ 1 m trước điểm).
3. **Planner kiểu ô tô.** `SmacPlannerHybrid REEDS_SHEPP` với bán kính quay 1,2 m vẽ đường vòng và đoạn lùi.
   Controller lại bật cùng lúc `allow_reversing` và `use_rotate_to_heading`, nên Nav2 tự tắt chế độ lùi. Robot không
   đi lùi được theo đường đã vẽ, phải xoay qua xoay lại.
4. **Gia tốc Nav2 là 1,0 m/s²**, trong khi phanh thật của xe là 0,3 m/s².
5. **Sai số tới đích 0,30 m / 17°.** Vùng đệm vật cản 1,2 m lại phủ lên chỗ nhận hàng cạnh băng tải.

## Đã làm
**HMI — hướng robot tại điểm** (panel *Chi tiết điểm*)
* **Quy ước góc:** 0° = đầu xe nhìn sang **phải** trên bản đồ, 90° = nhìn **lên**, góc dương = quay **trái**
  (ngược chiều kim đồng hồ). Giống Nav2 và RViz.
* Mỗi điểm có hai chế độ hướng:
  * **Tự động** (mặc định): điểm đi qua nhìn theo đoạn kế tiếp; điểm dừng giữ hướng đang đi tới, nên không phải xoay.
  * **Cố định**: nhập số độ, hoặc bấm **Lấy hướng robot**.
* Trên bản đồ có mũi tên hướng ở từng điểm:
  * nét đứt = hướng tự động;
  * xanh ngọc = hướng cố định;
  * cam = điểm docking;
  * chấm ở đầu mũi tên = điểm đi qua.
* Mục **Tại điểm này** có ba lựa chọn:
  * Tự động: dừng nếu điểm có task, là điểm sạc / home / cửa thang / kết thúc, hoặc là điểm cuối; còn lại đi qua.
  * Dừng.
  * Đi qua không dừng.
* Chế độ chạy trực tiếp cũ (không qua executive) cũng gửi hướng thật.
* Chế độ xác nhận tay vẫn dừng ở mọi điểm.

**Executive — đi qua không dừng.** Với điểm đi qua, khi robot còn cách điểm ≤ 0,6 m (`pass_through_radius_m`),
executive gửi luôn goal kế tiếp. Nav2 thay goal mà không giảm tốc về 0. Kết quả của goal cũ bị bỏ qua (có mã thứ tự).

**Docking băng tải — gói mới `agv_docking`**
* Lõi viết thuần Python; node `conveyor_dock_node`; lệnh qua `/agv/dock/command`, trạng thái ở `/agv/dock/status`.
* Trình tự:
  1. Robot tới điểm chờ (điểm HMI).
  2. Chờ PIO HO_AVBL báo băng tải sẵn sàng.
  3. Lùi thẳng song song, chậm dần từ 0,10 xuống 0,02 m/s. Lidar khớp đường thẳng mặt bên băng tải (RANSAC) để sửa
     lệch ngang và góc.
  4. Dừng theo odom, hoặc theo tấm phản quang nếu đã dạy.
  5. Đo lại. Nếu chỉ lệch góc thì xoay tại chỗ thật chậm. Nếu lệch ngang quá 2 cm thì ra rồi vào lại, tối đa 2 lần.
* Cần **dạy vị trí một lần** cho mỗi băng tải: lái robot đứng đúng chỗ rồi bấm **Dạy vị trí** trong task băng tải.
  Robot nhớ khoảng cách và góc tới mặt băng tải, và vị trí tấm phản quang nếu có.
* Executive có hai bước mới `DOCK_CONVEYOR` và `UNDOCK_CONVEYOR`. HMI tự thêm hai bước này quanh task băng tải
  khi bật **Docking**.
* Mã lỗi:

  | Mã | Ý nghĩa |
  |---|---|
  | D01 | băng tải không sẵn sàng |
  | D02 | không thấy mặt băng tải |
  | D03 | không đạt sai số |
  | D04 | vật cản |
  | D05 | quá giờ |
  | D06 | hồ sơ sai |
  | E040 | executive báo docking lỗi |
  | E041 | executive: quá giờ hoặc node docking không chạy |

* Có trong bringup (`with_docking:=true`). Node đứng yên cho tới khi có lệnh.

**Nav2 — file mới `mec_mobile_navigation/config/navigation_diff.yaml`**, đã đặt làm mặc định cho launch và agv_config:
* SmacPlanner2D.
* RPP không lùi; lookahead 0,5–1,6 m; giảm tốc khi tới đích từ 0,6 m; tắt giảm tốc theo chi phí costmap.
* Gia tốc 0,3 m/s².
* Sai số tới đích 0,08 m / 0,10 rad.
* Vùng đệm vật cản 0,70 m.
* `min_y_velocity_threshold` từ 0,5 về 0,001.
* `agv_config` (`busan_amr.yaml`): sai số tới đích 0,08 / 0,10.
* File cũ `navigation_ekf.yaml` vẫn giữ. Muốn quay lại: `nav_params_file:=.../navigation_ekf.yaml`.

**Công cụ đo:** `ros2 run agv_docking nav_metrics` ghi lại một lần chạy: thời gian, số lần dừng giữa đường, thời gian
xoay tại chỗ, tổng góc xoay, gia tốc lớn nhất, độ giật. Dùng để so sánh trước và sau.

## Câu hỏi của bạn
* **Sau này thiết kế robot chuyển hàng khác có phải sửa chương trình docking không?** Không, nếu vẫn là xe vi sai đỗ
  song song (trái hoặc phải), lùi hoặc tiến: chỉ đổi *hồ sơ* (`side`, `approach`, quãng lùi, tốc độ, sai số).
  Robot chuyển hàng phía trước hoặc phía sau (đâm thẳng vào băng tải) cần thêm một bộ dò mặt trước — đã để chỗ
  (`detect.py`), bộ điều khiển dùng lại được.
* **QR hay lidar?**
  * Lidar + tấm phản quang: không thêm phần cứng, đạt 1–2 cm nếu mặt băng tải phẳng và dài ≥ 0,8 m. Hợp với yêu cầu
    2 cm / 0,5° hiện tại.
  * QR (camera nhìn sàn): 2–5 mm, ổn định hơn, nhưng cần camera, đèn và giữ mã sạch.
  * Đề xuất: làm lidar + phản quang trước. Chuyển sang QR nếu thử thật không đạt hoặc mặt băng tải thưa. Bộ dò QR cắm
    vào cùng giao diện.

## Kiểm thử đã chạy
* `agv_docking` 12 bài. Mô phỏng động học xe vi sai, laser giả có nhiễu 4–8 mm, thêm trễ chấp hành 0,2 s và giới hạn
  gia tốc 0,3 m/s². Từ lệch 6–9 cm / 2,5–4° đạt ≤ 2 cm / ≤ 0,5°. Có các trường hợp: dạy rồi dừng theo phản quang,
  băng tải bên phải, đi tiến, lỗi D01–D06, chạy mù theo odom, undock.
* `agv_executive` 104 đạt (6 bài mới: docking, quá giờ, nối goal đi qua, bỏ kết quả goal cũ).
* `agv_hmi` 99 đạt (3 bài mới). Đã sửa 3 bài cũ theo hành vi mới: điểm không task thì đi qua; hướng không còn luôn 0.
  `test_ui_collapsible` lỗi sẵn từ trước, không do bản này.
* `agv_config` 29 đạt. 2 bài lỗi sẵn từ trước (như trên bản 4.22), không do bản này.
* Kiểm overlay trên cây sạch.

## CHƯA kiểm chứng — nói thẳng
* **Chưa chạy Nav2 và Gazebo** (ở đây không có ROS). `navigation_diff.yaml` chỉ được kiểm cú pháp và tên tham số theo
  Nav2 Jazzy. Bạn chạy mô phỏng với `nav_metrics` cho cả file cũ và mới rồi gửi mình hai file JSON để chỉnh tiếp.
* **Docking mới thử trên mô phỏng động học tự viết**, chưa thử trong Gazebo hay trên xe:
  * Laser thật thấy mặt băng tải (chân, khung) có đủ thẳng và dài không phải thử thực tế.
  * Mô phỏng Gazebo cần có mô hình băng tải trong world thì laser mới thấy. Không có thì chạy `sim:=true`: docking đi
    mù theo odom, chỉ để thử luồng.
* **Vùng an toàn phía sau** có thể chạm băng tải khi lùi sát. Bản này không tắt an toàn. Cần làm thêm bộ vùng an toàn
  riêng cho docking ở tốc độ thấp (sẽ làm cùng safety_monitor).
* Nếu bật mux của `agv_control` (`control.use_cmd_vel_mux`), phải đặt `cmd_vel_topic: /cmd_vel_fork` cho node docking.
* **Bánh xe mô phỏng 8 cm → 10 cm:** chưa sửa, vì lúc làm không kết nối được máy bạn để đọc
  `mec_mobile_description`. `agv_config` đã đúng 0,2 m đường kính. Khi máy kết nối lại, mình sửa
  `robot_3d_agv.urdf.xacro`: bán kính bánh 0,10 m, và `wheel_radius` / `wheel_separation` của plugin DiffDrive Gazebo.
  Bánh sai thì odom sai 25%, docking theo odom cũng sai theo.
* Điểm chờ docking nên đặt **hướng cố định** song song băng tải. Hướng tự động lấy theo đoạn đường đi tới, chỉ đúng khi
  đoạn đó đã song song băng tải.
