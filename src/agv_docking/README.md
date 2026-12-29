# agv_docking (4.23) — docking chính xác vào băng tải

Robot BUSAN_AMR: băng tải chuyển hàng ngang lưng, robot đỗ SONG SONG và LÙI vào. Yêu cầu 2 cm / 0.5°.

```
Nav2 -> ĐIỂM CHỜ (điểm trên HMI, ~1 m trước vị trí nhận hàng, đúng hướng băng tải)
     -> DOCK_CONVEYOR: chờ PIO HO_AVBL -> lùi thẳng 0.02–0.10 m/s, sửa lệch ngang + góc theo mặt băng tải (lidar)
        -> dừng theo odom hoặc tấm phản quang -> đo lại -> (chỉnh góc tại chỗ / ra vào lại tối đa 2 lần)
     -> chuyển hàng (LOCAL_TASK băng tải như cũ)
     -> UNDOCK_CONVEYOR: tiến ra đúng quãng đã lùi
```

## Điểm nhận hàng theo tấm phản quang (5.5, cách nên dùng)
HMI → Bản đồ → chọn điểm → **Cài đặt nhận hàng**. Nav2 đưa xe tới điểm chờ, node này chạy đường vào, đo theo từng tấm, đạt sai số thì báo DONE,
xong việc thì chạy đường ra. Hồ sơ nằm trong lộ trình (`wp["station"]`), gửi xuống qua `profile.station`.
- `station_geom.py`: hình học và kiểm lỗi (HMI dùng bản chép giống hệt). `landmarks.py`: tìm và khớp tấm, gộp nhiều lần đo lúc xe đang chạy (`Window`), nhặt tấm chưa khai (`Extras`). `station_ctl.py`: bộ điều khiển.
- Tấm (giấy phản quang loại cầu hoặc lăng kính, không dùng gương phẳng vì chỉ dội về lidar khi chiếu vuông góc): từ 2 tấm, nên 4 (mỗi đầu giá 2 tấm), rộng khoảng 8 cm, ngang tầm quét của lidar, khoảng cách không đều nhau.
- Lệnh `leave` (5.5.1): ra khỏi giá từ bất cứ chỗ nào trên đường vào hoặc đường ra; không ở trong giá thì báo DONE ngay.
- Tắt lại cách này cho một điểm: tắt "Dùng cài đặt này" ở mục Điểm và hướng.

## Dùng trên HMI (cách cũ, docking trong việc băng tải)
1. Đặt điểm chờ: điểm làm việc, **hướng cố định** = hướng song song băng tải (đầu xe nhìn ra phía ngược hướng lùi).
   Nút "Lấy hướng robot" lấy hướng robot đang đứng.
2. Task băng tải -> tick **Docking**, chọn băng tải ở **trái/phải** robot, quãng lùi.
3. Lái tay robot vào **đúng** vị trí nhận hàng một lần -> **Dạy vị trí** -> "Cập nhật task" -> lưu lộ trình.

## Robot/trạm khác
Chỉ đổi hồ sơ (`config/conveyor_dock.yaml` hoặc theo từng điểm trên HMI): `side`, `approach` (reverse/forward),
`approach_dist_m`, tốc độ, sai số. Hướng trước/sau (`front`/`rear`) và bộ dò QR là khung TODO trong `detect.py`.

## Lidar hay QR?
* Lidar (mặt băng tải + tấm phản quang): không thêm phần cứng, ±1–2 cm nếu mặt băng tải phẳng, dài ≥ 0.8 m và laser
  thấy rõ. Nên dán **tấm phản quang** ở đầu băng tải để dừng dọc chính xác (Richbeam L1 có kênh cường độ — chỉnh
  `reflector_intensity_min` khi thử).
* QR/DataMatrix (camera nhìn sàn): ±2–5 mm, không phụ thuộc hình dạng băng tải; cần camera, đèn, giữ mã sạch.
  Chọn khi cần < 1 cm hoặc mặt băng tải thưa/không phẳng. Cùng giao diện `Measurement` -> thêm sau không đổi bộ điều khiển.

## Đo chất lượng di chuyển
`ros2 run agv_docking nav_metrics --ros-args -p out:=/tmp/truoc.json` -> chạy lộ trình -> Ctrl+C. Làm với
`nav_params_file:=.../navigation_ekf.yaml` (cũ) và mặc định mới (`navigation_diff.yaml`) rồi so sánh.

## An toàn
Docking đi qua safety_monitor như mọi lệnh vận tốc. Khi lùi sát băng tải, vùng bảo vệ phía sau có thể chạm băng tải:
cần bộ vùng an toàn riêng cho docking ở tốc độ thấp (TODO, không tắt an toàn).
