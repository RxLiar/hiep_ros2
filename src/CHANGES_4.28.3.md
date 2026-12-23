# CHANGES 4.28.3 — E-stop hiện trên HMI; lệnh PLC cũ không chạy muộn; firmware PLC 0.6.2

Cài sau 4.28.1. Gói này không đè lên phần chạy làn của 4.28.1 (chỉ trùng `version.py`, đã gồm nội dung 4.28.1).

## Cài
```
colcon build --packages-select hiep_robot2 agv_hmi
```
Nạp firmware `hiep_robot2/firmware/mega2560_plc/mega2560_plc.ino` (0.6.2). Giao thức không đổi (vẫn 0.6.0).

## Thay đổi
| Hạng mục | Trước | Nay |
|---|---|---|
| E-stop trên HMI | Nghe `/emergency_stop`, không ai phát | Nghe `topics.estop_hw` của model xe; mặc định `/agv/estop_hw` |
| `forklift_node` | Mặc định `/emergency_stop` | `/agv/estop_hw`, có trong `forklift.yaml` |
| Ghi rosbag | `/emergency_stop` | Đúng topic của xe |
| Hàng đợi lệnh PLC (`plc_cmd_queue.py`, mới) | Lệnh cũ chạy lại khi có cổng; hàng đầy bỏ lệnh ở đầu, là chỗ của STOP | Lệnh thường bỏ khi mất cổng hoặc quá 1 s; lệnh dừng không bao giờ bị bỏ, và xoá lệnh chạy cũ của cùng băng tải |
| Đèn tháp | Gửi lại mọi lệnh cũ | Chỉ gửi lại trạng thái mới nhất |
| Số thứ tự | Bắt đầu từ 1, khởi động lại node bị `STALE_SEQUENCE` khoảng 2 s | Theo giờ (ms); cấp ngay trước khi gửi |
| POLL | 10 Hz | 20 Hz |
| `dtr_reset_wait_s` | 2 s | 0 (đặt 2.0 nếu nối cổng USB của bo) |
| Firmware 0.6.2 | USB mirror bật | Tắt mirror; `DISCOVER` đặt lại số thứ tự |
| Bộ kiểm tra PLC v1.3 | In cứng "v0.6.0" | In phiên bản thật; thêm bài kiểm `DISCOVER` |

## Hành vi mới cần biết
- Nhấn E-stop: HMI hiện banner đỏ, báo động, **và dừng nhiệm vụ đang chạy từ HMI**. Phần này có sẵn trong HMI nhưng trước đây không bao giờ chạy tới.
- Bo chưa đấu dây NC đang đọc `EMG=1`, nên HMI sẽ báo E-stop liên tục cho tới khi đấu dây. Đó là đúng.

## Đã kiểm
- Firmware thật biên dịch chạy trên PC, nối node cầu thật qua cổng serial ảo: E-stop từ lúc đổi chân tới lúc phát lên ROS lớn nhất khoảng 55 ms (chưa tính thời gian truyền RS232 thật); khởi động lại node không bị STALE; mất cổng thì lệnh băng tải cũ không chạy lại; STOPALL gửi lúc mất cổng vẫn tới PLC.
- Cũng bài đó chạy với node cũ thì hỏng vì `STALE_SEQUENCE`.
- HMI thật (không màn hình): banner, cảnh báo bumper, kiểm tra trước khi chạy.
- Biên dịch cho ATmega2560 bằng avr-gcc 7.3. Bộ kiểm tra PLC: 8/8 với firmware chạy giả lập.

## Chưa kiểm
- **Chưa nạp 0.6.2 lên bo thật, chưa chạy trên xe, chưa build bằng colcon.**
- Ở 20 Hz, một lượt POLL dài khoảng 156 ký tự, tức dùng khoảng 27 % đường truyền 115200 (tài liệu trước ghi 10 % là thấp hơn thực tế).

## Phát hiện, chưa sửa
- `agv_fleet/fleet_agent.py` cũng nghe `/emergency_stop`, nên Fleet Monitor (DDS) không thấy E-stop.
- `safety_monitor_node.py` có giá trị mặc định `/emergency_stop` khi chạy thiếu file cấu hình.
