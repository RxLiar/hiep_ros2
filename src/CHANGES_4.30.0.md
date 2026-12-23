# CHANGES 4.30.0 — Đọc pin Tabos, hiện pin trên HMI

Cài sau 4.29.0 (giải nén đè lên `~/hiep_ros2/src`).

## Cài
```
cd ~/hiep_ros2
colcon build --packages-select agv_interfaces
source install/setup.bash
colcon build --packages-select agv_bms_can agv_diagnostics agv_config agv_executive agv_fleet agv_hmi
```
Sau đó sinh lại cấu hình của xe như thường lệ (`ros2 run agv_config agv_config generate <mã xe>`).

## Đấu pin
Chỉ model có **"COM"** trong tên mới có cổng truyền thông, ví dụ `LH-MOTOR-25V-60AH-X2COM`.

| Kiểu nối | Chân trên pin | Cài đặt |
|---|---|---|
| **CAN** (mặc định, hãng khuyên dùng) | D-sub 9: 2 = CAN-L, 7 = CAN-H | **500 kbps**; bật điện trở đầu cuối nếu pin ở cuối dây |
| RS485 | D-sub 9: 7 = DATA+, 3 = DATA−, 5 = GND | `transport: serial`, cổng `/dev/agv_bms` |
| RS232 | D-sub 9: 2 = RXD, 3 = TXD, 5 = GND. **Không nối chân 1 (ra 5 V)** | `transport: serial`, cổng `/dev/agv_bms` |

- **Công tắc BMU (chân 1–2 của đầu remote switch) phải nối.** Nếu hở thì pin không trả lời và **quạt không chạy**.
- Cài đặt nằm trong `agv_bms_can/config/bms_can.yaml`.
- Bật CAN mỗi lần khởi động (thử tay):
```
sudo ip link set can0 up type can bitrate 500000 restart-ms 100
```
- Tự bật khi mở máy: tạo `/etc/systemd/network/80-can0.network` rồi `sudo systemctl enable --now systemd-networkd`:
```
[Match]
Name=can0
[CAN]
BitRate=500K
RestartSec=100ms
```

## Thử pin lần đầu (không cần ROS)
```
cd ~/hiep_ros2/src/agv_bms_can/agv_bms_can
python3 tabos_check.py --can can0
python3 tabos_check.py --serial /dev/ttyUSB1
```
Chương trình chỉ gửi lệnh đọc. File `tabos_check_*.log` ghi mọi khung thô; nếu số liệu lạ, gửi lại file này.
**Kiểm kỹ tên cổng serial trước khi chạy.** Chương trình từ chối `/dev/keya_driver` và `/dev/agv_plc_rs232`, nhưng chỉ nhận ra khi hai tên udev đó tồn tại.

## Thay đổi
| Hạng mục | Trước | Nay |
|---|---|---|
| Mức pin trên HMI | Nghe `/battery_status`, không node nào phát | Nghe `/agv/battery`; mất dữ liệu quá 6 s thì hiện "—" |
| Chi tiết pin | Không có | Bấm vào mức pin trên thanh tiêu đề, hoặc Chẩn đoán → **Pin** |
| Trạng thái sạc gửi ACS | Luôn là "không sạc" (`battery_monitor` làm rơi) | Đúng theo dòng pin |
| Dòng tái sinh khi hãm | Bị coi là đang sạc | Bỏ qua; phải có dòng dương liên tục 3 s |
| Ước lượng SOC khi pin chỉ báo điện áp | Bảng LiFePO4 8 cell | Có thêm NCM 7 cell cho `tbd_amra` |
| Fleet Monitor (DDS) | Không có mức pin và E-stop | Lấy từ `/agv/battery`, `/agv/estop_hw` |
| Cảnh báo | Chỉ có pin yếu | Thêm mất dữ liệu pin và 8 lỗi BMU (quá áp, quá nóng, lỗi quạt…) |

- Topic mới: `/agv/bms/state` (`BmsState`). `/battery_state` giữ nguyên.
- Node BMS cũ (Daly, JBD) vẫn còn: đặt `protocol_profile: daly_can`.

## Cần quyết định trước khi chạy tự động
- **Điện áp bộ sạc.** Theo hãng, sạc 28 V chỉ đầy khoảng 80 %, 29 V khoảng 95 %. HMI đang đặt ngưỡng "sạc xong" là 90 %, nên với bộ sạc 28 V **xe sẽ không bao giờ rời trạm**. Cần bộ sạc 29 V, hoặc hạ ngưỡng xuống khoảng 75 %.
- **Mất dữ liệu pin quá 120 s thì xe bị chặn chế độ tự động** (lỗi E007, quy định có sẵn). Xe chưa lắp pin có COM: đặt `comm: {bms: {enabled: false}}` trong file cấu hình xe rồi sinh lại cấu hình; trước đây công tắc này không tắt được E007.
- **Fleet Server nay thấy E-stop**, nên sẽ không giao việc cho xe đang nhấn E-stop. Trước đây không chặn.

## Đã kiểm
- Pin giả viết riêng theo tài liệu: CAN (socket giả) và serial (cổng ảo thật của Linux), cả hai đời BMU, có nhiễu, có tiếng vọng RS485, mất rồi có lại pin.
- Khung ví dụ trong tài liệu Tabos khớp. Riêng một ví dụ in mã kiểm `81`, tính đúng theo công thức của họ là `82`; chương trình theo công thức.
- Các lần hỏi cách nhau ít nhất 0,5 s như tài liệu yêu cầu.
- HMI chạy không màn hình, có ảnh chụp.

## Chưa kiểm
- **Chưa thử với pin Tabos thật, chưa thử với bộ chuyển CAN thật** (máy thử không hỗ trợ CAN), chưa build bằng colcon.
- Cách đọc mã hàng qua cổng serial là suy đoán theo CAN. Sai thì chỉ sai tên pin, không ảnh hưởng số liệu.
- Bảng SOC theo điện áp cho NCM là số điển hình, không phải của Tabos; chỉ dùng khi pin không báo SOC.
- Ba bài test cũ hỏng từ trước vì con số viết cứng đã lỗi thời: hai trong `agv_config`, một trong `agv_diagnostics`.
