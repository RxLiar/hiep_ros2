# CHANGES 4.29.0 — Firmware PLC 0.7.0, trang PLC I/O trên HMI

Cài sau 4.28.3 (giải nén đè lên `~/hiep_ros2/src`).

## Cài
```
cd ~/hiep_ros2
colcon build --packages-select agv_interfaces
source install/setup.bash
colcon build --packages-select hiep_robot2 agv_hmi
```
Có hai bản tin mới, nên **phải build `agv_interfaces` trước**. Sau đó nạp `mega2560_plc.ino` (0.7.0), hoặc file `.hex` trong `plc_link_test_v1.4.zip`.
Node mới vẫn chạy với firmware 0.6.2; khi đó chưa xem được từng đầu nối và lệnh còi bị từ chối.

## Đầu nối đã đổi
| Đầu nối | Trước | Nay |
|---|---|---|
| Y8–Y10 | AUX (còi ở Y8) | PIO TR_REQ / BUSY / COMPT, **đang tắt** |
| Y11 | AUX | **Còi**, tự tắt, tối đa 5 s |
| Y14 / Y15 | Dự phòng | Đèn mất kết nối (nháy chậm) / đèn an toàn (nháy nhanh) |
| X20 | Dự phòng | **Tiếp xúc trạm sạc 24 V** |
| X13 | Càng trên | Phản hồi rơ-le E-stop, **đang tắt** (`RELAY_FEEDBACK_ENABLED`) |

## Firmware 0.7.0
| Hạng mục | Trước | Nay |
|---|---|---|
| Mất kết nối PC | Băng tải dừng sau 2 s | Sau 0,8 s |
| Đảo chiều băng tải | Đổi ngay | Nghỉ 150 ms |
| Nhận hàng dở dang (qua A, chưa tới B, hết giờ) | Coi như xong | Báo lỗi băng tải, vẫn nhớ là có hàng |
| Hàng bị lấy đi bằng tay | Cờ "có hàng" còn mãi | Tự xoá sau 2 s cả hai cảm biến trống |
| Dòng `XSTAT` | Không có | Trạng thái 24 đầu vào, 20 đầu ra trong mỗi POLL |

## ROS
- `/agv/plc/state` (`PlcState`): trạng thái PLC đầy đủ, 20 Hz; 5 Hz khi mất kết nối.
- `/agv/plc/cmd_result` (`PlcCmdResult`): kết quả từng lệnh kèm lý do từ chối.
- Tiếp xúc trạm sạc nằm ở **bit 8** của `sensor_mask` trong `/agv/plc/io_state`. Trong HMI → Cài đặt sạc, chọn nguồn tín hiệu `sensor_mask`, bit 8.
- Topic cũ giữ nguyên.

## HMI
- Chẩn đoán → **PLC I/O**: đèn từng đầu nối, chất lượng đường truyền, 200 thay đổi gần nhất, thử đầu ra, nút dừng tất cả.
- Thử đầu ra: chỉ kỹ sư, xe đứng yên, không có nhiệm vụ, không ở chế độ tự động. Băng tải chạy 20 %, tối đa 3 s, có hỏi xác nhận.
- Chip **PLC** trên thanh tiêu đề: xanh / vàng (đang có lỗi hoặc nút an toàn) / đỏ (mất kết nối).
- PLC từ chối lệnh thì HMI hiện lý do (VI/EN/KO). Trước đây chỉ có trong log.
- Node cầu PLC bị tắt: HMI báo mất kết nối sau khoảng 2 s. Trước đây vẫn hiện "online".
- Sửa màu các chip và thanh nhiệm vụ: màu vàng trước đây hiện ra gần như đỏ.

## Đã kiểm
- Firmware thật biên dịch chạy trên PC, nối node cầu thật qua cổng serial ảo: tiếp xúc sạc, còi, đảo chiều, nhận dở dang, tự xoá cờ hàng, E-stop, mất kết nối.
- Bài này đã bắt được một lỗi trong chính bản 0.7.0 đang làm (cờ có hàng đôi khi bị xoá ngay); đã sửa trước khi phát hành.
- Biên dịch cho ATmega2560 không cảnh báo. Bộ kiểm tra PLC 1.4: 8/8 với cả 0.7.0 và 0.6.2 giả lập.
- HMI chạy không màn hình, có ảnh chụp.

## Chưa kiểm
- **Chưa nạp lên bo thật, chưa chạy trên xe, chưa build bằng colcon.**
- **Cực tính X20**: chương trình giả định có +24 V thì chân MCU xuống thấp. Nếu HMI hiện ngược, đổi `CHARGE_CONTACT_ACTIVE_HIGH` thành `true`.
- X20 dành cho tín hiệu **+24 V**. Nếu trạm sạc cho tiếp điểm khô hoặc NPN thì phải dùng X14.
- Dòng XSTAT nâng mức dùng đường truyền 115200 từ khoảng 27 % lên khoảng 33 % (tính, chưa đo).
- Bộ test HMI chạy đủ và đạt, nhưng tiến trình test bị sập lúc thoát. Lỗi này có từ bản trước; ứng dụng HMI thật thoát bình thường.
