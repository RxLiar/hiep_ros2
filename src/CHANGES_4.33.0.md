# 4.33.0 — KEYA KYDAS4402A đúng tài liệu V2.3, vị trí lidar đúng xe (23/12/2026)

Cài sau 4.32.0. Chỉ có gói robot; ACS giữ 4.32.0.

## Lỗi tìm ra khi đối chiếu tài liệu
| Lỗi | Hậu quả | Đã sửa |
|---|---|---|
| Cấu hình để `rs485` nhưng node gửi khung của RS232 | Driver không trả lời, motor đứng yên, trong khi HMI báo bật motor thành công | Khung RS485 riêng (có ID và checksum); không bật được motor khi driver không trả lời |
| RS485 chỉ một bên được nói mỗi lúc, node gửi lệnh không chờ trả lời | Có thể đè lên câu trả lời, mất số đếm encoder | Xếp lượt lệnh và câu hỏi |
| Một motor báo lỗi, motor kia vẫn chạy | Xe quay ngoắt | Tắt cả hai motor, phải bấm bật lại. Hỏi lỗi 10 lần/s (trước: 5 s một lần) |
| Có dây lại sau khi mất truyền thông | Xe tự chạy tiếp | Chốt tắt, phải bấm bật lại |
| Cờ "motor đang tắt" bị coi là lỗi | HMI báo lỗi KEYA mỗi khi tắt motor | Bỏ cờ này; lỗi thật hiện bằng chữ VI/EN/KO, ví dụ "trái: quá dòng [7]" |
| Dòng điện hiện nhỏ đi 10 lần | Ngưỡng quá dòng không bao giờ tác dụng | 1 đơn vị = 1 A |
| `gear_ratio: 1.0` mặc định | Xe thật chạy và đo sai theo tỉ số hộp số | Chưa khai báo thì khoá motor |
| File `hardware.yaml` sinh ra nhưng không ai nạp | Đổi bánh xe, tốc độ trong model không tới driver | Launch tự nạp |
| `tbd_amra.yaml` ghi lidar ở giữa, góc 0° / 180° | Sai chỗ khi dùng chế độ 2 lidar riêng và trên hình ở HMI | Trước trái (0,9; 0,35; 45°), sau phải (−0,9; −0,35; −135°), có test so với URDF |

## Cài
```bash
cd ~/hiep_ros2/src && unzip -o ~/Downloads/agv_4.33.0_keya.zip
cd ~/hiep_ros2 && colcon build --symlink-install && source install/setup.bash
ros2 run agv_config agv_config generate TBD_AMR_01_RSA
```
Xem thử không cần động cơ: `ros2 launch agv_sim xe_gia.launch.py keya:=true` (node KEYA thật + driver giả, hộp số 1:10), rồi `ros2 run agv_sim check_drive`.

## Đấu dây driver (khuyên dùng RS485: có checksum, chịu nhiễu tốt hơn cạnh dây motor)
| Chân driver | Nối tới bộ chuyển USB-RS485 |
|---|---|
| 21 (485-A) | A |
| 22 (485-B) | B |
| 28 (S-GND) | GND |

RS232 thì dùng 23 (TX), 24 (RX), 28 (S-GND). Dây tín hiệu đi tách khỏi dây nguồn và dây U V W.
`/dev/keya_driver` đang gắn với chip CH340 (1a86:7523); bộ chuyển chip khác thì sửa udev theo `lsusb`.

## Cài đặt trong phần mềm KEYA (qua RS232), xong phải tắt nguồn bật lại
| Tham số (motor A / B) | Đặt | Vì sao |
|---|---|---|
| 0019 | 7 (RS485) hoặc 3 (RS232) | Sai thì driver bỏ qua lệnh |
| 0020 / 0050 | 1 | Điều khiển tốc độ |
| 0017, 0018 | 0, 1 | Hai motor độc lập; ID = 1 |
| 0002 / 0032 | 1500 | Phải bằng `rated_motor_rpm` |
| 0004 / 0034 | 2500 | Encoder 2500 xung |
| 0013 / 0043, 0030 / 0060 | 10 (1,0 s) | Dốc tăng / giảm của driver. Để dài (ví dụ 50 = 5 s) thì xe phanh chậm hơn phần mềm tính |
| 0024 | 20 V | Driver danh định 48 V. Ngưỡng thấp áp đặt cho 48 V thì pin 24 V không chạy được. Driver cần ít nhất 18 V |
| 0026 | 0 | Đảo chiều làm ở `left_reversed` / `right_reversed`, không làm ở cả hai chỗ |

Số cực (0001 / 0031) và các hệ số PI giữ theo nhà máy.

## Tỉ số truyền (bánh Ø 200 mm, motor 1500 rpm)
| Hộp số | 1:5 | 1:7 | 1:10 | 1:15 | 1:20 | 1:25 |
|---|---|---|---|---|---|---|
| Tốc độ tối đa (m/s) | 3,14 | 2,24 | 1,57 | 1,05 | 0,79 | 0,63 |
| Lực kéo định mức hai bánh, hiệu suất 90 % (N) | 230 | 320 | 460 | 690 | 920 | 1150 |

Muốn chạy 0,8 m/s cần từ 1:19 trở xuống; muốn 2 m/s cần 1:7. Từ 1:20 trở lên `agv_config` sẽ từ chối vì không đạt 0,8 m/s.
Mô-men định mức lấy 2,55 N·m theo trang KEYA cho KY80AS0204-15; tem motor của anh (KY80ACS0204-15) có thể khác.
Driver 20 A định mức, 40 A đỉnh: chỉ kéo được khoảng 2 lần mô-men định mức trong thời gian ngắn.

## Thử trên bàn, theo thứ tự (tắt node KEYA trước)
1. Kê bánh khỏi đất, E-stop trong tầm tay.
2. `ros2 run hiep_robot2 keya_check` — chỉ đọc, motor không quay: điện áp, nhiệt độ, lỗi, encoder.
3. `ros2 run hiep_robot2 keya_check --ti-so` — quay tay bánh một vòng, công cụ tính ra tỉ số truyền.
4. `ros2 run hiep_robot2 keya_check --quay 3` — quay từng motor 2 s. Motor rung, kêu hoặc nóng mà không quay: tắt nguồn ngay, sai thứ tự pha U V W có thể cháy motor.
5. Điền `gear_ratio`, `left_reversed`, `right_reversed` ở mục `drive` trong `agv_config/config/models/tbd_amra.yaml`, rồi generate lại.
6. Bật motor trên HMI, lái tay MANUAL chậm, vẫn kê bánh. Sau đó mới thả xuống đất.

## Cần biết
- **Đứt dây truyền thông hoặc máy tính treo: xe chạy tiếp gần 1 m ở 0,8 m/s** (đo với driver giả). Watchdog của driver là 1 s và tài liệu không có tham số để rút ngắn. E-stop, bumper và lidar an toàn phải cắt nguồn driver bằng phần cứng, không dựa vào phần mềm.
- Tài liệu không giải thích đuôi `-T` của KYDAS4402A-T. Hỏi KEYA: bản này có RS485 và dùng đúng khung của tài liệu V2.3 không.
- Vị trí lidar 0,9 / 0,35 m là góc thân xe trong mô hình; khi lắp xong cần đo lại tâm lidar tới mm và sửa cả URDF lẫn `tbd_amra.yaml`.

## Đã kiểm
- Khung lệnh so với các ví dụ in trong tài liệu (trang 36–46): khớp.
- Node cũ với driver giả RS485: motor đứng yên. Node mới: chạy đúng cả RS485 (kể cả bộ chuyển dội lệnh) và RS232, không đè bus.
- Cây sạch (mã 4.32.0 + gói này), Nav2 + docking + node KEYA qua driver giả: 7/7 bài; cập băng tải ngang 0,0 cm, dọc tối đa 1,5 cm, góc tối đa 0,27°.
- Gây lỗi motor và đứt dây giữa đường: tắt cả hai motor, không tự chạy lại khi hết lỗi.
- Test: KEYA protocol 5, driver giả 3, HMI 145: đạt. `agv_config` 33 đạt, 2 lỗi cũ từ trước.

## Chưa kiểm
Driver, motor, encoder và lidar thật. Driver giả viết theo tài liệu, nên chỗ nào tài liệu sai hoặc bản `-T` khác thì chỉ thấy được khi có hàng.
