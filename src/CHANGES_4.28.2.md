# CHANGES 4.28.2 — PLC Mega2560 nói chuyện qua cổng RS232 (Serial1)

## Nguyên nhân mất kết nối
Bo IOTPLC-A02 có hai cổng nối tiếp cho PC robot:
- **RS232** trên **Serial1** (RXD = D19, TXD = D18) — cổng cáp DB9 đang dùng trên xe.
- **RS485** trên **Serial2** (RXD = D17, TXD = D16).

Firmware 0.6.0 (và bộ kiểm tra v1.0–v1.1) chỉ mở Serial2. Vì vậy cáp RS232 không nhận được gì ở cả hai chiều.

## Thay đổi
- `hiep_robot2/firmware/mega2560_plc/mega2560_plc.ino` → **fw 0.6.1**.
  - Thêm `AGV_LINK_PORT`: `1` = RS232 Serial1 (mặc định), `2` = RS485 Serial2 như cũ.
  - Giao thức **không đổi** (vẫn 0.6.0, CRC-8). Dòng `ID` báo `0.6.1`.
  - Dòng khởi động trên USB in tên cổng đang dùng.
  - Firmware không dùng D18/D19 cho việc khác.
- `hiep_robot2/udev/99-tbd-amra.rules`: thêm cáp **Prolific PL2303 067b:23a3** → `/dev/agv_plc_rs232`. Giữ nguyên dòng FTDI.
- Bộ kiểm tra `plc_link_test_v1.2`: sketch chẩn đoán **diag-1.2** dùng Serial1; chữ hướng dẫn sửa theo D18/D19.

## Cài lên xe
1. Nạp `mega2560_plc.ino` bằng Arduino IDE (Board: Arduino Mega 2560).
2. Chép quy tắc udev:
   `sudo cp 99-tbd-amra.rules /etc/udev/rules.d/ && sudo udevadm control --reload && sudo udevadm trigger`
3. Kiểm: `ls -l /dev/agv_plc_rs232` phải trỏ tới `ttyUSB0`.
4. Chạy `python3 plc_link_test.py --auto`.

## Đã kiểm / chưa kiểm
- Đã kiểm:
  - Biên dịch sạch bằng avr-gcc 7.3 + ArduinoCore-avr: fw 16 118 B flash; diag 11 730 B flash.
  - Bảng ký hiệu xác nhận chỉ Serial1 được dùng.
  - Chạy giả lập trên PC qua cổng serial ảo: firmware 7/7 PASS, sketch chẩn đoán 7/7 PASS.
  - Test giao thức firmware: ALL OK.
- **Chưa kiểm trên bo thật.**
- **Chưa kiểm** quy tắc udev mới trên máy robot.
- Nếu xe sau này dùng RS485: firmware vẫn không điều khiển chân DE/RE (đã nêu trong PLC_MEGA2560_REVIEW).
- Có thêm cáp PL2303 thứ hai cùng 067b:23a3 thì hai cáp sẽ tranh tên → khi đó phải thêm `ATTRS{serial}=="DQEGb2A7N11"`.
