# Thang máy phía robot — việc còn lại (ghi lại 19/12/2026, làm tiếp khi có phần cứng)

Đã có: ACS điều phối thang (4.21: phiên thang, driver giả lập + Modbus TCP, SWITCH_MAP, lùi ra cabin).
4.22 chỉ thêm KHUNG phía robot: `link.py` (PIO / Modbus / OPC UA), `fallback.py` (mất mạng trong cabin).

## Cần chốt với anh Hiệp
- [ ] "Tự xuống tầng đầu" = tầng 1 (trệt) hay tầng robot vừa đi?
- [ ] PIO lắp ở đâu (cửa thang từng tầng / trong cabin), PLC xe còn bao nhiêu bit, hãng thang có bảng tín hiệu sẵn?
- [ ] Khách sạn: chế độ robot cấm người dùng thang, hay vẫn cho người đi chung (cần tín hiệu "cabin trống")?
- [ ] Nhiều thang một khu: ACS tự chọn thang rảnh/gần nhất?

## Việc code
1. Kênh PIO thang riêng trên PLC xe (firmware mega2560 + `mega2560_plc_bridge_node`): topic lệnh + trường đọc mới.
   Không dùng chung bit TR_REQ/BUSY/COMPT của băng tải.
2. Executive: khi ở bước RIDE mà mất ACS > 20 s -> giao cho `CabinFallback` thay vì huỷ order (E015).
   Khi có mạng lại: gửi `events` lên ACS (MQTT), ACS cập nhật phiên thang (STUCK/FAULT/đã về tầng dự phòng).
3. ACS (`acs_core/multifloor.py`): thêm `params.elevator.fallback` vào bước RIDE (tầng dự phòng, map, pose cabin, pose cửa).
4. Thang "điều khiển bởi robot" (PIO): ACS chỉ cấp quyền + theo dõi, mở khoá cả chặng thang ngay từ đầu;
   robot tự gọi tầng/giữ cửa qua `ElevatorLink`. Thêm `driver.type = "robot_pio"` trong site model.
5. `params.cabin_program`: khi vào cabin xong, chạy chương trình riêng (chương trình độc lập của HMI) — dùng sau.
6. Driver OPC UA (ACS và robot) theo tài liệu hãng.
7. Test với thang thật: thời gian chờ, cửa, mất Wi-Fi giữa chừng, thang lỗi khi robot đang trong cabin.
