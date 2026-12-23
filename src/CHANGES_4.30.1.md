# CHANGES 4.30.1 — Đọc pin Tabos qua RS232

Cài sau 4.30.0. Quyết định 22/12/2026: đọc pin bằng **RS232**, không dùng CAN.

## Cài
```
colcon build --packages-select agv_bms_can agv_hmi
```

## Thay đổi
- `bms_can.yaml`: mặc định `transport: serial`, cổng `/dev/agv_bms`, 19200 8N1. Muốn quay lại CAN: `transport: can`.
- `dat_ten_cong_pin.py` (mới): tạo tên cố định `/dev/agv_bms` cho cáp của pin.

## Vì sao cần đặt tên cổng
`99-tbd-amra.rules` đặt mọi cáp FTDI 0403:6001 và PL2303 067b:23a3 thành `agv_plc_rs232`, mọi CH340 thành `keya_driver`. Cắm thêm cáp cho pin thì hai cáp tranh cùng một tên: lệnh PLC có thể đi vào pin, hoặc lệnh động cơ đi sai cổng. File `99-z-agv-bms.rules` thay hẳn tên của cáp pin.

## Đấu dây
Cổng **SERIAL** (DB9 đực, phía dưới) của pin. Dây cái–cái 3 sợi: PC 3 → pin 2, PC 2 → pin 3, PC 5 → pin 5. **Không nối chân 1 (ra 5 V).**
Công tắc: COMM. ON/OFF hai cái trái ON; SERIAL TYPE PIN 1 ON (RS232); COMM. IP = 0; phích xanh nối chân 1–2.

## Đã kiểm / chưa kiểm
- Đã kiểm: test với sysfs giả (cáp có sê-ri riêng, không sê-ri, trùng sê-ri); toàn bộ đọc pin qua cổng serial ảo.
- **Chưa kiểm:** file udev trên máy thật, pin thật, colcon.
