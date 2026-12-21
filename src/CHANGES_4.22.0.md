# 4.22.0 — Khung giao tiếp thang máy phía robot (CHƯA có phần cứng, MẶC ĐỊNH TẮT)

Áp sau 4.21.0, vào `~/hiep_ros2/src`. Chỉ thêm tệp mới trong `agv_executive/agv_executive/elevator/`, không sửa tệp nào
đang chạy, không đổi hành vi robot.

* `elevator/link.py` — giao diện `ElevatorLink` + `PioElevatorLink` (bảng bit 8 vào / 8 ra ĐỀ XUẤT: xin chế độ robot,
  tầng 4 bit, giữ cửa, đã vào, đã ra / chế độ robot, tầng hiện tại, cửa mở hết, đang chạy, lỗi). Có thêm khung
  `ModbusElevatorLink`, `OpcUaElevatorLink` (TODO).
  Thang phải dùng **kênh PIO riêng**, không dùng chung bit TR_REQ/BUSY/COMPT của băng tải.
* `elevator/fallback.py` — máy trạng thái khi mất mạng trong cabin, đúng quy tắc đã chốt:
  * chỉ ra khi thang báo đúng tầng và cửa mở;
  * quá 120 s mà thang lỗi → đứng yên, báo ACS khi có mạng (E603);
  * quá 120 s mà thang không lỗi → tự về tầng dự phòng rồi ra cửa.
* `elevator/TODO.md` — các câu cần chốt và 7 việc code còn lại (kênh PIO trên PLC, nối vào executive thay cho huỷ E015,
  `params.elevator.fallback` từ ACS, kiểu thang `robot_pio`, `cabin_program`, OPC UA, thử thang thật).
* Test: `test/test_elevator_skeleton_422.py` (3 bài, chỉ kiểm logic).

Chưa kiểm chứng: toàn bộ, vì chưa có thang và kênh PIO. Bảng bit là đề xuất, phải đối chiếu tài liệu hãng thang.
