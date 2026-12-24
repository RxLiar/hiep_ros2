"""4.22 — KHUNG giao tiếp robot ↔ thang máy (chưa có phần cứng; MẶC ĐỊNH TẮT, không ảnh hưởng chạy hiện tại).

Mục tiêu khi đủ phần cứng (đã chốt với anh Hiệp 19/12/2026):
  * Thang giao tiếp bằng PIO (quang/hồng ngoại/dây) giữa robot và thang, hoặc Modbus TCP / OPC UA với PLC thang.
    Làm PIO trước vì chỉ PIO còn chạy khi mất Wi-Fi trong cabin.
  * Có Wi-Fi trong cabin. Robot đã vào cabin thì chạy tiếp các bước trong thang dù mất mạng, chỉ ra khi thang báo
    ĐÚNG TẦNG + CỬA MỞ. Không có tín hiệu đó trong 120 s -> robot hỏi thang: thang lỗi -> chờ, báo ACS khi có mạng;
    thang không lỗi -> robot tự gọi về tầng dự phòng (CHỜ CHỐT: tầng 1 hay tầng vừa đi) rồi ra cửa và đứng chờ.
  * Mỗi chuyến một robot; nhiều thang ở nhiều vị trí, có mã + tên (đã có trong ACS 4.20/4.21).
  * Khi vào cabin gọi một "chương trình thang máy" riêng (params.cabin_program) — chỉ có chỗ gắn, dùng sau.

Cấu trúc:
  link.py      giao diện ElevatorLink + bản PIO (bảng bit đề xuất), Modbus TCP, OPC UA (khung, TODO)
  fallback.py  máy trạng thái "mất mạng trong cabin" (thuần Python, có test)
  TODO.md      danh sách việc còn lại để làm tiếp
"""
