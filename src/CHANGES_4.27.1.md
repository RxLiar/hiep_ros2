# CHANGES 4.27.1 — sửa báo lỗi "Route khớp model xe: băng tải [3, 4] không có trên model"

Overlay robot: `agv_4.27.1_route_model_fix.zip`. Chỉ có agv_hmi. Giải nén đè lên `~/hiep_ros2/src`, rồi chạy
`colcon build --packages-select agv_hmi`.

## Lỗi anh gặp: nguyên nhân

- Route có task băng tải ở **điểm 15** dùng băng tải **số 3 và 4**.
- Model xe đang áp dụng, "AGV-1800×700", chỉ khai báo **2** thiết bị chuyển hàng (BT1, BT2).
- Bước kiểm tra trước khi chạy (từ 4.25) chặn route lại, vì nếu chạy thì PLC sẽ nhận lệnh cho băng tải không có trên xe.
- Bước kiểm tra này **chặn đúng**. Điều sai là giao diện không giúp anh sửa.
- Nhiều khả năng route này tạo từ trước 4.24.1. Khi đó HMI luôn hiện 4 ô băng tải, không theo model.

## Lỗi giao diện đi kèm (đã sửa)

**Trước 4.27.1:**
- Mở task đó trong trình sửa, ô BT3 và BT4 bị **ẩn**, không ô nào được tích. Không thấy task đang dùng băng tải nào.
- Nếu bấm "Cập nhật task" lúc đó, HMI **tự đổi thầm** thành BT1. Lộ trình đổi nghĩa mà không báo.

**Từ 4.27.1:**
- Task dùng băng tải mà model không có: hiện dòng đỏ ghi rõ task dùng băng tải nào, model có những băng tải nào, và hai cách sửa.
- Không chọn băng tải nào mà bấm "Cập nhật task": báo lỗi và **không lưu**. Không còn tự đổi thành BT1.
- Thông báo lỗi khi chạy route ghi thêm số lỗi còn lại và cách sửa. Thông báo hiện 12 s.

## Cách xử lý route hiện tại

Tuỳ xe thật có mấy băng tải:

1. **Xe chỉ có 2 băng tải:**
   - Vào Lộ trình, mở route, chọn điểm 15, chọn task băng tải.
   - Tích BT1 hoặc BT2, bấm "Cập nhật task", rồi lưu route.
   - Làm tương tự cho các điểm khác nếu còn báo lỗi.
2. **Xe có 4 băng tải:**
   - Vào Cài đặt → Robot & An toàn → Thiết bị chuyển hàng.
   - Thêm BT3, BT4 (kèm hướng chuyển hàng) vào model, rồi áp dụng.
   - Route chạy được, không cần sửa route.

## Kiểm thử

- Test mới `test_route_model_4271.py` (2): báo băng tải thiếu, không tự đổi thành BT1, chuỗi lỗi khi kiểm tra route.
- agv_hmi: **164 passed**.
- Cây sạch (src gốc + 4.18 … 4.27.0 + 4.27.1): khớp từng file với bản làm việc; agv_hmi 163 passed, 1 skipped (trần agv_config với HOME trống, như các bản trước).

## Chưa kiểm chứng

- Em không đọc được file route trên máy anh. Em chưa biết route nào còn dùng BT3/BT4, cũng chưa biết xe thật có mấy băng tải.
