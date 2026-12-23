# CHANGES 4.28.1 — rà luồng điểm lộ trình; qua giao lộ không dừng theo làn; bộ kiểm tra PLC RS232

Có hai gói:
- **`agv_4.28.1_junction_lane.zip`** — bản vá robot (agv_executive + agv_hmi). Giải nén đè lên `~/hiep_ros2/src`, rồi chạy:
  ```
  colcon build --packages-select agv_executive agv_hmi
  ```
- **`plc_link_test_v1.0.zip`** — bộ kiểm tra kết nối PLC Mega2560 qua RS232: sketch chẩn đoán `.ino` + `.hex`, `plc_link_test.py`, README. Không đụng tới mã robot.

---

## 1. Bộ kiểm tra PLC IO Mega2560 qua RS232

Xem README trong gói. Tóm tắt:

**`plc_diag_mega2560.ino`** — sketch **nạp tạm** để kiểm. Dùng cùng khung CRC-8 và sơ đồ chân với firmware chạy xe v0.6.0. Các lệnh:

| Lệnh | Dùng để |
|---|---|
| PING / ECHO | Độ trễ, toàn vẹn dữ liệu |
| INFO | Nguyên nhân reset, số lỗi CRC phía bo, thời gian vòng lặp |
| IN | Đọc X0–X15 |
| OUT | Bật từng Y0–Y19, **tự tắt sau 3 s** |
| PWM | D10, D11, D44, D45, D46 |
| WDT | Cố ý treo để thử watchdog / bootloader |

**`plc_link_test.py`** — chạy trên PC Linux, chỉ cần pyserial. Tự tìm cổng và tự nhận firmware đang nạp (chẩn đoán hay v0.6.0). Có menu tương tác hoặc chạy `--auto`. Báo cáo PASS / FAIL / WARN ra JSON và log từng khung tin.
- Thử từng đầu vào có hướng dẫn; **cảnh báo khi một đầu vào khác đổi theo** (dấu hiệu chập dây).
- Thử từng đầu ra có xác nhận của người kiểm.
- Kiểm giao thức firmware thật: DISCOVER, POLL 10 Hz, CRC, gửi trùng, số thứ tự cũ, mất kết nối 2 s.
- Thử băng tải và đèn có xác nhận.

**Đã kiểm (không có bo thật):**
- Sketch biên dịch sạch cho ATmega2560: 11 KB flash, 1.3 KB RAM.
- Cả hai firmware được dịch chạy trên PC theo thời gian thực, nối với `plc_link_test.py` qua cổng serial giả (pty):
  - chế độ tự động: **7/7 PASS** với mỗi firmware;
  - thử đầu vào: phát hiện đúng, cảnh báo đúng khi giả lập chập dây;
  - thử băng tải: dừng đúng cảm biến;
  - giả lập watchdog: bo tự khởi động lại.

## 2. Luồng điểm lộ trình — kết quả rà soát

Em kiểm cả luồng, bằng test dựng lộ trình giống của anh: giao lộ B → giao lộ D → kho D → D → giao lộ E → kho C → E → D → B.

**Phần ĐÚNG, không đổi:**
- Bấm vào nút cũ trên map tạo **lượt ghé lại** cùng nút (cùng toạ độ, không tạo điểm mới).
- Task là của từng lượt ghé.
- Lưu / nạp route giữ đủ: toạ độ, nút, loại, task, hướng, cờ dừng, tên.
- Order có **đủ mọi lượt ghé** (9/9), kể cả các giao lộ cũ trên đường về.
- Hướng tự động lượt đi / lượt về tính đúng.

**Nguyên nhân "bật qua giao lộ thì AMR không về các giao lộ cũ":**
1. Kiểu "cua sớm" (4.27.2) **gửi goal kế tiếp khi còn cách giao lộ 0.6–2.5 m**, rồi để planner Nav2 **tự tìm đường thẳng** tới điểm sau.
   - Ở vùng trống, đường đó cắt chéo, cách giao lộ nhiều mét. Xe trông như bỏ qua giao lộ.
   - Điều này đặc biệt dễ thấy ở lượt về, như 10 → 11 → 12 trong ảnh của anh.
   - Đây là lỗi thiết kế của kiểu cua sớm, không phải dữ liệu route bị sai.
2. **Hướng cố định** anh đặt tại giao lộ **bị bỏ qua** khi bật cua sớm. Xe không tới tâm giao lộ thì không thể quay đúng hướng đó.

**Sửa:**
- **Điểm có hướng cố định luôn dừng tại tâm và quay đúng hướng đó** (`stops_at`).
- **"Qua giao lộ không dừng" chỉ còn dùng khi đi theo làn**, và làm theo cách mới:
  - Executive nối các giao lộ liên tiếp thành **một đường liền**: làn thẳng, **bo cung bán kính 0.5 m tại mỗi giao lộ**.
  - Gửi một lần qua `follow_path`.
  - Xe đi đúng làn vào giao lộ, cua sát tâm (đường bo cách tâm 0.21 m), rồi đi đúng làn mới.
  - Bước giao lộ được tính xong khi xe đã qua góc. Tiến độ trên HMI / ACS vẫn đúng từng điểm.
  - Trước giao lộ, executive gửi `/speed_limit` tuyệt đối để xe **giảm về "tốc độ qua giao lộ"** (mặc định 0.3 m/s, chỉnh ở Lộ trình → ⚙ Cài đặt), qua xong thì trả giới hạn cũ.
  - Quay đầu (rẽ > 150°) không bo được: xe dừng tại tâm và quay.
  - Gặp vật cản giữa chuỗi: dừng chờ như 4.28.0. Thử lại thì dựng chuỗi từ bước hiện tại. Tạm dừng thì bỏ giới hạn tốc độ.
- **Không đi theo làn, hoặc dùng bộ chạy dự phòng:** **không cua sớm nữa**. Mọi giao lộ là tới tâm rồi quay (như 4.27.3).
  - Ô "Qua giao lộ không dừng" bị khoá khi tắt đi theo làn.
  - Order từ ACS không có `params.lane` mà vẫn ghi `pass_through` thì vẫn dùng kiểu cũ, chỉ khi `lane_follow_default:=false`.

### Giới hạn vật lý cần biết (mô phỏng RPP)

Với bộ điều khiển RPP hiện tại (`min_lookahead_dist` = 0.5 m), xe vi sai **qua giao lộ 90° mà không dừng sẽ luôn cắt góc khoảng 0.5 m**, kể cả rất chậm. Ở 1 m/s khoảng 0.6 m, ở 2 m/s khoảng 1 m.
- Vì vậy executive giảm tốc trước giao lộ.
- Cần đúng tâm giao lộ (sai số 8 cm) thì **tắt "Qua giao lộ không dừng"**: xe dừng ở tâm, quay tại chỗ, rồi đi tiếp. Đây là mặc định.

## Tham số mới của executive

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `lane_junction_fillet_m` | 0.5 | Bán kính bo tại giao lộ |
| `lane_corner_speed_mps` | 0.3 | Tốc độ qua giao lộ (bước có `corner_speed_mps` thì dùng giá trị của bước) |
| `lane_corner_decel_mps2` | 0.3 | Giảm tốc trước giao lộ |

## Kiểm thử

- **agv_hmi:**
  - `test_route_flow_4281.py` (4): ghé lại nút cũ, lưu / nạp, order đủ lượt, chỉ qua giao lộ khi theo làn, hướng cố định thì dừng, hướng tự động lượt về.
  - Sửa test 4.27.2 / 4.28 theo hành vi mới.
  - Kết quả: **177 passed**.
- **agv_executive:**
  - `test_lane_chain_4281.py` (4): một goal liền qua giao lộ; lượt về qua sát giao lộ cũ; giảm tốc rồi trả giới hạn; vẫn hoàn tất khi không kịp nhận biết đã qua góc; quay đầu thì cắt chuỗi; vật cản giữa chuỗi thì chờ và dựng lại từ bước hiện tại; tạm dừng bỏ giới hạn.
  - Các test cua sớm cũ nay ghi rõ `lane: false`.
  - Kết quả: **119 passed**.
- Cây sạch (src gốc + 4.18 … 4.28.0 + 4.28.1): khớp từng file; agv_hmi 176 passed, 1 skipped (như các bản trước); agv_executive 119 passed.

## Chưa kiểm chứng (nói thẳng)

- **Chưa chạy trên xe, chưa chạy Nav2 thật**; chưa chạy với bo PLC thật.
- **Cần thấy trên xe:**
  - controller_server có nhận `/speed_limit` tuyệt đối khi đang chạy `follow_path` không. Theo tài liệu Jazzy là có.
  - RPP bám đường bo tới đâu.
- **Phát hiện chưa sửa:** executive đã có một giới hạn tốc độ theo % (chế độ tự chủ, pin yếu) trên cùng topic. Qua giao lộ xong, executive gửi lại giá trị % đang có. Em chưa kiểm hai tính năng này chạy cùng lúc trên xe.
