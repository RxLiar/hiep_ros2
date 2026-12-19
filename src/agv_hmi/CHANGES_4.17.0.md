# 4.17.0 — AGV tự về trạm sạc khi pin yếu (agv_executive + agv_hmi)

## Trước đây
Chỉ có cảnh báo E301 (≤20%) và E302 (≤10%, chặn AUTO). Không có gì tự gửi `GO_CHARGE`; `GO_CHARGE` đi tới `charger_x/y` cố định;
`CHARGE_START` chỉ đặt trạng thái CHARGING (không kiểm tra tiếp xúc, không biết đầy, không quay lại làm việc).

## Cách hoạt động (robot tự quyết, không cần HMI/ACS đang chạy)
Lõi `agv_executive/charge_core.py` (thuần Python, có test) nằm trong executive, đọc `/agv/battery`.

| Tình huống | Hành động |
|---|---|
| pin ≤ **ngưỡng bắt đầu** (mặc định 25%), robot rảnh | tạo order về trạm sạc gần nhất |
| pin ≤ ngưỡng bắt đầu, đang có nhiệm vụ | theo cài đặt **Nhiệm vụ đang dở** (bên dưới) |
| pin ≤ **ngưỡng khẩn cấp** (mặc định 12%) | bỏ nhiệm vụ ngay (kể cả đang giữa đường), **giảm tốc 50%**, đi thẳng về sạc |
| vào trạm | xác nhận đang sạc bằng **tín hiệu tiếp xúc PLC** (nếu cấu hình) **hoặc dòng sạc BMS** > 0.5 A |
| không thấy sạc sau 30 s / mất tiếp xúc quá 10 s | đậu lại, tối đa 3 lần; quá số lần ⇒ trạng thái **FAULT** + báo lỗi, chờ người xử lý (nút «Thử lại») |
| pin ≥ **ngưỡng đầy** (mặc định 90%) | kết thúc phiên sạc, rồi theo cài đặt **Sau khi sạc đầy** |

### Ba cài đặt trong HMI (Cài đặt → "Tự về sạc khi pin yếu", chỉ Kỹ sư sửa được; Operator xem)
1. **Ba ngưỡng pin**: bắt đầu về sạc / khẩn cấp / đầy. HMI tự chỉnh nếu vô lý (khẩn cấp < bắt đầu < đầy−5%) và **cảnh báo nếu khẩn cấp < 10%**
   (thấp hơn mức nguy kịch E302 ⇒ robot có thể bị chặn AUTO trước khi kịp về).
2. **Nhiệm vụ đang dở khi pin yếu**: *hoàn tất điểm hiện tại rồi bỏ phần còn lại* (bỏ ở ranh giới waypoint, không bỏ giữa nâng/hạ/băng tải)
   hoặc *chạy hết cả lộ trình rồi mới về sạc*.
3. **Sau khi sạc đầy**: *tự chạy lại phần đã bỏ* (từ điểm kế tiếp; nếu khẩn cấp thì từ bước đang dở) hoặc *về trạng thái rảnh chờ lệnh*.

Bấm **Áp dụng cho robot** ⇒ HMI gửi `/agv/charge/config` (latched) ⇒ executive kiểm tra lại, **lưu đĩa** (`state_dir/flags.json`) ⇒ khởi động lại
robot không cần HMI vẫn đúng cấu hình. HMI cũng nhớ cấu hình và gửi lại khi mở.

### Tín hiệu tiếp xúc trạm sạc (PLC IO Mega2560)
HMI đã đọc `/agv/plc/io_state` (`PlcIoState`). Trong khung "Tín hiệu tiếp xúc" chọn **nguồn** (không dùng / `sensor_mask` bit 0–15 / `pio_in_mask` bit 0–7),
**bit số** và **mức tích cực**. Có ô hiển thị **từng bit PLC theo thời gian thực** (bit được chọn có viền vàng) và đèn "ĐÃ TIẾP XÚC" để đối chiếu khi đấu dây.
Executive đọc cùng topic đó để quyết định (PLC offline/quá 3 s không cập nhật ⇒ coi như không có tín hiệu, quay về dùng dòng BMS).

> **Cần làm bên firmware (tôi KHÔNG sửa firmware):** `mega2560_plc.ino` / `plc_io_protocol.py` hiện **chưa có đầu vào riêng cho tiếp xúc trạm sạc**.
> Cần đấu dây tiếp điểm vào một chân rảnh và đưa lên một bit rảnh của `sensor_mask` (bit 8–15) — hoặc `pio_in` bit 5–7 — rồi chọn đúng bit ở HMI.
> Cho tới lúc đó để nguồn = "Không dùng": robot xác nhận sạc bằng dòng BMS (`/agv/battery.current` dương = sạc, theo `current_sign` của `agv_bms_can`).

### Trạm sạc
Lấy từ trang **Trạm** (loại «Sạc») của bản đồ đang dùng; HMI gửi `/agv/charge/stations` (latched) và executive lưu đĩa. Robot chọn trạm **gần nhất** theo vị trí
`/amcl_pose` (không có vị trí thì dùng điểm đến gần nhất đã biết). Không có trạm nào ⇒ **không tự đi** (báo "chưa có trạm sạc"); muốn dùng điểm cố định
`charger_x/y` thì đặt param `charger_fallback:=true`. `GO_CHARGE` từ ACS/HMI nay nhận thêm `station_id` hoặc `pose` trong params.

### Giao diện
* Dải banner dưới banner quyền điều phối: *đang chờ hết điểm / đang về sạc (khẩn cấp: đỏ) / đang sạc xx% (đầy ở 90%) / không vào sạc được / pin thấp nhưng không ở AUTO / chưa có trạm sạc*,
  kèm nút **Huỷ** (dừng tự về sạc cho tới khi pin hồi hoặc có sạc thật) và **Thử lại**. Toast khi đổi trạng thái; FAULT tạo alarm.
* Executive không còn báo >10 s ⇒ banner tự ẩn (không hiện số liệu cũ).

## Hành vi cần biết
* Đang về sạc/đang sạc ⇒ executive **từ chối order mới** (ack `charging: …`) để ACS biết robot bận; muốn làm việc ngay thì bấm **Huỷ** trên banner. `GO_CHARGE` vẫn nhận.
* Order do ACS giao bị bỏ ⇒ ghi `CANCELLED` với `detail = battery_low: …`; **không tự chạy lại** (ACS tự giao lại, đúng nguyên tắc ACS điều phối). Order HMI chạy lại với id `<id>-Rxxxx`.
* Chương trình tự chủ (mất ACS): được **gác** khi đi sạc; `resume` ⇒ tự chạy lại sau khi đầy, `idle` ⇒ không tự chạy lại (kể cả failover) cho tới khi bấm Start / có chương trình mới / ACS giành lại quyền.
* Cần robot ở **AUTO** (executive không ép đổi chế độ): MANUAL/ESTOP ⇒ chỉ báo.
* Mất dữ liệu pin (>10 s) ⇒ coi như không biết, **không** tự ra quyết định; đang sạc mà mất dữ liệu ⇒ không biết khi nào đầy (người dùng bấm Huỷ).

## Giao diện ROS mới (không đổi topic/msg cũ)
| Topic | Kiểu | Hướng |
|---|---|---|
| `/agv/charge/config` | String JSON, latched | HMI → executive |
| `/agv/charge/stations` | String JSON, latched | HMI → executive |
| `/agv/charge/ctl` | `{"cmd":"cancel"\|"reset"\|"release"}` | HMI → executive |
| `/agv/charge/status` | String JSON, latched | executive → HMI (và có thể cho cầu MQTT/ACS) |
Executive subscribe thêm (không bắt buộc, thiếu gói thì suy giảm nhẹ): `/agv/battery` (BatteryState, 0..1), `/amcl_pose`, `/agv/plc/io_state`.
Param mới: `battery_topic`, `pose_topic`, `plc_io_topic`, `battery_stale_s`, `plc_stale_s`, `charger_fallback`.

## Tệp
**agv_executive:** `agv_executive/charge_core.py` (mới), `executive_node.py` (hook nhỏ: `_accept_order` nguồn "CHARGE", `_tick`, `CANCEL`, `GO_CHARGE`, `_start_standalone`), `test/mock_exec_ros.py` (thêm msg giả).
**agv_hmi:** `core/charge_cfg.py`, `ui/charge_settings.py`, `ui/charge_banner.py`, `ui/charge_i18n.py` (mới); `ui/main_window.py`, `ui/settings_page.py`, `ros/ros_node.py`, `main.py`, `core/prefs.py` (nối vào).
Không đổi: `agv_interfaces`, `agv_comm_mqtt`, `agv_fleet`, firmware, `agv_diagnostics`, `agv_bms_can`.

## Kiểm thử đã chạy
`agv_executive`: 91 test (34 lõi sạc + 26 executive-với-rclpy-giả + 31 cũ). `agv_hmi`: `test_charge_hmi` 17 (lõi cấu hình, **so khớp 300 cấu hình ngẫu nhiên với lõi executive**, hộp Cài đặt, banner, và **đầu-cuối MainWindow thật ↔ ExecutiveNode thật**:
áp dụng cấu hình → robot nhận → pin tụt → banner → huỷ → thử lại; tín hiệu PLC). Các test 4.13–4.16 vẫn đạt (waypoint 9, route_unify 9, exec_e2e 9, exec_pure 9, fleet 37…).

## Giới hạn nói thẳng
* **Chưa chạy trên robot/Nav2/BMS/PLC thật**; kiểm bằng rclpy giả. Việc tới đúng trạm (docking chính xác), chiều dòng BMS và độ trễ `/agv/battery` cần thử trên xe.
* Chưa có tín hiệu tiếp xúc thật (firmware, xem trên). Tiếp xúc chỉ **xác nhận** sạc; chưa tự điều khiển rơ-le/relay sạc.
* **Nhiều robot / nhiều trạm**: robot chỉ chọn trạm gần nhất, **chưa biết trạm đang bị robot khác chiếm** (xếp hàng, giữ trạm = việc của ACS, làm sau). Hiện chưa có gì chống 2 xe cùng đi tới 1 trạm.
* Nhiệm vụ HMI chạy lại sau khi sạc được **giám sát như order ngoài** (HMI chưa gắn lại tô màu tiến độ trên trang Lộ trình cho order `-R`).
* Cầu MQTT chưa chuyển tiếp `/agv/charge/status` lên ACS (ACS vẫn thấy `MissionState` loại CHARGE và order bị CANCELLED `battery_low`); thêm sau khi chốt định dạng với ACS.
* Khởi động lại executive giữa chừng: phần nhiệm vụ đã bỏ (chờ chạy lại) **không** được lưu đĩa; order sạc đang dở khôi phục ở PAUSED như mọi order (chờ RESUME).
* Ngưỡng 12% chỉ cách E302 (10%) 2%: nếu trạm sạc xa, nên tăng ngưỡng khẩn cấp/bắt đầu.
