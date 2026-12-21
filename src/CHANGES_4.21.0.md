# 4.21.0 — Điều phối robot qua thang máy (mỗi sàn một map)

Áp **sau 4.20.0**. Hai overlay:
* `tbd_amra_platform_4.21.0_elevator.zip` → `~/tbd_amra_platform`
* `agv_4.21.0_elevator.zip` → `~/hiep_ros2/src` (chỉ gói `agv_executive`; build lại: `colcon build --packages-select agv_executive`)

## Cách hiểu đã chốt
* **Mỗi sàn là một map.** Toà nhà nhiều tầng = nhiều map. Tầng nào dùng map nào: khai ở *Khu & tầng & thang máy* (4.20).
* Nút **"Cửa thang máy"** vẽ trên HMI robot ở **từng tầng** (loại điểm `elevator` từ 4.19), đề xuất lên ACS và phát hành
  đồ thị. Trong thiết lập thang, mỗi tầng dừng chọn nút cửa của tầng đó.
* **ACS điều khiển thang** qua mạng: driver *giả lập* (để chạy thử) hoặc **Modbus TCP** (bảng thanh ghi cấu hình được).
  ACS không đụng mạch an toàn của thang, chỉ gọi tầng / giữ cửa / bật chế độ robot qua cổng giao tiếp của hãng.
* **Một robot một chuyến** (thang giữ riêng). **Một cửa:** robot tiến vào, lùi ra.
* Robot chỉ được **vào** khi thang đã ở tầng đi và cửa MỞ. Chỉ được **đổi map và ra** khi thang đã ở tầng đến, đứng yên và
  cửa MỞ. Chờ quá **120 s** ở bất kỳ pha nào thì dừng và báo lỗi.

## Luồng một order qua thang
```
... NAVIGATE tới cửa tầng 1
NAVIGATE vào cabin            (khoá)  ← ACS mở khi thang ở tầng 1 + cửa MỞ, ACS giữ cửa
SWITCH_MAP map tầng 2         (khoá)  ← ACS mở khi thang ở tầng 2 + đứng yên + cửa MỞ, ACS giữ cửa
NAVIGATE lùi ra cửa tầng 2    (khoá)  ← mở cùng lúc với SWITCH_MAP
... NAVIGATE trên map tầng 2  (mở dần theo khoá đường)
```
Pha thang trên ACS: **rảnh → đang gọi → robot đang vào → đang chở → robot đang ra → rảnh**. ACS gọi thang trước khi robot
tới cửa, để thang chờ sẵn. Nếu robot được giữ thang mà chưa tới cửa trong khi robot khác đã đứng ở cửa, ACS **nhường lượt**
cho robot đang đứng ở cửa (tránh hai robot kẹt nhau ở cửa thang).

**Sự cố:**
* Quá 120 s → **LỖI (E601)**: không mở thêm bước nào.
* Order bị huỷ hoặc hỏng **khi robot đã vào cabin** → **E602**: ACS giữ thang, không tự đóng cửa hay chạy thang.
* Cả hai trường hợp: người vận hành kiểm tra tận nơi rồi bấm **"Trả thang"** (màn *Bản đồ theo tầng* hoặc
  `POST /api/v1/elevators/{id}/release`).
* Order dừng khi robot **chưa** vào cabin → ACS trả thang ngay.

## Phía robot (`agv_executive`)
* **Bước mới `SWITCH_MAP`** (`map_switch_core.py`, test được không cần ROS), làm theo thứ tự:
  1. Gọi `/map_server/load_map` với `~/.agv_hmi/fleet_maps/<map_id>/active.yaml` (kho map đồng bộ từ ACS ở 4.18), rồi tới thư viện `~/maps`.
  2. Đặt `/initialpose` = vị trí cabin trên map mới.
  3. Phát `/fleet/map_context`, để HMI, Fleet và cầu MQTT biết map mới.
  4. Gọi `/request_nomotion_update` mỗi 0,5 s.
  5. Xong khi `/amcl_pose` ≤ 0,5 m và ≤ 0,35 rad so với vị trí đặt, hiệp phương sai ≤ 0,1.
  * Lỗi **E030**: không có map hoặc nạp lỗi. Lỗi **E031**: quá 15 s chưa định vị.
* **Lùi ra khỏi cabin:** bước `NAVIGATE` có `params.reverse` dùng Nav2 behavior `backup` (lùi `backup_m` mét, 0,10 m/s).
* **Khi đang ở thang** (đã bắt đầu vào, đang chở, đang ra):
  * không bỏ order để đi sạc;
  * từ chối GO_HOME/GO_CHARGE (`in_elevator`).
  Toạ độ home và sạc có thể thuộc map tầng khác.
* Tham số mới: `fleet_map_root`, `map_library_dir`, `load_map_service`, `nomotion_service`, `map_switch_timeout_s`,
  `backup_action`, `backup_speed`. `package.xml` thêm `std_srvs`.
* Thiếu gói `nav2_msgs.srv`/`std_srvs`: bước tương ứng báo lỗi rõ ràng, executive vẫn chạy.

## Phía ACS
* `acs_traffic_control/elevator_driver.py`: SimElevator, ModbusTcpElevator (client Modbus TCP tự viết, FC3/FC6, không
  thêm thư viện), NullElevator.
  * Modbus mặc định ghi: `reg_call=0`, `reg_hold=1`, `reg_agv=2`.
  * Modbus mặc định đọc: `reg_floor=10`, `reg_door=11` (0 đóng / 1 đang mở / 2 mở / 3 đang đóng), `reg_status=12`
    (bit0 đang chạy, bit1 lỗi, bit2 chế độ robot).
* `acs_core/elevator_session.py`: phiên thang, hàng chờ, nhường lượt, thời hạn, FAULT/STUCK, trả thang.
* `acs_core/multifloor.py`: tìm thang nối hai map, sinh 3 bước qua thang, **HorizonKeeper** mở dần bước theo khoá đường
  của chặng hiện tại.
* `fleet_engine.py`:
  * `build_steps` lập lộ trình qua thang; không có thang nối thì order đứng hàng chờ, `plan_error` ghi lý do.
  * Mỗi vòng điều phối thang và mở horizon; order có bước vừa mở thì gửi lại cho robot.
  * Chế độ DEMO tôn trọng bước thang còn khoá.
* `main.py`: `GET /api/v1/elevators`, `POST /api/v1/elevators/{id}/release`; snapshot thêm `elevators`, `elevator_events`.
* UI (`floors.js`, tablet `www` đồng bộ):
  * thẻ thang hiện pha, robot đang giữ, hàng chờ, lỗi và nút **Trả thang** (ẩn ở bản web chỉ xem);
  * thiết lập thang nhập được toạ độ cabin từng tầng (để 0,0 thì tự tính = nút cửa + nửa sâu cabin + 0,5 m theo hướng nút cửa).
* `config`: `ACS_ELEVATOR_TIMEOUT_S=120`, `ACS_HORIZON_KEEPER=true`.
* Tài liệu: `shared_contracts/mqtt_v1/ELEVATOR_v1.md`; `order.schema.json` thêm `SWITCH_MAP`.
* devtools: `run_lift_demo_421.py`, `ui_check_421.py`.

## Lỗi cũ tìm ra và đã sửa
**Trước 4.21, ACS ở chế độ thật không bao giờ mở thêm bước sau cửa sổ khoá đường ban đầu.** `request_window` chỉ chạy
một lần khi giao order; chỉ chế độ DEMO tự mở. Hậu quả: order dài hơn vài nút đứng chờ mãi ("waiting ACS horizon lock")
rồi bị huỷ khi mất ACS. Order qua thang không thể chạy nếu không sửa, nên 4.21 thêm HorizonKeeper. Tắt bằng
`ACS_HORIZON_KEEPER=false` nếu cần so sánh.

## Kiểm thử đã chạy
* ACS: `tests/test_elevator_421.py` 9 bài:
  * driver giả lập; Modbus TCP với server Modbus giả qua socket thật, kể cả khi server tắt;
  * tìm thang, vị trí cabin, 1→2 và 1→3, không có thang;
  * HorizonKeeper;
  * trong engine: robot giả đi 1→2;
  * hai robot thay phiên, có tình huống kẹt ở cửa đã sửa bằng nhường lượt;
  * thang hỏng → E601; huỷ trong cabin → STUCK/E602; API.
  * Cả thư mục: **61 đạt**.
* Robot: `test_map_switch_421.py` 6 bài (schema, lõi đổi map, executive sim chạy hết chuyến thang, chặn GO_HOME, thiếu map
  → E030). `agv_executive` **96 đạt**, `agv_comm_mqtt` 30, `agv_fleet` 37.
* **ACS thật (uvicorn) + robot giả làm theo order:** Home tầng 1 → "Line" tầng 2 qua Thang A (driver giả lập), qua đủ các
  pha, map robot đổi sang tầng 2, order COMPLETED. Ảnh chụp ở các pha kèm theo.
* Kiểm overlay trên cây sạch (gốc + 4.18 + 4.19 + 4.20 + 4.21).

## Chưa kiểm chứng — nói thẳng
* **Chưa chạy với thang thật, robot thật, Nav2/AMCL thật.** Driver Modbus mới thử với server giả. Bảng thanh ghi là đề xuất:
  phải đối chiếu tài liệu giao tiếp của hãng thang (nhiều hãng dùng tiếp điểm khô / RS485 / API riêng — cần viết driver
  tương ứng).
* `SWITCH_MAP` gọi `/map_server/load_map` của **map_server đang chạy**. Cấu hình Nav2 của bạn (`navigation_amcl.launch.py`)
  phải để map_server nhận `load_map`. Ngưỡng hội tụ AMCL (0,1) có thể phải nới nếu laser trong cabin thấy ít đặc điểm.
  **Rủi ro lớn nhất:** cabin là hộp kín nhỏ, AMCL dễ lệch. Nên đặt pose cabin chính xác bằng số trong thiết lập thang.
* Lùi ra bằng Nav2 `backup` không tránh vật cản phía sau như planner thường; dựa vào collision monitor (nếu có) và cảm
  biến an toàn của xe.
* Chưa có phát hiện "cabin có người": chọn **robot đi riêng** là giả định, ACS không kiểm tra được người trong cabin.
* Mất Wi-Fi trong cabin: robot vẫn chờ; ACS mất quá 20 s mà bước còn khoá thì executive huỷ order (E015) và robot đứng
  trong cabin. ACS ghi STUCK và giữ thang. Cần người xử lý.
* Thời gian tải map lớn chưa đo (thời hạn 15 s gồm cả nạp map và định vị).
* Màn 3D chưa vẽ robot bên trong cabin khi đang chở: robot hiện ở map cũ cho tới khi đổi map xong.
* HorizonKeeper đổi cách mở horizon ở chế độ thật cho **mọi** order (không chỉ order qua thang). Đã có test, nhưng chưa
  chạy với đội xe thật.
