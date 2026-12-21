# 4.25.0 — An toàn chủ động: giảm tốc theo khoảng trống (cho phép tới 2 m/s), giám sát định vị, nhớ vị trí, kiểm tra trước khi chạy

Bản overlay cho `~/hiep_ros2/src`, áp **sau 4.24.2**. Gồm 37 tệp (10 mới, 27 sửa) trong 5 gói: `hiep_robot2`, `agv_executive`, `agv_config`, `mec_mobile_navigation`, `agv_hmi`. Không đổi phía ACS và giao thức MQTT.

> **Đọc trước:** trần tốc độ là 2,0 m/s, nhưng tốc độ xe thực sự được chạy do **giảm tốc phanh** quyết định. Hiện cấu hình ghi 0,3 m/s² (chưa đo), nên trần an toàn tính ra **1,22 m/s**. Muốn chạy được 2,0 m/s với tầm lidar 3 m thì cần **giảm tốc ≥ 0,89 m/s²**. Cách đo ở mục 1. Tôi không tự nhập số lớn khi chưa đo.

## 1. Giảm tốc theo khoảng trống (safety_monitor)

Ngoài vùng STOP/CHẬM tĩnh (giữ nguyên như cũ), mỗi chu kỳ robot tính khoảng trống `d` tới vật gần nhất **trong đường thân xe đi qua**: rộng bằng thân xe cộng vùng STOP hai bên, đo về phía trước khi tiến và về phía sau khi lùi. Sau đó robot chỉ cho phép tốc độ mà quãng dừng còn nằm gọn trong `d`:

```
quãng dừng(v) = v²/(2·a) + v·t + lề
v_cho_phép(d) = −a·t + √((a·t)² + 2·a·(d − lề))
```

- Vật càng gần thì xe càng chậm, **liên tục**, không giảm theo bậc. Lệnh của Nav2 hay joystick chỉ bị **hạ**, không bao giờ bị tăng.
- **Ngoài tầm lidar tin cậy** (mặc định 3 m) thì coi như có thể có vật. Vì vậy `v_cho_phép(tầm)` là **trần tốc độ an toàn** của xe.
- **Dừng khi tốc độ thật quá cao:** nếu tốc độ đo từ `/odom` vượt mức cho phép quá 0,1 m/s, lệnh xuất ra là 0 để xe hãm ngay, không chờ giảm dần.
- **Docking và nạp pallet vẫn vào sát được:** vật nằm trong vùng bypass (băng tải khi docking, pallet trước càng nâng) không tính vào khoảng trống.
- `/safety_state` có thêm mục `guard` gồm khoảng trống trước/sau, tốc độ cho phép, trần và cờ báo đang bị giới hạn.

Cấu hình nằm ở **trang Robot & An toàn → khung "Tốc độ theo khoảng trống"** (lưu trong hồ sơ, khoá `speed_guard`):

| Ô | Mặc định | Ý nghĩa |
|---|---|---|
| Bật | có | Không nên tắt khi chạy > 0,5 m/s ở khu có người |
| Giảm tốc phanh đo được (m/s²) | 0,3 | **Phải đo** (cách đo bên dưới) |
| Thời gian phản ứng (s) | 0,3 | Trễ lidar + xử lý + driver |
| Lề sau khi dừng (m) | 0,15 | Khoảng cách còn lại tới vật khi đã dừng |
| Tầm lidar tin cậy (m) | 3,0 | Khoảng cách lidar chắc chắn thấy chân người hoặc càng xe nâng |

Khung này hiện ngay trần an toàn, bảng "vật cách X m → tối đa Y m/s", và mức giảm tốc cần có để chạy 2,0 m/s.

Với cấu hình mặc định (0,3 m/s², tầm 3 m), tốc độ tối đa theo khoảng cách tới vật là:

| Khoảng cách tới vật | 0,5 m | 1,0 m | 1,5 m | 2,0 m | 3,0 m |
|---|---|---|---|---|---|
| Tốc độ tối đa | 0,38 m/s | 0,63 m/s | 0,81 m/s | 0,97 m/s | 1,22 m/s |

Riêng trong vùng CHẬM tĩnh (mặc định 1,0 m phía trước), xe vẫn đi ở tốc độ chậm 0,15 m/s như cũ. Khi đã bật giảm tốc theo khoảng trống, có thể thu nhỏ vùng CHẬM tĩnh. agv_config mới tính vùng này = vùng STOP + 0,6 m.

**Cách đo giảm tốc:** cho xe chở tải thường dùng chạy thẳng ở v (ví dụ 1,0 m/s), lệnh dừng, đo quãng trượt `s` từ lúc ra lệnh tới lúc dừng hẳn. Khi đó `a ≈ v² / (2·(s − v·t))`. Nên đo vài lần và lấy giá trị **nhỏ nhất**.

## 2. Giám sát chất lượng định vị (node mới `localization_monitor`)

Node phát `/localization/quality` 2 lần/giây, dựa trên hai số:
- **tỉ lệ khớp:** phần trăm điểm scan rơi gần tường trên map (sai ≤ 10 cm);
- **σ:** độ bất định vị trí của AMCL.

| Trạng thái | Điều kiện mặc định | Xe làm gì |
|---|---|---|
| ok | khớp ≥ 55 % và σ ≤ 0,15 m | chạy bình thường |
| kém | khớp ≥ 30 % và σ ≤ 0,40 m | safety giới hạn tốc độ 0,5 m/s, HMI cảnh báo |
| mất | còn lại | safety đi chậm 0,15 m/s, **executive tự PAUSE nhiệm vụ** |

- Có trễ chuyển trạng thái: xấu đi phải kéo dài 1 giây mới tính, tốt lên phải kéo dài 2 giây. Nhờ vậy người đi ngang che lidar không làm xe chậm oan.
- Sau khi bị PAUSE vì mất định vị, xe **không tự chạy lại**. Người vận hành đặt lại vị trí rồi bấm Tiếp tục.
- Node được khởi chạy trong `robot_edge_bringup.launch.py` khi `with_nav:=true`.
- **Giới hạn đã biết:** nếu vị trí lệch **dọc theo một bức tường dài** (hành lang thẳng), các điểm trên tường song song vẫn khớp. Trong phòng thử 10×6 m, lệch 0,6 m dọc tường vẫn còn khớp 65 %. Trường hợp này chỉ còn σ của AMCL phát hiện. Các ngưỡng cần chỉnh lại khi chạy ở nhà máy thật.

## 3. HMI nhớ vị trí cuối

- HMI lưu vị trí xe vào `~/.agv_hmi/last_pose.json` mỗi 3 giây, **chỉ khi định vị tốt**.
- Khi mở HMI, nếu Nav2 đã chạy mà AMCL chưa có vị trí, HMI **hỏi một lần**: "Xe vẫn đứng đúng chỗ đó?". Chọn Có thì vị trí cũ được gửi cho AMCL; chọn Không thì người vận hành tự đặt trên map.
- HMI không tự đặt vị trí, vì xe có thể đã bị đẩy đi khi tắt máy. Vị trí lưu cách đây quá 7 ngày, hoặc lưu trên một map khác, thì không được đề nghị.

## 4. Kiểm tra trước khi chạy route (mở rộng)

Các mục mới thêm vào danh sách kiểm tra:
- **Motor đã bật** (từ trạng thái driver KEYA): chặn nếu chưa bật.
- **Chất lượng định vị:** "kém" chỉ cảnh báo; "mất" hoặc "không rõ" thì chặn.
- **Nav2 sẵn sàng:** chặn nếu chưa.
- **Tốc độ đặt so với trần an toàn:** chỉ cảnh báo, ví dụ "đặt 2,00 m/s nhưng an toàn chỉ cho ≤ 1,22 m/s — xe tự giới hạn".
- **Route khớp model xe** (kiểm ngay khi bấm chạy): băng tải task dùng phải có trên model, phía chuyển hàng phải làm được, phía docking phải trùng phía chuyển hàng. Sai thì không cho chạy.

Ngoài ra, panel Tốc độ hiện thêm "Trần an toàn (tốc độ theo khoảng trống): ≤ X m/s".

## 5. Cấu hình cho 2 m/s

- `agv_config` model `tbd_amra`: `max_linear_velocity_mps: 2.0`. Giá trị này đi tới driver KEYA, mode_manager, Nav2, cổng bảo trì và HMI.
- `agv_config` có thêm `safety.speed_guard` (bật), `guard_range_m` (3,0) và `guard_slow_extra_m` (0,6). Hồ sơ an toàn sinh ra có kèm khối `speed_guard`; `derive` có thêm `speed_ceiling_mps`.
- **Driver KEYA `encoder_jump_speed_limit`:** đổi từ 2,0 thành 1,5 × tốc độ bánh tối đa, tức 3,3 m/s. Giá trị cũ sẽ **loại nhầm số đọc encoder** khi chạy 2 m/s và làm hỏng odometry. Đã sửa cả bộ sinh `agv_config` lẫn `keya_hardware.yaml`.
- **RPP `max_lookahead_dist`:** đổi từ 1,6 thành 2,5 m. Ở 2 m/s với `lookahead_time` 1,5 s, xe cần nhìn trước khoảng 3 m; nhìn quá ngắn thì xe lắc.

## 6. Sửa nhỏ HMI

- Dấu "&" trên tab và nút từng hiện thành gạch dưới ("Robot _An toàn", "Áp dụng _lưu"); nay hiện đúng.
- Danh sách kiểm tra trước khi chạy cho dòng dài xuống dòng.
- Nhãn phiên bản: từ v4.12.1 thành **v4.25.0**. Từ nay số phiên bản HMI theo số bản phát hành.

## Tệp

Mới:
- `hiep_robot2/hiep_robot2/{speed_guard.py, loc_quality.py, localization_monitor_node.py}`
- `hiep_robot2/test/{test_speed_guard_425.py, test_loc_quality_425.py}`
- `agv_hmi/agv_hmi/core/{route_checks.py, pose_memory.py}`
- `agv_hmi/agv_hmi/ui/{ops_425.py, speed_guard_box.py}`
- `agv_hmi/test/test_safety_ops_425.py`

Sửa:
- `hiep_robot2`: `safety_logic.py` (thêm cấu hình `speed_guard`, chữ ký, hàm lọc điểm), `safety_monitor_node.py`, `setup.py`, `config/keya_hardware.yaml`
- `agv_executive`: `executive_node.py` (PAUSE khi mất định vị), `launch/robot_edge_bringup.launch.py`, test
- `agv_config`: `schema.py`, `derive.py`, `generators/{safety,drivers}.py`, `config/models/tbd_amra.yaml`, test
- `mec_mobile_navigation/config/navigation_diff.yaml`
- `agv_hmi`:
  - `core/robot_profile.py` (`speed_guard`, chữ ký khớp với node)
  - `core/health_model.py`
  - `core/speed_config.py`
  - `ros/ros_node.py`
  - `main.py`
  - `ui/main_window.py` (vài móc nối)
  - `ui/safety_page.py`
  - `ui/velocity_input.py`
  - `ui/preflight.py`
  - `ui/subtabs.py`
  - `ui/routes_page.py`
  - `ui/i18n_extra.py`
  - `version.py`

## Đã kiểm (máy phát triển, không có ROS, không có xe)

- `hiep_robot2` (ROS giả lập):
  - `test_speed_guard_425`:
    - công thức đúng: quãng dừng và tốc độ cho phép khớp nhau;
    - trần 1,22 m/s với 0,3 m/s²; 2,1 m/s với 1,0 m/s²;
    - chỉ tính vật trong đường đi của thân xe;
    - node: đường trống thì chạy 2,0 m/s; người cách 2 m thì 1,65 m/s; người cách 1,2 m thì 1,18 m/s;
    - tốc độ đo quá cao thì lệnh 0; vật trong vùng bypass docking không cản;
    - định vị kém thì 0,5 m/s, mất thì 0,15 m/s.
  - `test_loc_quality_425`: khớp đúng vị trí 100 %; lệch chéo 0,6 m còn 1 %; xoay lệch 17° còn 11 %; lệch dọc tường 0,6 m còn 65 % (giới hạn đã biết); trễ chuyển trạng thái đúng.
  - Các test safety cũ vẫn qua. `test_plc_v060` lỗi giống bản trước (thiếu gói ROS `agv_interfaces` trên máy dev).
- `agv_executive`: 105 qua, gồm test mới: mất định vị thì PAUSE, định vị kém thì vẫn chạy, không tự chạy lại, RESUME thì chạy tiếp.
- `agv_config`: 30 qua. 2 lỗi có sẵn từ trước, không do bản này. Hai test của công thức vùng tĩnh cũ được đổi sang kiểm khi tắt `speed_guard`, và có thêm test cho chế độ mới.
- `agv_hmi`:
  - toàn bộ qua, gồm 7 test mới `test_safety_ops_425`: chữ ký và công thức HMI khớp node, kiểm tra route theo model, nhớ vị trí, hỏi khôi phục đúng một lần và chỉ gửi khi người vận hành chọn Có, các mục kiểm tra mới;
  - `test_ui_collapsible` lỗi giống bản trước.
- `agv_docking`: 14 qua.
- Đã áp lên cây sạch (gốc + 4.18 → 4.24.2 + 4.25.0): giống hệt cây làm việc, test cho cùng kết quả.

## Chưa kiểm

- **Chưa chạy trên xe thật, chưa chạy với ROS thật.** Cụ thể chưa thử:
  - node `localization_monitor` với map, scan và TF thật;
  - safety_monitor nhận `/odom` thật;
  - phản ứng của driver KEYA khi lệnh đột ngột về 0 ở tốc độ cao;
  - RPP ở 2 m/s.
- **Ngưỡng định vị** (55 % / 30 %, σ 0,15 / 0,40 m) và **tầm lidar tin cậy 3 m** là giá trị ban đầu, cần chỉnh theo lidar và môi trường thật.
- **Đây vẫn là lớp an toàn phần mềm,** không thay cho safety scanner/PLC đạt chuẩn (ISO 3691-4 / PL d) khi bàn giao cho khách.
- **Thứ tự thử đề nghị:**
  1. Đo giảm tốc.
  2. Chạy 0,5 rồi 1,0 m/s ở khu trống, có người đứng sẵn để bấm E-stop.
  3. Thử người bước vào phía trước ở các khoảng cách 1, 2, 3 m.
  4. Che lidar hoặc đặt sai vị trí để kiểm tra cảnh báo và PAUSE.
  5. Sau cùng mới tăng tốc độ.
