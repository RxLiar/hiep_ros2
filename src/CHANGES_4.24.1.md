# 4.24.1 — HMI robot: cấu hình model xe, task băng tải theo model, kéo đổi độ rộng panel, sửa lỗi docking bị lớp an toàn chặn

Bản overlay cho `~/hiep_ros2/src`. Áp **sau 4.23.0** (4.24.0 chỉ đổi phía ACS, không đụng tới robot).
19 tệp: 3 tệp mới, 16 tệp sửa. Không đổi giao thức MQTT với ACS. Không đổi định dạng route cũ: route đã lưu vẫn chạy như trước.

## 1. Cấu hình model xe (thiết bị chuyển hàng + hướng chuyển hàng thực tế)

Vào **Cài đặt → Robot & An toàn**. Trang này có thêm khung **"Model xe: thiết bị & hướng chuyển hàng"**. Mỗi hồ sơ robot là một model xe.

- **Thiết bị:** từ 1 đến 4 băng tải, đặt tên tuỳ ý (BT1, BT2, "BT đầu"…). Tối đa 4 vì PLC mega2560 nhận `conveyor_id` 1..4.
- **Hướng chuyển hàng** của từng thiết bị: Hông trái, Hông phải, Đầu xe, Đuôi xe. Một thiết bị được chọn nhiều phía.
- **⇄ Đảo chiều PLC** cho từng phía. PLC chỉ hiểu `receive`/`send`. Nếu PLC hiểu đây là *chiều lăn*, thì nhận hàng từ phía bên kia cần lệnh ngược lại: bật ⇄ cho phía đó.
  - **Mặc định không đảo**, tức giữ đúng như HMI cũ.
- **Quãng vào docking** mặc định theo từng phía. Cách vào được cố định theo phía:
  - Hông trái/phải: đỗ song song rồi lùi.
  - Đầu xe: tiến thẳng vào đầu băng tải.
  - Đuôi xe: lùi thẳng vào.
- **Mẫu model** để tạo nhanh: 2 BT hai hông (xe hiện tại), 1 BT đầu xe, 1 BT đuôi xe, 1 BT dọc (nhận đầu / giao đuôi).
- **Xuất file model / Nhập file model** (`*.agvmodel.json`, định dạng `agv_model_v1`). File chứa toàn bộ hồ sơ: kích thước, lidar, vùng an toàn và thiết bị chuyển hàng. Dùng để cài cho xe khác cùng loại.
  - Nhập không ghi đè model đang có (tự thêm hậu tố " (2)").
  - Phải bấm **Áp dụng** thì model mới có hiệu lực.
- Model mặc định (khi hồ sơ cũ chưa có khối `transfer`): BT1 và BT2, chuyển hàng hai bên hông, không đảo. Hành vi xe hiện tại không đổi.

Lưu ở `~/.agv_hmi/robot_profile.json`, khoá `transfer` trong từng hồ sơ. Lõi xử lý ở `agv_hmi/core/robot_model.py` (không phụ thuộc Qt).

## 2. Task băng tải và docking theo model

Trình sửa task (trang Điều hướng → điểm → Task → Băng tải):

- Hiện tên model và chỉ hiện các băng tải mà model có, kèm tên thật.
- **Thao tác:** Nhận hàng / Giao hàng. **Phía:** chỉ liệt kê các phía mà *tất cả* băng tải được chọn đều làm được.
- Docking lấy phía từ task. Cách vào (lùi/tiến) và quãng vào mặc định lấy từ model.
- Task lưu thêm `side` và `operation`, rồi tự tính `conveyor_mode` (lệnh PLC) theo bảng ⇄ của model. Nếu các băng tải trong cùng task cần lệnh khác nhau, task có thêm `conveyor_mode_by_id`.
  - executive (`order_schema.conveyor_payloads`) và bộ chạy cũ của HMI đều đọc khoá này.
  - Task cũ không có `side` giữ nguyên.
- Nhãn task hiện phía, ví dụ "BT[2] Nhận hàng · đuôi xe … ⇤ docking".

## 3. Docking đầu xe / đuôi xe (agv_docking)

- `profile.side` nhận thêm `front` và `rear`. Hai phía này bắt buộc: `front` → `approach=forward`, `rear` → `approach=reverse`.
- Đo mặt đầu băng tải phía trước/sau robot bằng cách khớp đường x = a·y + b. Điều khiển 3 sai số:
  - khoảng cách tới mặt băng tải;
  - lệch tâm ngang (`target_center_m`, có trong kết quả **Dạy vị trí**);
  - góc.
- Chỉ kiểm bằng mô phỏng trong test (quét lidar giả). **Chưa chạy trên xe thật.** Độ chính xác 2 cm / 0,5° với mặt đầu băng tải chưa được đo.

## 4. Sửa lỗi: docking bị lớp an toàn chặn

Nguyên nhân: khi đỗ sát băng tải (khoảng hở vài cm), vùng STOP bên hông thấy chính băng tải và robot dừng hẳn.

Cách sửa: trong lúc docking, `conveyor_dock_node` gửi `/safety_bypass`, dùng đúng cơ chế bypass có sẵn của safety_monitor:

- chỉ bỏ qua **dải băng tải** phía cần đỗ (hình chữ nhật dài bằng thân xe, rộng tới 0,45 m tính từ mép xe);
- ttl 0,6 s, gửi lại mỗi chu kỳ;
- giới hạn tốc độ ≤ min(0,3, v_max docking) m/s.

Các phía khác vẫn được bảo vệ bình thường. Bypass tắt ngay khi xong, khi huỷ, khi lỗi, hoặc khi node dừng; nếu node chết thì bypass tự hết hạn sau 0,6 s. Tắt được bằng tham số `bypass_enabled:=false`.

**Chưa kiểm trên xe thật.** Kiểm bằng test node (đọc các bản tin bypass gửi đi) và test hình học.

Cần kiểm tại hiện trường:
- (a) safety_monitor trên xe nhận bypass (xem `bypass` trong `/safety/state`);
- (b) khoảng hở thật giữa xe và băng tải nằm trong 0,45 m.

## 5. Kéo đổi độ rộng các panel (laptop)

- Mọi panel bên của các trang (Điều hướng, Dựng Maps, Lộ trình ×2, Theo dõi AGV ×2) **kéo mép panel để đổi độ rộng**:
  - nhấp vẫn là thu/mở, nhấp đúp trả về độ rộng mặc định;
  - độ rộng từ 220 px tới 65% cửa sổ.
- Trang Robot & An toàn và trang Fork lift có **thanh chia kéo được** giữa hai cột.
- Kích thước được nhớ trong `~/.agv_hmi/hmi_prefs.json` (`ui_panel_widths`, `ui_splitters`).
- Các trang còn lại (Trạm, Lịch, Báo cáo, Cảnh báo, Chẩn đoán, Kho map, Cài đặt chung) đã rà: không có cột cố định độ rộng, nội dung giãn theo cửa sổ.
- Thẻ băng tải ở trang Home hiện đúng số thiết bị và tên theo model.

## Tệp

Mới:
- `agv_hmi/agv_hmi/core/robot_model.py`
- `agv_hmi/agv_hmi/ui/model_transfer.py`
- `agv_hmi/test/test_robot_model_4241.py`

Sửa, phía HMI:
- `agv_hmi/core/robot_profile.py` (thêm `transfer` khi chuẩn hoá)
- `ui/safety_page.py` (khung model, xuất/nhập, thanh chia)
- `ui/task_editor.py`
- `ui/collapsible.py` (kéo độ rộng, `persistent_splitter`)
- `ui/forklift_page.py`
- `ui/home_page.py`
- `ui/main_window.py` (2 móc nhỏ)
- `ui/i18n_extra.py`
- `test/test_heading_dock_423.py` (phía docking nay lấy từ phía của task)

Sửa, gói khác:
- `agv_executive/order_schema.py` (`conveyor_mode_by_id`)
- `agv_docking/{profile,detect,dock_core,conveyor_dock_node}.py` và test

## Đã kiểm (trong môi trường phát triển, PyQt6 offscreen, không có ROS/phần cứng)

- `agv_hmi`:
  - pytest từng file: tất cả qua, trong đó `test_robot_model_4241` có 11 test;
  - script smoke / safety_typing / forklift_params / forklift_setup_flow: OK;
  - `test_ui_collapsible` vẫn lỗi y như trên base 4.24.0 (lỗi có sẵn, không do bản này).
- `agv_executive`: 104 qua.
- `agv_docking`: 14 qua, gồm docking lùi vào đuôi băng tải và kiểm vùng bypass chỉ phủ dải băng tải.
- Áp overlay lên cây sạch (gốc + 4.18 + 4.19 + 4.21 + 4.22 + 4.23 + 4.24.1): giống hệt cây làm việc, các test trên lặp lại cùng kết quả.

## Chưa kiểm / cần anh xác nhận

1. **Chiều lệnh PLC theo phía:** khi nhận hàng từ hông phải, PLC cần `receive` hay `send`? Mặc định để giữ nguyên như HMI cũ. Nếu sai thì bật ⇄ cho phía đó.
2. Docking đầu/đuôi xe và bypass an toàn: chưa chạy trên xe thật.
3. Model xe chưa được gửi lên ACS. ACS vẫn dùng `robot_conveyor_ids` / `side` trong danh mục trạm (4.24.0), nên hai bên cần khai khớp nhau. Có thể tự đồng bộ ở bản sau.
