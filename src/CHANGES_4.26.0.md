# 4.26.0 — Bảng người vận hành, model xe gửi lên ACS, hoàn thiện tiếng Việt / Anh / Hàn

Bản này gồm hai overlay:

| Gói | Áp vào | Áp sau | Số tệp | Gói phần mềm bị sửa |
|---|---|---|---|---|
| `agv_4.26.0_operator_i18n.zip` | `~/hiep_ros2/src` | 4.25.0 | 45 (8 mới, 37 sửa) | `agv_hmi`, `agv_comm_mqtt`, `agv_executive` |
| `tbd_amra_platform_4.26.0_capability.zip` | `~/tbd_amra_platform` | 4.24.0 | 15 (3 mới, 12 sửa) | `acs_server`, `acs_tablet_app/www`, `shared_contracts` |

Hai bên cần cập nhật **cùng lúc** thì mới dùng được tính năng mới. Nếu chỉ cập nhật một bên, hệ thống vẫn chạy như cũ: ACS bản cũ bỏ qua hai topic mới; ACS bản mới gặp robot bản cũ (chưa gửi model) thì coi xe đó làm được mọi trạm.

## 1. Bảng người vận hành (đầu trang Home của HMI robot)

Bảng này dành cho người đứng cạnh xe: chữ lớn để nhìn từ xa và năm nút lớn. Bảng hiện ở cả hai vai trò (Vận hành và Kỹ sư); các trang cấu hình vẫn chỉ kỹ sư thấy, như trước.

**Phần hiển thị:**
- Xe đang làm gì: Đang chạy → trạm, Đang chuyển hàng, **Chờ xác nhận: …**, Tạm dừng, Lỗi, Sạc, Rảnh.
- Mã nhiệm vụ và nguồn giao việc (ACS hay HMI), bước hiện tại / tổng số bước.
- Cảnh báo mất hoặc kém định vị, và cảnh báo mất liên lạc với ACS.

**Các nút:**

| Nút | Bấm được khi |
|---|---|
| ✔ Xác nhận | Xe đang chờ xác nhận bốc/dỡ hàng tay |
| ⏸ Tạm dừng | Xe đang chạy hoặc đang chuyển hàng |
| ▶ Tiếp tục | Xe đang tạm dừng do HMI hoặc do lớp an toàn. Nếu ACS là bên ra lệnh dừng thì nút bị khoá, kèm dòng giải thích |
| 📍 Đặt vị trí | Luôn bấm được; mở thẳng chế độ Pose Estimate trên trang Điều hướng |
| ⚠ Báo sự cố | Luôn bấm được; chọn lý do (kẹt/rơi hàng, sai trạm, đường bị chặn, xe hỏng, nguy hiểm an toàn, khác) và ghi chú, rồi gửi lên ACS |

**Sửa lỗi phía executive (quan trọng):** trước bản này, khi xe chạy theo lệnh ACS (quyền `ACS_AUTO`), executive **từ chối** Xác nhận và Tiếp tục gửi từ HMI trên xe. Hậu quả: người đứng tại trạm làm tay không xác nhận được hàng đã lên/xuống; sau khi xe tự dừng vì mất định vị (4.25), cũng không cho chạy tiếp tại chỗ được.

Từ bản này:
- **CONFIRM** từ HMI được nhận khi xe đang ở bước chờ xác nhận.
- **RESUME** từ HMI được nhận nếu lần tạm dừng do HMI hoặc lớp an toàn gây ra. HMI không mở được lần tạm dừng do ACS ra lệnh.
- **CANCEL** từ HMI vẫn bị từ chối khi quyền đang là ACS.

## 2. Model xe gửi lên ACS

- Thông tin gửi lên gồm model, kích thước, các băng tải với phía chuyển hàng của từng cái, tốc độ đặt và trần an toàn.
- HMI gửi tin này khi khởi động, khi áp dụng hồ sơ và khi đổi tốc độ. Topic là `acs/v1/<robot>/factsheet`, dạng retained, và cầu MQTT gửi lại mỗi lần kết nối lại broker.
- Hợp đồng chi tiết: `shared_contracts/mqtt_v1/FACTSHEET_INCIDENT_v1.md`.

ACS dùng thông tin này vào ba việc:
- **Chỉ giao việc cho xe làm được.** Ví dụ trạm băng tải phía phải chỉ được giao cho xe có băng tải chuyển hàng được phía phải. Xe chưa gửi model thì không bị chặn.
- **Báo khi không xe nào làm được.**
  - Trong trang Trạm có khung cảnh báo "Không xe nào (đã báo model) làm được các trạm sau", kèm lý do. Khi bấm Lưu danh mục trạm cũng hiện cảnh báo này.
  - Nhiệm vụ đang chờ mà không xe online nào làm được thì ACS mở sự cố `NO_CAPABLE_ROBOT`. Nhiệm vụ vẫn tự được giao ngay khi có xe phù hợp lên mạng.
- **Hiện model trong thẻ xe** ở trang Tổng quan: model, kích thước, từng băng tải với các phía, tốc độ đặt và trần an toàn.

**Sự cố người vận hành báo** (`acs/v1/<robot>/incident`): ACS tạo sự cố `OPERATOR_REPORT`.
- Nếu xe đang làm nhiệm vụ, sự cố gắn với nhiệm vụ đó (nhiệm vụ không tự bị giữ lại; người điều phối quyết định).
- Nếu không, sự cố đứng riêng, chỉ có nút "Đã biết".

## 3. Ngôn ngữ: tiếng Việt, tiếng Anh, tiếng Hàn đầy đủ

- **Chuỗi viết cứng:** 294 chỗ tiếng Việt trước đây viết thẳng trong code giờ đi qua hàm `T("câu gốc")`. Hàm này tra bản dịch theo chính câu tiếng Việt; bảng dịch nằm ở `ui/i18n_src.py` (256 câu, có tiếng Anh và tiếng Hàn).
  - f-string được chuyển thành mẫu `T("… {} …", giá trị)`, giữ nguyên định dạng số.
  - Công cụ chuyển và kiểm tra nằm ở `tools/` (không nằm trong overlay).
- **Khoá cũ thiếu tiếng Hàn:** 232 khoá `tr()` trước đây hiện tiếng Anh khi chọn tiếng Hàn (Fleet, Fork lift, kiểm tra an toàn, sửa map, thanh nhiệm vụ…). Nay đã có tiếng Hàn, trong `ui/i18n_ko_426.py`. Riêng khoá "rosbag" giữ nguyên vì là tên công cụ.
- **Tiếng Nhật, tiếng Trung:** giữ bản dịch đang có; các câu mới hiện tiếng Anh.
- **Sửa bản dịch sai từ trước:** tên ứng dụng tiếng Hàn từng dịch "Pacific" thành "부산" (Busan); nay sửa thành "AMR Pacific 자율 주행 로봇".
- **Còn chưa dịch:** các dòng log ghi ra terminal cho kỹ sư vẫn là tiếng Việt; chúng không hiện trên màn hình.
- **Hạn chế khi đổi ngôn ngữ lúc đang chạy:** một số nhãn dựng một lần ở các trang cũ (Lộ trình, Điều hướng…) chỉ đổi theo ngôn ngữ mới sau khi mở lại HMI. Chọn ngôn ngữ ở màn hình đăng nhập thì toàn bộ giao diện đúng ngôn ngữ ngay. Bảng người vận hành và các khung mới của 4.24–4.26 thì đổi ngay.
- **Test chống quên dịch:** có test kiểm rằng không còn chuỗi tiếng Việt hiển thị nào viết cứng, mọi câu `T()` có đủ tiếng Anh và tiếng Hàn với cùng số chỗ `{}`, và mọi khoá có tiếng Hàn. Lần sau ai thêm chữ mà quên dịch thì test sẽ báo.

> **Tiếng Hàn do Claude dịch, chưa được người Hàn rà.** Thuật ngữ đã chọn theo cách dùng phổ biến trong ngành (예: 컨베이어, 도킹, 위치 추정, 일시 정지, 재개), nhưng nên nhờ một người bản ngữ đọc lại trước khi giao cho Samsung hoặc LG. Danh sách cần rà nằm gọn trong 2 tệp: `ui/i18n_src.py` và `ui/i18n_ko_426.py`.

## 4. Sửa nhỏ

- **HMI:**
  - Trang Home hiện đúng số thẻ băng tải theo model ngay khi mở. Ở 4.24.1, số thẻ chỉ cập nhật khi áp dụng hồ sơ.
  - Trên trang Lộ trình, nút "Xoá lịch sử" không còn mất màu đỏ khi đổi ngôn ngữ (trước đây màu dựa vào việc so chữ).
  - `test_ui_collapsible` đã qua. Test này lỗi từ trước vì viết trước khi có nút an toàn dành cho kỹ sư; nay kiểm đúng thiết kế: khi thu gọn joystick, chỉ chip và nút kỹ sư nhận chuột, phần còn lại để bản đồ dùng được.
  - Nhãn phiên bản: v4.26.0.
- **Web ACS:** thẻ sự cố bị thiếu khoảng cách giữa nhãn và giá trị ("Nhiệm vụJ…", lỗi từ 4.24.0); đã sửa.

## Tệp

**Robot — mới:**
- `agv_hmi/core/{factsheet,operator_view}.py`
- `agv_hmi/ui/{operator_panel,i18n_src,i18n_ko_426}.py`
- `agv_hmi/test/{test_operator_426,test_i18n_426}.py`

**Robot — sửa:**
- `agv_comm_mqtt/mqtt_bridge_node.py` (factsheet, incident) và test
- `agv_executive/executive_node.py` (CONFIRM / RESUME tại xe) và test
- `agv_hmi`:
  - `ui/main_window.py`: móc nối bảng người vận hành và factsheet
  - `ui/home_page.py`, `ui/navigation_page.py`, `ros/ros_node.py`, `main.py`, `version.py`
  - `ui/i18n.py`: thêm hàm `T()`
  - 27 tệp chỉ đổi chuỗi sang `T()`
  - `test/test_ui_collapsible.py`

**ACS — mới:**
- `tests/test_capability_426.py`
- `devtools/ui_check_426.py`
- `shared_contracts/mqtt_v1/FACTSHEET_INCIDENT_v1.md`

**ACS — sửa:**
- `acs_core/{fleet_engine,mqtt_bridge,main}.py`
- `acs_ops/{jobs,stations,api}.py`
- `web_hmi/{app.js,ops.js,styles.css}` và bản sao trong `acs_tablet_app/www`

## Đã kiểm (máy phát triển, không có ROS, không có xe, không có broker thật)

- **HMI:** toàn bộ test qua, gồm 9 test mới và `test_ui_collapsible`, lần đầu qua từ bản 4.24. Các test mới kiểm:
  - factsheet;
  - nút bật/tắt đúng theo trạng thái;
  - lý do báo sự cố khớp với bảng của ACS;
  - ngôn ngữ: đủ bản dịch, đúng chỗ `{}`, không còn chuỗi cứng, giao diện dựng bằng tiếng Hàn.
- **`agv_comm_mqtt`:** 38 test qua, gồm 2 test mới: factsheet retained và gửi lại khi nối lại; sự cố kèm mã nhiệm vụ và trạm.
- **`agv_executive`:** 106 test qua. Test mới kiểm trường hợp quyền ACS:
  - người tại xe tự dừng rồi tự chạy tiếp được;
  - không mở được lần dừng do ACS ra lệnh;
  - sau khi mất định vị thì chạy tiếp được;
  - xác nhận dỡ hàng được;
  - vẫn không huỷ được nhiệm vụ.
- **ACS:** 78 test qua, gồm 6 test mới:
  - quy tắc trạm ↔ model;
  - lọc dữ liệu factsheet;
  - xe phía đuôi đứng ngay tại trạm vẫn không được giao việc ở trạm cần phía hông; xe phù hợp ở xa nhận và làm xong;
  - sự cố `NO_CAPABLE_ROBOT` chỉ báo một lần và tự hết khi có xe phù hợp;
  - sự cố người vận hành có và không có nhiệm vụ;
  - cầu MQTT chuyển đúng hai topic mới.
- **Ảnh chụp:**
  - HMI chụp offscreen ở tiếng Việt / Anh / Hàn, nền tối và sáng.
  - Web ACS chụp bằng Playwright ở chế độ demo, nền tối và sáng, không có lỗi JavaScript.
- **Cây sạch:** đã áp lên cây sạch cả hai phía (robot: gốc + 4.18 → 4.25 + 4.26; ACS: gốc + 4.18 → 4.24.0 + 4.26). Kết quả giống hệt cây làm việc, test cho cùng kết quả.

## Chưa kiểm

- Chưa chạy với ROS thật, broker thật và xe thật: chưa kiểm luồng HMI → `/agv/robot_model` → MQTT → ACS từ đầu tới cuối, cũng chưa kiểm nút Xác nhận trên xe với một nhiệm vụ ACS thật.
- Bản tiếng Hàn chưa có người bản ngữ rà.
