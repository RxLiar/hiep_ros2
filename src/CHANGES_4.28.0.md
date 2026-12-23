# CHANGES 4.28.0 — Đi theo làn: đường thẳng giữa các điểm, gặp vật cản thì dừng chờ

Overlay robot: `agv_4.28.0_lane_follow.zip`. Gồm agv_executive và agv_hmi, 13 file. Giải nén đè lên `~/hiep_ros2/src`, rồi chạy:

```
colcon build --packages-select agv_executive agv_hmi
```

ACS không đổi.

## Đã chốt với anh

1. Có chế độ **đi theo làn**: xe đi đường thẳng giữa hai điểm liên tiếp, không tự tìm đường.
2. Gặp vật cản trên làn: xe **dừng chờ**, không lách. Muốn cho lách sau một thời gian chờ thì **cấu hình được**.

## Cách làm

### Executive (`lane_core.py` mới + `executive_node.py`)

Mỗi bước NAVIGATE có một **làn**: đoạn thẳng từ điểm điều hướng trước đó (cùng map) tới điểm này.

**Đi trên làn**
- Executive dựng đường thẳng, mỗi 5 cm một điểm, hướng dọc làn. Điểm cuối mang hướng của điểm đích.
- Đường này gửi thẳng cho bộ điều khiển Nav2 qua action **`follow_path`** (controller `FollowPath` = RPP, goal checker `general_goal_checker`).
- Không qua planner, không qua cây hành vi của `navigate_to_pose`. Vì vậy không còn đi chéo hay cắt góc, và cũng không còn các hành vi tự gỡ kẹt như **xoay tròn** hay lùi.

**Bắt đầu đường**
- Đường bắt đầu từ **hình chiếu của xe lên làn**.
- Hai trường hợp không có làn để bám thì xe "vào làn" bằng `navigate_to_pose` như cũ:
  - Bước đầu tiên (chưa có điểm trước).
  - Xe lệch làn quá 0.5 m (`lane_join_tol_m`).
- Sau đổi map (thang máy) và sau khi lùi ra khỏi cabin, xe cũng vào làn lại bằng planner.

**Tới điểm**
- Xe tới đúng tâm điểm (sai số 8 cm), RPP quay tại chỗ về hướng đã định, rồi mới đi đoạn kế.
- Ở giao lộ: đi thẳng tới tâm, quay, đi tiếp, đúng như anh yêu cầu.
- "Cua sớm qua giao lộ" (4.27.2) **không dùng** khi đi theo làn.

**Gặp vật cản**
- RPP thấy vật cản phía trước (`use_collision_detection`), hoặc progress checker thấy xe không nhích được, thì `follow_path` thất bại.
- Khi đó executive **dừng chờ**:
  - Nhiệm vụ vẫn ở trạng thái đang chạy, không báo lỗi.
  - Trạng thái ghi `lane blocked N s — waiting`.
  - Cứ mỗi 2 s (`lane_retry_s`) thử đi tiếp trên đúng làn đó. Đường trống thì xe tự đi tiếp.
- **Cho lách sau** (`lane_bypass_after_s`, mặc định **0 = không lách**): chờ quá số giây này thì cho Nav2 tìm đường vòng qua (`navigate_to_pose`), riêng cho bước đó.
- **Báo kẹt sau** (`lane_give_up_s`, mặc định **0 = chờ mãi**): chờ quá số giây này thì nhiệm vụ chuyển FAILED, mã **E043** "kẹt trên làn". Người vận hành dùng Thử lại / Bỏ qua bước như các lỗi khác.

**Tạm dừng / Tiếp tục**
- Tạm dừng khi đang chờ: không tự thử lại nữa.
- Tiếp tục: gửi lại đường làn từ vị trí hiện tại.

**Order từ ACS**
- Bước nào không ghi `params.lane` thì dùng `lane_follow_default` (mặc định **bật**). Vậy xe nhận order ACS cũng đi theo các cạnh của đồ thị ACS.
- Đặt `lane_follow_default:=false` để trở lại như cũ.

**Tương thích ngược**
- Thiếu gói `nav2_msgs` / `nav_msgs` hoặc không có action `follow_path`: tự quay về `navigate_to_pose` như trước.

### HMI

- **Lộ trình → ⚙ Cài đặt → "Đi theo làn"** (chỉ kỹ sư chỉnh):
  - "Đi thẳng theo làn": mặc định **bật**.
  - "Cho lách vật cản sau": 0 = Không lách.
  - "Báo kẹt sau": 0 = Chờ mãi.
  - Lưu ở prefs (`route_lane`, `route_lane_bypass_s`, `route_lane_giveup_s`). Gửi xuống executive trong từng bước NAVIGATE (`params.lane`, `lane_bypass_after_s`, `lane_give_up_s`).
- **Đang chờ vật cản:** dòng trạng thái và toast "⛔ Có vật cản trên làn — xe đang dừng chờ (N s)". Khi cho lách: "↪ … Nav2 đang tìm đường vòng".
- **Kiểm tra trước khi chạy (chỉ cảnh báo, không chặn):** đoạn làn nào cắt qua ô bị chiếm trên map (tường, kệ) trong nửa bề rộng xe thì báo "làn A → B cắt qua vật cản / tường trên map". Nếu chạy, xe sẽ dừng chờ ở đó. Hai đầu mỗi đoạn không xét, vì điểm làm việc nằm sát băng tải là bình thường.
- **Bộ chạy dự phòng** (khi executive không phản hồi) **không** đi theo làn, vì nó vẫn dùng `navigate_to_pose`. HMI báo rõ điều này khi chuyển sang bộ chạy dự phòng.
- Sửa chữ ô tích ở Lộ trình → ⚙ Cài đặt cho gọn. Chữ dài làm panel phải bị cắt ngang.

## Tham số executive mới

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `lane_follow_default` | true | Bước không ghi `params.lane` có đi theo làn không |
| `lane_join_tol_m` | 0.5 | Lệch làn hơn mức này thì vào làn bằng planner |
| `lane_retry_s` | 2.0 | Khi đang chờ vật cản, bao lâu thử đi tiếp một lần |
| `lane_bypass_after_s` | 0 | Chờ bao lâu thì cho lách; 0 = không lách |
| `lane_give_up_s` | 0 | Chờ bao lâu thì báo E043; 0 = chờ mãi |
| `follow_path_action` | follow_path | Tên action của controller_server |
| `lane_controller_id` / `lane_goal_checker_id` | FollowPath / general_goal_checker | Khớp `navigation_diff.yaml` |

## Kiểm thử

- **agv_executive** `test_lane_428.py` (7). Kiểm:
  - lõi làn: điểm đầu làn, hình chiếu, ngắt làn khi đổi map, đường thẳng 5 cm;
  - bước đầu dùng planner, các bước sau dùng `follow_path` với đường thẳng đúng;
  - xe lệch làn và `lane: false` thì dùng planner;
  - vật cản: chờ và thử lại khoảng 60 s mà không lách, không báo lỗi; đường trống thì xong nhiệm vụ;
  - lách sau 5 s; báo kẹt E043 sau 4 s;
  - tạm dừng khi đang chờ thì không thử lại, tiếp tục thì gửi lại;
  - cua sớm bị bỏ qua khi đi theo làn.
  - Kết quả: **115 passed**.
- **agv_hmi** `test_lane_hmi_428.py` (3): tham số làn trong order (mặc định và theo prefs), kiểm làn cắt vật cản, trạng thái chờ và cấu hình ở Lộ trình. Kết quả: **173 passed**.

- Cây sạch (src gốc + 4.18 … 4.27.3 + 4.28.0): khớp từng file với bản làm việc; agv_hmi 172 passed, 1 skipped
  (như các bản trước), agv_executive 115, agv_comm_mqtt 38, agv_docking 19.

## Chưa kiểm chứng (nói thẳng)

- **Chưa chạy trên xe, chưa chạy Nav2 thật.** Test dùng action giả.
- **Hai điểm phải xem trên xe:**
  - RPP có báo `follow_path` thất bại khi gặp vật cản không, hay chỉ đứng yên chờ tới khi progress checker hết 15 s. Cả hai trường hợp, executive đều xử lý thành "dừng chờ".
  - Tên trường `controller_id` / `goal_checker_id` của `FollowPath.Goal` trong Jazzy. Executive chỉ gán nếu trường đó có trong goal.
- **Lớp an toàn (safety_monitor) vẫn là lớp dừng chính khi có người.** Tín hiệu "có vật cản" của RPP dựa trên costmap cục bộ, chỉ để executive biết mà chờ.
- **Đi theo làn không có hành vi gỡ kẹt của Nav2** (xoá costmap, xoay, lùi). Nếu costmap giữ lại vật cản "ma" (đã đi nhưng costmap chưa xoá), xe sẽ chờ tới khi costmap tự xoá (theo tham số clearing của lidar), hoặc tới khi hết thời gian cho lách / báo kẹt.
- **Sai số vị trí (AMCL) quyết định xe bám làn thật chính xác tới đâu.** Executive không bù sai số định vị.
