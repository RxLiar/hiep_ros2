# agv_hmi 4.15.0 — Loại điểm (waypoint) + nút giao dùng lại được

## Vấn đề
1. Waypoint chỉ có tên, chưa phân loại chức năng.
2. Lộ trình là danh sách tuyến tính, và click vào điểm có sẵn chỉ *chọn* điểm
   ⇒ không thể đi C → A → B rồi **B → A** mà không đặt thêm một waypoint trùng chỗ.

## Cách làm
Lộ trình vẫn là danh sách các **lượt ghé** `{label, x, y, tasks, name?, station_id?}` như cũ
(nên MainWindow, `routes_page`, `exec_mirror`, executive không phải đổi). Chỉ **thêm hai khoá tuỳ chọn**:

| khoá | ý nghĩa |
|------|---------|
| `type` | `junction` (nút giao) · `work` (điểm làm việc) · `charge` (trạm sạc) · `home` (điểm chờ) · `end` (kết thúc, nút "Thêm điểm kết thúc") |
| `node` | id của nút (`n1`, `n2`…). Nhiều lượt ghé cùng `node` = **cùng một nút trên map** |

* Dùng chung cho mọi lượt ghé của một nút: toạ độ, tên, loại, station. Đổi tên/loại/áp dụng station ở một lượt ⇒ mọi lượt theo.
* `tasks` là của **từng lượt ghé** (lần 1 bốc hàng, lần 2 chỉ đi qua…).
* **Nút giao = chỉ đi qua**: không có task (ô Task bị ẩn; đổi một nút đang có task sang "Nút giao" sẽ hỏi xác nhận trước khi xoá), vẫn đặt tên được.
* Route cũ (không có `type`/`node`) mở bình thường: mỗi điểm là một điểm làm việc / một nút riêng (không tự gộp theo toạ độ).

## Màn Navigation
* Hai chế độ click map: **➕ Thêm / đi lại** (mặc định) và **👆 Chọn điểm** (hành vi 4.13).
  * Click chỗ trống → nút mới, theo **«Loại điểm sẽ thêm»**.
  * Click vào nút có sẵn → thêm một **lượt ghé lại** nút đó (A → B → A không tạo điểm mới).
  * Click đúng nút xe đang "đứng" ở lượt cuối → bỏ qua (tránh thêm lặp vô nghĩa).
* Nút **↩ Đi lại điểm này**: ghé lại nút đang chọn từ danh sách.
* Khi đã có điểm kết thúc **E**, điểm/lượt mới được chèn **trước E** (không còn bị chặn).
* Chi tiết điểm có ô **Loại điểm**, và dòng "Ghé 3 lần: [2], [4], [6]".
* Danh sách: `◇ nút giao · ● làm việc · ⚡ sạc · 🏠 chờ · ⚑ kết thúc`, lượt ghé lại ghi `↩ lại [n]`.
* Tóm tắt: "7 lượt · 5 nút (1 nút giao) · ≈ 25.6 m".

## Bản đồ
* Nút giao = hình thoi tím, trạm sạc = ô vuông xanh ngọc, Home = xanh lá, E = đỏ (điểm thường giữ màu cũ).
* Nút được ghé nhiều lần chỉ vẽ **một** ký hiệu; các lượt sau là **huy hiệu số nhỏ** cạnh nút. Tên chỉ vẽ một lần.
* Đoạn đi và về cùng cặp điểm (A→B rồi B→A) được **lệch song song** để thấy cả hai chiều.
* Các trang khác dùng `MapWidget` không đổi (phần tử tuple thứ 5, 6 là tuỳ chọn).

## Chạy thật (order / executive)
* `order_builder` thêm `meta.type` / `meta.node` vào step khi điểm có khai báo; step NAVIGATE của **nút giao** có
  `params: {"pass_through": true, "straight": true}`. **Executive hiện bỏ qua khoá lạ** nên chạy y như trước —
  cờ này là chỗ để về sau cho xe không dừng hẳn / dùng planner đường thẳng tại nút giao.
* Route cũ sinh ra order **y hệt** 4.14 (có test).
* `meta.wp` vẫn là chỉ số lượt ghé ⇒ `ExecMirror`, nút Retry/Skip, highlight map không đổi.

## Sửa kèm theo
* Ô chọn Station (4.13) có thể kéo rộng panel phải >392 px khi hiện thông báo dài "Chưa có station…" làm các nút bị cắt mép phải. Đã giới hạn độ rộng.

## Giới hạn cần biết (nói thẳng)
* **"Đi theo đường thẳng"** hiện là ý định + cách vẽ trên map. Đường thật vẫn do Nav2 lập (như 4.14) — chưa ép planner đi thẳng, và chưa
  thể kiểm chứng ở đây vì không có Nav2/robot. Cờ `pass_through/straight` đã sẵn trong order để bước sau xử lý.
* **Manual mode** vẫn hỏi xác nhận ở mọi điểm kể cả nút giao (giữ nguyên hành vi cũ để không đụng bộ chạy).
* Lượt ghé lại lấy toạ độ của nút gốc (không lấy toạ độ chỗ click), yaw vẫn 0 như cũ.

## Test
* `test/test_waypoint_nodes.py` (9): mô hình nút/ghé lại, đồng bộ tên/loại, E luôn cuối, route cũ, order + hợp đồng `parse_order` của executive, UI offscreen (thêm, đi lại, chọn, đổi loại có hỏi, lưu→nạp JSON), operator mở route cũ.
* `test/test_exec_e2e.py` +1: route C→A(nút giao)→B→A chạy qua ExecutiveNode thật, kết thúc COMPLETED, order có 4 NAVIGATE, lượt 2 và 4 cùng nút.
* Hồi quy: exec_pure 9, exec_e2e 9, nav_groups, map_editor, lidar_override, smoke đều OK; executive 15+5 OK.
  `test_ui_collapsible`, `test_forklift_setup_flow` fail như bản gốc (đã có từ trước, không liên quan).

## File thay đổi (overlay lên 4.14.0)
```
agv_hmi/agv_hmi/core/waypoint_model.py     (mới)
agv_hmi/agv_hmi/core/order_builder.py
agv_hmi/agv_hmi/ui/navigation_page.py
agv_hmi/agv_hmi/ui/map_widget.py
agv_hmi/agv_hmi/ui/nav_i18n.py
agv_hmi/test/test_waypoint_nodes.py        (mới)
agv_hmi/test/test_exec_e2e.py
agv_hmi/CHANGES_4.15.0.md
```
Giải nén đè lên thư mục `src/` đã có bản 4.14.0. Chỉ cần build lại `agv_hmi`.
