# 4.14.0 — Pha A + B + Tự chủ khi mất ACS (executive là bộ chạy mission duy nhất)

Gói thay đổi: `agv_hmi`, `agv_executive`, `agv_comm_mqtt`, `agv_interfaces` (chỉ thêm 1 hằng số). Không sửa `agv_fleet`, `agv_gateway`,
`agv_control`, `agv_diagnostics`. Hợp đồng cho phía ACS: xem `ACS_INTEGRATION_4.14.0.md`.

## Pha A — HMI biết và tôn trọng quyền điều phối
* HMI đọc `/agv/mode`, `/agv/mission/state`, `/agv/acs/link`, `/agv/standalone/status`; dải **banner** ở đầu cửa sổ cho biết ai đang giữ quyền,
  ACS còn sống không, robot có đang tự chủ / bị cô lập không. Nút: *Lấy quyền local*, *Cô lập ACS / Bỏ cô lập*, *Trả quyền cho ACS*, *Chuyển AUTO*.
* **Cổng Start**: khóa Start cục bộ CHỈ khi ACS đang thực sự điều phối (quyền ACS_AUTO + ACS còn sống + chưa cô lập). Khi ACS đã mất mà quyền còn dính
  ở ACS, HMI không bị kẹt: chỉ cần bấm *Lấy quyền local*. Chưa có executive (máy dev) → hành vi cũ, không khóa gì.
## Pha B — Phân phối thống nhất
* `agv_executive` là bộ chạy mission duy nhất. Một lược đồ order cho mọi nguồn (ACS / HMI / chương trình tự chủ). Action mới:
  `CONFIRM`, `LOCAL_TASK`, `LOCAL_TASK_GROUP`, `FORK_LIFT/LOWER/INSERT/RETRACT` (+ `params` cho mọi `FORK_*`). Instant action mới của HMI:
  kênh `/agv/hmi/instant_action_raw` (PAUSE, RESUME, CANCEL, CONFIRM, RETRY_STEP, SKIP_STEP{count}, SET_MODE, SET_AUTHORITY…) có kiểm quyền.
* HMI đổi route thành order (`core/order_builder.py`, giữ đúng ngữ nghĩa task song song/tuần tự/confirm/fork và Manual mode cũ) và **phản chiếu**
  `MissionState` lên các thành phần UI cũ (trạng thái từng waypoint, kẹt → Thử lại/Bỏ qua/Huỷ, xác nhận, Manual, Pause/Resume/Stop).
* `prefs["exec_mode"]`: `auto` (mặc định) = dùng executive khi nó sống, quyền LOCAL và robot ở AUTO; `off` = luôn dùng bộ chạy cũ; `on` = luôn dùng executive.
  Executive im lặng 3,5 s sau khi gửi order → tự quay về bộ chạy cũ. Robot ở MANUAL → bộ chạy cũ (executive sẽ từ chối).
* Executive: lưu order xuống đĩa (`~/.agv/executive/`), khởi động lại khôi phục ở trạng thái **PAUSED** chờ RESUME; ack order tại `/agv/mission/ack`;
  lịch sử order tại `/agv/mission/history` (đối soát với ACS). `MissionState.STATE_WAITING_CONFIRM = 8` (hằng số mới, không đổi layout msg).
## Tự chủ khi mất ACS
* Cầu nối MQTT theo dõi **heartbeat của ACS server** (`acs/v1/server/heartbeat`) chứ không chỉ kết nối broker; phát `/agv/acs/link`. Mất ACS = `E015`.
* Executive: mất ACS ≥ `acs_lost_after_s` (10 s) → xin quyền `LOCAL_HMI`, KHÔNG cắt order đang chạy; khi rảnh và đang AUTO → chạy **chương trình tự chủ**
  (lộ trình chọn trong HMI → tab Robot → "TỰ CHỦ KHI MẤT ACS"; lặp lại, giảm tốc qua `/speed_limit`). Bước chờ ACS mở khóa (`released=false`) quá
  `unreleased_timeout_s` khi ACS đã mất → huỷ gọn order thay vì chờ vô hạn.
* ACS trở lại ổn định `acs_restore_hold_s` (10 s) → dừng chương trình sau vòng hiện tại, **trả quyền khi robot rảnh** (không giật giữa chừng).
  `handback_mode: operator` để người vận hành tự bấm. *Cô lập ACS*: bỏ qua mọi order/lệnh từ ACS, không bao giờ tự trả quyền, cờ lưu bền.
## Kiểm thử
`agv_executive/test` (31 test: lõi failover, lược đồ/lưu trữ, node qua rclpy giả), `agv_comm_mqtt/test`, `agv_hmi/test/test_exec_pure.py`
và `test_exec_e2e.py` (MainWindow thật + ExecutiveNode thật nối qua signal/topic). Toàn bộ test HMI có sẵn cho kết quả giống hệt bản gốc.
Chưa chạy trên robot thật / ROS thật — xem mục "Cần kiểm tra trên robot" trong tài liệu ACS.
