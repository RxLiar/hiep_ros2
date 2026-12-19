# Hợp đồng ACS ↔ robot (4.14.0)

## 1. Việc ACS server PHẢI làm
| Việc | Chi tiết |
|---|---|
| **Heartbeat** | Publish `acs/v1/server/heartbeat` (QoS 0, nội dung tuỳ ý, vd `{"ts":...}`) mỗi 2–5 s. Robot coi ACS mất nếu im quá `acs_heartbeat_timeout_s` (15 s) — kể cả khi broker vẫn sống. |
| Bật chế độ bắt buộc | Sau khi ACS đã gửi heartbeat: đặt `acs_heartbeat_required: true` trong `mqtt_bridge.yaml`. Mặc định `false` để ACS cũ (chưa gửi heartbeat) không bị coi là mất. |
| **Đối soát** | Robot publish `acs/v1/<robot>/history` (QoS 1) khi có thay đổi và mỗi lần nối lại broker: `{"robot_id","orders":[{order_id, order_type, source, state, step_index, total_steps, error_code, detail, finished_at}]}` (20 order gần nhất). Quy tắc: bản ghi **mới nhất** của một `order_id` là đúng (một order có thể FAILED rồi COMPLETED sau khi thử lại). Đừng giao lại order đã COMPLETED/CANCELLED. `source = STANDALONE` là chương trình tự chủ cục bộ, không phải đơn của ACS. |
| Đọc trạng thái tự chủ | `acs/v1/<robot>/state` có thêm khoá `autonomy`: `failover` (ONLINE/SUSPECT/AUTONOMOUS/RESTORING/ISOLATED), `acs`, `isolated`, `has_program`, `program`, `running`, `cycles`, `speed_pct`, `handback_ready`. Trạng thái mission có thêm giá trị `WAITING_CONFIRM`. |

## 2. Hành vi khi mất / có lại ACS
1. Mất liên lạc: robot **không dừng**. Order ACS đang chạy được chạy hết (bước `released=false` chờ tối đa `unreleased_timeout_s`, sau đó huỷ gọn, `E015`).
2. Sau `acs_lost_after_s` (10 s) robot chuyển quyền sang `LOCAL_HMI`. Trong lúc này order từ ACS bị từ chối (ack `authority=LOCAL_HMI`).
3. Robot rảnh + ở AUTO + có chương trình tự chủ → chạy chương trình (lặp, tốc độ giảm). Không có chương trình → đứng yên ở quyền local.
4. ACS trở lại ổn định `acs_restore_hold_s` (10 s) → robot dừng chương trình sau vòng hiện tại và **tự yêu cầu `ACS_AUTO`** khi rảnh. ACS không cần làm gì; sau khi `authority=ACS_AUTO` xuất hiện trong state, ACS giao việc bình thường.
5. Bị cô lập (người vận hành bấm): robot bỏ qua mọi order/instant action từ ACS và không tự trả quyền cho tới khi bỏ cô lập tại HMI.

## 3. Mở rộng lược đồ order (tương thích ngược)
Order cũ của ACS chạy như trước. Executive còn hiểu thêm các action `CONFIRM`, `LOCAL_TASK`, `LOCAL_TASK_GROUP`, `FORK_LIFT|LOWER|INSERT|RETRACT`;
`FORK_*` nhận `params` (độ cao, độ sâu…) chuyển nguyên cho `/forklift/command`. Order sai lược đồ bị từ chối có lý do tại `/agv/mission/ack`
(hiện chỉ ở ROS; ACS thấy kết quả qua state/history).
Instant action mới dùng được từ ACS: `RETRY_STEP`, `SKIP_STEP` (`params.count` = số bước bỏ), `CONFIRM`.

## 4. Lưu ý bảo mật
Instant action `SET_AUTHORITY` từ ACS **vẫn lấy lại được quyền** kể cả khi robot đang ở LOCAL (hành vi có sẵn, cần cho ACS tiếp quản). Nếu nghi ngờ ACS bị xâm nhập,
dùng *Cô lập ACS* tại HMI — khi đó mọi lệnh từ ACS (kể cả SET_AUTHORITY) bị bỏ qua. Nên bổ sung TLS hai chiều / ký order ở giai đoạn sau.

## 5. Cần kiểm tra trên robot (chưa kiểm chứng được ở môi trường dựng test)
* Build lại `agv_interfaces` (thêm `STATE_WAITING_CONFIRM`) rồi `agv_executive`, `agv_comm_mqtt`.
* Executive publish `/speed_limit` (nav2_msgs/SpeedLimit, phần trăm) để giảm tốc khi tự chủ: kiểm tra Nav2 `controller_server` của bạn có nhận topic này
  (`speed_limit_topic`, mặc định `speed_limit`) và plugin controller hỗ trợ giới hạn tốc độ. Không có thì robot tự chủ vẫn chạy nhưng không giảm tốc.
* Service `/agv/authority/set` do `agv_control` có thể từ chối trong một số trạng thái (lỗi, E-stop): executive thử lại mỗi 5 s.
* Robot phải ở **AUTO** để executive nhận order / chạy chương trình tự chủ (không tự bật AUTO). HMI có nút *Chuyển AUTO* khi đang ở quyền local + MANUAL.
* Tham số executive (declare_parameter): `failover_enabled`, `acs_lost_after_s`, `acs_restore_hold_s`, `handback_mode` (auto_idle|operator), `acs_link_stale_s`,
  `unreleased_timeout_s`, `state_dir`, `conveyor_topic`, `robot_id`.
