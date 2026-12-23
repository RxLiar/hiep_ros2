# CHANGES 4.31.0 — ACS và executive chạy mượt; mô phỏng đội xe trên web

Hai gói, nên cài cả hai:
- `acs_4.31.0_smooth_sim.zip` → giải nén đè lên `~/tbd_amra_platform` (đã gồm cả 4.28.4).
- `agv_4.31.0_smooth.zip` → giải nén đè lên `~/hiep_ros2/src` sau 4.30.1.

## Cài
```
cd ~/tbd_amra_platform/acs_server && docker compose up -d --build
cd ~/hiep_ros2 && colcon build --packages-select agv_executive agv_hmi --symlink-install
```
Robot còn ở 4.30.1 vẫn chạy được với ACS mới (mô phỏng: không chạm, xong 20/24, 18/18, 67/70) nhưng dừng nhiều hơn, khoảng 150-175 lần/km.
`ACS_DATA_DIR` phải nằm trong volume của Docker thì order mới còn sau khi tạo lại container (file `docker-compose.yml` không có trong mã anh gửi nên chưa kiểm được).

## Xem mô phỏng
Chạy ACS thật và `agv_executive` thật, thân xe giả lập. Không cần ROS, Docker, broker. Hướng dẫn: `acs_server/devtools/fleet_sim/README.md`.

## Lỗi đã sửa
Phần lớn lộ ra khi chạy mô phỏng trên bản cũ, phần còn lại tìm thấy khi đọc mã.

1. **Xe dừng ở từng nút khi chạy lệnh ACS**, quay về 0° rồi quay lại. Nay hướng xe theo hướng đi, qua nút không dừng khi nút kế đã mở; ACS mở thêm đường thì xe nối dài đường đang chạy mà không dừng.
2. **Nút đã đi qua bị khoá lại tới hết order**, nhiều xe thì kẹt cứng. Nay nhả khi đuôi xe đã ra khỏi nút.
3. **ACS cấp nút mà không xét thân xe khác** (xe không có việc, xe chạy quyền LOCAL_HMI, sau khi ACS khởi động lại). Nay xét kích thước xe, lề 0,3 m.
4. **Mất một gói tin là một xe bị giao hai order.** Nay mỗi xe một order; order chưa nhận được gửi lại mỗi 5 s, quá 60 s thì báo.
5. **Nhiệm vụ đang chở hàng bị huỷ nhầm** khi ACS huỷ một lệnh đỗ xe cũ. Lệnh CANCEL nay luôn ghi mã order; xe bỏ qua lệnh huỷ của order khác.
6. **ACS khởi động lại thì mất hết order.** Nay order lưu ở `orders.sqlite3` trong `ACS_DATA_DIR`, nhiệm vụ chạy tiếp.
7. **Trạm sạc bị giữ mãi** sau khi huỷ order sạc; gọi một xe làm việc thì xe khác mất trạm sạc.
8. **Chọn xe theo đường chim bay** → nay theo quãng đường trên làn. Không có làn tới đích thì báo lỗi; trước đây xe được lệnh chạy thẳng tới đích.
9. **Xe đứng yên không ai biết**: nay có sự cố "Xe đứng yên" kèm lý do, tự đóng khi xe chạy lại. Lỗi mức `stop` / `safety` của xe trước đây không bao giờ lên mục sự cố, nay có.
10. **Xe rảnh chắn đường**: ACS cho dời đi; nhiều xe rảnh chắn nối nhau thì dời từ xe ngoài cùng.
11. **Một lỗi thoáng qua của Nav2 làm hỏng cả nhiệm vụ**: executive thử lại 3 lần, cách 3 s.

## Biến / tham số mới
ACS: `ACS_LOCK_AHEAD_M` (6), `ACS_BODY_MARGIN_M` (0,3), `ACS_STUCK_ALERT_S` (30). Executive: `nav_retry_max` (3), `nav_retry_s` (3,0).

## Kết quả mô phỏng
| Tình huống | Bản cũ (4.28.4 + 4.30.1) | 4.31.0 |
|---|---|---|
| Vòng một chiều, 4 xe, 30 phút | xong 0/24, 242 lần dừng/km | xong 22/24, 23 lần dừng/km |
| Lưới hai chiều, 6 xe, 30 phút | xong 4/18, 234 lần dừng/km, **1 lần chạm** | xong 18/18, 67 lần dừng/km |
| Xưởng 72 × 40 m, 20 xe, 40 phút | xong 2/70, 249 lần dừng/km | xong 69/70, 40 lần dừng/km |
| Xưởng 72 × 40 m, 28 xe, 60 phút, 200 nhiệm vụ/giờ | không chạy | xong 178/183, 46 lần dừng/km |

Mọi lần chạy bản mới: 0 lần thân xe chạm nhau, 0 lần vào nút của xe khác.

Kịch bản xấu, 5 xe, 40 phút, trên cả vòng và lưới: ACS khởi động lại 3 lần, một xe mất mạng 2 phút, hai xe pin yếu, huỷ ngẫu nhiên, mất 30 % gói lệnh. Không kịch bản nào kẹt.

## Đã kiểm
- Cây sạch (mã gốc + các bản trước + gói này), môi trường Python mới cài từ `requirements.txt`: ACS 131 test, `agv_executive` 128 test, `agv_hmi` 140 test, đều đạt. Có 33 test mới; 7 trong 8 test mới của executive hỏng khi chạy trên mã 4.30.1.
- Màn hình mô phỏng và giao diện ACS mở thật trên trình duyệt, kể cả nút ngắt mạng, đặt vật cản, pin yếu.

## Chưa kiểm
- **Chưa chạy với broker MQTT, Docker, ROS, Nav2 và xe thật.**
- Mô phỏng không có: Nav2/costmap, sai số định vị, lidar, trượt bánh, trễ mạng. Docking chỉ là lùi thẳng, không qua `agv_docking`.
- Việc nối dài `follow_path` khi xe đang chạy dựa vào `controller_server` nhận goal mới mà không dừng. Cần xem trên Gazebo hoặc xe thật.

## Hạn chế
- Lưới hai chiều vẫn dừng nhiều (khoảng 50-90 lần/km, vòng một chiều 17-45). Nên vẽ làn một chiều ở nơi đông xe.
- Số chỗ đỗ ít hơn số xe rảnh thì xe rảnh đỗ trên làn; ACS dời được nhưng mất thời gian.
- Các nút tuyến mẫu "R1: HOME_01 → DROP_01" ở trang Bản đồ đội xe là chữ viết sẵn, không khớp đồ thị thật.
