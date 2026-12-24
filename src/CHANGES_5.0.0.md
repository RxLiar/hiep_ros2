# 5.0.0 — giao diện HMI mới (23/12/2026)

Gói robot. Cài đè lên 4.34.0. Ngoài `agv_hmi` có ba gói đổi ít: `agv_executive`, `agv_comm_mqtt`, `mec_mobile_navigation`.

## 1. Cài đặt

```bash
cd ~/hiep_ros2/src && unzip -o ~/Downloads/agv_5.0.0_hmi.zip
cd ~/hiep_ros2 && colcon build --packages-select agv_hmi agv_executive agv_comm_mqtt mec_mobile_navigation
source install/setup.bash            # fish: source install/setup.fish
ros2 run agv_config agv_config generate TBD_AMR_01_RSA     # bắt buộc: Nav2 đổi một thời gian chờ (mục 4)
ros2 run agv_hmi hmi
```

**Đăng nhập:** người vận hành vào thẳng. Tài khoản `admin` (kỹ sư) và `amr` (nâng cao) dùng mật khẩu anh đã đưa. Mật khẩu kỹ sư cũ không còn dùng được. Đổi cả hai trước khi giao xe: Cài đặt, Tài khoản.

Nếu app trước đây đang để nền tối thì vẫn mở nền tối, vì app nhớ lựa chọn cũ. Đổi ở Cài đặt, Hệ thống.

## 2. Theo 10 điểm anh đã duyệt

| Anh yêu cầu | Đã làm |
|---|---|
| 1. Trang chủ A | Hình xe vẽ theo cấu hình băng tải, càng nâng và lidar; một câu trạng thái trên thanh màu; cột phải là việc cần làm |
| 2. MES | Lệnh vẫn qua ACS. Thêm cổng cho MES đọc trạng thái xe: `GET http://<ip xe>:8088/api/v1/status`. Mặc định **tắt**, bật ở Cài đặt, Mạng & kết nối. Giới hạn được IP và đặt khoá |
| 3. Cỡ màn hình | Kéo mép hoặc góc cửa sổ bằng chuột; nhớ cỡ lần trước; toàn màn hình; ba cỡ chữ. Dùng được từ khoảng 1050 x 600 tới FHD |
| 4. Tài khoản | `admin`, `amr`, thêm được kỹ sư khác. Sai 5 lần thì chờ 30 giây. Mật khẩu lưu dạng băm |
| 5. Nền sáng | Mặc định sáng; có tối và theo máy |
| 6. Cài đặt thêm | Số băng tải 1 đến 4, cảm biến 1 đến 6 mỗi băng, lăn dọc hoặc ngang, nối tiếp hoặc cạnh nhau, tốc độ từng băng, đầu nối PLC từng cảm biến. Xe nâng: kích thước càng, pallet, độ cao |
| 7. Ngôn ngữ | Việt, Anh, Hàn, Nhật, Trung. Đổi ngay khi đang mở, không phải mở lại app |
| 8. Gọi kỹ thuật | Kêu còi trên xe (tối đa 3 phút, có nút tắt) và báo ACS |
| 9. Xem IO | Nhật ký, Chẩn đoán, PLC I/O: từng đầu nối X, Y, nhật ký thay đổi, thử đầu ra. Tên đầu vào theo cấu hình băng tải |
| 10. Tính năng cũ | Giữ đủ 15 trang cũ, gom vào 6 mục menu. Chỗ đổi vị trí ở mục 3 |

Cài đặt xếp như Windows 11: danh mục bên trái, có ô tìm. Các tham số Nav2 (nhìn trước, vào cua, sai số tới đích), thời gian xử lý khi gặp vật cản, khi mất ACS, địa chỉ ACS đều chỉnh được tại đây và gửi ngay cho node đang chạy. Giá trị lưu ở `~/.agv_hmi/node_params.yaml`.

## 3. Chỗ đã đổi vị trí

- Tốc độ xe và loại xe: từ trang Navigation / Dựng bản đồ / An toàn sang **Cài đặt, Điều khiển & di chuyển**.
- An toàn, Càng nâng, điều khiển Fleet: vào **Cài đặt**.
- Bảng số liệu tổng quan cũ: vào **Nhật ký, Chuyến đã chạy**.
- Đoạn hướng dẫn dài: gấp vào nút "Hướng dẫn".

## 4. Lỗi tìm ra khi chạy thử và đã sửa

- **Nav2 bỏ chuyến khi máy bận.** `default_server_timeout` là 20 ms, máy khựng một nhịp là cả chuyến hỏng. Đã tăng lên 200 ms. Phải chạy lại `agv_config generate` thì mới có tác dụng.
- **Đặt vị trí xong xe vẫn "mất định vị".** Xe đứng yên thì AMCL không tính lại nên độ bất định kẹt ở khoảng 0,45 m. HMI giờ yêu cầu AMCL khớp lại tại chỗ sau khi đặt vị trí.
- **Kiểm tra trước khi chạy báo "no pose" khi xe đứng yên quá 5 giây**, dù định vị vẫn tốt.
- HMI báo mất kết nối cả xe khi chỉ node KEYA tắt. Giờ hai việc này được báo riêng.
- Nav2 do HMI bật giờ có nhật ký ở `~/.agv_hmi/logs/navigation.log`.
- Đổi ngôn ngữ khi đang mở trước đây còn sót 162 chỗ tiếng Việt, nay không còn.

## 5. Đã kiểm

- HMI thật + ROS 2 Jazzy + Nav2 thật với xe mô phỏng: đặt vị trí, bấm Chạy, xe đi hai điểm và dừng cách đích 3 cm (lần đo quỹ đạo).
- 9 tham số Nav2 và 10 tham số executive đổi khi đang chạy, đọc lại đúng; giá trị ngoài khoảng bị từ chối.
- Kéo cỡ cửa sổ: 14 đến 19 ms mỗi bước trên máy thử 2 nhân, không card đồ hoạ.
- CPU của HMI ở Trang chủ 34 %, bản 4.34.0 là 47 % (cùng máy thử).
- Trên cây sạch (mã gốc + mọi overlay): test `agv_hmi` đạt hết, `agv_hmi` cài được. `agv_executive` 135 test đạt.
- Test hỏng sẵn từ trước, không phải do bản này: 2 của `agv_config`, 1 của `hiep_robot2` (chỉ hỏng trong môi trường thử).

## 6. Chưa kiểm

- Xe thật, PLC thật, KEYA thật, màn cảm ứng, tablet 11 inch.
- Kéo cỡ cửa sổ trên màn hình GNOME của máy anh.
- Đổi địa chỉ ACS khi đang chạy: đã có test, chưa thử với ACS có TLS.
- MES đọc trạng thái: đã thử trong máy, chưa thử với MES thật.
- Bản dịch Hàn, Nhật, Trung do tôi dịch. Nên nhờ người bản ngữ xem lại trước khi giao khách, nhất là các câu về an toàn.

## 7. Cần biết

- **Cảm biến giữa chỉ để xem.** Firmware 0.7.0 dừng băng theo cảm biến đầu và cuối. Muốn dừng theo cảm biến giữa phải sửa firmware. HMI vẽ sẵn cảm biến giữa ở X4 và X5, đấu khác thì đổi trong Loại xe.
- Cổng MES chạy trong HMI: tắt HMI thì MES không đọc được.
- Đổi sang tiếng Nhật / Trung mất vài giây trên máy thử, do phải nạp lại phông chữ.
- Bàn phím ảo khi đăng nhập có chữ, số và `. _ -`. Mật khẩu có ký tự khác thì cần bàn phím ngoài.
- Gói kèm hai file của 4.28.1 (`order_builder.py`, `waypoint_model.py`), vì bản mã anh gửi trước đây chưa có.
