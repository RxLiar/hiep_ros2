# 4.34.0 — HMI thành ứng dụng Linux, app ACS trên tablet, logo công ty (23/12/2026)

Cài sau 4.33.0 (robot) và ACS 4.32.0.

## 1. AGV HMI: bấm icon là chạy
```bash
cd ~/hiep_ros2/src && unzip -o ~/Downloads/agv_4.34.0_hmi_app.zip
cd ~/hiep_ros2 && colcon build --packages-select agv_hmi --symlink-install && source install/setup.bash
ros2 run agv_hmi install_app             # icon trong menu ứng dụng và trên màn hình nền
```
- Chạy `install_app` trong đúng terminal anh vẫn mở HMI: mở bằng icon thì không đọc `.bashrc`, nên bộ cài ghi lại `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION`... Đổi các biến này thì chạy lại `install_app`.
- `--tu-mo`: tự mở HMI khi đăng nhập máy (màn hình trên xe). `--go`: gỡ icon.
- Bấm hai lần không mở hai HMI. Nếu không mở được thì hiện hộp thoại nêu lý do. Nhật ký ở `~/.agv_hmi/logs/`.
- Lần đầu Ubuntu có thể hỏi: bấm chuột phải vào icon trên màn hình nền, chọn *Allow Launching*.
- Logo nằm trong gói. Trước đây HMI đọc `/home/hiep0247/Downloads/TBD_logo.png`, máy khác không có.
- Icon chỉ mở HMI, không tự chạy phần mềm xe (KEYA, PLC, Nav2).

## 2. App ACS trên tablet
**Cách 1, cài ngay:** chép `ACS_tablet_4.34.0.apk` vào tablet rồi mở (cho phép cài từ nguồn không xác định), hoặc `adb install ACS_tablet_4.34.0.apk`.
Gỡ app cũ trên tablet trước, vì file này ký bằng khoá thử khác với khoá trên máy anh. Dữ liệu nằm ở ACS nên không mất.

**Cách 2, tự dựng từ nay về sau:**
```bash
cd ~/tbd_amra_platform && unzip -o ~/Downloads/acs_4.34.0_tablet.zip
cd acs_tablet_app && ./lam_apk.sh           # ra ~/tbd_amra_platform/ACS_tablet_4.34.0.apk ; thêm --cai để cài qua USB
```
Script tự lấy giao diện mới nhất từ `acs_server/web_hmi`, chứng chỉ CA hiện tại, icon và số phiên bản.

**Để tablet nối được ACS:** cùng mạng; mở `https://<IP máy ACS>:8443`; chứng chỉ `server.crt` phải ghi đúng IP đó (`lam_apk.sh` in ra danh sách IP). Mặc định là 192.168.1.20.

Mới trong app: nhớ địa chỉ máy chủ và tài khoản (không nhớ mật khẩu); báo rõ cần kiểm gì khi không nối được; hiện số phiên bản trong Cài đặt; nối được ACS ở IP khác 192.168.1.20 nếu chứng chỉ do CA nội bộ ký.

## 3. Tinh chỉnh khi chạy động cơ thật
| Cần chỉnh | Ở đâu | Có tác dụng |
|---|---|---|
| Tốc độ tối đa, tốc độ quay | HMI | Ngay |
| Tăng / giảm tốc, độ êm, theo loại hàng | HMI → Cài đặt → Gia tốc theo loại hàng | Ngay |
| Vùng dừng, vùng chậm, giảm tốc theo khoảng trống | HMI → Robot & An toàn | Ngay |
| Bù lệch khi cập băng tải (dọc / ngang / góc) | HMI → tác vụ băng tải của điểm | Lần cập sau |
| Bám đường: lắc, cắt cua | Thử: `ros2 param set /controller_server FollowPath.min_lookahead_dist 1.0` | Ngay, mất khi tắt Nav2 |
| | Giữ lại: `mec_mobile_navigation/config/navigation_diff.yaml`, generate | Mở lại Nav2 |
| Tỉ số truyền, chiều motor, đường kính bánh, khoảng cách bánh | `agv_config/config/models/tbd_amra.yaml`, generate | Mở lại node KEYA và Nav2 |
| Tốc độ, sai số cho phép khi cập | `agv_docking/config/conveyor_dock.yaml` | Mở lại node docking |
| PI vòng tốc độ motor (rung, hú, đáp ứng chậm) | Phần mềm KEYA, tham số 0007 / 0008 và 0037 / 0038 | Tắt nguồn driver bật lại |

generate = `ros2 run agv_config agv_config generate TBD_AMR_01_RSA`

Chỉnh theo thứ tự này, vì phần sau dựa vào phần trước:
1. **Chiều quay và tỉ số truyền** (`keya_check`).
2. **Đường kính bánh:** chạy thẳng 5 m, đo thước. Đường kính mới = đường kính cũ × quãng đo thật ÷ quãng HMI báo.
3. **Khoảng cách bánh:** quay tại chỗ 10 vòng theo odometry bánh xe. Khoảng cách mới = khoảng cách cũ × góc odometry báo ÷ góc quay thật.
4. **PI motor**, khi có đủ tải.
5. **Gia tốc và quãng dừng.**
6. **Bám đường:** lắc trái phải thì tăng `min_lookahead_dist`; cắt cua thì giảm. Mỗi lần đổi 0,1–0,2.
7. **Docking.**

## Đã kiểm
- HMI: mở từ icon với môi trường trống, ROS 2 thật, thấy xe giả và node KEYA; 149 test đạt.
- App tablet: giao diện lấy ra từ chính file APK, chạy trong Chromium khổ 1280 × 800, nối ACS thật qua HTTPS; đăng nhập và mở đủ 9 trang, không lỗi. Mã Android trong APK giống hệt bản anh build 12/12. ACS 132 test đạt.

## Chưa kiểm
- **APK chưa cài trên tablet Android thật.** Ở đây không có máy Android.
- `lam_apk.sh`: bước Gradle chưa chạy thật (không tải được Android SDK); các bước còn lại đã thử.
- Icon trên màn hình GNOME thật (mới thử trên màn hình ảo).

## Cần biết
Màn hình đăng nhập ACS đang điền sẵn tài khoản engineer kèm mật khẩu. Ai cầm tablet cũng vào được với quyền kỹ sư. Nên bỏ phần điền sẵn và đổi mật khẩu trước khi đưa cho người vận hành.
