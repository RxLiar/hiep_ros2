"""version.py — Nguồn version duy nhất cho toàn app.

v5.5.6: HMI tự mở phần nhận việc từ ACS (mode_manager, agv_executive), có công tắc; người ở xe cao hơn ACS: DỪNG, Huỷ, lấy quyền được cả khi xe đang chạy việc của ACS.
v5.5.5: đi thang máy sang tầng khác thì HMI theo đúng bản đồ xe đang chạy (trước đây vẫn coi là tầng cũ); hướng cửa thang gửi lên ACS.
v5.5.4: nút Gửi lên ACS cho bản đồ và lộ trình (trang Lộ trình, Kho bản đồ, Xem và lái), theo dõi tới khi ACS duyệt; ACS biết bản đồ xe đang chạy ngay khi mở Nav2.
v5.5.3: tự mở chương trình nối ACS, công tắc Nối tới ACS, nút Kiểm tra thử đúng cổng MQTT.
v5.5.1: báo khi quét còn thiếu tấm phản quang và thêm tấm còn sót sau một lần chạy thử; nút Ra khỏi giá, hướng dẫn khi vào giá bị lỗi; gửi cài đặt nhận hàng lên ACS cùng lộ trình.
v5.5.0: màn hình cài đặt điểm nhận hàng dạng cây (gương phản quang, vị trí dừng tới mm, đường vào ra riêng, chạy thử); Nav2 chỉ đưa xe tới điểm chờ.
v5.4.2: giữ và kéo vạch ↔ giữa hai khung để đổi độ rộng ở mọi trang; nội dung khung công cụ không còn bị cắt khi điểm có tác vụ băng tải.
v5.4.1: cắm pin là HMI tự hiện mức pin: HMI tự mở node đọc pin khi chưa ai mở, rút cáp thì hiện "—", cắm lại thì tự hiện lại.
v5.4.0: gửi ACS hướng lăn, số cảm biến, chân cảm biến của từng băng tải để ACS vẽ đúng hình xe.
v5.3.0: Cài đặt có trang Dẫn đường (thông số Nav2: cách tường, né vật cản, vào cua, tới đích) kèm giải thích; khung hai bên trang Lộ trình không còn tràn khỏi cửa sổ.
v5.2.2: nhận tay cầm USB phổ thông (Microntek / DragonRise 12 nút); lái tay luôn đi được kể cả khi sát vật, chạm bumper, mất lidar, chỉ chậm lại.
v5.2.1: HMI tự mở chương trình tay cầm khi chưa ai mở (trước đây chỉ control.launch.py mở); báo rõ khi thiếu quyền đọc, sai driver;
        sửa lệnh lái tay (joystick màn hình và tay cầm) mất hút khi chạy Nav2 mà không có mode_manager.
v5.2.0: lái bằng tay cầm PS5 (agv_control/gamepad_teleop_node): giữ L1 để lái, L1 + R1 chạy nhanh, R2 phanh; HMI hiện tay cầm, pin, lý do xe không chạy; chỉnh tốc độ tay cầm trong Cài đặt.
v5.1.2: chạm joystick là giành lái (tạm dừng chuyến, chuyển lái tay), thoát kẹt chậm trong vùng dừng, báo rõ vì sao không lái được; icon đúng trên thanh dock; Đội xe: sắp lại cụm làn đường ACS, báo khi tệp làn không khớp bản đồ.
v5.1.1: cờ các nước ở chỗ chọn ngôn ngữ; logo nhúng sẵn trong mã; thanh trên khi chưa kết nối đổi từ xám sang xanh đậm.
v5.1.0: nút ẩn xuống / phóng to / đóng ở góc trên phải (đóng thì hỏi lại); ảnh nhỏ đường đi trên từng thẻ lộ trình; trang Pin & sạc cho biết xe đã tự
        về sạc được chưa và thiếu gì, có nút Về sạc ngay; HMI theo đúng chuyến khi xe tự đi sạc rồi chạy tiếp; trạm gắn với bản đồ; đi tới trạm không
        khởi động lại Nav2; không chạy hai bộ an toàn cùng lúc.
v5.0.0: giao diện mới: menu 6 mục, thanh trạng thái một câu, Trang chủ vẽ xe theo cấu hình băng tải, Cài đặt kiểu Windows 11, sáng / tối,
        co giãn cửa sổ bằng chuột; tài khoản admin (kỹ sư) và amr (nâng cao); đủ 5 thứ tiếng, đổi ngôn ngữ tại chỗ; số băng tải, cảm biến, hướng lăn,
        tốc độ băng tải đặt được trên HMI; tham số Nav2, executive, cầu MQTT chỉnh trong Cài đặt; MES đọc trạng thái xe qua HTTP (tắt sẵn).
v4.34.0: cài như ứng dụng Linux (ros2 run agv_hmi install_app): icon trong menu và trên màn hình nền, nhật ký, báo lỗi khi không mở được.
v4.33.0: lỗi driver KEYA hiện bằng chữ (trái / phải, tên lỗi), báo khi node tự tắt cả hai motor và khi chưa khai báo tỉ số truyền;
        không còn báo lỗi nhầm lúc motor đang tắt.
v4.32.0: joystick đi qua mode_manager khi nó đang chạy (/cmd_vel_teleop); mở Nav2 / Dựng Maps đúng đồng hồ (xe thật hay Gazebo) và
        đúng cấu hình đã sinh của robot.
v4.30.0: đọc pin Tabos (CAN / serial), HMI hiện mức pin, trạng thái sạc và bảng chi tiết; báo khi mất dữ liệu pin.
v4.29.0: trang Chẩn đoán -> PLC I/O (từng đầu nối, đường truyền, nhật ký, thử đầu ra), chip PLC, báo lý do khi PLC từ chối lệnh.
v4.28.3: hiện E-stop phần cứng đúng topic theo model xe (/agv/estop_hw); lệnh PLC cũ không chạy muộn, lệnh dừng không bị mất.
v4.27.0: hồ sơ gia tốc theo loại hàng (hệ số tăng dần riêng cho tăng / giảm tốc, robot định hình trong safety_monitor),
        bù sai số docking băng tải (dọc / ngang / góc) theo từng tác vụ.
v4.26.1: cài đặt gia tốc / giảm tốc (trang Cài đặt -> Nav2 velocity_smoother + joystick), panel phải Dựng Maps / Lộ trình
        dạng tab, sửa Nav lỗi sau khi Dựng Maps, Fleet monitor nạp JSON đồ thị ACS + hiện ảnh map.
v4.26.0: bảng người vận hành (Xác nhận / Tạm dừng / Tiếp tục / Đặt vị trí / Báo sự cố lên ACS), model xe gửi lên ACS,
        hoàn thiện tiếng Việt / Anh / Hàn (chuỗi viết cứng -> T() tra theo câu gốc, bổ sung tiếng Hàn cho khoá cũ).
v4.25.0: an toàn chủ động — giảm tốc theo khoảng trống trước/sau (tới 2 m/s), giám sát chất lượng định vị,
        nhớ & khôi phục vị trí có xác nhận, kiểm tra trước khi chạy mở rộng (motor, Nav2, định vị, route ↔ model xe).
        Từ bản này số phiên bản HMI đi theo số bản phát hành của hệ thống (4.18 … 4.25).
v4.12.1: Fleet — map chia sẻ cũng nằm trong ~/maps với tên file = Map ID trên mọi máy (Map Library + "Dùng trong Nav"), hiện tên gốc
        và mô tả/ngày; hộp thoại chia sẻ liệt kê map theo tên file, cảnh báo trùng; cùng nội dung map luôn báo cùng một Map ID.
v4.12.0: Fleet — chia sẻ map từ máy server tới mọi robot (Map ID = mã AGV + ngày + mô tả, robot bắt buộc nhận), ô IP máy server
        (unicast) + nút Kiểm tra mạng khi robot không vào được domain Fleet; sửa chữ vô hình ở theme light và trang Fleet bị tràn màn hình nhỏ.
v4.11.0: Fleet — bật Fleet Server và kết nối robot ngay trên giao diện (không gõ lệnh), có log, kiểm tra gói ROS, chip Fleet.
v4.10.0: Sidebar còn 6 thẻ chính (Home, Navigation, Mapping, Routes, Fleet, Settings), các trang khác thành tab con;
        chip trạng thái Safety / Nav2 / Mission trên thanh tiêu đề; Home hiện cả vận tốc góc.
v4.9.1: Mapping — mở map đã lưu (.yaml) để sửa tiếp, lưu ra tên mới.
v4.9.0: Mapping — sửa map bằng tay (bút, tẩy, đường thẳng, chữ nhật, làm dày/mỏng tường, hoàn tác/làm lại),
        đo nhiều điểm; mission tiếp tục chạy khi sang thẻ khác (thanh trạng thái + cảnh báo).
v4.8.0: Safety page có 2 lidar (mỗi cái 1 topic + pose riêng); Engineer tắt vùng safety khi teleop
        (công tắc trên joystick, tự bật lại khi chạy mission / mất HMI); sửa safety_monitor crash khi khởi động.
v4.7.0: thanh ẩn/hiện (panel, sidebar, nhóm, joystick), chế độ tập trung, animation.
v4.6.0: fork lift (loại robot, task pallet, bypass vùng đầu càng, trang Fork lift).
v4.5.0: bản đồ riêng của HMI (làm sạch + tường thẳng), cảnh báo, chẩn đoán, kiểm tra trước khi chạy, ...
v4.4.0: lớp phần cứng — nút Bật/Tắt motor (/motor_enable), thẻ PLC + E-stop,
        trạng thái driver KEYA, trang băng tải còn 8 cảm biến (4 belt x 2).

v4.3.0: thêm Stuck-handling (Thử lại/Bỏ qua/Huỷ khi mission gặp sự cố)
        + chế độ Auto/Manual trên Routes screen.
"""

APP_VERSION = "5.5.6"
ROS_DISTRO = "ROS2 Jazzy"


def full_label() -> str:
    return f"v{APP_VERSION} · {ROS_DISTRO}"
