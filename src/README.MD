# mec_mobile_robot Thai Binh Duong #  V4.12.1


Chương trình AMR cho Thái Bình Dương. Mục tiêu điều khiển robot AMR đội nhóm làm việc trong nhà máy. Chương trình sẽ gồm phần mềm gia diện HMI, chương trình ACS và máy chủ ACS điều phối toàn bộ giao thông đội hình AMR đồng thời quan sát vị trí các robot, chương trình navigation sẽ điều hướng độc lập SLAM.

- APP HMI chạy trong agv_hmi chạy chương trình app local trên AGV, bật chương trình máy Server. 
 Trong navigation screen, waypoint khi setup chưa ghi tên lựa chọn vị trí waypoint mà mới chỉ ghi 1,2,3.... Và chưa thế hiện đường đi trực quan trên map từ điểm đến với nhau, nên cần bổ sung. Tôi cần navigation screen thông minh, đẹp và cấu trúc hợp lý hơn. 



+ HMI hiện tại có chức năng điều phối nhiệm vụ mission làm việc của AMR. cần Quản lý phân phối thống nhất lại nhiệm vụ giữa ACS và agv_hmi. 

- ACS server hiện đã có giao diện nhưng chức năng chưa được kiểm duyệt và kết nối thực tế hoạt động với từng robot. 

- ACS server sẽ chạy như một app trên linux. (hiện đã có giao diện app acs trên web và APP apk để theo dõi acs trên tabled )
