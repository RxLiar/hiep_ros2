# 4.29.0 - trạng thái đầy đủ của PLC IO Mega2560, một nguồn duy nhất. Phát sau mỗi POLL (20 Hz), 5 Hz khi mất kết nối.
std_msgs/Header header
bool    online              # có dữ liệu trong 1 s gần nhất
string  port
string  firmware
uint32  uptime_ms
float32 age_s               # tuổi dữ liệu, -1 = chưa có
float32 rtt_ms              # POLL -> ACK, -1 = chưa có
uint32  rx_count
uint32  tx_count
uint32  crc_errors_host
uint32  crc_errors_plc
uint32  nack_count
uint32  retry_count
uint32  dropped_count       # lệnh bị bỏ vì quá tuổi / mất cổng
# đầu vào đã lọc rung và hiểu theo nghĩa vận hành
bool    estop
bool    stop_button
bool    start_button
bool    bumper_left
bool    bumper_right
bool    charge_contact
bool    relay_fault         # nhấn E-stop nhưng rơ-le không nhả
bool    horn
uint8   sensor_mask         # bit 0..7 = cảm biến 1A 1B 2A 2B 3A 3B 4A 4B
uint8   cargo_mask
uint8   running_mask
uint8   fault_mask
uint8[4] conveyor_mode      # 0 nghỉ, 1 nhận, 2 trả, 3 lỗi
uint8   tower_light_mask
# đầu nối trên bo (firmware >= 0.7.0)
bool    raw_valid
uint32  x_mask              # bit n = Xn đang có tín hiệu (opto dẫn)
uint32  y_mask              # bit n = Yn đang bật
