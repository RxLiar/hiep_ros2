# 4.30.0 - số liệu đầy đủ của pin (BMU). Số chưa biết: float = NaN, int = -1, chuỗi rỗng.
std_msgs/Header header
bool    online              # có điện áp, dòng, SOC mới trong rx_timeout_s
string  transport           # can | serial | sim
string  detail              # lý do khi mất liên lạc (tiếng Việt, cho kỹ sư)
float32 age_s               # tuổi số liệu chính, -1 = chưa có
uint32  rx_count
uint32  tx_count
uint32  error_count
float32 voltage_v
float32 current_a           # dương = sạc, âm = xả
float32 temperature_c
int16   soc_pct
int16   soh_pct
float32 remaining_ah
float32 remaining_wh
int32   time_to_full_min
int32   time_to_empty_min
int32   cycles
bool    charging
# bit 0 quá áp, 1 thấp áp, 2 quá dòng sạc, 3 quá dòng xả, 4 nóng, 5 lạnh, 6 lỗi BMU, 7 lỗi quạt
uint16  status_bits
string  part_number
int16   cells
int16   fw_version
