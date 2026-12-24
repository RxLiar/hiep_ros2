# 4.29.0 - kết quả từng lệnh gửi PLC
builtin_interfaces/Time stamp
string  command             # CV | LED | HORN | AUX | FORK | STOPALL
string  description
bool    ok
string  reason              # rỗng nếu ok; SAFETY_ACTIVE, DESTINATION_OCCUPIED, LINK_LOST, EXPIRED, NO_REPLY...
float32 latency_ms          # từ lúc nhận lệnh tới lúc có kết quả
