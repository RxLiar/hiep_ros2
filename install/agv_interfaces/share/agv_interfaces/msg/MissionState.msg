uint8 STATE_IDLE             = 0
uint8 STATE_EXECUTING        = 1
uint8 STATE_PAUSED           = 2
uint8 STATE_WAITING_TRANSFER = 3
uint8 STATE_CHARGING         = 4
uint8 STATE_COMPLETED        = 5
uint8 STATE_FAILED           = 6
uint8 STATE_CANCELLED        = 7
uint8 STATE_WAITING_CONFIRM  = 8

std_msgs/Header header
string order_id
string order_type
string source
uint8  state
uint16 current_step_index
uint16 total_steps
string current_station
float32 progress_pct
string error_code
string detail
