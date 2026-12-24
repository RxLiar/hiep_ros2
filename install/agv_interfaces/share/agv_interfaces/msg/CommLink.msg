# Health of ONE communication link (one CAN bus, one OPC UA station, the MQTT broker, the gateway ...).
uint8 STATE_UNKNOWN      = 0
uint8 STATE_CONNECTED    = 1
uint8 STATE_DEGRADED     = 2
uint8 STATE_DISCONNECTED = 3

string name                # can0, mqtt, opcua:ST_A, gateway
string protocol            # can | mqtt | opcua | http
uint8  state
float32 last_rx_age_s      # seconds since the last frame / message / heartbeat received; -1 = never
uint64 rx_count
uint64 tx_count
uint64 error_count
float32 latency_ms         # round trip where it can be measured, -1 otherwise
string last_error_code     # E0xx of the last error of this link, "" if none
string detail
