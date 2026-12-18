# Liveness of a critical node. Topic /agv/heartbeat/<node>, best effort, 1-2 Hz.
# A watchdog (agv_diagnostics) raises E019 when it stops.
uint8 STATE_OK       = 0
uint8 STATE_DEGRADED = 1
uint8 STATE_FAILING  = 2

std_msgs/Header header
string node
uint8  state
string detail
