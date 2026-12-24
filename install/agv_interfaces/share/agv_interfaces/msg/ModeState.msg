# Operating mode & dispatch authority of the robot (owned by mode_manager). Topic /agv/mode, latched.
uint8 MODE_AUTO        = 0
uint8 MODE_MANUAL      = 1
uint8 MODE_MAINTENANCE = 2
uint8 MODE_FAULT       = 3
uint8 MODE_ESTOP       = 4

uint8 AUTHORITY_NONE      = 0
uint8 AUTHORITY_LOCAL_HMI = 1
uint8 AUTHORITY_ACS_AUTO  = 2

std_msgs/Header header
uint8  mode
uint8  requested_mode
bool   transition_allowed
string reason
string[] blocking_errors
uint8  dispatch_authority
string authority_owner
