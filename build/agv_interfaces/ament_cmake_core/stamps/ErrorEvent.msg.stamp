# One change of one error (raised / cleared / acknowledged). The catalog (error_catalog.yaml) gives
# the text, cause and fix for every code; the message only carries the code and the context.
uint8 CLASS_WARNING = 0    # keeps running, must be recorded
uint8 CLASS_STOP    = 1    # motion stopped; clears itself or needs a reset
uint8 CLASS_SAFETY  = 2    # stopped and latched; cleared only by an authorised acknowledgement

uint8 STATE_RAISED       = 0
uint8 STATE_CLEARED      = 1    # the condition ended and no acknowledgement was needed
uint8 STATE_ACKNOWLEDGED = 2    # an operator cleared a latched error
uint8 STATE_WAITING_ACK  = 3    # the condition ended but the error stays active until it is acknowledged

uint8 BLOCKS_AUTO   = 1         # bit mask of the modes this error forbids (while active)
uint8 BLOCKS_MANUAL = 2

builtin_interfaces/Time stamp
string code                # E001 ...
uint8  error_class
uint8  state
uint8  blocks              # BLOCKS_* bit mask, effective now (an escalated warning blocks more)
string source              # node or adapter that detected it
string detail              # free text for the log, not translated
string trace_id            # mission / order the robot was working on, "" if none
string config_hash
uint32 occurrences         # how many times this code was raised since boot
