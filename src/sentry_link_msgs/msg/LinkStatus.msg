# The link to the chassis board, and the board's answer (NavAck 0x20) to our velocity commands.
std_msgs/Header header

# The link is open and a packet arrived in the last 0.5 s.
bool connected
# The board clock estimate is fresh. Without it nothing the board measures is published, and
# velocities go out without a reference time.
bool clock_synced
# A NavAck has arrived since the link opened. The fields below mean nothing until then.
bool ack_received

uint8 RESULT_EXECUTING = 0
uint8 RESULT_NO_CHASSIS_CONTROL = 1     # the remote is not in the navigation mode
uint8 RESULT_ROBOT_DISABLED = 2         # the remote is off, lost or not armed
uint8 RESULT_CHASSIS_BOARD_OFFLINE = 3
uint8 RESULT_CHASSIS_FAULT = 4
uint8 RESULT_COMMAND_EXPIRED = 5        # in the navigation mode, but no command in the last 100 ms
uint8 RESULT_PROTOCOL_MISMATCH = 6
uint8 result

uint8 OWNER_NONE = 0
uint8 OWNER_PC = 1
uint8 OWNER_BOARD = 2
uint8 OWNER_REMOTE = 3
uint8 chassis_owner

uint8 ROTATION_FOLLOW_COMMAND = 0
uint8 ROTATION_SPIN = 1
uint8 ROTATION_FOLLOW_GIMBAL = 2
uint8 rotation_mode

uint16 last_sequence
uint8 protocol_version
