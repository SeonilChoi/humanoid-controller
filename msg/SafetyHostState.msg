# Controller -> safety_link node, one message per controller tick: the HOST_CMD fields. The safety_link node feeds
# the ESP32 heartbeat counter once per new tick, so the counter stops when the controller's loop stops.
builtin_interfaces/Time stamp
uint32 tick                  # +1 per controller tick
uint8 mode                   # ESP32 MODE_JOYSTICK 0 / MODE_AUTONOMOUS 1 (frame.h; not RobotStatus.mode)
bool power_req
bool soft_estop
bool stood
bool estop_latched           # the controller's latched emergency stop (a re-arm is refused while set)
uint32 rearm_request_seq     # +1 per operator re-arm request (combo on the pad)
uint32 tof_cal_request_seq   # +1 per ToF floor calibration request
