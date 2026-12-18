# ESP32 safety board as the safety_link node sees it (hardware/safety LinkView + ESP_STATUS, frame.h).
# Package-local: proposed for humanoid_interfaces once the shape settles.
builtin_interfaces/Time stamp
bool port_open
bool hello_seen          # an ESP_HELLO arrived since the port was (re)opened
bool compatible          # that hello has the controller's protocol major
uint8 proto_major
uint8 proto_minor
uint8 fw_major
uint8 fw_minor
uint8 fw_patch
string git_hash
uint8 reset_reason
bool have_status
int64 status_age_ms      # age of the last ESP_STATUS when this message was made
uint8 state              # ST_* (TRIPPED / ARMING / ARMED / FAULT)
uint8 trip_reason
uint16 faults            # FAULT_* bits, latched until an ESP32 reset
uint8 stop_flags         # STOP_* bits (TOF_NEAR 1, TOF_FAULT 2, TOF_UNCAL 4, BATT_LOW 8, POWER_OFF 16)
uint8 coil
uint16 motor_mv
uint16 tof_min_mm        # 65535 = nothing valid in range
uint16 tof_age_ms
uint32 uptime_ms
uint32 crc_errors
bool host_state_fresh    # the controller's SafetyHostState is arriving (else: no power request, counter stopped)
