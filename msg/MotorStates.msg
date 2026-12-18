# Motor bus state (motor_interface::motor_state_t per motor). Index = motor id - 1 (motor.yaml).
builtin_interfaces/Time stamp
bool running         # bus threads alive
bool comm_fault      # link fault (a master update failed or a motor stopped answering); false if the library cannot tell
float64[] position
float64[] velocity
float64[] torque
float64[] temperature
uint8[] error
