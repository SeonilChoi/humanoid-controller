# Motor bus command (motor_interface::motor_command_t per motor). Index = motor id - 1 (motor.yaml).
# Package-local: hardware-level data inside the robot, not an interface between repositories.
builtin_interfaces/Time stamp
float64[] position   # rad (output side)
float64[] velocity   # rad/s
float64[] torque     # Nm feed-forward
float64[] kp         # driver units (motor.yaml kp)
float64[] kd
