# ARTI-H1 interfaces of this package (included from ros2/ros2.cmake before the interfaces are generated).
# SafetyStatus is in humanoid_interfaces; SafetyHostState stays here (msg/ must sit at the package root for rosidl).
list(APPEND HUMANOID_CONTROLLER_EXTRA_INTERFACES msg/SafetyHostState.msg)
