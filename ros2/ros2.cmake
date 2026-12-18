# ROS 2 part of the humanoid_controller package (included from the top-level CMakeLists.txt, so the interfaces are
# generated at the top level). Layout:
#   msg/, srv/                    package-local interfaces between the hardware nodes and a controller node
#   ros2/include, ros2/src        hardware nodes (components) and the ROS-backed robot_io (robot/core/robot_io.hpp)
#   launch/                       launch files
# A generation branch adds its own nodes by appending to
#   HUMANOID_CONTROLLER_EXTRA_INTERFACES       more msg/srv files of this package
#   HUMANOID_CONTROLLER_EXTRA_INTERFACE_DEPS   packages those interfaces use
#   HUMANOID_CONTROLLER_EXTRA_ROS2             cmake files included after the shared nodes (its own nodes, installs)
# before this file is included.

find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    msg/MotorCommands.msg
    msg/MotorStates.msg
    msg/MotorHoming.msg
    srv/GetMotorInfo.srv
    srv/SetHomingOffset.srv
    srv/NoRotationUpdate.srv
    ${HUMANOID_CONTROLLER_EXTRA_INTERFACES}
    DEPENDENCIES builtin_interfaces ${HUMANOID_CONTROLLER_EXTRA_INTERFACE_DEPS}
)
rosidl_get_typesupport_target(HUMANOID_CONTROLLER_TYPESUPPORT ${PROJECT_NAME} rosidl_typesupport_cpp)

# What every node of this package uses
add_library(humanoid_ros2_common INTERFACE)
target_include_directories(humanoid_ros2_common INTERFACE
    ${CMAKE_CURRENT_SOURCE_DIR}/ros2/include
    ${CMAKE_CURRENT_SOURCE_DIR}/robot/include
)
target_link_libraries(humanoid_ros2_common INTERFACE
    rclcpp::rclcpp
    rclcpp_components::component
    ${sensor_msgs_TARGETS}
    ${std_srvs_TARGETS}
    "${HUMANOID_CONTROLLER_TYPESUPPORT}"
)

# robot_io over the hardware nodes' topics, for controller nodes (static: linked into each controller component)
add_library(humanoid_ros_io STATIC ros2/src/ros_robot_io.cpp)
target_link_libraries(humanoid_ros_io PUBLIC humanoid_ros2_common motor sensor joy)

# Hardware nodes. Each is a component (load it into a container) and also a standalone executable.
add_library(joy_node_component SHARED ros2/src/joy_node.cpp)
target_link_libraries(joy_node_component PRIVATE humanoid_ros2_common joy)
rclcpp_components_register_node(joy_node_component
    PLUGIN "humanoid_controller::JoyNode"
    EXECUTABLE joy_node)

add_library(motor_bus_node_component SHARED ros2/src/motor_bus_node.cpp)
target_link_libraries(motor_bus_node_component PRIVATE humanoid_ros2_common motor)
rclcpp_components_register_node(motor_bus_node_component
    PLUGIN "humanoid_controller::MotorBusNode"
    EXECUTABLE motor_bus_node)

add_library(imu_node_component SHARED ros2/src/imu_node.cpp)
target_link_libraries(imu_node_component PRIVATE humanoid_ros2_common sensor yaml-cpp)
rclcpp_components_register_node(imu_node_component
    PLUGIN "humanoid_controller::ImuNode"
    EXECUTABLE imu_node)

install(TARGETS joy_node_component motor_bus_node_component imu_node_component
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

foreach(extra ${HUMANOID_CONTROLLER_EXTRA_ROS2})
    include(${extra})
endforeach()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
