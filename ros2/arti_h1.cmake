# ARTI-H1 nodes (included from ros2/ros2.cmake through HUMANOID_CONTROLLER_EXTRA_ROS2): the safety_link node, the
# controller node, the ARTI-H1 launch file and parameters. SafetyHostState is generated with the package's own
# interfaces (top-level CMakeLists.txt, HUMANOID_CONTROLLER_EXTRA_INTERFACES); SafetyStatus is in humanoid_interfaces.

find_package(humanoid_interfaces REQUIRED)

# safety::SafetyIO over the safety_link node, for controller nodes
add_library(humanoid_ros_safety_io STATIC ros2/src/ros_safety_io.cpp)
target_link_libraries(humanoid_ros_safety_io PUBLIC humanoid_ros2_common safety ${humanoid_interfaces_TARGETS})

add_library(safety_link_node_component SHARED ros2/src/safety_link_node.cpp)
target_link_libraries(safety_link_node_component PRIVATE humanoid_ros2_common humanoid_ros_safety_io safety)
rclcpp_components_register_node(safety_link_node_component
    PLUGIN "humanoid_controller::SafetyLinkNode"
    EXECUTABLE safety_link_node)

add_library(arti_h1_controller_node_component SHARED ros2/src/arti_h1_controller_node.cpp)
target_link_libraries(arti_h1_controller_node_component PRIVATE
    humanoid_ros2_common
    humanoid_ros_io
    humanoid_ros_safety_io
    robot
    yaml-cpp
    ${humanoid_interfaces_TARGETS}
)
rclcpp_components_register_node(arti_h1_controller_node_component
    PLUGIN "humanoid_controller::ArtiH1ControllerNode"
    EXECUTABLE arti_h1_controller_node)

install(TARGETS safety_link_node_component arti_h1_controller_node_component
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin
)
