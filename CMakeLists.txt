cmake_minimum_required(VERSION 3.16)
project(humanoid_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# The static hardware libraries are linked into the ROS 2 component libraries (shared); keep the link paths
# (onnxruntime in ~/.local/lib, pinocchio in /opt/openrobots) in the installed libraries.
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH ON)

list(PREPEND CMAKE_PREFIX_PATH "/opt/openrobots")

find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)
# ESP32 safety link frame codec (humanoid-interfaces safety_frame/, the one copy shared with the firmware):
# humanoid_interfaces::safety_frame from the colcon workspace (or a sourced one in a plain build). Without it
# hardware/safety builds the codec from a humanoid-interfaces checkout (HUMANOID_INTERFACES_DIR).
find_package(humanoid_interfaces QUIET)

add_subdirectory(hardware)
add_subdirectory(robot)
add_subdirectory(examples)

# Host-only unit tests (no hardware, no ROS): ctest in the build directory, or colcon test
option(HUMANOID_CONTROLLER_TESTS "Build the host-only unit tests" ON)
if(HUMANOID_CONTROLLER_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()

# ROS 2 package (ros2/ros2.cmake): built when ROS 2 is sourced (colcon build); the robot runs only through it. A
# plain cmake build without ROS 2 builds the libraries, the bench examples and the host tests.
# ARTI-H1 adds the safety-link interface SafetyHostState (SafetyStatus is in humanoid_interfaces), the controller
# and safety-link nodes, its launch file and parameters.
set(HUMANOID_CONTROLLER_EXTRA_INTERFACES
    msg/SafetyHostState.msg
)
set(HUMANOID_CONTROLLER_EXTRA_INTERFACE_DEPS)
set(HUMANOID_CONTROLLER_EXTRA_ROS2 ${CMAKE_CURRENT_SOURCE_DIR}/ros2/arti_h1.cmake)
option(HUMANOID_CONTROLLER_ROS2 "Build the ROS 2 nodes when ament_cmake is found" ON)
find_package(ament_cmake QUIET)
if(HUMANOID_CONTROLLER_ROS2 AND ament_cmake_FOUND)
    include(ros2/ros2.cmake)
endif()
