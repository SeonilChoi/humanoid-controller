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

# One include root for all of our code: #include "hardware/motor/motor_manager.hpp", "policy/robot.hpp",
# "ros2/topics.hpp", "<robot>/<file>.hpp".
include_directories(${PROJECT_SOURCE_DIR})

# Host-only unit tests (no hardware, no ROS): ctest in the build directory, or colcon test.
option(HUMANOID_CONTROLLER_TESTS "Build the host-only unit tests" ON)
if(HUMANOID_CONTROLLER_TESTS)
    enable_testing()
endif()

# Our libraries are STATIC on purpose: the ROS 2 packages turn BUILD_SHARED_LIBS on (kept in the CMake cache), and
# shared copies are not installed, so the component libraries could not be loaded.
# ---- hardware/: motor bus, IMUs, pad --------------------------------------------------------------------------------

add_library(motor STATIC hardware/motor/motor_manager.cpp)
target_link_libraries(motor PRIVATE yaml-cpp Threads::Threads)

add_library(joy STATIC
    hardware/joy/joy_handler.cpp
    hardware/joy/f710.cpp
    hardware/joy/dualsense.cpp
)
target_link_libraries(joy PUBLIC yaml-cpp Threads::Threads usb-1.0)

# Vendored Xsens SDK (third_party/xspublic), built in its own tree with its Makefiles. -fPIC: the static Xsens
# libraries end up in the ROS 2 component libraries (shared).
set(XSPUBLIC_DIR ${PROJECT_SOURCE_DIR}/third_party/xspublic)
add_custom_target(xspublic_build
    COMMAND ${CMAKE_COMMAND} -E env "CFLAGS=-fPIC" "CXXFLAGS=-fPIC" make
    WORKING_DIRECTORY ${XSPUBLIC_DIR}
)

add_library(imu STATIC
    hardware/imu/sensor_manager.cpp
    hardware/imu/xsens_mti.cpp
    hardware/imu/iahrs.cpp
    hardware/imu/iahrs_stream.cpp
)
add_dependencies(imu xspublic_build)
target_include_directories(imu PUBLIC ${XSPUBLIC_DIR})
target_link_libraries(imu PUBLIC
    yaml-cpp
    ${XSPUBLIC_DIR}/xscontroller/libxscontroller.a
    ${XSPUBLIC_DIR}/xscommon/libxscommon.a
    ${XSPUBLIC_DIR}/xstypes/libxstypes.a
    pthread
    dl
)

# ---- policy/: ONNX policy runner and the shared robot interfaces (Robot, robot_io, kinematics, controller) -------

find_path(ONNXRUNTIME_INCLUDE_DIR onnxruntime_cxx_api.h HINTS $ENV{HOME}/.local/include)
find_library(ONNXRUNTIME_LIB onnxruntime HINTS $ENV{HOME}/.local/lib)

add_library(onnx_policy STATIC policy/onnx_policy.cpp)
target_include_directories(onnx_policy PUBLIC ${ONNXRUNTIME_INCLUDE_DIR})
target_link_libraries(onnx_policy PUBLIC yaml-cpp ${ONNXRUNTIME_LIB})

add_library(robot INTERFACE)
target_link_libraries(robot INTERFACE
    motor
    imu
    joy
    onnx_policy
    yaml-cpp
    Eigen3::Eigen
    pinocchio::pinocchio
)

# ---- tools/: bench programs, one source file each (tools/<name>.cpp -> <build>/tools/<name>; not installed) -------

file(GLOB HUMANOID_CONTROLLER_TOOLS CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/tools/*.cpp)
foreach(tool_source ${HUMANOID_CONTROLLER_TOOLS})
    get_filename_component(tool ${tool_source} NAME_WE)
    add_executable(${tool} ${tool_source})
    target_link_libraries(${tool} PRIVATE motor imu joy yaml-cpp Threads::Threads)
    set_target_properties(${tool} PROPERTIES RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/tools)
endforeach()

# ---- tests/: shared host-only tests (plain executables, exit code 0 = pass; tests/check.hpp) ----------------------

if(HUMANOID_CONTROLLER_TESTS)
    add_executable(test_i3_arbiter tests/test_i3_arbiter.cpp)
    add_test(NAME i3_arbiter COMMAND test_i3_arbiter)

    add_executable(test_iahrs_sync tests/test_iahrs_sync.cpp)
    add_test(NAME iahrs_sync COMMAND test_iahrs_sync)

    add_executable(test_iahrs_stream tests/test_iahrs_stream.cpp hardware/imu/iahrs_stream.cpp)
    target_link_libraries(test_iahrs_stream PRIVATE Threads::Threads)
    add_test(NAME iahrs_stream COMMAND test_iahrs_stream)

    add_executable(test_stream_stats tests/test_stream_stats.cpp)
    add_test(NAME stream_stats COMMAND test_stream_stats)

    add_executable(test_foot_contact tests/test_foot_contact.cpp)
    add_test(NAME foot_contact COMMAND test_foot_contact)

    add_executable(test_signal_tools tests/test_signal_tools.cpp)
    add_test(NAME signal_tools COMMAND test_signal_tools)
endif()

# ---- ros2/: ROS 2 package, built when ROS 2 is sourced (colcon build) ---------------------------------------------
# A plain cmake build without ROS 2 builds the libraries, the bench tools and the host tests.

option(HUMANOID_CONTROLLER_ROS2 "Build the ROS 2 nodes when ament_cmake is found" ON)
find_package(ament_cmake QUIET)
set(HUMANOID_CONTROLLER_WITH_ROS2 OFF)
if(HUMANOID_CONTROLLER_ROS2 AND ament_cmake_FOUND)
    set(HUMANOID_CONTROLLER_WITH_ROS2 ON)
endif()

if(HUMANOID_CONTROLLER_WITH_ROS2)
    find_package(rclcpp REQUIRED)
    find_package(rclcpp_components REQUIRED)
    find_package(sensor_msgs REQUIRED)
    find_package(std_srvs REQUIRED)
    find_package(builtin_interfaces REQUIRED)
    find_package(rosidl_default_generators REQUIRED)

    # Package-local interfaces between the hardware nodes and a controller node: every file in msg/ and srv/ (a
    # generation branch adds its own there).
    file(GLOB HUMANOID_CONTROLLER_INTERFACES RELATIVE ${PROJECT_SOURCE_DIR} CONFIGURE_DEPENDS
        ${PROJECT_SOURCE_DIR}/msg/*.msg ${PROJECT_SOURCE_DIR}/srv/*.srv)
    rosidl_generate_interfaces(${PROJECT_NAME}
        ${HUMANOID_CONTROLLER_INTERFACES}
        DEPENDENCIES builtin_interfaces
    )
    rosidl_get_typesupport_target(HUMANOID_CONTROLLER_TYPESUPPORT ${PROJECT_NAME} rosidl_typesupport_cpp)

    # What every node of this package uses
    add_library(humanoid_ros2_common INTERFACE)
    target_link_libraries(humanoid_ros2_common INTERFACE
        rclcpp::rclcpp
        rclcpp_components::component
        ${sensor_msgs_TARGETS}
        ${std_srvs_TARGETS}
        "${HUMANOID_CONTROLLER_TYPESUPPORT}"
    )

    # robot_io over the hardware nodes' topics, for controller nodes (static: linked into each controller component)
    add_library(humanoid_ros_io STATIC ros2/ros_robot_io.cpp)
    target_link_libraries(humanoid_ros_io PUBLIC humanoid_ros2_common motor imu joy)

    # Hardware nodes. Each is a component (load it into a container) and also a standalone executable.
    add_library(joy_node_component SHARED ros2/joy_node.cpp)
    target_link_libraries(joy_node_component PRIVATE humanoid_ros2_common joy)
    rclcpp_components_register_node(joy_node_component
        PLUGIN "humanoid_controller::JoyNode"
        EXECUTABLE joy_node)

    add_library(motor_bus_node_component SHARED ros2/motor_bus_node.cpp)
    target_link_libraries(motor_bus_node_component PRIVATE humanoid_ros2_common motor)
    rclcpp_components_register_node(motor_bus_node_component
        PLUGIN "humanoid_controller::MotorBusNode"
        EXECUTABLE motor_bus_node)

    add_library(imu_node_component SHARED ros2/imu_node.cpp)
    target_link_libraries(imu_node_component PRIVATE humanoid_ros2_common imu yaml-cpp)
    rclcpp_components_register_node(imu_node_component
        PLUGIN "humanoid_controller::ImuNode"
        EXECUTABLE imu_node)

    install(TARGETS joy_node_component motor_bus_node_component imu_node_component
        LIBRARY DESTINATION lib
        ARCHIVE DESTINATION lib
        RUNTIME DESTINATION bin
    )
    install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
endif()

# ---- <robot>/robot.cmake: a robot's own library, tests, nodes and launch files ------------------------------------
# Robot folders live on the generation branches (arti-h1, arti-h2, arti-h3); main has none. Nothing above names a
# robot, so main merges into a generation branch without touching the same lines. A robot.cmake builds its ROS 2
# parts only if(HUMANOID_CONTROLLER_WITH_ROS2).

file(GLOB HUMANOID_CONTROLLER_ROBOTS CONFIGURE_DEPENDS ${PROJECT_SOURCE_DIR}/*/robot.cmake)
foreach(robot_cmake ${HUMANOID_CONTROLLER_ROBOTS})
    include(${robot_cmake})
endforeach()

if(HUMANOID_CONTROLLER_WITH_ROS2)
    ament_export_dependencies(rosidl_default_runtime)
    ament_package()
endif()
