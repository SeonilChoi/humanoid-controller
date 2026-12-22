# ARTI-H1 (included from the top-level CMakeLists.txt after the shared libraries and the ROS 2 hardware nodes):
# the ESP32 safety link (hardware/safety), the robot class, its host tests, and with ROS 2 its nodes and launch file.
# Configs are in config/arti_h1/.

# ---- ESP32 safety link, host side (hardware/safety) ---------------------------------------------------------------
# safety_proto: the frame codec (humanoid-interfaces safety_frame/, the one copy shared with the firmware) plus the
# pure host rules (header only); no I/O, so the PC tests link it alone. safety: the serial thread (Linux termios).
# The codec comes from humanoid_interfaces::safety_frame (colcon workspace, or a sourced one in a plain build), or
# else from a humanoid-interfaces checkout (HUMANOID_INTERFACES_DIR).
find_package(humanoid_interfaces QUIET)
if(TARGET humanoid_interfaces::safety_frame)
    set(SAFETY_FRAME_TARGET humanoid_interfaces::safety_frame)
else()
    set(HUMANOID_INTERFACES_DIR "${PROJECT_SOURCE_DIR}/../humanoid-interfaces" CACHE PATH
        "humanoid-interfaces checkout (arti-h1), used when humanoid_interfaces::safety_frame is not found")
    if(NOT EXISTS "${HUMANOID_INTERFACES_DIR}/safety_frame/frame.c")
        message(FATAL_ERROR "safety_frame not found: build humanoid_interfaces (arti-h1) in the colcon workspace and "
            "source it, or set -DHUMANOID_INTERFACES_DIR=<humanoid-interfaces checkout>")
    endif()
    add_library(safety_frame STATIC ${HUMANOID_INTERFACES_DIR}/safety_frame/frame.c)
    target_include_directories(safety_frame
        PUBLIC ${HUMANOID_INTERFACES_DIR}
        PRIVATE ${HUMANOID_INTERFACES_DIR}/safety_frame)  # frame.c includes "frame.h"
    set(SAFETY_FRAME_TARGET safety_frame)
endif()

add_library(safety_proto INTERFACE)
target_link_libraries(safety_proto INTERFACE ${SAFETY_FRAME_TARGET})

# STATIC on purpose: the ROS 2 packages found before this file turn BUILD_SHARED_LIBS on, and a shared libsafety /
# libarti_h1 is not installed, so the component libraries could not be loaded.
add_library(safety STATIC hardware/safety/safety_link.cpp)
target_link_libraries(safety PUBLIC safety_proto yaml-cpp Threads::Threads)

# ---- robot class ----------------------------------------------------------------------------------------------------
add_library(arti_h1 STATIC
    arti_h1/arti_h1.cpp
    arti_h1/observation.cpp
    arti_h1/mode.cpp
    arti_h1/servo.cpp
    arti_h1/safety.cpp
    arti_h1/homing.cpp
    arti_h1/logging.cpp
)
target_link_libraries(arti_h1 PUBLIC robot safety)

# ---- on-board bench tools that run a policy (tools/policy_bench.cpp, tools/loop_jitter.cpp) -----------------------
# The top-level tools loop links the hardware libraries only; these two also need the ONNX policy runner.
foreach(policy_tool policy_bench loop_jitter)
    target_link_libraries(${policy_tool} PRIVATE onnx_policy)
endforeach()

# ---- host-only tests ------------------------------------------------------------------------------------------------
# Safety frame codec and host rules; the bench tools' timing statistics (tools/timing_stats.hpp); the Olaf parity test of the observation / action numerics (arti_h1/olaf_math.hpp)
# against fixtures recorded from the training env (arti_h1/gen_olaf_parity_fixture.py, run on the Isaac machine, into
# arti_h1/fixtures/). Header-only: Eigen only.
if(HUMANOID_CONTROLLER_TESTS)
    add_executable(test_safety_frame hardware/safety/test_safety_frame.cpp)
    target_link_libraries(test_safety_frame PRIVATE safety_proto)
    add_test(NAME safety_frame COMMAND test_safety_frame)

    add_executable(test_safety_logic hardware/safety/test_safety_logic.cpp)
    target_link_libraries(test_safety_logic PRIVATE safety_proto)
    add_test(NAME safety_logic COMMAND test_safety_logic)

    add_executable(test_timing_stats tests/test_timing_stats.cpp)
    add_test(NAME timing_stats COMMAND test_timing_stats)

    add_executable(test_olaf_parity arti_h1/test_olaf_parity.cpp)
    target_link_libraries(test_olaf_parity PRIVATE Eigen3::Eigen)
    file(GLOB OLAF_PARITY_FIXTURES ${PROJECT_SOURCE_DIR}/arti_h1/fixtures/olaf_parity_*.txt)
    if(OLAF_PARITY_FIXTURES)
        foreach(fixture ${OLAF_PARITY_FIXTURES})
            get_filename_component(fixture_name ${fixture} NAME_WE)
            add_test(NAME ${fixture_name} COMMAND test_olaf_parity ${fixture})
        endforeach()
    else()
        message(STATUS "arti_h1: no Olaf parity fixture in arti_h1/fixtures (see arti_h1/gen_olaf_parity_fixture.py); "
                       "test_olaf_parity is built but not registered")
    endif()
endif()

# ---- ROS 2: safety_link node, controller node, launch file ---------------------------------------------------------
# SafetyHostState is generated with the package's own interfaces (msg/); SafetyStatus and the I3 messages are in
# humanoid_interfaces.
if(HUMANOID_CONTROLLER_WITH_ROS2)
    find_package(humanoid_interfaces REQUIRED)

    # safety::SafetyIO over the safety_link node, for controller nodes
    add_library(humanoid_ros_safety_io STATIC arti_h1/ros_safety_io.cpp)
    target_link_libraries(humanoid_ros_safety_io PUBLIC humanoid_ros2_common safety ${humanoid_interfaces_TARGETS})

    add_library(safety_link_node_component SHARED arti_h1/safety_link_node.cpp)
    target_link_libraries(safety_link_node_component PRIVATE humanoid_ros2_common humanoid_ros_safety_io safety)
    rclcpp_components_register_node(safety_link_node_component
        PLUGIN "humanoid_controller::SafetyLinkNode"
        EXECUTABLE safety_link_node)

    add_library(arti_h1_controller_node_component SHARED arti_h1/arti_h1_controller_node.cpp)
    target_link_libraries(arti_h1_controller_node_component PRIVATE
        humanoid_ros2_common
        humanoid_ros_io
        humanoid_ros_safety_io
        arti_h1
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
    install(FILES arti_h1/arti_h1.launch.py DESTINATION share/${PROJECT_NAME}/launch)
endif()
